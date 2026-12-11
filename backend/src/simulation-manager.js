/**
 * Session manager. One active session per client connection; the Python worker is started on the
 * first session and stopped (gracefully) when the last session ends. A crashed worker is NOT silently
 * restarted: sessions receive system.error{worker_exit} and the client must start again, so failures stay visible.
 */
import { randomUUID } from 'node:crypto';
import { CLIENT_TYPES, SENSOR_TYPES } from './protocol/codec.js';
import { SensorRouter } from './sensor-router.js';

export class SimulationManager {
  /** @param {{createWorker:()=>import('./python-worker.js').PythonWorker, logger?:object, statusIntervalMs?:number, ackTimeoutMs?:number, idleStopMs?:number}} o */
  constructor(o) {
    this.o = { logger: console, statusIntervalMs: 1000, ackTimeoutMs: 5000, idleStopMs: 1000, ...o };
    this.sessions = new Map(); this.endedSessions = new Set();
    this.worker = null; this.starting = null; this.router = null; this.statusTimer = null; this.idleTimer = null;
  }

  snapshot() { return { worker: this.worker ? this.worker.snapshot() : { state: 'stopped', pid: null, healthy: true, rttMs: null }, sensors: this.router?.snapshot() ?? null, sessions: this.sessions.size }; }

  #err(conn, code, message, requestId) { conn.send({ type: 'system.error', session: conn.session, data: { code, message, ...(requestId ? { requestId } : {}) } }); }

  async #ensureWorker() {
    clearTimeout(this.idleTimer); this.idleTimer = null;
    if (this.worker && this.worker.state === 'ready') return this.worker;
    if (this.starting) return this.starting;
    const worker = this.o.createWorker();
    worker.on('message', (h, p) => this.#fromWorker(h, p));
    worker.on('exit', (info) => this.#onExit(worker, info));
    worker.on('unhealthy', () => this.#broadcastError('worker_unhealthy', 'The Python worker stopped answering heartbeats.'));
    worker.on('recovered', () => this.#broadcast({ type: 'system.status', data: { event: 'worker_recovered' } }));
    this.o.logger.info?.('[simulation] starting Python AI worker');
    this.starting = worker.start().then(() => { this.worker = worker; this.router = new SensorRouter(worker); this.o.logger.info?.('[simulation] Python AI worker ready', worker.snapshot()); return worker; }).catch((error) => { this.o.logger.error?.('[simulation] Python AI worker failed to start', error); throw error; }).finally(() => { this.starting = null; });
    return this.starting;
  }

  #broadcast(header) { for (const s of this.sessions.values()) s.conn.send({ ...header, session: s.id }); }
  #broadcastError(code, message, extra = {}) { this.#broadcast({ type: 'system.error', data: { code, message, ...extra } }); }

  #onExit(worker, info) {
    if (worker !== this.worker) return;
    this.worker = null; this.router = null;
    if (!info.expected) {
      this.o.logger.error?.(`[manager] worker exited unexpectedly (code ${info.code}, signal ${info.signal})`);
      this.#broadcastError('worker_exit', `The Python worker exited unexpectedly (code ${info.code}, signal ${info.signal}). Start a new session to relaunch it.`, { exitCode: info.code, signal: info.signal });
      for (const s of this.sessions.values()) { clearTimeout(s.ackTimer); s.conn.session = null; }
      this.sessions.clear(); this.#syncTimers();
    }
  }

  #fromWorker(header, payload) {
    const s = header.session ? this.sessions.get(header.session) : null;
    if (!s) {
      // A stop acknowledgement may arrive after the browser disconnected and
      // #endSession already removed the session. This is an expected late frame,
      // not evidence of a worker/session corruption. Keep tombstones bounded.
      if (header.session && !this.endedSessions.has(header.session)) {
        this.o.logger.warn?.(`[manager] dropped worker message for unknown session ${header.session}`);
      }
      return;
    }
    if (header.type === 'system.status') {
      if (header.data.event === 'simulation.started') clearTimeout(s.ackTimer);
      if (header.data.event === 'simulation.stopped') { this.#endSession(s); s.conn.send(header, payload); return; }
    }
    s.conn.send(header, payload);
  }

  #endSession(s) {
    clearTimeout(s.ackTimer); this.sessions.delete(s.id); this.o.logger.info?.(`[simulation] session ended id=${s.id}`);
    this.endedSessions.add(s.id);
    if (this.endedSessions.size > 128) this.endedSessions.delete(this.endedSessions.values().next().value);
    if (s.conn.session === s.id) s.conn.session = null; this.router?.reset(s.id); this.#syncTimers();
    this.#scheduleIdleStop();
  }
  #syncTimers() {
    if (this.sessions.size && !this.statusTimer) { this.statusTimer = setInterval(() => this.#broadcast({ type: 'system.status', data: { event: 'heartbeat', ...this.snapshot() } }), this.o.statusIntervalMs); this.statusTimer.unref?.(); }
    else if (!this.sessions.size && this.statusTimer) { clearInterval(this.statusTimer); this.statusTimer = null; }
  }

  /** Entry point for every validated client message. Never throws for client mistakes; replies with system.error. */
  async handle(conn, header, payload) {
    const requestId = typeof header.data.requestId === 'string' ? header.data.requestId.slice(0, 64) : undefined;
    if (!CLIENT_TYPES.has(header.type)) return this.#err(conn, 'forbidden_type', `${header.type} cannot be sent by clients.`, requestId);
    if (header.type === 'system.ping' && header.data.target !== 'worker') {
      return conn.send({ type: 'system.pong', session: conn.session, data: { requestId, origin: 'backend', t: header.data.t ?? null, serverTime: Date.now(), ...this.snapshot() } });
    }
    if (header.type === 'simulation.start') return this.#start(conn, header, requestId);
    if (!conn.session) return this.#err(conn, 'session_required', `${header.type} requires an active session; send simulation.start first.`, requestId);
    if (header.session !== null && header.session !== conn.session) return this.#err(conn, 'session_mismatch', 'header.session does not match this connection\'s session.', requestId);
    const s = this.sessions.get(conn.session);
    if (!s || !this.worker) return this.#err(conn, 'worker_unavailable', 'The Python worker is not running.', requestId);
    if (SENSOR_TYPES.includes(header.type)) { this.router.route(s.id, header, payload); return; }
    const res = this.worker.send({ type: header.type, session: s.id, simTime: header.simTime, data: header.data });
    if (!res.sent) return this.#err(conn, 'worker_unavailable', `Could not reach the Python worker (${res.reason}).`, requestId);
    if (header.type === 'simulation.reset') this.router.reset(s.id);
    if (header.type === 'simulation.stop') s.ackTimer = setTimeout(() => { this.#err(conn, 'worker_timeout', 'Worker did not acknowledge stop; session closed anyway.', requestId); this.#endSession(s); }, this.o.ackTimeoutMs);
  }

  async #start(conn, header, requestId) {
    if (conn.session) return this.#err(conn, 'session_active', 'This connection already has an active session.', requestId);
    let worker;
    try { worker = await this.#ensureWorker(); }
    catch (e) { this.o.logger.error?.(`[manager] worker start failed: ${e.message}`); return this.#err(conn, 'worker_start_failed', e.message, requestId); }
    if (conn.closed) { this.#maybeIdle(); return; }
    if (conn.session) return this.#err(conn, 'session_active', 'This connection already has an active session.', requestId);
    const id = randomUUID(); const s = { id, conn, ackTimer: null };
    this.sessions.set(id, s); conn.session = id; this.router.reset(id); this.o.logger.info?.(`[simulation] session created id=${id}`); this.#syncTimers();
    const res = worker.send({ type: 'simulation.start', session: id, simTime: header.simTime, data: header.data });
    if (!res.sent) { this.#endSession(s); return this.#err(conn, 'worker_unavailable', `Could not reach the Python worker (${res.reason}).`, requestId); }
    s.ackTimer = setTimeout(() => { this.#err(conn, 'worker_timeout', 'Python worker did not acknowledge simulation.start.', requestId); this.#endSession(s); }, this.o.ackTimeoutMs);
  }
  #scheduleIdleStop() {
    clearTimeout(this.idleTimer);
    this.idleTimer = null;
    if (this.sessions.size !== 0 || !this.worker) return;
    const worker = this.worker;
    this.idleTimer = setTimeout(() => {
      this.idleTimer = null;
      // A StrictMode remount or quick scenario/session reconnect may have
      // attached while this idle grace period was running. Never stop a worker
      // that has become active again.
      if (this.sessions.size !== 0 || this.worker !== worker) return;
      void worker.stop()
        .then((result) => this.o.logger.log?.(`[manager] worker stopped (graceful=${result.graceful})`))
        .catch((error) => this.o.logger.error?.(`[manager] worker idle stop failed: ${error.message}`));
    }, this.o.idleStopMs);
  }

  #maybeIdle() { this.#scheduleIdleStop(); }

  /** Called when a client connection closes. */
  detach(conn) {
    conn.closed = true;
    const s = conn.session ? this.sessions.get(conn.session) : null;
    if (s && this.worker) { this.worker.send({ type: 'simulation.stop', session: s.id, data: {} }); }
    if (s) this.#endSession(s);
  }

  async shutdown() {
    clearInterval(this.statusTimer); clearTimeout(this.idleTimer); this.statusTimer = null;
    for (const s of this.sessions.values()) clearTimeout(s.ackTimer);
    this.sessions.clear();
    if (this.starting) await this.starting.catch(() => {});
    if (this.worker) { const w = this.worker; await w.stop(); }
  }
}
