/**
 * Supervises one Python AI worker process (child_process.spawn, binary framed stdio).
 * Node never performs inference; it only starts, feeds, monitors and stops the worker.
 * Worker stdout carries protocol frames ONLY; its stderr is treated as log output.
 */
import { spawn } from 'node:child_process';
import { EventEmitter } from 'node:events';
import { performance } from 'node:perf_hooks';
import { DEFAULT_LIMITS, FrameParser, ProtocolError, SENSOR_TYPES, WORKER_INBOUND_TYPES, WORKER_OUTBOUND_TYPES, encode } from './protocol/codec.js';

export class WorkerStartError extends Error {
  constructor(code, message) { super(message); this.name = 'WorkerStartError'; this.code = code; }
}

export class PythonWorker extends EventEmitter {
  /** @param {{command:string,args:string[],cwd?:string,env?:object,limits?:object,startupTimeoutMs?:number,pingIntervalMs?:number,missedPingsLimit?:number,maxPendingBytes?:number,shutdownGraceMs?:number,killGraceMs?:number,logger?:object}} o */
  constructor(o) {
    super();
    this.o = { limits: DEFAULT_LIMITS, startupTimeoutMs: 15000, pingIntervalMs: 2000, missedPingsLimit: 3, maxPendingBytes: 128 * 1024, shutdownGraceMs: 2000, killGraceMs: 1000, logger: console, ...o };
    this.state = 'stopped'; // stopped | starting | ready | stopping | crashed
    this.child = null; this.hello = null; this.healthy = true; this.rttMs = null;
    this.stats = { framesIn: 0, framesOut: 0, droppedBackpressure: 0 };
    this.#seq = 0; this.#missed = 0; this.#awaitingPong = false;
  }
  #seq; #missed; #awaitingPong; #pingTimer = null; #closed = null; #startFailed = false;

  get pid() { return this.child?.pid ?? null; }
  snapshot() { return { state: this.state, pid: this.pid, healthy: this.healthy, rttMs: this.rttMs, python: this.hello?.python ?? null, capabilities: this.hello?.capabilities ?? null, ...this.stats }; }

  start() {
    if (this.state !== 'stopped' && this.state !== 'crashed') return Promise.reject(new WorkerStartError('bad_state', `Cannot start a worker in state ${this.state}.`));
    this.state = 'starting'; this.hello = null; this.healthy = true; this.rttMs = null; this.#missed = 0; this.#awaitingPong = false;
    const { command, args, cwd, env, limits, startupTimeoutMs, logger } = this.o;
    return new Promise((resolve, reject) => {
      let settled = false;
      const fail = (err) => { if (settled) return; settled = true; this.#startFailed = true; clearTimeout(timer); if (this.state === 'starting') this.state = 'crashed'; try { this.child?.kill('SIGKILL'); } catch { /* already gone */ } reject(err); };
      let child;
      try { child = spawn(command, args, { cwd, env: { ...process.env, ...env, PYTHONUNBUFFERED: '1', PYTHONUTF8: '1' }, stdio: ['pipe', 'pipe', 'pipe'], windowsHide: true }); }
      catch (e) { this.state = 'crashed'; reject(new WorkerStartError('spawn_failed', `Could not spawn ${command}: ${e.message}`)); return; }
      this.child = child;
      this.#closed = new Promise((r) => child.once('close', (code, signal) => r({ code, signal })));
      const parser = new FrameParser(limits, WORKER_OUTBOUND_TYPES);
      const timer = setTimeout(() => fail(new WorkerStartError('startup_timeout', `Python worker sent no ready message within ${startupTimeoutMs} ms.`)), startupTimeoutMs);
      child.stdin.on('error', (e) => logger.warn?.(`[worker] stdin error: ${e.code ?? e.message}`));
      child.once('error', (e) => fail(new WorkerStartError(e.code === 'ENOENT' ? 'executable_not_found' : 'spawn_failed', `Could not run "${command}": ${e.message}`)));
      child.stdout.on('data', (chunk) => {
        let frames;
        try { frames = parser.push(chunk); }
        catch (e) { logger.error?.(`[worker] fatal framing error: ${e.message}`); this.emit('error', e instanceof ProtocolError ? e : new Error(String(e))); fail(new WorkerStartError('bad_worker_output', e.message)); try { child.kill('SIGKILL'); } catch { /* ignore */ } return; }
        for (const f of frames) {
          this.stats.framesIn++;
          if (f.header.type === 'system.status' && f.header.data.event === 'ready' && this.state === 'starting') {
            this.hello = f.header.data; this.state = 'ready'; settled = true; clearTimeout(timer); this.#startHeartbeat(); resolve(this.snapshot());
          } else this.#onFrame(f);
        }
      });
      let errTail = '';
      child.stderr.on('data', (d) => { errTail = (errTail + d.toString('utf8')).slice(-4000); for (const line of d.toString('utf8').split(/\r?\n/)) if (line) { logger.log?.(`[python] ${new Date().toISOString()} ${line}`); this.emit('log', line); } });
      child.once('close', (code, signal) => {
        clearInterval(this.#pingTimer); this.#pingTimer = null;
        const expected = this.state === 'stopping';
        if (this.#startFailed) { this.#startFailed = false; this.child = null; return; } // start() already rejected
        if (!settled) { settled = true; clearTimeout(timer); this.state = 'crashed'; reject(new WorkerStartError('exited_during_startup', `Python worker exited during startup (code ${code}, signal ${signal}). Last stderr: ${errTail.trim().split('\n').slice(-3).join(' | ') || '(none)'}`)); return; }
        this.state = expected ? 'stopped' : 'crashed'; this.child = null;
        this.emit('exit', { code, signal, expected });
      });
    });
  }

  #onFrame({ header, payload }) {
    if (header.type === 'system.pong' && header.data.heartbeat === true) {
      this.rttMs = performance.now() - header.data.t; this.#missed = 0; this.#awaitingPong = false;
      if (!this.healthy) { this.healthy = true; this.emit('recovered'); }
      return;
    }
    this.emit('message', header, payload);
  }
  #startHeartbeat() {
    const { pingIntervalMs, missedPingsLimit } = this.o;
    this.#pingTimer = setInterval(() => {
      if (this.state !== 'ready') return;
      if (this.#awaitingPong && ++this.#missed >= missedPingsLimit && this.healthy) { this.healthy = false; this.emit('unhealthy', { missedPings: this.#missed }); }
      this.#awaitingPong = true;
      this.send({ type: 'system.ping', data: { heartbeat: true, t: performance.now() } }, undefined, { critical: true });
    }, pingIntervalMs);
    this.#pingTimer.unref?.();
  }

  /** Send a frame. Sensor frames are dropped (not queued) when the pipe is backed up. Returns {sent, reason?}. */
  send(header, payload, { critical = false } = {}) {
    if (this.state !== 'ready' && this.state !== 'stopping') return { sent: false, reason: 'not_running' };
    const stdin = this.child?.stdin; if (!stdin || stdin.destroyed || !stdin.writable) return { sent: false, reason: 'pipe_closed' };
    if (!critical && SENSOR_TYPES.includes(header?.type) && stdin.writableLength > this.o.maxPendingBytes) { this.stats.droppedBackpressure++; return { sent: false, reason: 'backpressure' }; }
    const frame = encode({ session: null, simTime: null, data: {}, seq: this.#seq++, ...header }, payload, this.o.limits, WORKER_INBOUND_TYPES);
    stdin.write(frame); this.stats.framesOut++; return { sent: true };
  }

  /** Graceful stop: system.shutdown, then SIGTERM, then SIGKILL. Resolves once the process has closed. */
  async stop() {
    if (!this.child || this.state === 'stopped' || this.state === 'crashed') { this.state = this.state === 'crashed' ? 'crashed' : 'stopped'; return { graceful: true, alreadyStopped: true }; }
    this.state = 'stopping'; clearInterval(this.#pingTimer);
    const child = this.child, { shutdownGraceMs, killGraceMs } = this.o;
    let graceful = true;
    try { this.send({ type: 'system.shutdown' }, undefined, { critical: true }); child.stdin.end(); } catch { /* process already gone */ }
    const t1 = setTimeout(() => { graceful = false; try { child.kill('SIGTERM'); } catch { /* ignore */ } }, shutdownGraceMs);
    const t2 = setTimeout(() => { graceful = false; try { child.kill('SIGKILL'); } catch { /* ignore */ } }, shutdownGraceMs + killGraceMs);
    const res = await this.#closed; clearTimeout(t1); clearTimeout(t2);
    return { graceful: graceful && res.code === 0, ...res };
  }
}
