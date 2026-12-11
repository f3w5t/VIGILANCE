/**
 * Browser/Node client for the VIGILANCE backend. Request/response is correlated with data.requestId.
 * This module only transports messages; it does not interpret sensor data or make driving decisions.
 */
import { decodeFrame, encodeFrame, type ClientMessageType, type Frame, type Header, type SensorType } from './protocol.ts';
import { log } from '../utils/logger';

export class BackendError extends Error {
  readonly code: string;
  constructor(code: string, message: string) { super(message); this.name = 'BackendError'; this.code = code; }
}
export type ConnectionState = 'idle' | 'connecting' | 'open' | 'closed';
export interface ClientOptions { url: string; requestTimeoutMs?: number; webSocketImpl?: typeof WebSocket; maxBufferedBytes?: number }
type Pending = { resolve: (f: Frame) => void; reject: (e: Error) => void; timer: ReturnType<typeof setTimeout> };

export class BackendClient {
  private ws: WebSocket | null = null;
  private pending = new Map<string, Pending>();
  private handlers = new Set<(f: Frame) => void>();
  private stateHandlers = new Set<(s: ConnectionState) => void>();
  private seqByStream = new Map<string, number>();
  private nextRequest = 1;
  private opts: Required<Pick<ClientOptions, 'url' | 'requestTimeoutMs' | 'maxBufferedBytes'>> & { webSocketImpl?: typeof WebSocket };
  state: ConnectionState = 'idle';
  session: string | null = null;
  droppedLocal = 0;

  constructor(options: ClientOptions) { this.opts = { requestTimeoutMs: 8000, maxBufferedBytes: 4 * 1024 * 1024, ...options }; }

  private setState(s: ConnectionState) { const previous = this.state; this.state = s; log.info('backend', `connection ${previous} → ${s}`, { url: this.opts.url }); this.stateHandlers.forEach((h) => h(s)); }
  onFrame(h: (f: Frame) => void) { this.handlers.add(h); return () => { this.handlers.delete(h); }; }
  onState(h: (s: ConnectionState) => void) { this.stateHandlers.add(h); return () => { this.stateHandlers.delete(h); }; }

  connect(): Promise<void> {
    if (this.state === 'open' || this.state === 'connecting') return Promise.reject(new BackendError('bad_state', `Already ${this.state}.`));
    const Impl = this.opts.webSocketImpl ?? globalThis.WebSocket;
    if (!Impl) return Promise.reject(new BackendError('no_websocket', 'WebSocket is not available in this environment.'));
    this.setState('connecting');
    return new Promise((resolve, reject) => {
      const ws = new Impl(this.opts.url); ws.binaryType = 'arraybuffer'; this.ws = ws;
      ws.onopen = () => { this.setState('open'); resolve(); };
      ws.onerror = () => { if (this.state === 'connecting') { this.setState('closed'); reject(new BackendError('connect_failed', `Could not connect to ${this.opts.url}. Is the backend running (npm run dev:all)?`)); } };
      ws.onclose = (ev) => {
        const wasConnecting = this.state === 'connecting';
        this.session = null; this.setState('closed');
        // close() during CONNECTING (React StrictMode mounts/unmounts effects) must settle connect(), not hang.
        if (wasConnecting) reject(new BackendError('connect_aborted', `Connection to ${this.opts.url} was closed before it opened.`));
        const err = new BackendError('connection_closed', `Connection closed (code ${ev.code}${ev.reason ? `: ${ev.reason}` : ''}).`);
        for (const p of this.pending.values()) { clearTimeout(p.timer); p.reject(err); }
        this.pending.clear();
      };
      ws.onmessage = (ev) => {
        if (!(ev.data instanceof ArrayBuffer)) return; // the backend only sends binary frames
        let frame: Frame; try { frame = decodeFrame(ev.data); } catch (e) { console.error('[backendClient] dropped malformed frame:', e); return; }
        const rid = frame.header.data.requestId;
        if (typeof rid === 'string' && this.pending.has(rid)) {
          const p = this.pending.get(rid)!; this.pending.delete(rid); clearTimeout(p.timer);
          if (frame.header.type === 'system.error') { log.error('backend', 'request failed', frame.header.data); p.reject(new BackendError(String(frame.header.data.code), String(frame.header.data.message))); }
          else p.resolve(frame);
        }
        if (frame.header.type.startsWith('system.')) log.debug('backend', `received ${frame.header.type}`, frame.header.data);
        this.handlers.forEach((h) => h(frame));
      };
    });
  }

  close() { this.ws?.close(); }

  private send(type: ClientMessageType, simTime: number | null, data: Record<string, unknown>, payload?: Uint8Array, seq?: number, bin?: Header['bin']) {
    if (!this.ws || this.state !== 'open') throw new BackendError('not_connected', 'Not connected to the backend.');
    const key = type + ':' + String(data.sensorId ?? '');
    const s = seq ?? (this.seqByStream.set(key, (this.seqByStream.get(key) ?? -1) + 1), this.seqByStream.get(key)!);
    this.ws.send(encodeFrame({ type, session: this.session, seq: s, simTime, data, ...(bin ? { bin } : {}) }, payload));
    if (!type.startsWith('sensor.')) log.debug('backend', `sent ${type}`, { session: this.session, simTime, data });
  }

  private request(type: ClientMessageType, simTime: number | null, data: Record<string, unknown>): Promise<Frame> {
    const requestId = `r${this.nextRequest++}`;
    return new Promise((resolve, reject) => {
      const timer = setTimeout(() => { this.pending.delete(requestId); reject(new BackendError('timeout', `No response to ${type} within ${this.opts.requestTimeoutMs} ms.`)); }, this.opts.requestTimeoutMs);
      this.pending.set(requestId, { resolve, reject, timer });
      try { this.send(type, simTime, { ...data, requestId }); } catch (e) { clearTimeout(timer); this.pending.delete(requestId); reject(e as Error); }
    });
  }

  /** Starts a session; the backend launches the Python worker on demand. Resolves when Python acknowledges. */
  async startSession(config: Record<string, unknown> = {}): Promise<string> {
    const f = await this.request('simulation.start', 0, { config });
    this.session = f.header.session; log.info('simulation', 'session started', { session: this.session, config }); if (!this.session) throw new BackendError('protocol', 'Backend did not return a session id.');
    return this.session;
  }
  async resetSession() { await this.request('simulation.reset', 0, {}); log.info('simulation', 'session reset', { session: this.session }); }
  async stopSession() { await this.request('simulation.stop', null, {}); log.info('simulation', 'session stopped', { session: this.session }); this.session = null; }
  /** target 'backend' measures client<->Node; 'worker' measures client<->Node<->Python and returns Python's sensor accounting. */
  async ping(target: 'backend' | 'worker' = 'backend') {
    const t0 = performance.now(); const f = await this.request('system.ping', null, { target, t: t0 });
    return { rttMs: performance.now() - t0, origin: String(f.header.data.origin), data: f.header.data };
  }
  /**
   * Fire-and-forget sensor packet; the backend drops stale/backed-up packets and never queues them.
   * The browser side follows the same rule: if the socket's send buffer is already holding more than
   * `maxBufferedBytes` (slow link, e.g. through a tunnel), the packet is dropped and counted instead of
   * growing the buffer without bound. Returns false when the packet was dropped.
   */
  sendSensor(type: SensorType, p: { simTime: number; sensorId: string; frame: string; seq: number; meta?: Record<string, unknown>; payload?: Uint8Array; bin?: Header['bin'] }): boolean {
    if (this.ws && this.ws.bufferedAmount > this.opts.maxBufferedBytes) { this.droppedLocal++; return false; }
    this.send(type, p.simTime, { sensorId: p.sensorId, frame: p.frame, ...(p.meta ?? {}) }, p.payload, p.seq, p.bin);
    return true;
  }
}
