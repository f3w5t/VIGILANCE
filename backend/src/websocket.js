import { randomUUID } from 'node:crypto';
import { WebSocketServer } from 'ws';
import { CLIENT_TYPES, PREAMBLE_BYTES, ProtocolError, decode, encode, validateHeader } from './protocol/codec.js';

// ai.control is safety-critical: it is never silently dropped. If a client cannot keep up we close the
// link so the browser arbiter sees a disconnect and applies its conservative braking fallback.
const DROPPABLE = new Set(['ai.perception', 'ai.tracking', 'ai.prediction', 'ai.planning']);

export function isOriginAllowed(origin, allowedOrigins) {
  if (origin === undefined || origin === '') return true; // non-browser clients (tests, CLI tools)
  return allowedOrigins.includes(origin);
}

export function attachWebSocket({ httpServer, manager, limits, allowedOrigins, logger = console, path = '/ws', maxClientBufferBytes = 8 * 1024 * 1024 }) {
  const wss = new WebSocketServer({
    server: httpServer, path,
    maxPayload: limits.maxHeaderBytes + limits.maxPayloadBytes + PREAMBLE_BYTES, // ws closes with 1009 above this
    verifyClient: (info, done) => (isOriginAllowed(info.origin, allowedOrigins) ? done(true) : done(false, 403, 'Origin not allowed')),
  });
  wss.on('connection', (ws) => {
    const seqByType = new Map();
    const conn = {
      id: randomUUID(), session: null, closed: false,
      send(header, payload) {
        if (ws.readyState !== ws.OPEN) return false;
        if (ws.bufferedAmount > maxClientBufferBytes) {
          if (DROPPABLE.has(header.type)) return false; // slow client: drop stale AI telemetry only
          if (header.type === 'ai.control') {
            logger.warn?.("[ws] client backpressure while delivering ai.control; closing link so autonomy falls back to braking");
            ws.close(1013, 'control_backpressure');
            return false;
          }
        }
        const seq = header.seq ?? (seqByType.set(header.type, (seqByType.get(header.type) ?? -1) + 1), seqByType.get(header.type));
        try { ws.send(encode({ simTime: null, data: {}, ...header, seq }, payload, limits), { binary: true }); return true; }
        catch (e) { logger.error?.(`[ws] could not encode outgoing ${header.type}: ${e.message}`); return false; }
      },
    };
    const reject = (e, requestId) => conn.send({ type: 'system.error', session: conn.session, data: { code: e.code ?? 'bad_frame', message: e.message, ...(requestId ? { requestId } : {}) } });
    ws.on('message', (data, isBinary) => {
      let header, payload;
      try {
        if (isBinary) ({ header, payload } = decode(data, limits, CLIENT_TYPES));
        else {
          if (data.length > limits.maxHeaderBytes) throw new ProtocolError('header_too_large', 'Text message too large.');
          let raw; try { raw = JSON.parse(data.toString('utf8')); } catch { throw new ProtocolError('bad_header', 'Text message is not valid JSON.'); }
          header = validateHeader(raw, CLIENT_TYPES); payload = Buffer.alloc(0);
        }
      } catch (e) { reject(e); return; }
      manager.handle(conn, header, payload).catch((e) => { logger.error?.(`[ws] handler failure: ${e.stack ?? e}`); reject(new ProtocolError('internal_error', 'Internal backend error.'), header.data.requestId); });
    });
    ws.on('close', () => manager.detach(conn));
    ws.on('error', (e) => logger.warn?.(`[ws] socket error: ${e.message}`));
  });
  return wss;
}
