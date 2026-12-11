/**
 * Collision Radar wire protocol, version 1 (see docs/PROTOCOL.md).
 *
 * Frame = 12-byte preamble | JSON header (UTF-8) | binary payload
 *   preamble: ASCII "CRP1", uint32 BE headerLength, uint32 BE payloadLength
 * The same frame is used on WebSocket (binary messages) and on the Node<->Python stdio pipes.
 * Length limits are checked from the preamble BEFORE any body bytes are buffered.
 */
import { Buffer } from 'node:buffer';

export const PROTOCOL_VERSION = 1;
export const MAGIC = Buffer.from('CRP1', 'ascii');
export const PREAMBLE_BYTES = 12;
export const DEFAULT_LIMITS = Object.freeze({ maxHeaderBytes: 64 * 1024, maxPayloadBytes: 8 * 1024 * 1024 });

export const SENSOR_TYPES = Object.freeze(['sensor.camera', 'sensor.lidar', 'sensor.radar', 'sensor.imu', 'sensor.gnss']);
export const AI_TYPES = Object.freeze(['ai.perception', 'ai.tracking', 'ai.prediction', 'ai.planning', 'ai.control']);
/** Types a browser client may send. */
export const CLIENT_TYPES = new Set(['simulation.start', 'simulation.stop', 'simulation.reset', 'system.ping', ...SENSOR_TYPES]);
/** Types the backend may send to the Python worker (clients can never send system.shutdown). */
export const WORKER_INBOUND_TYPES = new Set([...CLIENT_TYPES, 'system.shutdown']);
/** Types the worker may send; the same set is what clients may receive. */
export const WORKER_OUTBOUND_TYPES = new Set(['system.status', 'system.error', 'system.pong', ...AI_TYPES]);
export const ALL_TYPES = new Set([...WORKER_INBOUND_TYPES, ...WORKER_OUTBOUND_TYPES]);

const HEADER_KEYS = ['v', 'type', 'session', 'seq', 'simTime', 'data', 'bin'];
const SESSION_RE = /^[A-Za-z0-9_-]{1,64}$/;

export class ProtocolError extends Error {
  constructor(code, message) { super(message); this.name = 'ProtocolError'; this.code = code; }
}
const isPlain = (v) => v !== null && typeof v === 'object' && !Array.isArray(v);

/** Validate and normalise a header. Throws ProtocolError; never returns a partially valid header. */
export function validateHeader(raw, allowedTypes = ALL_TYPES) {
  if (!isPlain(raw)) throw new ProtocolError('bad_header', 'Header must be a JSON object.');
  for (const key of Object.keys(raw)) if (!HEADER_KEYS.includes(key)) throw new ProtocolError('bad_header', `Unknown header field "${key}".`);
  if (raw.v !== PROTOCOL_VERSION) throw new ProtocolError('unsupported_version', `Protocol version ${String(raw.v)} is not supported (expected ${PROTOCOL_VERSION}).`);
  if (typeof raw.type !== 'string' || !ALL_TYPES.has(raw.type)) throw new ProtocolError('unknown_type', `Unknown message type ${JSON.stringify(raw.type)}.`);
  if (!allowedTypes.has(raw.type)) throw new ProtocolError('forbidden_type', `Message type ${raw.type} is not allowed on this channel.`);
  const session = raw.session ?? null;
  if (session !== null && (typeof session !== 'string' || !SESSION_RE.test(session))) throw new ProtocolError('bad_header', 'session must be null or 1-64 chars of [A-Za-z0-9_-].');
  if (!Number.isSafeInteger(raw.seq) || raw.seq < 0) throw new ProtocolError('bad_header', 'seq must be a non-negative integer.');
  const simTime = raw.simTime ?? null;
  if (simTime !== null && (typeof simTime !== 'number' || !Number.isFinite(simTime) || simTime < 0)) throw new ProtocolError('bad_header', 'simTime must be null or a finite non-negative number of simulation seconds.');
  const data = raw.data ?? {};
  if (!isPlain(data)) throw new ProtocolError('bad_header', 'data must be a JSON object.');
  if (raw.bin !== undefined) {
    if (!isPlain(raw.bin) || typeof raw.bin.encoding !== 'string' || raw.bin.encoding.length === 0 || raw.bin.encoding.length > 32) throw new ProtocolError('bad_header', 'bin must be {encoding: string, shape?: number[]}.');
    if (raw.bin.shape !== undefined && (!Array.isArray(raw.bin.shape) || raw.bin.shape.length > 4 || !raw.bin.shape.every((n) => Number.isSafeInteger(n) && n >= 0))) throw new ProtocolError('bad_header', 'bin.shape must be up to 4 non-negative integers.');
  }
  if (raw.type.startsWith('sensor.')) {
    if (simTime === null) throw new ProtocolError('sensor_invalid', 'Sensor packets must carry a simulation timestamp.');
    if (typeof data.sensorId !== 'string' || data.sensorId.length === 0 || data.sensorId.length > 64) throw new ProtocolError('sensor_invalid', 'Sensor packets must carry data.sensorId.');
    if (typeof data.frame !== 'string' || data.frame.length === 0 || data.frame.length > 64) throw new ProtocolError('sensor_invalid', 'Sensor packets must name their coordinate frame in data.frame.');
  }
  const out = { v: PROTOCOL_VERSION, type: raw.type, session, seq: raw.seq, simTime, data };
  if (raw.bin !== undefined) out.bin = raw.bin;
  return out;
}

export function encode(header, payload = Buffer.alloc(0), limits = DEFAULT_LIMITS, allowedTypes = ALL_TYPES) {
  const h = validateHeader({ v: PROTOCOL_VERSION, ...header }, allowedTypes);
  const headerBytes = Buffer.from(JSON.stringify(h), 'utf8');
  const body = Buffer.isBuffer(payload) ? payload : Buffer.from(payload.buffer, payload.byteOffset, payload.byteLength);
  if (headerBytes.length > limits.maxHeaderBytes) throw new ProtocolError('header_too_large', `Header is ${headerBytes.length} bytes (limit ${limits.maxHeaderBytes}).`);
  if (body.length > limits.maxPayloadBytes) throw new ProtocolError('payload_too_large', `Payload is ${body.length} bytes (limit ${limits.maxPayloadBytes}).`);
  const pre = Buffer.alloc(PREAMBLE_BYTES); MAGIC.copy(pre, 0); pre.writeUInt32BE(headerBytes.length, 4); pre.writeUInt32BE(body.length, 8);
  return Buffer.concat([pre, headerBytes, body]);
}

function checkPreamble(buf, limits) {
  if (!buf.subarray(0, 4).equals(MAGIC)) throw new ProtocolError('bad_frame', 'Bad frame magic.');
  const hl = buf.readUInt32BE(4), pl = buf.readUInt32BE(8);
  if (hl === 0 || hl > limits.maxHeaderBytes) throw new ProtocolError('header_too_large', `Declared header length ${hl} is outside 1..${limits.maxHeaderBytes}.`);
  if (pl > limits.maxPayloadBytes) throw new ProtocolError('payload_too_large', `Declared payload length ${pl} exceeds ${limits.maxPayloadBytes}.`);
  return { hl, pl };
}
function parseBody(buf, hl, pl, allowedTypes) {
  let raw;
  try { raw = JSON.parse(buf.subarray(PREAMBLE_BYTES, PREAMBLE_BYTES + hl).toString('utf8')); }
  catch { throw new ProtocolError('bad_header', 'Header is not valid JSON.'); }
  return { header: validateHeader(raw, allowedTypes), payload: buf.subarray(PREAMBLE_BYTES + hl, PREAMBLE_BYTES + hl + pl) };
}

/** Decode exactly one complete frame (WebSocket messages). */
export function decode(buf, limits = DEFAULT_LIMITS, allowedTypes = ALL_TYPES) {
  if (buf.length < PREAMBLE_BYTES) throw new ProtocolError('bad_frame', 'Frame shorter than the 12-byte preamble.');
  const { hl, pl } = checkPreamble(buf, limits);
  if (buf.length !== PREAMBLE_BYTES + hl + pl) throw new ProtocolError('bad_frame', `Frame length ${buf.length} does not match declared ${PREAMBLE_BYTES + hl + pl}.`);
  return parseBody(buf, hl, pl, allowedTypes);
}

/** Incremental parser for the stdio byte stream. Any ProtocolError it throws is fatal for the stream. */
export class FrameParser {
  #buf = Buffer.alloc(0);
  constructor(limits = DEFAULT_LIMITS, allowedTypes = ALL_TYPES) { this.limits = limits; this.allowedTypes = allowedTypes; }
  push(chunk) {
    this.#buf = this.#buf.length ? Buffer.concat([this.#buf, chunk]) : chunk;
    const frames = [];
    while (this.#buf.length >= PREAMBLE_BYTES) {
      const { hl, pl } = checkPreamble(this.#buf, this.limits);
      const total = PREAMBLE_BYTES + hl + pl;
      if (this.#buf.length < total) break;
      frames.push(parseBody(this.#buf, hl, pl, this.allowedTypes));
      this.#buf = this.#buf.subarray(total);
    }
    return frames;
  }
}
