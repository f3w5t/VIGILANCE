/** Browser-side codec for Collision Radar wire protocol v1 (mirror of backend/src/protocol/codec.js; see docs/PROTOCOL.md). */
export const PROTOCOL_VERSION = 1;
export const PREAMBLE_BYTES = 12;
const MAGIC = [0x43, 0x52, 0x50, 0x31]; // "CRP1"

export type SensorType = 'sensor.camera' | 'sensor.lidar' | 'sensor.radar' | 'sensor.imu' | 'sensor.gnss';
export type ClientMessageType = 'simulation.start' | 'simulation.stop' | 'simulation.reset' | 'system.ping' | SensorType;
export type ServerMessageType = 'system.status' | 'system.error' | 'system.pong' | 'ai.perception' | 'ai.tracking' | 'ai.prediction' | 'ai.planning' | 'ai.control';
export type MessageType = ClientMessageType | ServerMessageType;

export interface Header<T extends MessageType = MessageType> {
  v: 1; type: T; session: string | null; seq: number; simTime: number | null;
  data: Record<string, unknown>; bin?: { encoding: string; shape?: number[] };
}
export interface Frame<T extends MessageType = MessageType> { header: Header<T>; payload: Uint8Array }

export class ProtocolError extends Error {
  readonly code: string;
  constructor(code: string, message: string) { super(message); this.name = 'ProtocolError'; this.code = code; }
}

const SERVER_TYPES = new Set<string>(['system.status', 'system.error', 'system.pong', 'ai.perception', 'ai.tracking', 'ai.prediction', 'ai.planning', 'ai.control']);
const textEncoder = new TextEncoder();
const textDecoder = new TextDecoder('utf-8', { fatal: true });

export interface Limits { maxHeaderBytes: number; maxPayloadBytes: number }
export const DEFAULT_LIMITS: Limits = { maxHeaderBytes: 64 * 1024, maxPayloadBytes: 8 * 1024 * 1024 };

export function encodeFrame(header: Omit<Header, 'v'> | Header, payload: Uint8Array = new Uint8Array(0), limits: Limits = DEFAULT_LIMITS): Uint8Array {
  const ordered: Record<string, unknown> = { v: PROTOCOL_VERSION, type: header.type, session: header.session ?? null, seq: header.seq, simTime: header.simTime ?? null, data: header.data ?? {} };
  if (header.bin !== undefined) ordered.bin = header.bin;
  if (!Number.isSafeInteger(header.seq) || header.seq < 0) throw new ProtocolError('bad_header', 'seq must be a non-negative integer.');
  if (header.simTime != null && (!Number.isFinite(header.simTime) || header.simTime < 0)) throw new ProtocolError('bad_header', 'simTime must be finite and non-negative.');
  const hb = textEncoder.encode(JSON.stringify(ordered));
  if (hb.length > limits.maxHeaderBytes) throw new ProtocolError('header_too_large', `Header is ${hb.length} bytes (limit ${limits.maxHeaderBytes}).`);
  if (payload.byteLength > limits.maxPayloadBytes) throw new ProtocolError('payload_too_large', `Payload is ${payload.byteLength} bytes (limit ${limits.maxPayloadBytes}).`);
  const out = new Uint8Array(PREAMBLE_BYTES + hb.length + payload.byteLength);
  out.set(MAGIC, 0);
  const dv = new DataView(out.buffer); dv.setUint32(4, hb.length); dv.setUint32(8, payload.byteLength);
  out.set(hb, PREAMBLE_BYTES); out.set(payload, PREAMBLE_BYTES + hb.length);
  return out;
}

/** Decode one complete server->client frame. Throws ProtocolError on anything malformed. */
export function decodeFrame(input: ArrayBuffer | Uint8Array, limits: Limits = DEFAULT_LIMITS): Frame {
  const buf = input instanceof Uint8Array ? input : new Uint8Array(input);
  if (buf.length < PREAMBLE_BYTES) throw new ProtocolError('bad_frame', 'Frame shorter than the 12-byte preamble.');
  for (let i = 0; i < 4; i++) if (buf[i] !== MAGIC[i]) throw new ProtocolError('bad_frame', 'Bad frame magic.');
  const dv = new DataView(buf.buffer, buf.byteOffset, buf.byteLength);
  const hl = dv.getUint32(4), pl = dv.getUint32(8);
  if (hl === 0 || hl > limits.maxHeaderBytes) throw new ProtocolError('header_too_large', `Declared header length ${hl} is out of range.`);
  if (pl > limits.maxPayloadBytes) throw new ProtocolError('payload_too_large', `Declared payload length ${pl} exceeds the limit.`);
  if (buf.length !== PREAMBLE_BYTES + hl + pl) throw new ProtocolError('bad_frame', 'Frame length does not match its preamble.');
  let raw: unknown;
  try { raw = JSON.parse(textDecoder.decode(buf.subarray(PREAMBLE_BYTES, PREAMBLE_BYTES + hl))); } catch { throw new ProtocolError('bad_header', 'Header is not valid JSON.'); }
  const h = raw as Partial<Header> | null;
  if (!h || typeof h !== 'object' || h.v !== PROTOCOL_VERSION) throw new ProtocolError('unsupported_version', 'Unsupported protocol version.');
  if (typeof h.type !== 'string' || !SERVER_TYPES.has(h.type)) throw new ProtocolError('unknown_type', `Unexpected server message type ${String(h.type)}.`);
  if (!Number.isSafeInteger(h.seq) || (h.seq as number) < 0) throw new ProtocolError('bad_header', 'Invalid seq.');
  if (h.simTime != null && !Number.isFinite(h.simTime)) throw new ProtocolError('bad_header', 'Invalid simTime.');
  if (h.data === undefined || h.data === null || typeof h.data !== 'object' || Array.isArray(h.data)) throw new ProtocolError('bad_header', 'data must be an object.');
  return { header: h as Header, payload: buf.subarray(PREAMBLE_BYTES + hl) };
}
