"""Collision Radar wire protocol v1 (mirror of backend/src/protocol/codec.js; see docs/PROTOCOL.md).

Frame = 12-byte preamble | JSON header (UTF-8) | binary payload
  preamble: b"CRP1", uint32 BE header length, uint32 BE payload length
Declared lengths are checked before any body bytes are read.
"""
from __future__ import annotations

import json
import math
import re
import struct
from typing import BinaryIO, Optional, Tuple

PROTOCOL_VERSION = 1
MAGIC = b"CRP1"
PREAMBLE = struct.Struct(">4sII")
DEFAULT_MAX_HEADER = 64 * 1024
DEFAULT_MAX_PAYLOAD = 8 * 1024 * 1024

SENSOR_TYPES = frozenset({"sensor.camera", "sensor.lidar", "sensor.radar", "sensor.imu", "sensor.gnss"})
AI_TYPES = frozenset({"ai.perception", "ai.tracking", "ai.prediction", "ai.planning", "ai.control"})
INBOUND_TYPES = frozenset({"simulation.start", "simulation.stop", "simulation.reset", "system.ping", "system.shutdown"}) | SENSOR_TYPES
OUTBOUND_TYPES = frozenset({"system.status", "system.error", "system.pong"}) | AI_TYPES
ALL_TYPES = INBOUND_TYPES | OUTBOUND_TYPES

_HEADER_KEYS = ("v", "type", "session", "seq", "simTime", "data", "bin")
_SESSION_RE = re.compile(r"^[A-Za-z0-9_-]{1,64}$")


class ProtocolError(Exception):
    def __init__(self, code: str, message: str):
        super().__init__(message)
        self.code = code
        self.message = message


def _is_int(v) -> bool:
    return isinstance(v, int) and not isinstance(v, bool)


def _is_number(v) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def validate_header(raw, allowed=ALL_TYPES) -> dict:
    if not isinstance(raw, dict):
        raise ProtocolError("bad_header", "Header must be a JSON object.")
    for key in raw:
        if key not in _HEADER_KEYS:
            raise ProtocolError("bad_header", f'Unknown header field "{key}".')
    if raw.get("v") != PROTOCOL_VERSION or isinstance(raw.get("v"), bool):
        raise ProtocolError("unsupported_version", f"Protocol version {raw.get('v')!r} is not supported (expected {PROTOCOL_VERSION}).")
    mtype = raw.get("type")
    if not isinstance(mtype, str) or mtype not in ALL_TYPES:
        raise ProtocolError("unknown_type", f"Unknown message type {mtype!r}.")
    if mtype not in allowed:
        raise ProtocolError("forbidden_type", f"Message type {mtype} is not allowed on this channel.")
    session = raw.get("session")
    if session is not None and (not isinstance(session, str) or not _SESSION_RE.match(session)):
        raise ProtocolError("bad_header", "session must be null or 1-64 chars of [A-Za-z0-9_-].")
    seq = raw.get("seq")
    if not _is_int(seq) or seq < 0 or seq > 2**53 - 1:
        raise ProtocolError("bad_header", "seq must be a non-negative integer.")
    sim_time = raw.get("simTime")
    if sim_time is not None and (not _is_number(sim_time) or sim_time < 0):
        raise ProtocolError("bad_header", "simTime must be null or a finite non-negative number of simulation seconds.")
    data = raw.get("data", {})
    if not isinstance(data, dict):
        raise ProtocolError("bad_header", "data must be a JSON object.")
    out = {"v": PROTOCOL_VERSION, "type": mtype, "session": session, "seq": seq, "simTime": sim_time, "data": data}
    if "bin" in raw:
        b = raw["bin"]
        if not isinstance(b, dict) or not isinstance(b.get("encoding"), str) or not 0 < len(b["encoding"]) <= 32:
            raise ProtocolError("bad_header", "bin must be {encoding: string, shape?: number[]}.")
        shape = b.get("shape")
        if shape is not None and (not isinstance(shape, list) or len(shape) > 4 or not all(_is_int(n) and n >= 0 for n in shape)):
            raise ProtocolError("bad_header", "bin.shape must be up to 4 non-negative integers.")
        out["bin"] = b
    if mtype in SENSOR_TYPES:
        if sim_time is None:
            raise ProtocolError("sensor_invalid", "Sensor packets must carry a simulation timestamp.")
        sid, frame = data.get("sensorId"), data.get("frame")
        if not isinstance(sid, str) or not 0 < len(sid) <= 64:
            raise ProtocolError("sensor_invalid", "Sensor packets must carry data.sensorId.")
        if not isinstance(frame, str) or not 0 < len(frame) <= 64:
            raise ProtocolError("sensor_invalid", "Sensor packets must name their coordinate frame in data.frame.")
    return out


def encode(header: dict, payload: bytes = b"", max_header: int = DEFAULT_MAX_HEADER, max_payload: int = DEFAULT_MAX_PAYLOAD, allowed=ALL_TYPES) -> bytes:
    h = validate_header({"v": PROTOCOL_VERSION, **header}, allowed)
    hb = json.dumps(h, separators=(",", ":"), ensure_ascii=False, allow_nan=False).encode("utf-8")
    if len(hb) > max_header:
        raise ProtocolError("header_too_large", f"Header is {len(hb)} bytes (limit {max_header}).")
    if len(payload) > max_payload:
        raise ProtocolError("payload_too_large", f"Payload is {len(payload)} bytes (limit {max_payload}).")
    return PREAMBLE.pack(MAGIC, len(hb), len(payload)) + hb + bytes(payload)


def _reject_constant(name):
    raise ProtocolError("bad_header", f"Header contains non-finite constant {name}.")


def _read_exact(stream: BinaryIO, n: int) -> Optional[bytes]:
    """Read exactly n bytes; None on clean EOF before the first byte; ProtocolError on EOF mid-read."""
    chunks, got = [], 0
    while got < n:
        part = stream.read(n - got)
        if not part:
            if got == 0:
                return None
            raise ProtocolError("bad_frame", "Stream ended in the middle of a frame.")
        chunks.append(part)
        got += len(part)
    return b"".join(chunks)


def read_frame(stream: BinaryIO, max_header: int = DEFAULT_MAX_HEADER, max_payload: int = DEFAULT_MAX_PAYLOAD, allowed=ALL_TYPES) -> Optional[Tuple[dict, bytes]]:
    """Return (header, payload), or None at clean EOF. ProtocolError for framing violations."""
    pre = _read_exact(stream, PREAMBLE.size)
    if pre is None:
        return None
    magic, hl, pl = PREAMBLE.unpack(pre)
    if magic != MAGIC:
        raise ProtocolError("bad_frame", "Bad frame magic.")
    if hl == 0 or hl > max_header:
        raise ProtocolError("header_too_large", f"Declared header length {hl} is outside 1..{max_header}.")
    if pl > max_payload:
        raise ProtocolError("payload_too_large", f"Declared payload length {pl} exceeds {max_payload}.")
    hb = _read_exact(stream, hl)
    payload = _read_exact(stream, pl) if pl else b""
    if hb is None or (pl and payload is None):
        raise ProtocolError("bad_frame", "Stream ended in the middle of a frame.")
    try:
        raw = json.loads(hb.decode("utf-8"), parse_constant=_reject_constant)
    except (UnicodeDecodeError, json.JSONDecodeError):
        raise ProtocolError("bad_header", "Header is not valid JSON.") from None
    return validate_header(raw, allowed), payload
