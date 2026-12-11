"""Protocol loop for the AI worker process.

Transport, session lifecycle, health and bounded sensor accounting are handled here; all perception,
tracking, prediction, planning and control lives in `ai`. Sensor packets are validated before use and
the worker reports honestly in `capabilities` which detector backends actually exist in this build.
"""
from __future__ import annotations

import os
import platform
import sys
import time
import traceback
from dataclasses import dataclass, field, replace
import math
from typing import BinaryIO, Dict, Optional

from ai.pipeline import AIPipeline, capabilities
from config.settings import Settings
from communication import protocol as P

# Static view of the stages implemented in this build. The real camera status is determined at startup
# (ONNX weights + runtime); it is reported in the `ready` message via AIPipeline.capabilities().
CAPABILITIES = capabilities({"ready": False, "reason": "depends on ONNX weights and runtime; see the ready message"})


@dataclass
class SessionRuntime:
    """All mutable AI state for one browser simulation session."""
    settings: Settings
    pipeline: AIPipeline
    sensor_stats: Dict[str, dict] = field(default_factory=dict)
    sensor_errors: Dict[str, dict] = field(default_factory=dict)


class Worker:
    def __init__(self, inp: BinaryIO, out: BinaryIO, settings: Optional[Settings] = None):
        self.inp, self.out = inp, out
        self._base_settings = settings or Settings()
        self.settings = self._base_settings  # compatibility/diagnostic view of the most recently active session
        self._seq: Dict[str, int] = {}
        self.session: Optional[str] = None
        self.sessions: Dict[str, SessionRuntime] = {}
        self.running = True
        self.sensor_stats: Dict[str, dict] = {}
        self.sensor_errors: Dict[str, dict] = {}
        self.pipeline = self._make_pipeline(self._base_settings, None)

    def _make_pipeline(self, settings: Settings, session: Optional[str]) -> AIPipeline:
        # Capture the session ID in the emitter and every diagnostic stream.
        # Multiple browser tabs/dev-mode remounts can temporarily coexist; without
        # this tag their stderr diagnostics look like contradictory decisions.
        pipeline = AIPipeline(settings, lambda t, d, st=None: self.emit(t, session, d, st))
        diagnostic_session = session or "default"
        pipeline.session_id = diagnostic_session
        pipeline.planner.session_id = diagnostic_session
        pipeline.predictor.session_id = diagnostic_session
        pipeline.controller.session_id = diagnostic_session
        return pipeline

    def _bind_compatibility_view(self, session: Optional[str]) -> None:
        """Keep legacy diagnostic attributes pointing at one session without sharing state."""
        runtime = self.sessions.get(session) if session else None
        if runtime is None and self.sessions:
            session = next(reversed(self.sessions))
            runtime = self.sessions[session]
        self.session = session if runtime else None
        self.settings = runtime.settings if runtime else self._base_settings
        self.pipeline = runtime.pipeline if runtime else self._make_pipeline(self._base_settings, None)
        self.sensor_stats = runtime.sensor_stats if runtime else {}
        self.sensor_errors = runtime.sensor_errors if runtime else {}

    def _settings_for_session(self, config: object) -> Settings:
        """Apply a small validated scenario-configuration whitelist per Python session."""
        if not isinstance(config, dict):
            return self._base_settings
        raw = config.get("plannerSettings", {})
        if not isinstance(raw, dict):
            return self._base_settings
        fields = {
            "roadWidthM": ("road_width_m", 3.0, 30.0),
            "laneCount": ("lane_count", 1, 8),
            "frictionMu": ("road_friction_mu", 0.0, 1.5),
            "maxBrakeDecelerationMps2": ("max_brake_decel_mps2", 0.1, 30.0),
            "predictionHorizonS": ("prediction_horizon_s", 0.5, 10.0),
            "maxLateralAccelerationMps2": ("max_lateral_accel_mps2", 0.1, 15.0),
            "minimumClearanceM": ("minimum_clearance_m", 0.1, 5.0),
            "egoLengthM": ("ego_length_m", 2.0, 12.0),
            "egoWidthM": ("ego_width_m", 1.0, 4.0),
            "wheelbaseM": ("wheelbase_m", 1.0, 10.0),
            "maxSteerRad": ("max_steer_rad", 0.05, 1.0),
            "steerActuatorRateRadS": ("steer_actuator_rate_rad_s", 0.05, 3.0),
        }
        changes = {}
        for external, (internal, lo, hi) in fields.items():
            if external not in raw:
                continue
            value = raw[external]
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(float(value)) or not lo <= float(value) <= hi:
                raise ValueError(f"Invalid planner setting {external}; expected a finite value in [{lo}, {hi}].")
            if internal == "lane_count":
                if int(value) != value:
                    raise ValueError("laneCount must be an integer.")
                changes[internal] = int(value)
            else:
                changes[internal] = float(value)
        return replace(self._base_settings, **changes)

    # ---- output -------------------------------------------------------------------------------
    def emit(self, mtype: str, session: Optional[str] = None, data: Optional[dict] = None, sim_time: Optional[float] = None) -> None:
        seq = self._seq.get(mtype, 0)
        self._seq[mtype] = seq + 1
        frame = P.encode({"type": mtype, "session": session, "seq": seq, "simTime": sim_time, "data": data or {}},
                         max_header=self.settings.max_header_bytes, max_payload=self.settings.max_payload_bytes, allowed=P.OUTBOUND_TYPES)
        self.out.write(frame)
        self.out.flush()

    def error(self, code: str, message: str, session: Optional[str] = None, request_id: Optional[str] = None) -> None:
        data = {"code": code, "message": message}
        if request_id:
            data["requestId"] = request_id
        self.emit("system.error", session, data)

    # ---- lifecycle ----------------------------------------------------------------------------
    def run(self) -> int:
        print(f"[system] Python AI worker ready pid={os.getpid()} python={platform.python_version()}", file=sys.stderr)
        self.emit("system.status", None, {"event": "ready", "pid": os.getpid(), "python": platform.python_version(),
                                          "implementation": platform.python_implementation(), "protocol": P.PROTOCOL_VERSION,
                                          "capabilities": self.pipeline.capabilities()})
        while self.running:
            try:
                frame = P.read_frame(self.inp, self.settings.max_header_bytes, self.settings.max_payload_bytes, P.INBOUND_TYPES)
            except P.ProtocolError as e:
                # Header-level problems arrive intact and could continue, but a framing violation desynchronises the stream.
                self.error(e.code, e.message)
                print(f"[worker] fatal protocol error: {e.code}: {e.message}", file=sys.stderr)
                return 2
            if frame is None:
                return 0  # parent closed our stdin
            header, payload = frame
            try:
                self.handle(header, payload)
            except Exception as e:  # a bug in a handler must be visible, not silent, and must not kill the loop
                self._report_handler_error(header, e)
                self.error("internal_error", f"{type(e).__name__}: {e}", header.get("session"), header["data"].get("requestId"))
        return 0

    def handle(self, header: dict, payload: bytes) -> None:
        mtype, session, data = header["type"], header["session"], header["data"]
        rid = data.get("requestId") if isinstance(data.get("requestId"), str) else None
        extra = {"requestId": rid} if rid else {}
        if mtype == "system.ping":
            runtime = self.sessions.get(session) if session else None
            pipeline = runtime.pipeline if runtime else self.pipeline
            sensors = runtime.sensor_stats if runtime else {}
            self.emit("system.pong", session, {"origin": "python", "t": data.get("t"), "heartbeat": data.get("heartbeat") is True,
                                               "sensors": sensors, "activeSession": session if runtime else None,
                                               "activeSessions": len(self.sessions),
                                               "pipeline": {"frames": pipeline.frames, "dropped": pipeline.dropped,
                                                            "processingMs": round(pipeline.processing_ms, 3)}, **extra})
        elif mtype == "simulation.start":
            if not isinstance(session, str) or not session:
                raise ValueError("simulation.start requires a non-empty session ID")
            # Validate configuration before mutating the session map.
            session_settings = self._settings_for_session(data.get("config"))
            pipeline = self._make_pipeline(session_settings, session)
            pipeline._session = session
            runtime = SessionRuntime(session_settings, pipeline)
            self.sessions[session] = runtime
            print(f"[simulation] started session={session} roadWidth={session_settings.road_width_m:.2f}m lanes={session_settings.lane_count} frictionMu={session_settings.road_friction_mu:.2f} horizon={session_settings.prediction_horizon_s:.2f}s", file=sys.stderr)
            self._bind_compatibility_view(session)
            self.emit("system.status", session, {"event": "simulation.started", **extra,
                "plannerSettings": {"roadWidthM": session_settings.road_width_m, "laneCount": session_settings.lane_count,
                                    "frictionMu": session_settings.road_friction_mu,
                                    "maxBrakeDecelerationMps2": session_settings.max_brake_decel_mps2,
                                    "predictionHorizonS": session_settings.prediction_horizon_s}})
        elif mtype == "simulation.reset":
            runtime = self.sessions.get(session)
            if runtime is None:
                raise ValueError(f"unknown simulation session: {session}")
            runtime.sensor_stats.clear()
            runtime.sensor_errors.clear()
            runtime.pipeline.reset()
            print(f"[simulation] reset session={session}", file=sys.stderr)
            self._bind_compatibility_view(session)
            self.emit("system.status", session, {"event": "simulation.reset", **extra})
        elif mtype == "simulation.stop":
            runtime = self.sessions.pop(session, None)
            if runtime is not None:
                print(f"[simulation] stopped session={session} sensorStats={runtime.sensor_stats} pipelineFrames={runtime.pipeline.frames} dropped={runtime.pipeline.dropped}", file=sys.stderr)
            self._bind_compatibility_view(None)
            self.emit("system.status", session, {"event": "simulation.stopped", **extra})
        elif mtype == "system.shutdown":
            self.running = False
        elif mtype in P.SENSOR_TYPES:
            runtime = self.sessions.get(session)
            if runtime is not None and self._account_sensor(header, payload, runtime):
                runtime.pipeline.handle_sensor(mtype, header, payload)

    def _account_sensor(self, header: dict, payload: bytes, runtime: SessionRuntime) -> bool:
        key = f"{header['type']}:{header['data']['sensorId']}"
        st = runtime.sensor_stats.setdefault(key, {"packets": 0, "bytes": 0, "outOfOrder": 0, "lastSeq": -1, "lastSimTime": -1.0})
        if header["seq"] <= st["lastSeq"]:
            st["outOfOrder"] += 1
            return False
        st["packets"] += 1
        st["bytes"] += len(payload)
        st["lastSeq"] = header["seq"]
        st["lastSimTime"] = header["simTime"]
        if st["packets"] == 1 or st["packets"] % 100 == 0:
            print(f"[sensor] {key} packets={st['packets']} bytes={st['bytes']} simTime={st['lastSimTime']:.2f}s", file=sys.stderr)
        return True

    def _report_handler_error(self, header: dict, error: Exception) -> None:
        """Report a failing sensor stream without flooding stderr every sample."""
        sensor = header["type"]
        fingerprint = f"{sensor}:{type(error).__name__}:{error}"
        now = time.monotonic()
        runtime = self.sessions.get(header.get("session"))
        errors = runtime.sensor_errors if runtime else self.sensor_errors
        stats_by_sensor = runtime.sensor_stats if runtime else self.sensor_stats
        record = errors.setdefault(fingerprint, {"count": 0, "lastLog": -float("inf")})
        record["count"] += 1
        details = (f"sensor={sensor} session={header.get('session')} seq={header.get('seq')} "
                   f"simTime={header.get('simTime')} error={error!r}")
        if record["count"] == 1 or now - record["lastLog"] >= 5.0:
            record["lastLog"] = now
            print(f"[worker] handler error: {details}\n{traceback.format_exc()}", file=sys.stderr)
        if sensor in P.SENSOR_TYPES:
            key = f"{sensor}:{header['data'].get('sensorId', 'unknown')}"
            stats = stats_by_sensor.setdefault(key, {"packets": 0, "bytes": 0, "outOfOrder": 0, "lastSeq": -1, "lastSimTime": -1.0})
            stats["errors"] = int(stats.get("errors", 0)) + 1
            stats["status"] = "degraded"
