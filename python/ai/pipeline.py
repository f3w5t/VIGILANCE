"""Phase 8 orchestration: sensor measurements in, AI frames out.

The pipeline runs at LiDAR rate (5 Hz by default), the only cycle that carries a full geometric scene.
All other sensors update bounded caches. No simulator state is available here: ego pose comes from GNSS
measurements, motion from IMU measurements, objects from LiDAR/radar measurements.
"""
from __future__ import annotations

import json
import math
import sys
import time
from dataclasses import dataclass
from typing import Any, Callable, Dict, Mapping, Optional, Tuple

from config.settings import Settings
from ai.control import Controller
from ai.geometry import Pose, finite_number
from ai.perception import Perception
from ai.planning import Planner
from ai.prediction import Predictor
from ai.tracking import Tracker

Emitter = Callable[[str, dict, Optional[float]], None]


@dataclass(frozen=True)
class CachedSensorPacket:
    """A sensor frame retained between LiDAR-driven perception cycles.

    Keep metadata, binary bytes and simulation time distinct.  In particular, binary
    camera pixels must never be used as a timestamp when deciding frame freshness.
    """
    data: Mapping[str, Any]
    payload: bytes
    sim_time: float
    bin_meta: Optional[Mapping[str, Any]] = None


def _move_towards(current: float, target: float, max_delta: float) -> float:
    if abs(target - current) <= max_delta:
        return target
    return current + math.copysign(max_delta, target - current)


# The planner keeps every evaluated rollout internally, but the wire/UI only
# needs a bounded shortlist. A full candidate set can exceed the 64 KiB JSON
# header limit when several tracks contribute per-candidate risk details.
_PLAN_CANDIDATE_WIRE_FIELDS = (
    "maneuver", "laneTarget", "laneChange", "brakingFraction", "throttleFraction",
    "feasible", "rejectionReasons", "score", "chosen", "collision",
    "uncertaintyConflict", "uncertaintyConflictTimeS", "uncertaintyConflictTrackId",
    "impactTimeS", "impactRelativeSpeedMps", "impactTrackId", "roadViolation",
    "frictionViolation", "minClearanceM", "nominalMinClearanceM", "timeOfMinClearanceS",
    "closestTrackId", "riskScore", "finalX", "finalY", "finalSpeedMps",
    "targetLaneY", "selected", "peakBrakingMps2", "peakLateralMps2",
    "combinedPeakMps2", "steeringEffort", "brakingEffort", "throttleEffort",
    "jerkEffort", "satChecks", "progressM",
)
_PLAN_TRACK_RISK_FIELDS = (
    "trackId", "minimumClearanceM", "timeOfClosestApproachS",
    "closingSpeedAtClosestApproachMps", "risk",
)
_PLAN_MAX_WIRE_CANDIDATES = 8
_PLAN_MAX_TRACK_RISK = 6


def compact_plan_for_wire(plan: Mapping[str, Any], max_header_bytes: int = 64 * 1024) -> Dict[str, Any]:
    """Return a bounded, UI-ready planning summary without mutating the full plan.

    All rollouts remain available to the planner and controller. Only the chosen
    rollout plus a short ranked alternative list is sent over the 64 KiB JSON
    header. This prevents verbose per-track risk detail from suppressing the
    subsequent safety-critical ``ai.control`` frame.
    """
    if not isinstance(plan, Mapping):
        return {"status": "no_safe_trajectory", "behavior": "emergency_braking",
                "reason": "Planner returned an invalid result.", "selected": {"steering": 0.0, "throttle": 0.0, "brake": 1.0},
                "candidates": [], "evaluatedCandidates": 0, "candidatesShown": 0,
                "candidatesTruncated": False}

    raw_candidates = plan.get("candidates")
    candidates = [c for c in raw_candidates if isinstance(c, Mapping)] if isinstance(raw_candidates, list) else []
    chosen = next((c for c in candidates if c.get("chosen") is True), None)
    ordered = ([chosen] if chosen is not None else []) + [c for c in candidates if c is not chosen]
    total_candidates = max(
        len(candidates),
        int(plan.get("evaluatedCandidates", len(candidates)))
        if isinstance(plan.get("evaluatedCandidates", len(candidates)), (int, float))
        and not isinstance(plan.get("evaluatedCandidates", len(candidates)), bool) else len(candidates),
    )

    def compact_candidate(candidate: Mapping[str, Any], include_track_risk: bool) -> Dict[str, Any]:
        result: Dict[str, Any] = {}
        for key in _PLAN_CANDIDATE_WIRE_FIELDS:
            if key not in candidate:
                continue
            value = candidate[key]
            if key == "rejectionReasons":
                result[key] = [str(reason)[:120] for reason in value[:5]] if isinstance(value, list) else []
            elif key == "selected" and isinstance(value, Mapping):
                result[key] = {name: value[name] for name in ("steering", "throttle", "brake") if name in value}
            elif isinstance(value, str):
                result[key] = value[:120]
            else:
                result[key] = value
        if include_track_risk:
            raw_risk = candidate.get("trackRisk")
            if isinstance(raw_risk, list):
                result["trackRisk"] = [
                    {key: item[key] for key in _PLAN_TRACK_RISK_FIELDS if key in item}
                    for item in raw_risk[:_PLAN_MAX_TRACK_RISK] if isinstance(item, Mapping)
                ]
        return result

    wire_candidates = [
        compact_candidate(candidate, include_track_risk=(candidate is chosen))
        for candidate in ordered[:_PLAN_MAX_WIRE_CANDIDATES]
    ]
    summary = {key: value for key, value in plan.items() if key != "candidates"}
    summary["candidates"] = wire_candidates
    summary["candidatesShown"] = len(wire_candidates)
    summary["candidatesTruncated"] = total_candidates > len(wire_candidates)
    summary["evaluatedCandidates"] = total_candidates
    if isinstance(summary.get("reason"), str):
        summary["reason"] = summary["reason"][:600]

    # Leave room for the protocol envelope (version, type, session, sequence,
    # and simulation time). Adapt to lower custom limits while keeping the
    # selected candidate at index zero.
    configured_limit = max(1024, int(max_header_bytes))
    budget = max(512, min(48 * 1024, configured_limit - 1024))

    def size_bytes(value: Mapping[str, Any]) -> int:
        return len(json.dumps(value, separators=(",", ":"), ensure_ascii=False, allow_nan=False).encode("utf-8"))

    while size_bytes(summary) > budget and len(summary["candidates"]) > 1:
        summary["candidates"].pop()
        summary["candidatesShown"] = len(summary["candidates"])
        summary["candidatesTruncated"] = True

    if size_bytes(summary) > budget:
        # Last-resort telemetry degradation: retain the decision and selected
        # action, but remove optional explanation fields. The controller already
        # has the untouched full planner result.
        for key in ("decisionEvidence", "rejected"):
            summary.pop(key, None)
        summary["reason"] = str(summary.get("reason", ""))[:180]
        for candidate in summary["candidates"]:
            candidate.pop("trackRisk", None)
            candidate["rejectionReasons"] = list(candidate.get("rejectionReasons", []))[:2]
        while size_bytes(summary) > budget and len(summary["candidates"]) > 1:
            summary["candidates"].pop()
            summary["candidatesShown"] = len(summary["candidates"])
            summary["candidatesTruncated"] = True
    if size_bytes(summary) > budget:
        summary["candidates"] = summary["candidates"][:1]
        summary["candidatesShown"] = len(summary["candidates"])
        summary["candidatesTruncated"] = total_candidates > len(summary["candidates"])
        summary.pop("decisionEvidence", None)
        summary.pop("rejected", None)
        summary["reason"] = str(summary.get("reason", ""))[:80]
    return summary


def capabilities(detector_status: Mapping[str, Any]) -> Dict[str, dict]:
    """Honest stage status, derived from what actually exists in this build."""
    return {
        "cameraDetector": {"ready": bool(detector_status.get("ready")), "reason": str(detector_status.get("reason", ""))},
        "lidarPerception": {"ready": True, "reason": "geometric clustering of real point-cloud measurements"},
        "radarPerception": {"ready": True, "reason": "range/bearing grouping of real radar measurements"},
        "fusionAndTracking": {"ready": True, "reason": "measurement association + covariance-aware tracks with bounded acceleration estimates"},
        "predictionAndPlanning": {"ready": True, "reason": "acceleration-aware prediction + candidate-specific vehicle-footprint rollouts, uncertainty margins, road-boundary and friction-circle checks"},
        "control": {"ready": True, "reason": "bounded command emitted; browser arbiter applies it to live physics"},
    }


class AIPipeline:
    def __init__(self, settings: Settings, emit: Emitter):
        self.settings = settings
        self.emit = emit
        self.perception = Perception(settings)
        self.tracker = Tracker(settings)
        self.predictor = Predictor(settings)
        self.planner = Planner(settings)
        self.controller = Controller(settings)
        self.reset()

    @property
    def detector_status(self) -> dict:
        return self.perception.camera.status()

    def capabilities(self) -> Dict[str, dict]:
        return capabilities(self.detector_status)  # detector_status is a property (a dict)

    def reset(self) -> None:
        self.pose: Optional[Pose] = None
        self.pose_time: Optional[float] = None
        self.ego: Dict[str, float] = {"x": 0.0, "y": 0.0, "heading": 0.0, "speed": 0.0, "vx": 0.0, "vy": 0.0}
        self.imu_yaw_rate = 0.0
        self.imu_time: Optional[float] = None
        # Actual controls applied by the browser's rate-limited arbiter, delivered
        # as explicitly labelled simulator feedback (not inferred from GNSS).
        self.applied_controls: Dict[str, float] = {"steering": 0.0, "throttle": 0.0, "brake": 0.0,
                                                   "steeringActuatorAngleRad": 0.0, "roadWheelAngleRad": 0.0}
        self.applied_controls_time: Optional[float] = None
        self.arbiter_feedback: Dict[str, Any] = {"status": "waiting", "ageS": None, "reason": "no command received yet"}
        self.lidar: Optional[CachedSensorPacket] = None
        self.radar: Optional[CachedSensorPacket] = None
        self.camera: Optional[CachedSensorPacket] = None
        self.tracker.reset()
        self.planner.reset()
        self.controller.reset()
        self.last_run: Optional[float] = None
        self.frames = 0
        self.dropped = 0
        self.processing_ms = 0.0
        self.last_status = ""
        self._last_log_signature: Optional[Tuple[str, str, int, str]] = None
        self._camera_status_logged = False
        if getattr(self.settings, "ai_log_enabled", True):
            print("[ai.pipeline] reset", file=sys.stderr)

    # ---- sensor caches --------------------------------------------------------------------
    def handle_sensor(self, mtype: str, header: Mapping[str, Any], payload: bytes) -> None:
        data, t = header["data"], float(header["simTime"])
        if mtype == "sensor.gnss":
            pos = data.get("positionM")
            heading, speed = data.get("headingRad"), data.get("speedMps")
            vel = data.get("velocityMps")
            if not (isinstance(pos, Mapping) and all(finite_number(pos.get(k)) for k in ("x", "y"))
                    and finite_number(heading) and finite_number(speed)):
                self.dropped += 1
                if getattr(self.settings, "ai_log_enabled", True):
                    print(f"[ai.pipeline] dropped invalid sensor.gnss at t={t:.2f}s", file=sys.stderr)
                return
            vx, vy = float(speed) * math.cos(float(heading)), float(speed) * math.sin(float(heading))
            if isinstance(vel, Mapping) and finite_number(vel.get("x")) and finite_number(vel.get("y")):
                vx, vy = float(vel["x"]), float(vel["y"])
            self.pose = (float(pos["x"]), float(pos["y"]), float(heading))
            self.pose_time = t
            self.ego = {"x": self.pose[0], "y": self.pose[1], "heading": float(heading),
                        "speed": max(0.0, float(speed)), "vx": vx, "vy": vy}
            feedback = data.get("actuatorFeedback")
            if isinstance(feedback, Mapping) and all(finite_number(feedback.get(k)) for k in ("steering", "throttle", "brake")):
                steering = max(-1.0, min(1.0, float(feedback["steering"])))
                throttle = max(0.0, min(1.0, float(feedback["throttle"])))
                brake = max(0.0, min(1.0, float(feedback["brake"])))
                # The normalized command and the physical steering actuator angle are
                # different states. The planner needs both to reproduce the browser plant.
                raw_angle = feedback.get("steeringActuatorAngleRad", feedback.get("roadWheelAngleRad", steering * self.settings.max_steer_rad))
                effective_angle = feedback.get("roadWheelAngleRad", raw_angle)
                raw_angle = max(-self.settings.max_steer_rad, min(self.settings.max_steer_rad, float(raw_angle))) if finite_number(raw_angle) else steering * self.settings.max_steer_rad
                effective_angle = max(-self.settings.max_steer_rad, min(self.settings.max_steer_rad, float(effective_angle))) if finite_number(effective_angle) else raw_angle
                self.applied_controls = {"steering": steering, "throttle": throttle, "brake": brake,
                                         "steeringActuatorAngleRad": raw_angle, "roadWheelAngleRad": effective_angle}
                self.applied_controls_time = t
                # Browser arbiter diagnostics travel beside simulator-applied
                # controls, never as inferred GNSS measurements.
                arbiter_status = feedback.get("arbiterStatus")
                if isinstance(arbiter_status, str) and arbiter_status in {
                    "ai", "waiting", "stale", "disconnected", "invalid", "rate-limited"
                }:
                    arbiter_age = feedback.get("arbiterAgeS")
                    arbiter_age = round(float(arbiter_age), 3) if finite_number(arbiter_age) and float(arbiter_age) >= 0 else None
                    arbiter_reason = feedback.get("arbiterReason")
                    self.arbiter_feedback = {
                        "status": arbiter_status,
                        "ageS": arbiter_age,
                        "reason": str(arbiter_reason)[:180] if isinstance(arbiter_reason, str) else "",
                    }
        elif mtype == "sensor.imu":
            gyro = data.get("gyroRadS")
            if isinstance(gyro, Mapping) and finite_number(gyro.get("z")):
                self.imu_yaw_rate = float(gyro["z"])
                self.imu_time = t
        elif mtype == "sensor.radar":
            self.radar = CachedSensorPacket(data, bytes(payload), t, header.get("bin"))
        elif mtype == "sensor.camera":
            self.camera = CachedSensorPacket(data, bytes(payload), t, header.get("bin"))
        elif mtype == "sensor.lidar":
            self.lidar = CachedSensorPacket(data, bytes(payload), t, header.get("bin"))
            self.run(t)

    # ---- AI cycle -------------------------------------------------------------------------
    def run(self, sim_time: float) -> None:
        started = time.perf_counter()
        if self.pose is None or self.pose_time is None or self.lidar is None:
            self.dropped += 1
            if getattr(self.settings, "ai_log_enabled", True) and (self.dropped == 1 or self.dropped % 10 == 0):
                print(f"[ai] dropped cycle #{self.dropped} at t={sim_time:.2f}s (waiting for pose/lidar)", file=sys.stderr)
            return
        # LiDAR drives the planning cadence (5 Hz) while GNSS is an independent
        # stream. Never combine a new LiDAR frame with an unadjusted older GNSS
        # pose: at 13 m/s, 0.25 s of pose age is more than 3 m of travel and can
        # make a valid lane-change rollout disagree with the live vehicle.
        pose_age = max(0.0, sim_time - self.pose_time)
        max_pose_extrapolation_s = 0.35
        if pose_age > max_pose_extrapolation_s:
            self.dropped += 1
            if getattr(self.settings, "ai_log_enabled", True):
                print(f"[ai] dropped cycle #{self.dropped} at t={sim_time:.2f}s (stale GNSS pose age={pose_age:.3f}s)", file=sys.stderr)
            return
        # Ignore a radar/camera cache that is older than one LiDAR period; stale measurements are never
        # presented as current. The threshold is a fixed 1 s bound, not scenario configuration.
        radar = self.radar.data if self.radar and sim_time - self.radar.sim_time <= 1.0 else None
        camera = self.camera if self.camera and sim_time - self.camera.sim_time <= 1.0 else None
        lidar_data, lidar_payload, lidar_bin = self.lidar.data, self.lidar.payload, self.lidar.bin_meta
        ego = dict(self.ego)
        imu_age = float("inf") if self.imu_time is None else max(0.0, sim_time - self.imu_time)
        imu_fresh = imu_age <= 0.12
        if pose_age > 0.0:
            # Constant world-velocity extrapolation is deliberately bounded by
            # max_pose_extrapolation_s. Use fresh IMU yaw rate for heading only;
            # stale or missing IMU data must not rotate the GNSS heading guess.
            ego["x"] += ego["vx"] * pose_age
            ego["y"] += ego["vy"] * pose_age
            if imu_fresh:
                ego["heading"] = math.atan2(
                    math.sin(ego["heading"] + self.imu_yaw_rate * pose_age),
                    math.cos(ego["heading"] + self.imu_yaw_rate * pose_age),
                )
        ego["yawRateRadS"] = self.imu_yaw_rate if imu_fresh else 0.0
        pose_now = (ego["x"], ego["y"], ego["heading"])

        if not self._camera_status_logged and getattr(self.settings, "ai_log_enabled", True):
            camera_status = self.detector_status
            camera_mode = "AI-enabled" if camera_status.get("ready") else "preview-only"
            camera_reason = str(camera_status.get("reason", "unknown"))[:180]
            print(f"[ai.camera] session={getattr(self, '_session', None) or 'default'} "
                  f"detector={'ready' if camera_status.get('ready') else 'unavailable'} "
                  f"mode={camera_mode} reason={camera_reason!r}", file=sys.stderr)
            self._camera_status_logged = True
        detections, camera_detections = self.perception.run(
            lidar_data, lidar_payload, radar,
            camera.data if camera else None, camera.payload if camera else None,
            pose_now, lidar_bin, (ego["vx"], ego["vy"]),
        )
        for d in detections:
            d["egoHeadingRad"] = ego["heading"]
        tracks = self.tracker.update(detections, sim_time)
        predictions = self.predictor.predict(tracks, ego, sim_time)
        # Use recent plant feedback to start the rollout from the real applied
        # actuator state. If a client does not provide it, retain the last
        # requested setpoint as a backwards-compatible approximation.
        actuator_age = float("inf") if self.applied_controls_time is None else max(0.0, sim_time - self.applied_controls_time)
        if self.applied_controls_time is not None and actuator_age <= max_pose_extrapolation_s:
            previous_control = dict(self.applied_controls)
            # Advance the measured actuator state to the LiDAR planning time.
            # The browser arbiter keeps slewing toward its last accepted setpoint
            # between GNSS feedback packets; seeding the rollout with the old
            # sample understates how far the steering/brake actuators have moved.
            fallback = {"steering": 0.0, "throttle": 0.0, "brake": 0.45}
            target_control = (self.controller.previous
                              if self.arbiter_feedback.get("status") == "ai" else fallback)
            elapsed = actuator_age
            previous_control["steering"] = _move_towards(
                float(previous_control.get("steering", 0.0)), float(target_control.get("steering", 0.0)),
                max(0.1, self.settings.max_steer_rate_per_s) * elapsed)
            previous_control["throttle"] = _move_towards(
                float(previous_control.get("throttle", 0.0)), float(target_control.get("throttle", 0.0)),
                3.0 * elapsed)
            previous_control["brake"] = _move_towards(
                float(previous_control.get("brake", 0.0)), float(target_control.get("brake", 0.45)),
                max(0.1, self.settings.max_brake_rate_per_s) * elapsed)
            actuator_angle = float(previous_control.get("steeringActuatorAngleRad", 0.0))
            actuator_angle = _move_towards(
                actuator_angle,
                previous_control["steering"] * self.settings.max_steer_rad,
                max(0.05, self.settings.steer_actuator_rate_rad_s) * elapsed,
            )
            previous_control["steeringActuatorAngleRad"] = actuator_angle
            grip = math.atan2(
                min(self.settings.max_lateral_accel_mps2,
                    max(0.0, self.settings.road_friction_mu) * 9.81) * self.settings.wheelbase_m,
                max(ego["speed"] * ego["speed"], 1e-6),
            ) if ego["speed"] > 0.1 else self.settings.max_steer_rad
            previous_control["roadWheelAngleRad"] = max(-grip, min(grip, actuator_angle))
            previous_control["feedbackAgeS"] = actuator_age
        else:
            previous_control = self.controller.previous
        plan = self.planner.plan(ego, predictions, sim_time, previous_control)
        command = self.controller.command(plan, sim_time, self._session)
        self.processing_ms = (time.perf_counter() - started) * 1000.0
        self.frames += 1
        counts = dict(self.perception.last_counts)

        # Send the safety-critical command before every optional telemetry
        # frame. A large perception/tracking/planning diagnostic must never
        # prevent the browser arbiter from receiving the already-computed action.
        self.emit("ai.control", {"source": "python", "command": command}, sim_time)

        self.emit("ai.perception", {
            "source": "python", "processingMs": round(self.processing_ms, 3),
            "fused": detections, "detections": detections,
            "cameraDetections": camera_detections, "counts": counts,
            "cameraDetector": self.detector_status,
            "ego": {"positionM": {"x": ego["x"], "y": ego["y"], "z": 0.0},
                    "headingRad": ego["heading"], "speedMps": ego["speed"],
                    "yawRateRadS": ego["yawRateRadS"], "source": "gnss+imu"},
        }, sim_time)
        self.emit("ai.tracking", {
            "source": "python", "tracks": tracks,
            "counts": {"confirmed": sum(1 for t in tracks if t["state"] == "confirmed"),
                       "tentative": sum(1 for t in tracks if t["state"] == "tentative")},
        }, sim_time)
        self.emit("ai.prediction", {
            "source": "python", "predictions": predictions,
            "horizonS": self.settings.prediction_horizon_s,
        }, sim_time)
        # Keep the detailed planning diagnostics bounded for the wire/UI.
        # The full plan was already consumed by Controller.command above.
        wire_plan = compact_plan_for_wire(plan, self.settings.max_header_bytes)
        self.emit("ai.planning", {
            "source": "python", "plan": wire_plan,
            "actuatorFeedback": {
                "source": "simulator-applied-controls",
                "ageS": None if self.applied_controls_time is None else round(max(0.0, sim_time - self.applied_controls_time), 3),
                "poseAgeS": round(pose_age, 3),
                **self.applied_controls,
                "arbiterStatus": self.arbiter_feedback["status"],
                "arbiterAgeS": self.arbiter_feedback["ageS"],
                "arbiterReason": self.arbiter_feedback["reason"],
            },
        }, sim_time)

        if getattr(self.settings, "ai_log_enabled", True):
            behavior = str(plan.get("behavior", "unknown"))
            status = str(plan.get("status", "unknown"))
            arbiter_status = str(self.arbiter_feedback.get("status", "unknown"))
            sig = (behavior, status, len(tracks), arbiter_status)
            if sig != self._last_log_signature or self.frames % self.settings.status_every_cycles == 0:
                self._last_log_signature = sig
                clr = plan.get("minClearanceM")
                risk = plan.get("risk")
                threat_risk = plan.get("threatRisk")
                clr_s = f"{float(clr):.2f}m" if isinstance(clr, (int, float)) else "—"
                risk_s = f"{float(risk):.2f}" if isinstance(risk, (int, float)) else "—"
                threat_risk_s = f"{float(threat_risk):.2f}" if isinstance(threat_risk, (int, float)) else "—"
                arb_age = self.arbiter_feedback.get("ageS")
                arb_age_s = f"{float(arb_age):.2f}s" if isinstance(arb_age, (int, float)) else "—"
                # The plan reason belongs to the command being generated now;
                # arbiter feedback describes the previously applied command. Keep
                # both labels explicit so a one-cycle feedback delay is not shown
                # as a contradictory maneuver explanation.
                plan_reason = str(plan.get("reason", ""))[:100]
                arb_reason = str(self.arbiter_feedback.get("reason", ""))[:100]
                applied = self.applied_controls
                print(
                    f"[ai] session={getattr(self, 'session_id', None) or getattr(self, '_session', None) or 'default'} "
                    f"t={sim_time:.2f}s ego=({ego['x']:.1f},{ego['y']:.2f}) h={ego['heading']:.3f}rad "
                    f"v={ego['speed']:.1f}m/s vy={ego.get('vy', 0.0):+.2f}m/s "
                    f"targetY={plan.get('targetLaneY')} laneCommit={plan.get('committedLaneY')} "
                    f"laneCommitActive={plan.get('laneCommitmentActive')} "
                    f"dets={counts.get('fused', len(detections))} tracks={len(tracks)} "
                    f"behavior={behavior} status={status} clr={clr_s} actionRisk={risk_s} threatRisk={threat_risk_s} "
                    f"cmd=(steer={command['steering']:.2f}, thr={command['throttle']:.2f}, brk={command['brake']:.2f}) "
                    f"applied=(steer={applied['steering']:.2f}, thr={applied['throttle']:.2f}, brk={applied['brake']:.2f}) "
                    f"arbiter={arbiter_status} age={arb_age_s} poseAge={pose_age:.2f}s "
                    f"planReason={plan_reason!r} arbiterReason={arb_reason!r} dt={self.processing_ms:.1f}ms",
                    file=sys.stderr,
                )

        if self.frames % self.settings.status_every_cycles == 0:
            self.emit("system.status", {
                "event": "ai.status", "frames": self.frames, "dropped": self.dropped,
                "processingMs": round(self.processing_ms, 3), "lastSimTime": sim_time,
                "capabilities": self.capabilities(), "counts": counts,
            }, sim_time)

    # Set by the worker on every session start so commands are addressed to that session.
    _session: Optional[str] = None
