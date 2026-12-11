"""Environment-driven settings. All values have safe defaults; invalid values fall back loudly to the default."""
from __future__ import annotations

import os
import sys
from dataclasses import dataclass


def _int_env(name: str, default: int, minimum: int, maximum: int | None = None) -> int:
    raw = os.environ.get(name)
    if raw is None or raw == "":
        return default
    try:
        value = int(raw)
    except ValueError:
        value = -1
    if value < minimum or (maximum is not None and value > maximum):
        print(f"[settings] ignoring invalid {name}={raw!r}; using {default}", file=sys.stderr)
        return default
    return value


def _float_env(name: str, default: float, minimum: float, maximum: float = float("inf")) -> float:
    raw = os.environ.get(name)
    if raw is None or raw == "":
        return default
    try:
        value = float(raw)
    except ValueError:
        value = float("nan")
    if not (minimum <= value <= maximum):
        print(f"[settings] ignoring invalid {name}={raw!r}; using {default}", file=sys.stderr)
        return default
    return value


@dataclass(frozen=True)
class Settings:
    max_header_bytes: int = 64 * 1024
    max_payload_bytes: int = 8 * 1024 * 1024

    # ---- AI assumptions (Phase 4-8) ---------------------------------------------------------
    # These are documented planner assumptions. Vehicle states still come only from noisy sensor
    # measurements; a narrow, validated session config supplies road/vehicle physical parameters.
    lidar_ground_z_m: float = 0.15       # vehicle-frame z below which LiDAR returns are treated as road
    min_cluster_points: int = 4          # fewer returns than this cannot form a detection
    cluster_cell_m: float = 1.1          # 2-D grid cell for LiDAR clustering
    fusion_gate_m: float = 3.0           # LiDAR<->radar association distance
    max_detections: int = 64             # hard bound on detections per cycle
    max_tracks: int = 24                 # hard bound on simultaneous tracks
    track_gate_m: float = 4.0            # detection<->track gate
    track_coast_s: float = 0.7           # coast a missing track for this long, then delete
    prediction_horizon_s: float = 3.0
    planner_max_horizon_s: float = 6.0       # bound worker compute; rear closure has a separate 8 s ceiling
    planner_max_rear_horizon_s: float = 8.0
    road_width_m: float = 10.5            # static road-width assumption, overridden by session config
    lane_count: int = 3
    road_friction_mu: float = 0.85        # static tire-road coefficient, overridden by session config
    max_brake_decel_mps2: float = 8.0     # actuator capability before friction-circle limit
    minimum_clearance_m: float = 0.75    # hard geometric clearance after uncertainty inflation
    ego_length_m: float = 4.6
    ego_width_m: float = 1.9
    speed_limit_mps: float = 70.0        # high enough not to clamp the observed simulation speed
    wheelbase_m: float = 2.8             # assumed ego wheelbase for the internal kinematic model
    max_steer_rad: float = 0.489         # full-lock road-wheel angle; overridden by scenario config
    steer_actuator_rate_rad_s: float = 0.6  # must match LiveParams.steerRateRadS in src/engine/live.ts
    max_lateral_accel_mps2: float = 3.2
    planner_dt_s: float = 0.02              # fixed 50 Hz planner integration step
    planner_sweep_resolution_m: float = 0.50
    planner_clearance_buffer_m: float = 0.25  # reserve beyond configured minimum for numerical/model margin
    max_steer_rate_per_s: float = 2.5  # must match src/engine/aiControl.ts defaults
    max_brake_rate_per_s: float = 4.0  # must match src/engine/aiControl.ts defaults
    command_ttl_ms: int = 1000           # must match browser AiCommandArbiter max TTL
    status_every_cycles: int = 10        # ai.status heartbeat cadence
    ai_log_enabled: bool = True          # detailed per-cycle diagnostics are emitted to the backend console

    # Optional camera detector. Without weights AND a runtime we report it as unavailable; we never
    # invent camera detections.
    camera_model_path: str = ""
    camera_labels_path: str = ""
    camera_confidence: float = 0.5

    @staticmethod
    def from_env() -> "Settings":
        return Settings(
            max_header_bytes=_int_env("COLLISION_RADAR_MAX_HEADER_BYTES", 64 * 1024, 1024),
            max_payload_bytes=_int_env("COLLISION_RADAR_MAX_PAYLOAD_BYTES", 8 * 1024 * 1024, 1024),
            lidar_ground_z_m=_float_env("COLLISION_RADAR_LIDAR_GROUND_Z", 0.15, 0.0, 2.0),
            min_cluster_points=_int_env("COLLISION_RADAR_MIN_CLUSTER_POINTS", 4, 1),
            cluster_cell_m=_float_env("COLLISION_RADAR_CLUSTER_CELL_M", 1.1, 0.2, 10.0),
            fusion_gate_m=_float_env("COLLISION_RADAR_FUSION_GATE_M", 3.0, 0.5, 20.0),
            max_detections=_int_env("COLLISION_RADAR_MAX_DETECTIONS", 64, 1),
            max_tracks=_int_env("COLLISION_RADAR_MAX_TRACKS", 24, 1),
            track_gate_m=_float_env("COLLISION_RADAR_TRACK_GATE_M", 4.0, 0.5, 20.0),
            track_coast_s=_float_env("COLLISION_RADAR_TRACK_COAST_S", 0.7, 0.1, 5.0),
            prediction_horizon_s=_float_env("COLLISION_RADAR_PREDICTION_HORIZON_S", 3.0, 0.5, 10.0),
            planner_max_horizon_s=_float_env("COLLISION_RADAR_PLANNER_MAX_HORIZON_S", 6.0, 3.0, 8.0),
            planner_max_rear_horizon_s=_float_env("COLLISION_RADAR_PLANNER_MAX_REAR_HORIZON_S", 8.0, 4.0, 10.0),
            road_width_m=_float_env("COLLISION_RADAR_ROAD_WIDTH_M", 10.5, 3.0, 30.0),
            lane_count=_int_env("COLLISION_RADAR_LANE_COUNT", 3, 1),
            road_friction_mu=_float_env("COLLISION_RADAR_ROAD_FRICTION_MU", 0.85, 0.0, 2.0),
            max_brake_decel_mps2=_float_env("COLLISION_RADAR_MAX_BRAKE_DECEL", 8.0, 0.1, 30.0),
            minimum_clearance_m=_float_env("COLLISION_RADAR_MIN_CLEARANCE", 0.75, 0.1, 5.0),
            ego_length_m=_float_env("COLLISION_RADAR_EGO_LENGTH_M", 4.6, 2.0, 12.0),
            ego_width_m=_float_env("COLLISION_RADAR_EGO_WIDTH_M", 1.9, 1.0, 4.0),
            speed_limit_mps=_float_env("COLLISION_RADAR_SPEED_LIMIT_MPS", 70.0, 1.0, 100.0),
            wheelbase_m=_float_env("COLLISION_RADAR_WHEELBASE_M", 2.8, 1.0, 10.0),
            max_steer_rad=_float_env("COLLISION_RADAR_MAX_STEER_RAD", 0.489, 0.05, 1.0),
            steer_actuator_rate_rad_s=_float_env("COLLISION_RADAR_STEER_ACTUATOR_RATE_RAD_S", 0.6, 0.05, 3.0),
            max_lateral_accel_mps2=_float_env("COLLISION_RADAR_MAX_LATERAL_ACCEL", 3.2, 0.5, 15.0),
            planner_dt_s=0.02,
            planner_sweep_resolution_m=_float_env("COLLISION_RADAR_PLANNER_SWEEP_M", 0.50, 0.12, 1.0),
            planner_clearance_buffer_m=_float_env("COLLISION_RADAR_PLANNER_CLEARANCE_BUFFER_M", 0.25, 0.0, 2.0),
            command_ttl_ms=_int_env("COLLISION_RADAR_COMMAND_TTL_MS", 1000, 50, 1000),
            status_every_cycles=_int_env("COLLISION_RADAR_STATUS_EVERY", 10, 1),
            ai_log_enabled=os.environ.get("COLLISION_RADAR_AI_LOG", "1") == "1",
            camera_model_path=os.environ.get("COLLISION_RADAR_CAMERA_MODEL", ""),
            camera_labels_path=os.environ.get("COLLISION_RADAR_CAMERA_LABELS", ""),
            camera_confidence=_float_env("COLLISION_RADAR_CAMERA_CONFIDENCE", 0.5, 0.05, 0.99),
        )
