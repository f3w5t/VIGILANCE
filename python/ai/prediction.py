"""Short-horizon motion prediction and conservative collision metrics.

Object states originate from tracked sensor measurements. Target acceleration is
used only as a bounded short-horizon estimate; the planner still validates every
candidate with oriented vehicle footprints. The reported TTC is an early warning
from a conservative bounding-circle envelope, not an exact OBB impact time.
"""
from __future__ import annotations

import math
import sys
from typing import Any, Dict, List, Mapping

from config.settings import Settings
from ai.geometry import clamp, propagate_axis


def _finite(value: Any, default: float = 0.0) -> float:
    return float(value) if isinstance(value, (int, float)) and math.isfinite(value) else default


class Predictor:
    def __init__(self, settings: Settings):
        self.settings = settings
        self.session_id: str | None = None

    def predict(self, tracks: List[Mapping[str, Any]], ego: Mapping[str, Any], sim_time: float) -> List[dict]:
        horizon = clamp(self.settings.prediction_horizon_s, 0.25, 10.0)
        ex, ey = _finite(ego.get("x")), _finite(ego.get("y"))
        evx, evy = _finite(ego.get("vx")), _finite(ego.get("vy"))
        ego_radius = 0.5 * math.hypot(self.settings.ego_length_m, self.settings.ego_width_m)
        out: List[dict] = []
        for tr in tracks:
            p = tr.get("position") or {}
            v = tr.get("velocity") or {}
            a = tr.get("acceleration") or {}
            if not all(isinstance(p.get(k), (int, float)) and math.isfinite(float(p[k])) for k in ("x", "y")):
                continue
            x, y = _finite(p.get("x")), _finite(p.get("y"))
            vx, vy = _finite(v.get("x")), _finite(v.get("y"))
            ax, ay = clamp(_finite(a.get("x")), -8.0, 8.0), clamp(_finite(a.get("y")), -8.0, 8.0)
            length = clamp(_finite(tr.get("lengthM"), 4.6), 0.8, 12.0)
            width = clamp(_finite(tr.get("widthM"), 1.9), 0.6, 4.0)
            pos_sigma = clamp(_finite(tr.get("positionSigmaM"), 0.5), 0.0, 3.0)
            vel_sigma = clamp(_finite(tr.get("velocitySigmaMps"), 0.8), 0.0, 3.0)
            accel_sigma = clamp(_finite(tr.get("accelerationSigmaMps2"), 1.0), 0.1, 3.0)
            confidence = clamp(_finite(tr.get("confidence"), 0.65), 0.05, 0.99)
            target_radius = 0.5 * math.hypot(length, width)
            envelope_radius = ego_radius + target_radius + 2.0 * pos_sigma

            def state_at(t: float) -> tuple[float, float, float, float]:
                tx, tvx = propagate_axis(x, vx, ax, t)
                ty, tvy = propagate_axis(y, vy, ay, t)
                return tx, ty, tvx, tvy

            samples: List[dict] = []
            closest_t, closest_d = 0.0, math.hypot(x - ex, y - ey)
            contact_t: float | None = 0.0 if closest_d <= envelope_radius else None
            # 20 Hz sample envelope. The planner performs a finer adaptive OBB
            # rollout; these points are for explainability and early warning only.
            sample_count = max(1, int(math.ceil(horizon / 0.05)))
            for i in range(1, sample_count + 1):
                t = min(horizon, i * horizon / sample_count)
                tx, ty, tvx, tvy = state_at(t)
                distance = math.hypot(tx - (ex + evx * t), ty - (ey + evy * t))
                if distance < closest_d:
                    closest_t, closest_d = t, distance
                uncertainty = pos_sigma + 0.25 * vel_sigma * t + 0.02 * accel_sigma * t * t
                if contact_t is None and distance <= envelope_radius + 2.0 * uncertainty:
                    contact_t = t
                if i % max(1, int(round(sample_count / max(1, math.ceil(horizon / 0.2))))) == 0 or i == sample_count:
                    heading = math.atan2(tvy, tvx) if math.hypot(tvx, tvy) > 0.1 else 0.0
                    samples.append({"dtS": round(t, 3), "x": round(tx, 3), "y": round(ty, 3),
                                    "headingRad": round(heading, 4)})

            center_clearance = closest_d - ego_radius - target_radius
            # Radial closure is signed: positive means the gap is shrinking,
            # negative means the target is moving away. This is direction-
            # independent, so it works for both front and rear approaches.
            initial_dx, initial_dy = x - ex, y - ey
            initial_range = max(math.hypot(initial_dx, initial_dy), 0.1)
            radial_closing = ((evx - vx) * initial_dx + (evy - vy) * initial_dy) / initial_range
            heading = _finite(ego.get("heading"))
            relative_longitudinal = initial_dx * math.cos(heading) + initial_dy * math.sin(heading)
            relative_lateral = -initial_dx * math.sin(heading) + initial_dy * math.cos(heading)
            lateral_limit = (self.settings.ego_width_m + width) / 2.0 + 0.5
            if abs(relative_lateral) > lateral_limit:
                approach_direction = "side"
            else:
                approach_direction = "rear" if relative_longitudinal < 0.0 else "front"

            # A conservative bounding circle can already overlap while both
            # objects are stationary (for example, a stopped ego 4 m from a car).
            # That is occupancy/proximity, not an immediate time-to-collision.
            # Keep TTC for genuine closure or a future CPA that moves closer.
            if radial_closing <= 0.25 and closest_t <= 0.05:
                contact_t = None
            approaching = (radial_closing > 0.25
                           or (closest_t > 0.05 and closest_d < initial_range - 0.05))
            urgency = clamp(1.0 - (contact_t if contact_t is not None else closest_t) / max(horizon, 0.1), 0.0, 1.0)
            proximity = clamp(1.0 - max(0.0, center_clearance) / 10.0, 0.0, 1.0)
            risk = (clamp(confidence * proximity * (0.3 + 0.7 * urgency), 0.0, 1.0)
                    if approaching else 0.0)
            out.append({
                "trackId": tr.get("id"), "state": tr.get("state"), "hits": int(tr.get("hits", 0) or 0),
                "sources": list(tr.get("sources") or []), "confidence": round(confidence, 4),
                "risk": round(risk, 4), "approachDirection": approach_direction,
                "relativeLongitudinalM": round(relative_longitudinal, 3),
                "relativeLateralM": round(relative_lateral, 3),
                "radialClosingSpeedMps": round(radial_closing, 3),
                "position": {"x": x, "y": y}, "velocity": {"x": vx, "y": vy},
                "acceleration": {"x": ax, "y": ay},
                "headingRad": math.atan2(vy, vx) if math.hypot(vx, vy) > 0.1 else 0.0,
                "lengthM": length, "widthM": width,
                "positionSigmaM": pos_sigma, "velocitySigmaMps": vel_sigma,
                "accelerationSigmaMps2": accel_sigma,
                "cpaM": round(closest_d, 3), "tCpaS": round(closest_t, 3),
                "ttcS": None if contact_t is None else round(contact_t, 3),
                "samples": samples,
            })
        out.sort(key=lambda item: (-item["risk"], item["cpaM"]))
        if getattr(self.settings, "ai_log_enabled", True) and out:
            summary = ", ".join(
                f"{p['trackId']} dir={p.get('approachDirection', 'unknown').upper()} "
                f"closing={p.get('radialClosingSpeedMps', 0.0):+.1f}m/s "
                f"ttc={'—' if p['ttcS'] is None else f'{p['ttcS']:.2f}s'} "
                f"cpa={p['cpaM']:.2f}m@{p['tCpaS']:.2f}s risk={p['risk']:.2f}"
                for p in out[:6]
            )
            print(f"[ai.prediction] session={self.session_id or 'default'} t={sim_time:.2f}s "
                  f"horizon={horizon:.2f}s count={len(out)}: [{summary}]", file=sys.stderr)
        return out
