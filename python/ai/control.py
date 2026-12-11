"""Convert a Python planner decision into a bounded autonomous setpoint.

The browser's AiCommandArbiter is the single actuator slew limiter. The planner
models those exact steering/braking rates during candidate rollouts, so this
layer forwards the selected setpoint without adding a second hidden low-pass
lag. If a plan is malformed, it requests conservative braking.
"""
from __future__ import annotations

import math
import sys
from typing import Any, Mapping

from config.settings import Settings
from ai.geometry import clamp


class Controller:
    def __init__(self, settings: Settings):
        self.settings = settings
        self.session_id: str | None = None
        self.seq = 0
        self.previous = {"steering": 0.0, "throttle": 0.0, "brake": 0.0}

    def reset(self) -> None:
        self.seq = 0
        self.previous = {"steering": 0.0, "throttle": 0.0, "brake": 0.0}

    @staticmethod
    def _bounded(value: Any, low: float, high: float, fallback: float) -> float:
        if not isinstance(value, (int, float)) or not math.isfinite(value):
            return fallback
        return clamp(float(value), low, high)

    def command(self, plan: Mapping[str, Any], sim_time: float, session: str | None) -> dict:
        self.seq += 1
        selected = plan.get("selected") if isinstance(plan.get("selected"), Mapping) else None
        if selected is None:
            # This path is reserved for an invalid/missing planner output. A valid
            # no_safe_trajectory plan contains the least-harm candidate and must
            # execute that maneuver rather than discarding its steering decision.
            target = {"steering": 0.0, "throttle": 0.0, "brake": 1.0}
        else:
            target = {
                "steering": self._bounded(selected.get("steering"), -1.0, 1.0, 0.0),
                "throttle": self._bounded(selected.get("throttle"), 0.0, 1.0, 0.0),
                "brake": self._bounded(selected.get("brake"), 0.0, 1.0, 1.0),
            }
        self.previous = dict(target)
        if getattr(self.settings, "ai_log_enabled", True):
            fallback = " FALLBACK(no-selected)" if selected is None else ""
            print(
                f"[ai.control] session={self.session_id or 'default'} seq={self.seq} t={sim_time:.2f}s{fallback} "
                f"steer={target['steering']:.2f} thr={target['throttle']:.2f} brk={target['brake']:.2f} "
                f"behavior={plan.get('behavior')} status={plan.get('status')} "
                f"targetY={plan.get('targetLaneY')} reason={str(plan.get('reason', ''))[:120]!r}",
                file=sys.stderr,
            )
        return {
            "steering": target["steering"], "throttle": target["throttle"], "brake": target["brake"],
            "timestamp": round(sim_time, 6), "mode": "autonomous", "session": session,
            "seq": self.seq, "basedOnSimTime": round(sim_time, 6),
            "ttlMs": self.settings.command_ttl_ms, "status": plan.get("status"),
            "reason": plan.get("reason"), "behavior": plan.get("behavior"),
        }
