"""Sensor-driven receding-horizon planner for VIGILANCE.

For every LiDAR-driven planning cycle this module evaluates a bounded set of
lane/braking policies over a fixed prediction horizon. Each candidate is
integrated with a kinematic bicycle model, rate-limited actuators, uncertainty-
inflated tracked vehicles, road bounds, and the combined tire-force circle.

Safe candidates are ranked by candidate-specific collision exposure, clearance,
progress, and control effort. If none is safe, the planner selects the least-
harmful evaluated action (rather than blindly commanding straight-line braking)
and explicitly reports that collision avoidance is not guaranteed.

This is a deterministic educational planner, not a certified vehicle controller.
"""
from __future__ import annotations

import math
import sys
import time
from typing import Any, Dict, List, Mapping, Optional, Tuple

from config.settings import Settings
from ai.geometry import clamp, propagate_axis

BRAKE_LEVELS = tuple(i / 10.0 for i in range(11))  # 0-100% braking, 10% resolution
THROTTLE_LEVELS = (0.06, 0.35, 0.75)  # cruise hold, speed recovery, and evasive acceleration
LONGITUDINAL_POLICIES = tuple((0.0, b) for b in BRAKE_LEVELS) + tuple((t, 0.0) for t in THROTTLE_LEVELS)
DEFAULT_TARGET_LENGTH_M = 4.6
DEFAULT_TARGET_WIDTH_M = 1.9
LANE_SIDE_CLEARANCE_TIE_M = 0.25


def _finite(value: Any, default: float = 0.0) -> float:
    return float(value) if isinstance(value, (int, float)) and math.isfinite(value) else default


def _wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _move_towards(current: float, target: float, max_delta: float) -> float:
    if abs(target - current) <= max_delta:
        return target
    return current + math.copysign(max_delta, target - current)


def _vehicle_clearance(a: Tuple[float, float, float, float, float],
                       b: Tuple[float, float, float, float, float]) -> Tuple[bool, float]:
    """OBB intersection and a conservative SAT separation lower bound.

    Tuple fields are (x, y, heading, length, width). Collision is determined
    exactly for the oriented rectangles by the four SAT axes. When separated,
    the largest positive projection gap is used: every separating-axis gap is
    a lower bound on Euclidean box distance, and the largest is the tightest
    conservative lower bound. Taking the smallest gap can falsely reject a
    safe diagonal pass when the boxes are separated in both longitudinal and
    lateral projections.
    """
    ax, ay, ah, al, aw = a
    bx, by, bh, bl, bw = b
    axes = (ah, ah + math.pi / 2, bh, bh + math.pi / 2)
    gaps: List[float] = []
    dx, dy = bx - ax, by - ay
    for angle in axes:
        nx, ny = math.cos(angle), math.sin(angle)
        centre = abs(dx * nx + dy * ny)
        ar = (al / 2) * abs(math.cos(ah - angle)) + (aw / 2) * abs(math.sin(ah - angle))
        br = (bl / 2) * abs(math.cos(bh - angle)) + (bw / 2) * abs(math.sin(bh - angle))
        gaps.append(centre - ar - br)
    # Keep the *signed* maximum SAT gap.  A negative value means the boxes
    # overlap on every separating axis; its magnitude is a useful penetration
    # signal for ranking unavoidable impacts.  Clipping overlaps to zero made
    # every emergency candidate look equally bad to the fallback selector.
    separating_gaps = [g for g in gaps if g > 0.0]
    separated = bool(separating_gaps)
    return not separated, max(gaps)

def _vehicle_clearance_pair(ego: Tuple[float, float, float, float, float],
                            robust: Tuple[float, float, float, float, float],
                            nominal: Tuple[float, float, float, float, float],
                            target_cos: float, target_sin: float) -> Tuple[bool, float, bool, float]:
    """Evaluate robust and nominal OBB SAT gaps in one pass without repeated trig.

    Both target boxes share a center and heading; only their dimensions differ.
    This is the hot collision-check path used by candidate rollouts.
    """
    ax, ay, ah, al, aw = ego
    bx, by, _bh, bl, bw = robust
    _nx, _ny, _nh, nbl, nbw = nominal
    ego_cos, ego_sin = math.cos(ah), math.sin(ah)
    axes = ((ego_cos, ego_sin), (-ego_sin, ego_cos),
            (target_cos, target_sin), (-target_sin, target_cos))
    dx, dy = bx - ax, by - ay
    robust_separated = False
    nominal_separated = False
    robust_max_gap = -float("inf")
    nominal_max_gap = -float("inf")
    for nx, ny in axes:
        centre = abs(dx * nx + dy * ny)
        ego_radius = (al / 2) * abs(ego_cos * nx + ego_sin * ny) + (aw / 2) * abs(-ego_sin * nx + ego_cos * ny)
        target_long = abs(target_cos * nx + target_sin * ny)
        target_lat = abs(-target_sin * nx + target_cos * ny)
        robust_gap = centre - ego_radius - (bl / 2) * target_long - (bw / 2) * target_lat
        nominal_gap = centre - ego_radius - (nbl / 2) * target_long - (nbw / 2) * target_lat
        robust_max_gap = max(robust_max_gap, robust_gap)
        nominal_max_gap = max(nominal_max_gap, nominal_gap)
        if robust_gap > 0.0:
            robust_separated = True
        if nominal_gap > 0.0:
            nominal_separated = True
    return (not robust_separated, robust_max_gap,
            not nominal_separated, nominal_max_gap)


class Planner:
    def __init__(self, settings: Settings):
        self.settings = settings
        self.session_id: Optional[str] = None
        # A short commitment prevents left/right oscillation between 5 Hz planner
        # cycles. It is only a preference: a newly unsafe committed path is rejected.
        self._committed_lane_y: Optional[float] = None
        self._committed_brake_fraction: Optional[float] = None
        self._committed_throttle_fraction: Optional[float] = None
        self._commit_until_s = 0.0
        # Hard expiry bounds lane-change hysteresis. A transient no-safe cycle
        # may preserve the selected corridor briefly, but cannot lock it forever.
        self._commit_hard_until_s = 0.0
        self._cruise_speed_mps: Optional[float] = None
        # Remember the lane we left and the measured blockers that occupied it.
        # Returning home is only offered after those blockers are confidently passed
        # and the normal candidate rollout validates the return path.
        self._home_lane_y: Optional[float] = None
        self._home_lane_blockers: Dict[str, dict] = {}
        self._returning_home = False

    def reset(self) -> None:
        """Clear maneuver memory when a simulation/session is reset."""
        self._committed_lane_y = None
        self._committed_brake_fraction = None
        self._committed_throttle_fraction = None
        self._commit_until_s = 0.0
        self._commit_hard_until_s = 0.0
        self._cruise_speed_mps = None
        self._home_lane_y = None
        self._home_lane_blockers.clear()
        self._returning_home = False

    def _lane_centres(self) -> List[float]:
        road = max(0.0, _finite(self.settings.road_width_m))
        count = max(1, int(self.settings.lane_count))
        width = road / count
        return [-road / 2 + width * (i + 0.5) for i in range(count)]

    def _target_lanes(self, y: float) -> Tuple[float, List[Tuple[str, float]]]:
        centres = self._lane_centres()
        current_index = min(range(len(centres)), key=lambda i: abs(centres[i] - y))
        targets: List[Tuple[str, float]] = [("maintain", centres[current_index])]
        # Only adjacent lanes are candidates. Multi-lane jumps are intentionally
        # excluded; they can be reconsidered by a later replanning cycle.
        if current_index + 1 < len(centres):
            targets.append(("lane_change_left", centres[current_index + 1]))
        if current_index - 1 >= 0:
            targets.append(("lane_change_right", centres[current_index - 1]))
        return centres[current_index], targets

    def _target_state(self, pred: Mapping[str, Any], t: float) -> Tuple[float, float, float, float, float, float, float, float]:
        """Predict one tracked footprint and expand it by time-growing uncertainty."""
        p = pred.get("position") or {}
        v = pred.get("velocity") or {}
        acc = pred.get("acceleration") or {}
        x0, y0 = _finite(p.get("x")), _finite(p.get("y"))
        vx, vy = _finite(v.get("x")), _finite(v.get("y"))
        ax = clamp(_finite(acc.get("x")), -8.0, 8.0)
        ay = clamp(_finite(acc.get("y")), -8.0, 8.0)
        x, future_vx = propagate_axis(x0, vx, ax, t)
        y, future_vy = propagate_axis(y0, vy, ay, t)
        heading_default = math.atan2(vy, vx) if math.hypot(vx, vy) > 0.1 else 0.0
        heading = math.atan2(future_vy, future_vx) if math.hypot(future_vx, future_vy) > 0.1 else _finite(pred.get("headingRad"), heading_default)
        length = clamp(_finite(pred.get("lengthM"), DEFAULT_TARGET_LENGTH_M), 0.8, 12.0)
        width = clamp(_finite(pred.get("widthM"), DEFAULT_TARGET_WIDTH_M), 0.6, 4.0)
        position_sigma = clamp(_finite(pred.get("positionSigmaM"), 0.5), 0.0, 3.0)
        velocity_sigma = clamp(_finite(pred.get("velocitySigmaMps"), 0.6), 0.0, 3.0)
        acceleration_sigma = clamp(_finite(pred.get("accelerationSigmaMps2"), 0.8), 0.1, 3.0)
        confidence = clamp(_finite(pred.get("confidence"), 0.65), 0.05, 0.99)
        # Lower-confidence tracks and longer extrapolations receive larger
        # footprints. The cap prevents one stale detection from blocking the
        # entire road indefinitely; its coast timeout remains the hard bound.
        sigma = position_sigma + (0.35 * velocity_sigma * t) + (0.04 * acceleration_sigma * t * t) + (1.0 - confidence) * 0.55
        sigma = clamp(sigma, 0.0, 3.0)
        return x, y, heading, length + 2.0 * sigma, width + 2.0 * sigma, future_vx, future_vy, sigma

    def _is_relevant(self, ego: Mapping[str, Any], pred: Mapping[str, Any], horizon_s: float) -> bool:
        """Conservative longitudinal broad-phase filter for distant tracks.

        A track is retained if its acceleration-bounded relative longitudinal
        interval can approach the combined vehicle half-lengths plus a guard
        distance before the next few replanning cycles. The main rollout may use
        a longer post-contact horizon; broad-phase relevance stays local so a
        distant track is reconsidered as the ego advances rather than forcing every
        candidate to simulate every distant vehicle for the full extended horizon.
        """
        p = pred.get("position") or {}
        v = pred.get("velocity") or {}
        a = pred.get("acceleration") or {}
        ego_heading = _finite(ego.get("heading"))
        c, sn = math.cos(ego_heading), math.sin(ego_heading)
        dx = _finite(p.get("x")) - _finite(ego.get("x"))
        dy = _finite(p.get("y")) - _finite(ego.get("y"))
        rel_x = dx * c + dy * sn
        rel_y = -dx * sn + dy * c
        ego_speed = max(0.0, _finite(ego.get("speed")))
        sources = set(pred.get("sources") or [])
        # Single-hit radar-only tentative returns are especially vulnerable to
        # beam association ghosts. Do not let a distant one shape lane decisions;
        # retain close corridor returns as immediate warnings until another sensor
        # confirms or tracking accumulates another hit.
        radar_only_tentative = (pred.get("state") == "tentative" and "radar" in sources
                                and not sources.intersection({"lidar", "camera"}))
        if radar_only_tentative and int(pred.get("hits", 1) or 1) < 2:
            target_width = clamp(_finite(pred.get("widthM"), DEFAULT_TARGET_WIDTH_M), 0.6, 4.0)
            in_corridor = abs(rel_y) <= (self.settings.ego_width_m + target_width) / 2.0 + 0.75
            near_horizon = abs(rel_x) <= max(14.0, ego_speed * 1.2 + 8.0)
            if not (in_corridor and near_horizon):
                return False
        target_vx = _finite(v.get("x")); target_vy = _finite(v.get("y"))
        target_ax = _finite(a.get("x")); target_ay = _finite(a.get("y"))
        target_along = target_vx * c + target_vy * sn
        target_accel_along = target_ax * c + target_ay * sn
        direction = 1.0 if rel_x >= 0.0 else -1.0
        # The rollout can be extended well beyond the base horizon after a TTC
        # estimate. Broad-phase pruning is intentionally limited to the normal
        # receding-horizon window (at least 3 s), because the scene is rescanned
        # every few tenths of a second and the full extended horizon is not a
        # reason to retain hundreds of metres of unrelated traffic.
        base_horizon = clamp(_finite(self.settings.prediction_horizon_s, 3.0), 0.25, 10.0)
        relevance_horizon = min(max(0.0, horizon_s), max(3.0, base_horizon))
        rel_v = target_along - ego_speed
        rel_a = target_accel_along
        target_length = clamp(_finite(pred.get("lengthM"), DEFAULT_TARGET_LENGTH_M), 0.8, 12.0)
        position_sigma = clamp(_finite(pred.get("positionSigmaM"), 0.5), 0.0, 3.0)
        velocity_sigma = clamp(_finite(pred.get("velocitySigmaMps"), 0.8), 0.0, 3.0)
        accel_sigma = clamp(_finite(pred.get("accelerationSigmaMps2"), 1.0), 0.1, 3.0)

        # The broad phase must account for motion the ego vehicle could make,
        # not just its measured velocity at this instant. The old filter assumed
        # constant ego speed. That made a stationary obstacle disappear from the
        # candidate rollouts when ego was stopped just outside the guard distance;
        # the score then rewarded throttle, the vehicle drove toward the obstacle,
        # and the next cycle rediscovered it and reversed the decision.
        #
        # For an object ahead, use the physically available forward acceleration
        # and the lower confidence bound of target speed/acceleration. For an
        # object behind, retain the measured relative-motion estimate; braking
        # envelopes for rear traffic are already covered by the contact-time path.
        if direction > 0.0:
            friction_accel = max(0.0, _finite(self.settings.road_friction_mu)) * 9.81
            # Match the vehicle model's available drive acceleration. This matters
            # at rest: a stationary obstacle just outside the old guard may be
            # reached as soon as the planner asks for throttle.
            ego_accel_bound = min(5.0, friction_accel)
            target_speed_bound = target_along - velocity_sigma
            target_accel_bound = clamp(target_accel_along - accel_sigma, -8.0, 8.0)
            rel_v = target_speed_bound - ego_speed
            rel_a = target_accel_bound - ego_accel_bound
        else:
            # Express rear-vehicle separation as a positive distance too; the
            # sign flip is required for closing/receding motion to be correct.
            rel_v = direction * (target_along - ego_speed)
            rel_a = direction * target_accel_along

        # Find the minimum signed centre separation over the interval. The
        # quadratic vertex is included, so the broad phase cannot miss a brief
        # approach that happens between the endpoints.
        times = [0.0, relevance_horizon]
        if abs(rel_a) > 1e-8:
            vertex = -rel_v / rel_a
            if 0.0 < vertex < relevance_horizon:
                times.append(vertex)
        signed_gap = abs(rel_x)
        values = [signed_gap + rel_v * t + 0.5 * rel_a * t * t for t in times]
        min_abs = max(0.0, min(values))
        uncertainty_reach = (position_sigma + 0.35 * velocity_sigma * relevance_horizon
                             + 0.04 * accel_sigma * relevance_horizon * relevance_horizon)
        longitudinal_guard = (self.settings.ego_length_m + target_length) / 2.0 + 6.0 + uncertainty_reach
        return min_abs <= longitudinal_guard

    def _needs_early_evasive_lane(self, ego: Mapping[str, Any],
                                  predictions: List[Mapping[str, Any]]) -> bool:
        """Identify threats for which early lateral avoidance is preferable.

        A slower vehicle travelling in the same direction can usually be handled
        by following/braking. Early lane-change promotion is reserved for a fast
        closing or oncoming object that still overlaps the ego corridor, a target
        crossing into that corridor, or a stationary blocker. Longitudinal closing
        in a different lane is not enough: after a pass it must not reopen the
        original lane and trigger left/right weaving.
        """
        heading = _finite(ego.get("heading"))
        c, sn = math.cos(heading), math.sin(heading)
        ego_speed = max(0.0, _finite(ego.get("speed")))
        for pred in predictions:
            pos = pred.get("position") or {}
            vel = pred.get("velocity") or {}
            dx = _finite(pos.get("x")) - _finite(ego.get("x"))
            dy = _finite(pos.get("y")) - _finite(ego.get("y"))
            longitudinal = dx * c + dy * sn
            lateral = -dx * sn + dy * c
            if longitudinal <= 0.0:
                continue
            target_along = _finite(vel.get("x")) * c + _finite(vel.get("y")) * sn
            target_lateral = -_finite(vel.get("x")) * sn + _finite(vel.get("y")) * c
            closing_speed = ego_speed - target_along
            # Promote early evasive planning before a hard stop becomes the only
            # feasible response. The previous 8 m/s threshold missed stationary
            # obstacles after the vehicle had already slowed substantially.
            lateral_extent = (self.settings.ego_width_m +
                              clamp(_finite(pred.get("widthM"), DEFAULT_TARGET_WIDTH_M), 0.6, 4.0)) / 2.0
            # Longitudinal closing speed alone must not trigger another lane
            # change once the ego is already safely beside the obstacle. The
            # old test ignored lateral separation and repeatedly reopened the
            # original lane after a successful pass, creating left/right weave.
            in_ego_corridor = abs(lateral) <= lateral_extent + 0.70
            fast_closing = in_ego_corridor and closing_speed >= max(5.0, ego_speed * 0.45)
            oncoming = in_ego_corridor and target_along <= -0.5
            crossing_into_corridor = (
                abs(lateral) > lateral_extent
                and lateral * target_lateral < 0.0
                and abs(target_lateral) >= 0.25
            )
            stationary_blocking = (
                abs(target_along) <= 0.5
                and abs(lateral) <= lateral_extent + 0.65
                and longitudinal <= max(12.0, ego_speed * 2.5 + ego_speed * ego_speed / 12.0)
            )
            if fast_closing or oncoming or crossing_into_corridor or stationary_blocking:
                return True
        return False

    def _estimate_longitudinal_contact_time(self, ego: Mapping[str, Any], pred: Mapping[str, Any]) -> Optional[float]:
        """Estimate longitudinal contact from either ahead or behind to size the rollout.

        This estimate is not proof of collision: every candidate is still checked with
        swept, oriented vehicle footprints. Rear-approaching traffic must also extend
        the horizon; otherwise a fast vehicle behind can appear harmless simply because
        its contact time falls just beyond the base horizon.
        """
        pos = pred.get("position") or {}
        vel = pred.get("velocity") or {}
        acc = pred.get("acceleration") or {}
        heading = _finite(ego.get("heading"))
        fx, fy = math.cos(heading), math.sin(heading)
        dx = _finite(pos.get("x")) - _finite(ego.get("x"))
        dy = _finite(pos.get("y")) - _finite(ego.get("y"))
        longitudinal = dx * fx + dy * fy
        lateral = -dx * fy + dy * fx
        # Ignore objects clearly outside the road envelope. Adjacent-lane objects
        # remain candidates because their predicted motion may cut into our lane.
        target_width = clamp(_finite(pred.get("widthM"), DEFAULT_TARGET_WIDTH_M), 0.6, 4.0)
        lateral_reach = self.settings.road_width_m / 2.0 + target_width
        if abs(lateral) > lateral_reach:
            return None

        half_length_sum = (self.settings.ego_length_m +
                           clamp(_finite(pred.get("lengthM"), DEFAULT_TARGET_LENGTH_M), 0.8, 12.0)) / 2.0
        direction = 1.0 if longitudinal >= 0.0 else -1.0
        bumper_gap = abs(longitudinal) - half_length_sum
        if bumper_gap <= 0.0:
            return 0.0

        ego_vx = _finite(ego.get("vx"), _finite(ego.get("speed")) * fx)
        ego_vy = _finite(ego.get("vy"), _finite(ego.get("speed")) * fy)
        target_vx, target_vy = _finite(vel.get("x")), _finite(vel.get("y"))
        # Positive closing speed is defined toward the nearest ego bumper. For an
        # object ahead this is ego-minus-target; for a rear approach it is target-minus-ego.
        ego_along = ego_vx * fx + ego_vy * fy
        target_along = target_vx * fx + target_vy * fy
        closing_speed = direction * (ego_along - target_along)
        target_ax, target_ay = _finite(acc.get("x")), _finite(acc.get("y"))
        # Ego acceleration is deliberately assumed zero for horizon sizing. The
        # signed acceleration changes with which end of the ego is being approached.
        relative_accel = -direction * (target_ax * fx + target_ay * fy)
        if abs(relative_accel) < 1e-5:
            return bumper_gap / closing_speed if closing_speed > 1e-4 else None

        # 0.5*a_rel*t^2 + closing_speed*t - gap = 0.
        disc = closing_speed * closing_speed + 2.0 * relative_accel * bumper_gap
        if disc < 0.0:
            return None
        root = math.sqrt(max(0.0, disc))
        roots = [(-closing_speed + root) / relative_accel,
                 (-closing_speed - root) / relative_accel]
        valid = [t for t in roots if math.isfinite(t) and t > 1e-4]
        return min(valid) if valid else None

    def _planning_horizon(self, ego: Mapping[str, Any], predictions: List[Mapping[str, Any]]) -> float:
        """Bound the rollout while retaining enough look-ahead for a rear approach.

        A stopped ego with a nearby static/front obstacle previously fell back to
        the full configured horizon whenever no future longitudinal contact root
        existed. That produced 400+ rollout steps despite the ego being stationary.
        Choose the short receding-horizon window in that case, but detect rear
        closure independently of the contact-root calculation so a fast vehicle
        behind is never shortened merely because its contact is beyond the window.
        """
        general_cap = clamp(_finite(getattr(self.settings, "planner_max_horizon_s", 6.0), 6.0), 3.0, 8.0)
        rear_cap = max(general_cap, clamp(
            _finite(getattr(self.settings, "planner_max_rear_horizon_s", 8.0), 8.0), 4.0, 10.0))
        base = clamp(_finite(self.settings.prediction_horizon_s, 3.0), 0.25, general_cap)
        fx, fy = math.cos(_finite(ego.get("heading"))), math.sin(_finite(ego.get("heading")))
        ego_speed = (_finite(ego.get("vx"), _finite(ego.get("speed")) * fx) * fx
                     + _finite(ego.get("vy"), _finite(ego.get("speed")) * fy) * fy)

        rear_approach = False
        for pred in predictions:
            pos, vel = pred.get("position") or {}, pred.get("velocity") or {}
            dx = _finite(pos.get("x")) - _finite(ego.get("x"))
            dy = _finite(pos.get("y")) - _finite(ego.get("y"))
            longitudinal = dx * fx + dy * fy
            lateral = -dx * fy + dy * fx
            target_along = _finite(vel.get("x")) * fx + _finite(vel.get("y")) * fy
            target_width = clamp(_finite(pred.get("widthM"), DEFAULT_TARGET_WIDTH_M), 0.6, 4.0)
            inside_road_envelope = abs(lateral) <= self.settings.road_width_m / 2.0 + target_width
            if longitudinal < -0.1 and inside_road_envelope and target_along - ego_speed > 0.25:
                rear_approach = True
                break

        contact_times = [self._estimate_longitudinal_contact_time(ego, pred) for pred in predictions]
        valid = [t for t in contact_times if t is not None and math.isfinite(t) and t >= 0.0]

        # A stopped ego with only forward/side threats needs only a short local
        # window. The sensors re-evaluate every 0.2 s, and broad-phase relevance
        # still keeps objects that can become hazardous as the ego starts moving.
        if _finite(ego.get("speed")) < 1.0 and not rear_approach:
            return min(base, 3.0)
        if not valid:
            return base

        margin = 1.25
        if rear_approach:
            return clamp(max(base, min(rear_cap, min(valid) + margin)), base, rear_cap)
        return clamp(max(3.0, min(general_cap, min(valid) + margin)), 3.0, general_cap)

    def _remember_home_lane(self, ego: Mapping[str, Any], predictions: List[Mapping[str, Any]],
                            home_lane_y: float, sim_time: float) -> None:
        """Remember measured objects that currently occupy the lane being left."""
        self._home_lane_y = float(home_lane_y)
        self._home_lane_blockers = {}
        heading = _finite(ego.get("heading"))
        c, sn = math.cos(heading), math.sin(heading)
        ego_x, ego_y = _finite(ego.get("x")), _finite(ego.get("y"))
        for pred in predictions:
            pos = pred.get("position") or {}
            x, y = _finite(pos.get("x")), _finite(pos.get("y"))
            dx, dy = x - ego_x, y - ego_y
            longitudinal = dx * c + dy * sn
            # Road lanes are parallel to the world lateral axis in this scene.
            # Use the target's world-y offset from the remembered lane centre;
            # mixing ego-relative lateral coordinates with a rotated heading can
            # falsely classify a still-ahead blocker as outside the home lane.
            lateral_to_home = y - home_lane_y
            width = clamp(_finite(pred.get("widthM"), DEFAULT_TARGET_WIDTH_M), 0.6, 4.0)
            lane_reach = (self.settings.ego_width_m + width) / 2.0 + 0.55
            if longitudinal >= 0.0 and abs(lateral_to_home) <= lane_reach:
                tid = str(pred.get("trackId", "unknown"))
                self._home_lane_blockers[tid] = {
                    "x": x, "y": y,
                    "vx": _finite((pred.get("velocity") or {}).get("x")),
                    "vy": _finite((pred.get("velocity") or {}).get("y")),
                    "ax": _finite((pred.get("acceleration") or {}).get("x")),
                    "ay": _finite((pred.get("acceleration") or {}).get("y")),
                    "length": clamp(_finite(pred.get("lengthM"), DEFAULT_TARGET_LENGTH_M), 0.8, 12.0),
                    "width": width, "lastSeen": sim_time,
                }

    def _home_lane_is_clear(self, ego: Mapping[str, Any], predictions: List[Mapping[str, Any]],
                            sim_time: float) -> bool:
        """Require every remembered home-lane blocker to be behind or outside its corridor."""
        if self._home_lane_y is None:
            return False
        current = {str(p.get("trackId", "unknown")): p for p in predictions}
        heading = _finite(ego.get("heading"))
        c, sn = math.cos(heading), math.sin(heading)
        ego_x, ego_y = _finite(ego.get("x")), _finite(ego.get("y"))
        ego_speed_along = (_finite(ego.get("vx"), _finite(ego.get("speed")) * c) * c
                           + _finite(ego.get("vy"), _finite(ego.get("speed")) * sn) * sn)
        # New tracks can enter the original lane after the initial evasive move.
        # Remember both nearby front traffic and fast rear approaches; otherwise
        # a return-home candidate could be offered using an outdated blocker set.
        for tid, pred in current.items():
            if tid in self._home_lane_blockers:
                continue
            pos, vel = pred.get("position") or {}, pred.get("velocity") or {}
            px, py = _finite(pos.get("x")), _finite(pos.get("y"))
            dx, dy = px - ego_x, py - ego_y
            longitudinal = dx * c + dy * sn
            lateral_to_home = py - self._home_lane_y
            width = clamp(_finite(pred.get("widthM"), DEFAULT_TARGET_WIDTH_M), 0.6, 4.0)
            lane_reach = (self.settings.ego_width_m + width) / 2.0 + 0.55
            target_speed_along = _finite(vel.get("x")) * c + _finite(vel.get("y")) * sn
            is_closing_from_rear = longitudinal < 0.0 and target_speed_along - ego_speed_along > 0.25
            if (abs(lateral_to_home) <= lane_reach and abs(longitudinal) <= 45.0
                    and (longitudinal >= 0.0 or is_closing_from_rear or abs(longitudinal) <= 10.0)):
                self._home_lane_blockers[tid] = {
                    "x": px, "y": py, "vx": _finite(vel.get("x")),
                    "vy": _finite(vel.get("y")),
                    "ax": _finite((pred.get("acceleration") or {}).get("x")),
                    "ay": _finite((pred.get("acceleration") or {}).get("y")),
                    "length": clamp(_finite(pred.get("lengthM"), DEFAULT_TARGET_LENGTH_M), 0.8, 12.0),
                    "width": width, "lastSeen": sim_time,
                }
        pending: Dict[str, dict] = {}
        for tid, old in self._home_lane_blockers.items():
            pred = current.get(tid)
            state = dict(old)
            if pred is not None:
                pos, vel, acc = pred.get("position") or {}, pred.get("velocity") or {}, pred.get("acceleration") or {}
                state.update({
                    "x": _finite(pos.get("x")), "y": _finite(pos.get("y")),
                    "vx": _finite(vel.get("x")), "vy": _finite(vel.get("y")),
                    "ax": _finite(acc.get("x")), "ay": _finite(acc.get("y")),
                    "length": clamp(_finite(pred.get("lengthM"), state["length"]), 0.8, 12.0),
                    "width": clamp(_finite(pred.get("widthM"), state["width"]), 0.6, 4.0),
                    "lastSeen": sim_time,
                })
            age = max(0.0, sim_time - _finite(state.get("lastSeen"), sim_time))
            # Coast a missing detection briefly, but do not extrapolate a lost object
            # indefinitely and then declare its lane clear from stale kinematics.
            if pred is None and age > 2.0:
                pending[tid] = state
                continue
            coast = min(age, 2.0)
            px, _ = propagate_axis(_finite(state["x"]), _finite(state["vx"]), _finite(state["ax"]), coast)
            py, _ = propagate_axis(_finite(state["y"]), _finite(state["vy"]), _finite(state["ay"]), coast)
            dx, dy = px - ego_x, py - ego_y
            longitudinal = dx * c + dy * sn
            lateral_to_home = py - self._home_lane_y
            target_speed_along = _finite(state["vx"]) * c + _finite(state["vy"]) * sn
            rear_closing = (longitudinal < 0.0
                            and target_speed_along - ego_speed_along > 0.25
                            and abs(longitudinal) < 45.0)
            passed_rear = (longitudinal < -((self.settings.ego_length_m + _finite(state["length"], DEFAULT_TARGET_LENGTH_M)) / 2.0 + 2.5)
                           and not rear_closing)
            safely_outside_home = abs(lateral_to_home) > (self.settings.ego_width_m + _finite(state["width"], DEFAULT_TARGET_WIDTH_M)) / 2.0 + 1.0
            rear_vehicle_still_near = longitudinal < 0.0 and abs(longitudinal) <= 10.0
            if (not passed_rear or rear_vehicle_still_near or rear_closing) and not safely_outside_home:
                pending[tid] = state
        self._home_lane_blockers = pending
        return not pending

    def _prepare_prediction_grid(self, ego: Mapping[str, Any], predictions: List[Mapping[str, Any]],
                                 horizon_s: float) -> Tuple[float, List[List[dict]]]:
        """Precompute target motion/uncertainty once for all candidate rollouts.

        Inputs are normalized once outside the time loop. A fixed 20 ms grid
        bounds CPU work independently of target count and relative speed.
        """
        speed = max(0.0, _finite(ego.get("speed")))
        ego_heading = _finite(ego.get("heading"))
        ego_vx, ego_vy = speed * math.cos(ego_heading), speed * math.sin(ego_heading)
        mu_g = max(0.0, _finite(self.settings.road_friction_mu)) * 9.81
        ego_accel_bound = min(mu_g, max(0.0, _finite(self.settings.max_brake_decel_mps2)))
        prepared: List[dict] = []
        for pred in predictions:
            p = pred.get("position") or {}
            v = pred.get("velocity") or {}
            acc = pred.get("acceleration") or {}
            x0, y0 = _finite(p.get("x")), _finite(p.get("y"))
            vx, vy = _finite(v.get("x")), _finite(v.get("y"))
            ax, ay = clamp(_finite(acc.get("x")), -8.0, 8.0), clamp(_finite(acc.get("y")), -8.0, 8.0)
            length = clamp(_finite(pred.get("lengthM"), DEFAULT_TARGET_LENGTH_M), 0.8, 12.0)
            width = clamp(_finite(pred.get("widthM"), DEFAULT_TARGET_WIDTH_M), 0.6, 4.0)
            position_sigma = clamp(_finite(pred.get("positionSigmaM"), 0.5), 0.0, 3.0)
            velocity_sigma = clamp(_finite(pred.get("velocitySigmaMps"), 0.6), 0.0, 3.0)
            acceleration_sigma = clamp(_finite(pred.get("accelerationSigmaMps2"), 0.8), 0.1, 3.0)
            confidence = clamp(_finite(pred.get("confidence"), 0.65), 0.05, 0.99)
            heading_fallback = _finite(pred.get("headingRad"), math.atan2(vy, vx) if math.hypot(vx, vy) > 0.1 else 0.0)
            prepared.append({
                "pred": pred, "id": str(pred.get("trackId", "unknown")),
                "x0": x0, "y0": y0, "vx": vx, "vy": vy, "ax": ax, "ay": ay,
                "length": length, "width": width, "positionSigma": position_sigma,
                "velocitySigma": velocity_sigma, "accelerationSigma": acceleration_sigma,
                "confidence": confidence, "headingFallback": heading_fallback,
            })

        # Fixed 50 Hz integration keeps planning cost bounded and repeatable.
        # At supported vehicle speeds a 20 ms step is shorter than a vehicle
        # footprint; SAT is still evaluated at every step for every target.
        dt = 0.02
        steps = max(1, int(math.ceil(horizon_s / dt)))
        dt = horizon_s / steps if horizon_s > 0 else nominal_dt

        grid: List[List[dict]] = []
        for step in range(steps + 1):
            t = min(step * dt, horizon_s)
            row: List[dict] = []
            for item in prepared:
                x, future_vx = propagate_axis(item["x0"], item["vx"], item["ax"], t)
                y, future_vy = propagate_axis(item["y0"], item["vy"], item["ay"], t)
                future_speed = math.hypot(future_vx, future_vy)
                heading = math.atan2(future_vy, future_vx) if future_speed > 0.1 else item["headingFallback"]
                sigma = item["positionSigma"] + 0.35 * item["velocitySigma"] * t + 0.04 * item["accelerationSigma"] * t * t + (1.0 - item["confidence"]) * 0.55
                sigma = clamp(sigma, 0.0, 3.0)
                robust_length = item["length"] + 2.0 * sigma
                robust_width = item["width"] + 2.0 * sigma
                nominal_length = max(0.8, item["length"])
                nominal_width = max(0.6, item["width"])
                cos_heading, sin_heading = math.cos(heading), math.sin(heading)
                row.append({
                    "pred": item["pred"], "id": item["id"],
                    "robustBox": (x, y, heading, robust_length, robust_width),
                    "nominalBox": (x, y, heading, nominal_length, nominal_width),
                    "cosHeading": cos_heading, "sinHeading": sin_heading,
                    "vx": future_vx, "vy": future_vy, "sigma": sigma,
                    "robustRadius": 0.5 * math.hypot(robust_length, robust_width),
                    "nominalRadius": 0.5 * math.hypot(nominal_length, nominal_width),
                })
            grid.append(row)
        return dt, grid

    def _simulate(self, ego: Mapping[str, Any], predictions: List[Mapping[str, Any]],
                  target_y: float, braking_fraction: float, horizon_s: float,
                  previous_control: Optional[Mapping[str, Any]] = None,
                  dt_override: Optional[float] = None, prediction_grid: Optional[List[List[dict]]] = None,
                  throttle_fraction: float = 0.0,
                  lane_change_intent: Optional[bool] = None) -> dict:
        x = _finite(ego.get("x")); y = _finite(ego.get("y")); heading = _finite(ego.get("heading"))
        speed = clamp(_finite(ego.get("speed")), 0.0, self.settings.speed_limit_mps)
        initial_x, initial_y = x, y
        ego_length = self.settings.ego_length_m
        ego_width = self.settings.ego_width_m
        mu_g = max(0.0, _finite(self.settings.road_friction_mu)) * 9.81
        max_lat = min(max(0.0, self.settings.max_lateral_accel_mps2), mu_g)
        max_brake = max(0.0, self.settings.max_brake_decel_mps2)
        max_accel = 5.0
        max_speed = max(1.0, _finite(self.settings.speed_limit_mps, 70.0))
        min_clearance = float("inf")
        nominal_min_clearance = float("inf")
        closest_time = horizon_s
        closest_track: Optional[str] = None
        track_minima: Dict[str, Tuple[float, float, float]] = {}
        collision = False
        uncertainty_conflict = False
        uncertainty_conflict_time: Optional[float] = None
        uncertainty_conflict_track: Optional[str] = None
        impact_time: Optional[float] = None
        impact_speed: Optional[float] = None
        impact_track: Optional[str] = None
        road_violation = False
        friction_violation = False
        first_steering_target = 0.0
        first_throttle_target = 0.0
        first_brake_target = 0.0
        peak_long = 0.0
        peak_lat = 0.0
        peak_combined = 0.0
        total_steer_energy = 0.0
        total_brake_energy = 0.0
        total_throttle_energy = 0.0
        total_jerk_energy = 0.0
        previous_ax = 0.0
        previous_ay = 0.0
        sat_checks = 0

        # The same fixed prediction grid is shared by every candidate in a
        # planning cycle. Direct unit tests may call _simulate without a grid.
        if dt_override is not None and prediction_grid is not None:
            dt = dt_override
            steps = max(1, len(prediction_grid) - 1)
        else:
            dt = 0.02
            steps = max(1, int(math.ceil(horizon_s / dt)))
            dt = horizon_s / steps if horizon_s > 0 else nominal_dt

        # Reproduce BOTH browser steering stages:
        # (1) normalized command slew in AiCommandArbiter, then
        # (2) physical road-wheel actuator slew in advanceEgo().
        # These are distinct states. Using only stage (1) made the planner predict
        # lane changes almost twice as fast as the vehicle could physically steer.
        prev = previous_control or {}
        steer_state = clamp(_finite(prev.get("steering")), -1.0, 1.0)
        throttle_state = clamp(_finite(prev.get("throttle")), 0.0, 1.0)
        brake_state = clamp(_finite(prev.get("brake")), 0.0, 1.0)
        steer_command_rate = max(0.1, _finite(getattr(self.settings, "max_steer_rate_per_s", 2.5), 2.5))
        steer_actuator_rate = max(0.05, _finite(getattr(self.settings, "steer_actuator_rate_rad_s", 0.6), 0.6))
        throttle_rate = 3.0
        brake_rate = max(0.1, _finite(getattr(self.settings, "max_brake_rate_per_s", 4.0), 4.0))
        wheelbase = max(0.5, _finite(self.settings.wheelbase_m, 2.8))
        max_steer = max(0.05, _finite(self.settings.max_steer_rad, 0.489))
        initial_actuator_angle = _finite(
            prev.get("steeringActuatorAngleRad"),
            _finite(prev.get("roadWheelAngleRad"), steer_state * max_steer),
        )
        steer_angle_state = clamp(initial_actuator_angle, -max_steer, max_steer)
        min_clearance_required = max(0.1, self.settings.minimum_clearance_m)

        for step in range(steps + 1):
            t = min(step * dt, horizon_s)
            # Pure-pursuit lane tracking replaces the inverse-acceleration
            # controller. Dividing desired lateral acceleration by v^2 made even
            # tiny heading/position noise saturate the wheel at crawl speed. A
            # look-ahead point on the selected lane gives bounded geometric
            # curvature and naturally drives steering toward zero as the car
            # settles into the lane, instead of alternating left/right corrections.
            # A shorter, speed-scaled lookahead gives the evasive move enough
            # lateral authority to complete before longitudinal braking drains
            # all speed. It still grows with speed to avoid twitchy steering.
            lookahead = clamp(6.0 + 0.45 * speed, 6.0, 14.0)
            target_dx = lookahead
            target_dy = target_y - y
            lateral_speed = speed * math.sin(heading)
            cos_h, sin_h = math.cos(heading), math.sin(heading)
            local_x = target_dx * cos_h + target_dy * sin_h
            local_y = -target_dx * sin_h + target_dy * cos_h
            alpha = math.atan2(local_y, max(0.5, local_x))
            desired_steer_angle = math.atan2(2.0 * wheelbase * math.sin(alpha), lookahead)
            # Preserve some authority while crawling, but avoid full-lock impulses
            # from tiny residual heading/lateral errors at almost-zero speed.
            crawl_steer_limit = 0.28 + 0.72 * clamp(speed / 6.0, 0.0, 1.0)
            desired_steer = clamp(desired_steer_angle / max_steer,
                                  -crawl_steer_limit, crawl_steer_limit)
            if step == 0:
                first_steering_target = desired_steer
                first_throttle_target = throttle_fraction
                first_brake_target = braking_fraction

            # Stage 1: browser arbiter slews the normalized requested command.
            steer_state = _move_towards(steer_state, desired_steer, steer_command_rate * dt)
            throttle_state = _move_towards(throttle_state, throttle_fraction, throttle_rate * dt)
            brake_state = _move_towards(brake_state, braking_fraction, brake_rate * dt)
            # Stage 2: the physical steering actuator slews the wheel angle in radians.
            steer_angle_state = _move_towards(
                steer_angle_state, steer_state * max_steer, steer_actuator_rate * dt)

            # Match advanceEgo(): clamp the effective road-wheel angle to the grip
            # envelope BEFORE calculating lateral acceleration or yaw rate. The old
            # model clipped a_lat for reporting but used an impossible, unclipped angle
            # for trajectory integration, so it could approve a lane change the plant
            # could not physically execute.
            grip_angle = (math.atan2(max_lat * wheelbase, max(speed * speed, 1e-6))
                          if speed > 0.1 else max_steer)
            effective_steer = clamp(steer_angle_state, -grip_angle, grip_angle)
            actual_lat = ((speed * speed / wheelbase) * math.tan(effective_steer)
                          if speed > 0.1 else 0.0)
            longitudinal_cap = math.sqrt(max(0.0, mu_g * mu_g - actual_lat * actual_lat))
            fade = max(0.0, 1.0 - (speed / max_speed) ** 2)
            actual_drive = min(throttle_state * max_accel * fade, longitudinal_cap)
            requested_brake = brake_state * max_brake
            actual_brake = min(requested_brake, longitudinal_cap, max_brake)
            net_tire_long = actual_drive - actual_brake
            combined = math.hypot(max(actual_brake, actual_drive), actual_lat)
            if combined > mu_g + 1e-5:
                friction_violation = True

            peak_long = max(peak_long, abs(net_tire_long))
            peak_lat = max(peak_lat, abs(actual_lat))
            peak_combined = max(peak_combined, combined)
            total_steer_energy += (steer_state * steer_state) * dt
            total_brake_energy += (actual_brake * actual_brake) * dt
            total_throttle_energy += (actual_drive * actual_drive) * dt
            if step > 0:
                total_jerk_energy += ((net_tire_long - previous_ax) ** 2 + (actual_lat - previous_ay) ** 2) / max(dt, 1e-6)
            previous_ax, previous_ay = net_tire_long, actual_lat

            ego_box = (x, y, heading, ego_length, ego_width)
            lateral_half_extent = (ego_length / 2) * abs(math.sin(heading)) + (ego_width / 2) * abs(math.cos(heading))
            if abs(y) + lateral_half_extent > self.settings.road_width_m / 2 - 1e-6:
                road_violation = True

            target_row = prediction_grid[step] if prediction_grid is not None else None
            if target_row is None:
                target_row = []
                for pred in predictions:
                    tx, ty, th, tl, tw, tvx, tvy, sigma = self._target_state(pred, t)
                    nl, nw = max(0.8, tl - 2.0 * sigma), max(0.6, tw - 2.0 * sigma)
                    target_row.append({"pred": pred, "id": str(pred.get("trackId", "unknown")),
                                       "robustBox": (tx, ty, th, tl, tw),
                                       "nominalBox": (tx, ty, th, nl, nw),
                                       "cosHeading": math.cos(th), "sinHeading": math.sin(th),
                                       "vx": tvx, "vy": tvy,
                                       "robustRadius": 0.5 * math.hypot(tl, tw),
                                       "nominalRadius": 0.5 * math.hypot(nl, nw)})
            ego_radius = 0.5 * math.hypot(ego_length, ego_width)
            for target in target_row:
                pred = target["pred"]
                target_box = target["robustBox"]
                nominal_box = target["nominalBox"]
                target_x, target_y_now = target_box[0], target_box[1]
                target_vx, target_vy = target["vx"], target["vy"]
                tid = target["id"]
                centre_distance = math.hypot(target_x - x, target_y_now - y)
                robust_circle_gap = centre_distance - ego_radius - target["robustRadius"]
                nominal_circle_gap = centre_distance - ego_radius - target["nominalRadius"]

                # Bounding-circle broad phase: if the enclosing circles already
                # clear the required margin by another 1.5 m, exact SAT cannot
                # reject this pair and the conservative circle gap is a valid
                # lower bound for clearance/risk. Close pairs still use exact OBB SAT.
                broad_clearance = min_clearance_required + 1.5
                if robust_circle_gap > broad_clearance:
                    robust_overlap, robust_gap = False, robust_circle_gap
                    nominal_overlap, nominal_gap = False, nominal_circle_gap
                else:
                    sat_checks += 1
                    (robust_overlap, robust_gap, nominal_overlap, nominal_gap) = _vehicle_clearance_pair(
                        ego_box, target_box, nominal_box, target["cosHeading"], target["sinHeading"])
                    if nominal_circle_gap > 0.0:
                        nominal_overlap, nominal_gap = False, nominal_circle_gap

                if robust_overlap and not nominal_overlap:
                    uncertainty_conflict = True
                    if uncertainty_conflict_time is None:
                        uncertainty_conflict_time = t
                        uncertainty_conflict_track = tid
                # Positive radial closing speed means the center-to-center range
                # is shrinking. This prevents a nearby vehicle moving away at the
                # same speed from being treated as an urgent collision threat.
                range_m = max(centre_distance, 0.1)
                ego_vx_now = speed * math.cos(heading)
                ego_vy_now = speed * math.sin(heading)
                closing_speed = ((ego_vx_now - target_vx) * (target_x - x)
                                 + (ego_vy_now - target_vy) * (target_y_now - y)) / range_m
                prev_min = track_minima.get(tid, (float("inf"), horizon_s, 0.0))
                if robust_gap < prev_min[0]:
                    # Store radial closure at the actual closest-approach instant,
                    # not the largest closure seen earlier in the rollout. A car
                    # that has already been slowed to a safe relative stop should
                    # not keep a high risk score simply because it was closing at t=0.
                    track_minima[tid] = (robust_gap, t, max(0.0, closing_speed))
                if robust_gap < min_clearance:
                    min_clearance = robust_gap
                    closest_time = t
                    closest_track = tid
                    nominal_min_clearance = nominal_gap
                if nominal_overlap:
                    collision = True
                    impact_time = t
                    ego_vx = speed * math.cos(heading)
                    ego_vy = speed * math.sin(heading)
                    impact_speed = math.hypot(ego_vx - target_vx, ego_vy - target_vy)
                    impact_track = tid
                    closest_time = t
                    closest_track = tid
                    break
            if collision or step == steps:
                break

            # Match advanceEgo() integration order exactly: braking and resistance,
            # stop-time handling, yaw from v1 and effective steer, then position using
            # the updated heading and mean speed.
            resist = (0.15 + 0.0004 * speed * speed) if speed > 0 else 0.0
            net_longitudinal_accel = actual_drive - actual_brake - resist
            next_speed = clamp(speed + net_longitudinal_accel * dt, 0.0, max_speed)
            move_time = dt
            if next_speed <= 0.0:
                move_time = (speed / -net_longitudinal_accel
                             if net_longitudinal_accel < 0.0 and speed > 0.0 else 0.0)
            mean_speed = (speed + next_speed) / 2.0
            yaw_rate = ((next_speed / wheelbase) * math.tan(effective_steer)
                        if next_speed > 0.1 else 0.0)
            heading = _wrap_angle(heading + yaw_rate * move_time)
            x += mean_speed * math.cos(heading) * move_time
            y += mean_speed * math.sin(heading) * move_time
            speed = next_speed

        if not math.isfinite(min_clearance):
            min_clearance = horizon_s * max(speed, 1.0)
            nominal_min_clearance = min_clearance
        track_risk: List[dict] = []
        risk_score = 0.0
        safety_gap = max(0.1, self.settings.minimum_clearance_m) + max(
            0.0, _finite(getattr(self.settings, "planner_clearance_buffer_m", 0.25), 0.25))
        for pred in predictions:
            tid = str(pred.get("trackId", "unknown"))
            gap, when, max_closing = track_minima.get(
                tid, (horizon_s * max(speed, 1.0), horizon_s, 0.0))
            confidence = clamp(_finite(pred.get("confidence"), 0.65), 0.05, 0.99)
            # Risk must represent an approaching conflict at closest approach,
            # not distance alone or the largest closing speed from an earlier instant.
            # When braking has already reduced relative speed to zero at the nearest
            # point, additional braking only increases effort without improving safety.
            clearance_margin = max(0.0, gap - safety_gap)
            if max_closing > 0.25:
                time_to_margin = clearance_margin / max(max_closing, 0.25)
                closure_factor = clamp(max_closing / 5.0, 0.0, 1.0)
                urgency = math.exp(-time_to_margin / 2.5)
                proximity = math.exp(-clearance_margin / 3.5)
                risk = clamp(confidence * closure_factor * urgency * proximity, 0.0, 1.0)
            else:
                risk = 0.0
            risk_score = max(risk_score, risk)
            track_risk.append({"trackId": tid, "minimumClearanceM": round(gap, 3),
                               "timeOfClosestApproachS": round(when, 3),
                               "closingSpeedAtClosestApproachMps": round(max_closing, 3),
                               "risk": round(risk, 4)})

        lane_change = (abs(target_y - initial_y) >= 0.5
                       if lane_change_intent is None else bool(lane_change_intent))
        if lane_change:
            side = "left" if target_y > initial_y else "right"
            prefix = "combined_braking_and_" if braking_fraction > 0.05 else ("accelerating_" if throttle_fraction > 0.4 else "")
            behavior = prefix + f"lane_change_{side}"
        elif braking_fraction > 0.05:
            behavior = "emergency_braking" if braking_fraction >= 0.75 else "controlled_braking"
        elif throttle_fraction > 0.4:
            behavior = "evasive_acceleration"
        else:
            behavior = "maintain_lane"

        return {
            "collision": collision,
            "uncertaintyConflict": uncertainty_conflict,
            "uncertaintyConflictTimeS": None if uncertainty_conflict_time is None else round(uncertainty_conflict_time, 4),
            "uncertaintyConflictTrackId": uncertainty_conflict_track,
            "impactTimeS": None if impact_time is None else round(impact_time, 4),
            "impactRelativeSpeedMps": None if impact_speed is None else round(impact_speed, 3),
            "impactTrackId": impact_track,
            "roadViolation": road_violation,
            "frictionViolation": friction_violation,
            "minClearanceM": round(min_clearance, 3),
            "nominalMinClearanceM": round(nominal_min_clearance, 3),
            "timeOfMinClearanceS": round(closest_time, 3),
            "closestTrackId": closest_track,
            "trackRisk": track_risk,
            "riskScore": round(risk_score, 4),
            "finalX": round(x, 3),
            "finalY": round(y, 3),
            "finalSpeedMps": round(speed, 3),
            "targetLaneY": round(target_y, 3),
            "behavior": behavior,
            "selected": {"steering": round(first_steering_target, 4),
                         "throttle": round(first_throttle_target, 4),
                         "brake": round(first_brake_target, 4)},
            "peakBrakingMps2": round(peak_long, 3),
            "peakLateralMps2": round(peak_lat, 3),
            "combinedPeakMps2": round(peak_combined, 3),
            "steeringEffort": total_steer_energy,
            "brakingEffort": total_brake_energy,
            "throttleEffort": total_throttle_energy,
            "jerkEffort": total_jerk_energy,
            "satChecks": sat_checks,
            "initialY": initial_y,
            "progressM": x - initial_x,
        }

    @staticmethod
    def _safe_key(candidate: Mapping[str, Any]) -> Tuple[float, ...]:
        """Rank feasible paths by the calibrated total cost, after hard safety gates.

        The old selector put raw risk ahead of every control-effort term and did
        not actually use the weighted score it had just calculated. As a result,
        it could choose 90% braking over 20% braking for a tiny risk reduction
        even though both paths already met the required clearance. The score now
        balances risk reduction against braking, steering, jerk, lane-change and
        progress costs; collision/road/friction/clearance remain hard rejections.
        """
        return (
            _finite(candidate.get("score"), 1e9),
            _finite(candidate.get("riskScore"), 1.0),
            1.0 if candidate.get("laneChange") else 0.0,
            -min(_finite(candidate.get("minClearanceM")), 12.0),
            _finite(candidate.get("jerkEffort")),
            _finite(candidate.get("brakingEffort")),
            _finite(candidate.get("steeringEffort")),
        )

    @staticmethod
    def _least_harm_key(candidate: Mapping[str, Any]) -> Tuple[float, ...]:
        """Choose the best mitigation even when every option is unsafe.

        Priority: avoid collision; otherwise delay impact and reduce impact speed;
        then avoid leaving the road or violating friction; avoid unnecessary
        throttle or steering when already non-colliding; finally maximize
        robust clearance and minimize risk/effort. This is not called a safe path.
        """
        collision = bool(candidate.get("collision"))
        impact_speed = _finite(candidate.get("impactRelativeSpeedMps"), 1e3)
        throttle_when_unsafe = _finite(candidate.get("throttleFraction"), 0.0) if not collision else 0.0
        return (
            1.0 if collision else 0.0,
            1.0 if candidate.get("roadViolation") else 0.0,
            1.0 if candidate.get("frictionViolation") else 0.0,
            # Signed SAT clearance is the primary discriminator: a small
            # penetration is preferable to a deep footprint overlap.  Only
            # then compare impact kinetic-energy proxy (v_rel squared).
            -_finite(candidate.get("minClearanceM")),
            impact_speed * impact_speed if collision else 0.0,
            -_finite(candidate.get("impactTimeS"), -1.0) if collision else 0.0,
            1.0 if throttle_when_unsafe > 0.0 else 0.0,
            -_finite(candidate.get("nominalMinClearanceM")),
            _finite(candidate.get("riskScore"), 1.0),
            1.0 if candidate.get("laneChange") else 0.0,
            _finite(candidate.get("jerkEffort")),
            _finite(candidate.get("score")),
        )

    def plan(self, ego: Mapping[str, Any], predictions: List[Mapping[str, Any]], sim_time: float,
             previous_control: Optional[Mapping[str, Any]] = None) -> dict:
        planner_started = time.perf_counter()
        current_y = _finite(ego.get("y"))
        if self._cruise_speed_mps is None:
            self._cruise_speed_mps = max(0.0, _finite(ego.get("speed")))
        cruise_speed = self._cruise_speed_mps
        # Prune distant traffic using the normal receding-horizon window before
        # extending the exact rollout to a predicted contact. Otherwise a far,
        # currently irrelevant track can stretch every one of the 42 rollouts
        # toward the 10 s cap and create avoidable worker latency / stale commands.
        base_horizon = clamp(_finite(self.settings.prediction_horizon_s, 3.0), 0.25, 10.0)
        relevant_predictions = [p for p in predictions if self._is_relevant(ego, p, base_horizon)]
        ignored_track_count = max(0, len(predictions) - len(relevant_predictions))
        horizon = self._planning_horizon(ego, relevant_predictions)
        _current_lane, lanes = self._target_lanes(current_y)
        ego_heading = _finite(ego.get("heading"))
        ego_speed = max(0.0, _finite(ego.get("speed")))
        lateral_speed_now = _finite(ego.get("vy"), ego_speed * math.sin(ego_heading))
        committed_lateral_error = (float("inf") if self._committed_lane_y is None
                                   else abs(current_y - self._committed_lane_y))
        lane_dynamically_settled = (
            committed_lateral_error <= 0.65
            and abs(_wrap_angle(ego_heading)) <= 0.08
            and abs(lateral_speed_now) <= 0.75
        )
        # The short timer protects the first decision; the hard timer bounds the
        # complete in-flight lane transition. Do not discard the commitment merely
        # because the vehicle has entered the destination lane's nearest-centre
        # Voronoi region: heading and lateral velocity must also settle first.
        commitment_deadline = max(self._commit_until_s, self._commit_hard_until_s)
        commitment_active = (self._committed_lane_y is not None
                             and sim_time <= commitment_deadline
                             and not lane_dynamically_settled)
        if commitment_active and not any(abs(target - float(self._committed_lane_y)) < 0.15 for _name, target in lanes):
            # Keep the selected adjacent lane as a candidate until reached. It
            # still has to pass the complete collision/road/friction validation.
            lanes.append(("committed_lane_change", float(self._committed_lane_y)))
        candidates: List[dict] = []
        evaluated = 0
        rejected = {"collision": 0, "uncertainty": 0, "road": 0, "friction": 0, "clearance": 0}
        minimum_clearance = max(0.1, self.settings.minimum_clearance_m) + max(
            0.0, _finite(getattr(self.settings, "planner_clearance_buffer_m", 0.25), 0.25))
        urgent_evasive_threat = self._needs_early_evasive_lane(ego, relevant_predictions)

        # Once an evasive lane has been reached, hold that lane until a new
        # threat actually intersects its corridor. Do not offer the just-cleared
        # lane as a fresh option merely because the obstacle is still closing
        # longitudinally in a different lane. This is a persistent *preference*,
        # not a safety override: an urgent threat re-opens adjacent candidates.
        # Finish a return-home transition only once the vehicle is dynamically settled.
        if (self._returning_home and self._home_lane_y is not None
                and self._committed_lane_y is not None
                and abs(self._committed_lane_y - self._home_lane_y) < 0.15
                and lane_dynamically_settled):
            self._home_lane_y = None
            self._home_lane_blockers.clear()
            self._returning_home = False

        home_lane_clear: Optional[bool] = (self._home_lane_is_clear(ego, predictions, sim_time)
                                               if self._home_lane_y is not None else None)
        lane_hold_active = (
            self._committed_lane_y is not None
            and lane_dynamically_settled
            and not urgent_evasive_threat
        )
        if lane_hold_active:
            lanes = [("maintain", float(self._committed_lane_y))]
            if (self._home_lane_y is not None and home_lane_clear
                    and abs(self._home_lane_y - self._committed_lane_y) >= 0.5):
                lanes.append(("return_home", float(self._home_lane_y)))
            commitment_active = True

        # A return-home corridor is a special manoeuvre, not an ordinary adjacent
        # lane-change candidate.  In-flight lane changes used to bypass the
        # home-lane blocker gate because _target_lanes() could offer the original
        # lane as lane_change_left/right while lane_hold_active was still false.
        # Filter that target in every planner state; only re-label it return_home
        # after the remembered home lane is actually clear.  The full rollout
        # collision/uncertainty/road/friction checks still apply afterwards.
        return_transition_active = (
            self._home_lane_y is not None and self._returning_home
            and self._committed_lane_y is not None
            and abs(self._committed_lane_y - self._home_lane_y) < 0.15
        )
        home_return_ready = bool(
            self._home_lane_y is not None and home_lane_clear
            and (lane_dynamically_settled or return_transition_active)
        )
        if self._home_lane_y is not None:
            guarded_lanes: List[Tuple[str, float]] = []
            for lane_name, target_y in lanes:
                if abs(target_y - self._home_lane_y) < 0.15:
                    may_enter_home = home_lane_clear and (lane_dynamically_settled or return_transition_active)
                    if may_enter_home:
                        guarded_lanes.append(("return_home", float(self._home_lane_y)))
                    # Never reverse direction while the original lane change is
                    # still settling. Once a return-home transition has started,
                    # keep its target available, but revoke it immediately if a
                    # newly observed blocker makes the home lane unsafe.
                    continue
                guarded_lanes.append((lane_name, target_y))
            lanes = guarded_lanes

        # With no relevant traffic and no remembered return/commitment objective,
        # changing lanes has no safety or progress benefit.  Evaluating 42
        # combinations here used to spend time on unnecessary lane changes and
        # could let small score fluctuations select a gratuitous manoeuvre.
        if (not relevant_predictions and self._home_lane_y is None
                and not commitment_active and not urgent_evasive_threat):
            lanes = [("maintain", _current_lane)]

        rollout_dt, prediction_grid = self._prepare_prediction_grid(ego, relevant_predictions, horizon)

        track_load = len(relevant_predictions)
        if track_load >= 12:
            # Keep a complete emergency-braking range but trim redundant pedal
            # samples when a dense scene makes every rollout expensive.
            longitudinal_policies = tuple((0.0, b) for b in (0.0, 0.25, 0.5, 0.75, 1.0)) + ((0.06, 0.0), (0.35, 0.0))
        elif track_load >= 6:
            longitudinal_policies = tuple((0.0, b) for b in (0.0, 0.2, 0.4, 0.6, 0.8, 1.0)) + ((0.06, 0.0), (0.35, 0.0))
        else:
            longitudinal_policies = LONGITUDINAL_POLICIES

        for lane_name, target_y in lanes:
            for throttle_fraction, brake_fraction in longitudinal_policies:
                evaluated += 1
                result = self._simulate(ego, relevant_predictions, target_y, brake_fraction, horizon,
                                        previous_control, rollout_dt, prediction_grid,
                                        throttle_fraction=throttle_fraction,
                                        lane_change_intent=(lane_name != "maintain"))
                reasons: List[str] = []
                if result["collision"]:
                    rejected["collision"] += 1; reasons.append("predicted physical vehicle-footprint intersection")
                if result["uncertaintyConflict"]:
                    rejected["uncertainty"] += 1; reasons.append("uncertainty envelopes overlap")
                if result["roadViolation"]:
                    rejected["road"] += 1; reasons.append("ego footprint crosses road boundary")
                if result["frictionViolation"]:
                    rejected["friction"] += 1; reasons.append("combined tire-force limit exceeded")
                if result["minClearanceM"] < minimum_clearance:
                    rejected["clearance"] += 1; reasons.append(f"robust clearance below {minimum_clearance:.2f} m requirement")
                feasible = not reasons

                # All terms are candidate-specific: a lane change that moves away
                # from a threat receives a different risk and clearance than braking
                # in the occupied lane.
                clearance_reward = min(max(0.0, result["minClearanceM"]), 12.0)
                # "maintain" targets the centre of the lane the vehicle already
                # occupies. A lateral correction of several decimetres inside
                # that lane is not a lane change and must not incur the full
                # lane-change penalty. In-flight changes retain their explicit
                # adjacent/committed lane labels.
                lane_change = lane_name != "maintain"
                # Prefer staying in the currently selected lane. A truly safer
                # alternative still wins via the hard safety gates/risk score,
                # while a small clearance-score fluctuation cannot cause weaving.
                lane_penalty = (1.5 if lane_name == "return_home" else (5.0 if lane_change else 0.0))
                brake_penalty = result["brakingEffort"] * 0.08
                throttle_penalty = result["throttleEffort"] * 0.06
                steer_penalty = result["steeringEffort"] * 0.55
                jerk_penalty = result["jerkEffort"] * 0.012
                progress_loss = max(0.0, max(0.0, _finite(ego.get("speed"))) * horizon - result["progressM"])
                progress_penalty = progress_loss * 0.035
                speed_error_penalty = abs(result["finalSpeedMps"] - cruise_speed) * 0.12
                risk_penalty = result["riskScore"] * 100.0
                collision_penalty = 1_000_000.0 if result["collision"] else 0.0
                road_penalty = 250_000.0 if result["roadViolation"] else 0.0
                friction_penalty = 250_000.0 if result["frictionViolation"] else 0.0
                clearance_penalty = max(0.0, minimum_clearance - result["minClearanceM"]) * 400.0
                score = (collision_penalty + road_penalty + friction_penalty + clearance_penalty
                         + risk_penalty + lane_penalty + brake_penalty + throttle_penalty
                         + steer_penalty + jerk_penalty + progress_penalty
                         + speed_error_penalty - clearance_reward * 0.65)
                candidate = {
                    **result,
                    "maneuver": result["behavior"],
                    "laneTarget": lane_name,
                    "laneChange": lane_change,
                    "brakingFraction": brake_fraction,
                    "throttleFraction": throttle_fraction,
                    "feasible": feasible,
                    "rejectionReasons": reasons,
                    "score": round(score, 4),
                }
                candidates.append(candidate)

        feasible_candidates = [c for c in candidates if c["feasible"]]
        fallback_tier: Optional[int] = None
        preserve_lane_commitment = False
        if feasible_candidates:
            def stable_safe_key(candidate: Mapping[str, Any]) -> Tuple[float, ...]:
                key = self._safe_key(candidate)
                target_y = _finite(candidate.get("targetLaneY"), current_y)
                # Add a small cost to changing a still-safe committed maneuver.
                # Because this is added to the weighted score, it only wins close
                # ties; a meaningful risk/clearance improvement still overrides it.
                commit_penalty = (0.0 if commitment_active and
                                  abs(target_y - float(self._committed_lane_y)) < 0.15 else
                                  (0.25 if commitment_active else 0.0))
                return (key[0] + commit_penalty,) + key[1:]
            feasible_candidates.sort(key=stable_safe_key)
            best = feasible_candidates[0]

            # Evasive-lane preference: do not wait for a full emergency-brake
            # command before considering a verified adjacent corridor. Promote
            # a change only for a fast-closing, oncoming, crossing, or stationary
            # blocking threat; ordinary following traffic still prefers braking.
            maintain_options = [
                c for c in feasible_candidates
                if c.get("laneTarget") == "maintain" and not c.get("laneChange")
            ]
            if maintain_options:
                best_maintain = min(maintain_options, key=stable_safe_key)
                maintain_brake = _finite(best_maintain.get("brakingFraction"))
                maintain_final_speed = _finite(best_maintain.get("finalSpeedMps"))
                strong_slowdown = maintain_brake >= 0.50 or maintain_final_speed <= max(
                    0.0, _finite(ego.get("speed")) - 4.0)
                if strong_slowdown and urgent_evasive_threat:
                    evasive_options = [
                        c for c in feasible_candidates
                        if c.get("laneChange")
                        and _finite(c.get("brakingFraction")) <= min(1.0, maintain_brake + 0.10)
                        and _finite(c.get("throttleFraction")) <= 0.06
                        and _finite(c.get("minClearanceM")) >= minimum_clearance
                        and _finite(c.get("riskScore"), 1.0)
                            <= _finite(best_maintain.get("riskScore"), 1.0) + 0.05
                        and abs(_finite(c.get("finalY"), _finite(c.get("targetLaneY")))
                                - current_y) >= 0.65
                    ]
                    if evasive_options:
                        # Choose the lateral side once from the current sensor frame.
                        # First retain the best safe rollout for each side, then prefer
                        # the side with more robust clearance. If the clearance values
                        # are effectively tied, use the right lane as a deterministic
                        # tie-break so small radar/lidar jitter cannot randomize the
                        # initial direction on a centred obstacle.
                        by_side: Dict[str, List[dict]] = {"left": [], "right": []}
                        for candidate in evasive_options:
                            target_y = _finite(candidate.get("targetLaneY"), current_y)
                            side = "left" if target_y > current_y else "right"
                            by_side[side].append(candidate)

                        best_by_side = {
                            side: min(options, key=self._safe_key)
                            for side, options in by_side.items() if options
                        }
                        if len(best_by_side) == 2:
                            left_candidate = best_by_side["left"]
                            right_candidate = best_by_side["right"]
                            clearance_delta = (
                                _finite(left_candidate.get("minClearanceM"))
                                - _finite(right_candidate.get("minClearanceM"))
                            )
                            if abs(clearance_delta) <= LANE_SIDE_CLEARANCE_TIE_M:
                                best = right_candidate
                            else:
                                best = left_candidate if clearance_delta > 0.0 else right_candidate
                        else:
                            best = next(iter(best_by_side.values()))

            # Decision hysteresis is for the selected CORRIDOR only. Pedal values
            # must be re-ranked from the current sensor frame on every cycle.
            # Retaining a previous moderate brake (for example 0.5/0.6) merely
            # because it is still feasible creates a self-renewing commitment:
            # every cycle extends the timer and the car keeps braking after a
            # slower target has pulled away. Emergency-brake commitments were
            # already excluded from pedal hysteresis; the live log showed that
            # moderate-brake hysteresis can strand the vehicle just as effectively.
            policy_commit_active = (
                self._committed_lane_y is not None
                and sim_time <= max(self._commit_until_s, self._commit_hard_until_s)
                # A stale commitment to the lane the ego is currently occupying
                # must not suppress a newly verified evasive lane change. Once an
                # adjacent corridor is selected, preserve it throughout the actual
                # lateral transition; only reopen alternatives when the ego has
                # settled close to that corridor and a threat still overlaps it.
                and not (urgent_evasive_threat
                         and abs(current_y - float(self._committed_lane_y)) <= 0.65)
            )
            if policy_commit_active:
                committed_candidates = [
                    c for c in feasible_candidates
                    if abs(_finite(c.get("targetLaneY"), current_y) - self._committed_lane_y) < 0.15
                ]
                if committed_candidates:
                    # Choose the best *current* longitudinal policy inside the
                    # committed corridor. Do not reuse _committed_brake_fraction
                    # or _committed_throttle_fraction here: those are historical
                    # diagnostics, not a safety requirement or a pedal lock.
                    committed = min(committed_candidates, key=stable_safe_key)
                    previous_brake = self._committed_brake_fraction
                    best_brake_now = _finite(best.get("brakingFraction"))
                    # Small pedal hysteresis is still useful when the current
                    # sensor frame independently says braking is needed. It must
                    # never preserve braking when the freshly ranked best action
                    # is coast/accelerate; that was the self-renewing stale-brake
                    # loop seen in the v4 live log.
                    if (previous_brake is not None and 0.05 < previous_brake < 0.75
                            and best_brake_now >= 0.15):
                        stable_pedal_candidates = [
                            c for c in committed_candidates
                            if abs(_finite(c.get("brakingFraction")) - previous_brake) <= 0.100001
                            and abs(_finite(c.get("throttleFraction"))
                                    - _finite(self._committed_throttle_fraction, 0.0)) <= 0.150001
                        ]
                        if stable_pedal_candidates:
                            committed = min(
                                stable_pedal_candidates,
                                key=lambda c: (
                                    abs(_finite(c.get("brakingFraction")) - previous_brake)
                                    + abs(_finite(c.get("throttleFraction"))
                                          - _finite(self._committed_throttle_fraction, 0.0)),
                                    stable_safe_key(c),
                                ),
                            )
                    # Do not hold a stale policy when a challenger materially
                    # improves predicted safety. Small score/risk fluctuations
                    # alone are not enough to reverse steering or brake commands.
                    risk_gain = _finite(committed.get("riskScore"), 1.0) - _finite(best.get("riskScore"), 1.0)
                    clearance_gain = _finite(best.get("minClearanceM")) - _finite(committed.get("minClearanceM"))
                    challenger_is_materially_safer = (risk_gain >= 0.20 or
                                                       (clearance_gain >= 2.0 and risk_gain >= 0.05))
                    if best is not committed and not challenger_is_materially_safer:
                        best = committed

            # After an evasive lane is reached, release unnecessary braking as
            # soon as a same-lane rollout is still robustly safe. This matters
            # because the original lane may remain longitudinally close even
            # though the obstacle is now well outside the selected corridor.
            # We only select candidates that already passed collision, uncertainty,
            # road, friction and clearance checks; no safety constraint is relaxed.
            ego_speed_for_release = max(0.0, _finite(ego.get("speed")))
            if (lane_hold_active and self._committed_lane_y is not None
                    and abs(_finite(ego.get("heading"))) <= 0.35
                    and abs(current_y - self._committed_lane_y) <= 1.05):
                release_candidates = [
                    c for c in feasible_candidates
                    if abs(_finite(c.get("targetLaneY"), current_y) - self._committed_lane_y) < 0.15
                    and _finite(c.get("brakingFraction")) <= 0.10
                    and _finite(c.get("throttleFraction")) <= 0.06
                    and _finite(c.get("minClearanceM")) >= minimum_clearance + 0.15
                    and _finite(c.get("riskScore"), 1.0) <= 0.05
                    and _finite(c.get("finalSpeedMps")) >= max(0.0, ego_speed_for_release - 0.5)
                ]
                if release_candidates:
                    release_candidates.sort(key=lambda c: (
                        _finite(c.get("brakingFraction")),
                        -_finite(c.get("throttleFraction")),
                        -_finite(c.get("minClearanceM")),
                        _finite(c.get("riskScore"), 1.0),
                        _finite(c.get("score"), 1e9),
                    ))
                    release = release_candidates[0]
                    if (_finite(best.get("brakingFraction")) >
                            _finite(release.get("brakingFraction")) + 0.05):
                        best = release

            # Return to the original lane only after remembered blockers have
            # cleared it AND the same OBB/uncertainty/road/friction gates used for
            # every other candidate approve the complete return rollout.
            if lane_hold_active and home_lane_clear and self._home_lane_y is not None:
                hold_candidates = [c for c in feasible_candidates
                                   if c.get("laneTarget") == "maintain" and not c.get("laneChange")]
                return_candidates = [c for c in feasible_candidates
                                     if c.get("laneTarget") == "return_home"
                                     and _finite(c.get("brakingFraction")) <= 0.10
                                     and _finite(c.get("throttleFraction")) <= 0.35
                                     and _finite(c.get("riskScore"), 1.0) <= 0.05
                                     and _finite(c.get("minClearanceM")) >= minimum_clearance + 0.15]
                if hold_candidates and return_candidates:
                    hold = min(hold_candidates, key=stable_safe_key)
                    safe_returns = [c for c in return_candidates
                                    if _finite(c.get("minClearanceM")) >=
                                       _finite(hold.get("minClearanceM")) - 0.50
                                    and _finite(c.get("riskScore"), 1.0) <=
                                       _finite(hold.get("riskScore"), 1.0) + 0.05
                                    and _finite(c.get("finalSpeedMps")) >=
                                       max(0.0, _finite(hold.get("finalSpeedMps")) - 0.75)]
                    if safe_returns:
                        best = min(safe_returns, key=stable_safe_key)

            # A near-stationary vehicle must not remain stranded merely because a
            # safe coast/brake candidate scores better on comfort. Recover only
            # through rollouts that already pass every hard safety gate. Prefer
            # its current lane; an adjacent recovery corridor is permitted only
            # when the current lane has no safe acceleration candidate.
            ego_speed = max(0.0, _finite(ego.get("speed")))
            if cruise_speed >= ego_speed + 2.0 and ego_speed < 1.0:
                recovery_candidates = [
                    c for c in feasible_candidates
                    if 0.0 < _finite(c.get("throttleFraction")) <= 0.35
                    and _finite(c.get("brakingFraction")) <= 0.001
                    and _finite(c.get("minClearanceM")) >= minimum_clearance + 0.15
                    and _finite(c.get("riskScore"), 1.0) <= 0.10
                    and _finite(c.get("finalSpeedMps")) >= ego_speed + 0.25
                ]
                if recovery_candidates:
                    in_lane_recovery = [c for c in recovery_candidates if c.get("laneTarget") == "maintain"]
                    pool = in_lane_recovery or recovery_candidates
                    pool.sort(key=lambda c: (
                        1.0 if c.get("laneChange") else 0.0,
                        -_finite(c.get("minClearanceM")),
                        -_finite(c.get("throttleFraction")),
                        _finite(c.get("riskScore"), 1.0),
                        _finite(c.get("score"), 1e9),
                    ))
                    best = pool[0]
                    if best.get("laneChange"):
                        preserve_lane_commitment = True
            status = "ok"
            mitigation_only = False
            reason = (f"Selected {best['maneuver']} from {evaluated} sensor-derived rollouts. "
                      f"Robust clearance {best['minClearanceM']:.2f} m; candidate risk "
                      f"{best['riskScore']:.2f}; peak combined acceleration "
                      f"{best['combinedPeakMps2']:.2f} m/s².")
        elif candidates:
            # Do not send a blind straight-brake command. Select the best available
            # mitigation through progressively relaxed robust-safety tiers.
            # Tier 1 relaxes uncertainty only; tier 2 also halves the requested
            # robust margin; tier 3 permits any nominally collision-free path.
            # Physical OBB collision, road departure and friction violations are
            # never relaxed. Status remains no_safe_trajectory in all three tiers.
            tier_candidates = (
                [c for c in candidates if not c["collision"] and not c["roadViolation"]
                 and not c["frictionViolation"]
                 and _finite(c.get("nominalMinClearanceM")) >= minimum_clearance],
                [c for c in candidates if not c["collision"] and not c["roadViolation"]
                 and not c["frictionViolation"]
                 and _finite(c.get("nominalMinClearanceM")) >= minimum_clearance * 0.5],
                [c for c in candidates if not c["collision"] and not c["roadViolation"]
                 and not c["frictionViolation"]],
            )
            for tier_index, pool in enumerate(tier_candidates, start=1):
                if pool:
                    best = min(pool, key=self._least_harm_key)
                    fallback_tier = tier_index
                    break
            else:
                best = min(candidates, key=self._least_harm_key)
            # A stopped vehicle may be physically blocked by a stationary object.
            # Do not perpetually brake when a tiered candidate proves that a slow
            # creep into an adjacent corridor is nominally collision-free. Keep the
            # recovery deliberately gentle; never creep into a predicted footprint.
            ego_speed = max(0.0, _finite(ego.get("speed")))
            if ego_speed < 0.8:
                can_creep = (not best["collision"] and not best["roadViolation"]
                             and not best["frictionViolation"] and fallback_tier is not None
                             and _finite(best.get("nominalMinClearanceM")) >= 0.25
                             and (best.get("laneChange") or _finite(best.get("throttleFraction")) > 0.0))
                if can_creep:
                    best["selected"]["throttle"] = min(0.15, max(0.06, _finite(best["selected"].get("throttle"))))
                    best["selected"]["brake"] = 0.0
                    best["throttleFraction"] = best["selected"]["throttle"]
                    best["brakingFraction"] = 0.0
                    best["blockedRecovery"] = True
                    best["maneuver"] = "blocked_creep_lane_change" if best.get("laneChange") else "blocked_creep"
                else:
                    in_lane_candidates = [
                        c for c in candidates
                        if c.get("laneTarget") == "maintain" and _finite(c.get("throttleFraction")) == 0.0
                    ]
                    if in_lane_candidates:
                        in_lane_candidates.sort(key=self._least_harm_key)
                        best = in_lane_candidates[0]
                    hold_brake = max(0.6, clamp(_finite(best.get("brakingFraction")), 0.0, 1.0))
                    best["selected"] = {"steering": 0.0, "throttle": 0.0, "brake": hold_brake}
                    best["steeringEffort"] = 0.0
                    best["throttleFraction"] = 0.0
                    best["brakingFraction"] = hold_brake
                    best["laneChange"] = False
                    best["laneTarget"] = "maintain"
                    best["targetLaneY"] = _current_lane
                    best["maneuver"] = "emergency_braking" if hold_brake >= 0.75 else "controlled_braking"
            elif (self._committed_lane_y is not None
                  and sim_time <= max(self._commit_until_s, self._commit_hard_until_s)):
                committed_unsafe = [
                    c for c in candidates
                    if abs(_finite(c.get("targetLaneY"), current_y) - self._committed_lane_y) < 0.15
                    and c["collision"] == best["collision"]
                ]
                if committed_unsafe:
                    committed_c = committed_unsafe[0]
                    if _finite(best.get("minClearanceM")) - _finite(committed_c.get("minClearanceM")) < 0.5:
                        best = committed_c
                        preserve_lane_commitment = True
            status = "no_safe_trajectory"
            mitigation_only = True
            if best["collision"]:
                reason = (f"No candidate satisfies all safety constraints. Executing the least-harm "
                          f"mitigation ({best['maneuver']}): predicted impact at "
                          f"{_finite(best.get('impactTimeS')):.2f} s with relative speed "
                          f"{_finite(best.get('impactRelativeSpeedMps'), 0.0):.2f} m/s. "
                          "Collision avoidance is not guaranteed.")
            else:
                reason = (f"No candidate meets the required robust clearance. Executing the least-harm "
                          f"mitigation ({best['maneuver']}) with predicted clearance "
                          f"{best['minClearanceM']:.2f} m. Collision avoidance is not guaranteed.")
        else:
            best = None
            status = "no_safe_trajectory"
            mitigation_only = True
            reason = "No valid candidate could be generated; conservative full braking is requested."

        if best is None:
            selected = {"steering": 0.0, "throttle": 0.0, "brake": 1.0}
            behavior = "emergency_braking"
            evidence = {}
            min_clearance = 0.0
            risk_score = 1.0
        else:
            selected = best["selected"]
            behavior = best["maneuver"]
            evidence = {
                "targetLaneY": best["targetLaneY"], "brakingFraction": best["brakingFraction"],
                "throttleFraction": best.get("throttleFraction", 0.0),
                "peakBrakingMps2": best["peakBrakingMps2"], "peakLateralMps2": best["peakLateralMps2"],
                "combinedPeakMps2": best["combinedPeakMps2"], "minimumClearanceM": best["minClearanceM"],
                "nominalMinimumClearanceM": best["nominalMinClearanceM"], "riskScore": best["riskScore"],
                "impactTimeS": best["impactTimeS"], "impactRelativeSpeedMps": best["impactRelativeSpeedMps"],
                "impactTrackId": best["impactTrackId"], "mitigationOnly": mitigation_only,
                "fallbackTier": fallback_tier, "blockedRecovery": bool(best.get("blockedRecovery")),
            }
            min_clearance = best["minClearanceM"]
            risk_score = best["riskScore"]

        # Commit only a fully verified lane choice. Keep that corridor through a
        # short no-safe transition when it remains the selected least-harm option;
        # clearing it on every such cycle made small track/clearance fluctuations
        # alternate left and right while the car was still crossing a lane boundary.
        if best is not None and status == "ok" and best.get("feasible"):
            selected_target_y = float(best["targetLaneY"])
            previous_commit_lane_y = self._committed_lane_y
            same_committed_lane = (previous_commit_lane_y is not None
                                   and abs(selected_target_y - float(previous_commit_lane_y)) < 0.15)
            self._committed_lane_y = selected_target_y
            if (best.get("laneChange") and urgent_evasive_threat and self._home_lane_y is None
                    and abs(selected_target_y - _current_lane) >= 0.5):
                self._remember_home_lane(ego, predictions, _current_lane, sim_time)
            if best.get("laneTarget") == "return_home":
                self._returning_home = True
            self._committed_brake_fraction = float(best["brakingFraction"])
            self._committed_throttle_fraction = float(best.get("throttleFraction", 0.0))
            selected_lane_settled = (
                abs(current_y - selected_target_y) <= 0.65
                and abs(_wrap_angle(ego_heading)) <= 0.08
                and abs(lateral_speed_now) <= 0.75
            )
            if best.get("laneChange"):
                # Start one bounded commitment when a new corridor is chosen.
                # Repeated planner cycles for the same target must not roll this
                # deadline forward forever.
                if not same_committed_lane:
                    self._commit_until_s = sim_time + 2.0
                    self._commit_hard_until_s = sim_time + 4.0
            elif lane_hold_active and same_committed_lane:
                # Once physically settled, keep the safe corridor while it stays
                # threat-free. A new threat reopens alternatives immediately.
                self._commit_until_s = sim_time + 2.0
                self._commit_hard_until_s = max(self._commit_hard_until_s, sim_time + 4.0)
            elif same_committed_lane and not selected_lane_settled:
                # The vehicle may be geometrically near the lane centre while
                # still carrying lateral velocity or heading error. Preserve the
                # original hard deadline; do not replace it with a 0.55 s timer.
                pass
            else:
                self._commit_until_s = sim_time + 0.55
                self._commit_hard_until_s = sim_time + 0.55
        elif (status != "ok" and best is not None and best.get("laneChange")
              and not best.get("collision") and not best.get("roadViolation")
              and not best.get("frictionViolation")):
            # A tiered fallback can be collision-free nominally while the
            # uncertainty envelope still rejects it. Remember the lane we are
            # leaving on this *first* fallback manoeuvre, and commit for at least
            # one second so a neighbouring score fluctuation cannot reverse it.
            selected_target_y = float(best["targetLaneY"])
            if self._home_lane_y is None and abs(selected_target_y - _current_lane) >= 0.5:
                self._remember_home_lane(ego, predictions, _current_lane, sim_time)
            self._committed_lane_y = selected_target_y
            self._commit_until_s = max(self._commit_until_s, sim_time + 1.0)
            self._commit_hard_until_s = max(self._commit_hard_until_s, sim_time + 4.0)
            preserve_lane_commitment = True
            commitment_active = True
        elif status != "ok" and preserve_lane_commitment and self._committed_lane_y is not None:
            if sim_time <= self._commit_hard_until_s:
                self._commit_until_s = min(self._commit_hard_until_s, sim_time + 0.35)
            else:
                preserve_lane_commitment = False
        commitment_expired = (self._committed_lane_y is not None
                              and sim_time > max(self._commit_until_s, self._commit_hard_until_s))
        settled_commitment_released = (
            self._committed_lane_y is not None
            and lane_dynamically_settled
            and sim_time > self._commit_until_s
            and not lane_hold_active
        )
        if (status != "ok" and not preserve_lane_commitment) or commitment_expired or settled_commitment_released:
            self._committed_lane_y = None
            self._committed_brake_fraction = None
            self._committed_throttle_fraction = None
            self._commit_until_s = 0.0
            self._commit_hard_until_s = 0.0

        for candidate in candidates:
            candidate["chosen"] = candidate is best
        min_ttc = min((_finite(p.get("ttcS"), horizon) for p in predictions if p.get("ttcS") is not None), default=horizon)
        ranked_candidates = sorted(candidates, key=lambda c: (not c["feasible"], c["score"]))
        if getattr(self.settings, "ai_log_enabled", True):
            top3 = ", ".join(
                f"{'*' if c.get('chosen') else ''}{c['maneuver']}({'OK' if c['feasible'] else 'REJ'}:"
                f"clr={c['minClearanceM']:.2f}m,risk={c['riskScore']:.2f},sc={c['score']:.1f})"
                for c in ranked_candidates[:3]
            )
            print(
                f"[ai.planning] session={self.session_id or 'default'} t={sim_time:.2f}s h={horizon:.2f}s "
                f"tracks={len(relevant_predictions)}(ign={ignored_track_count}) "
                f"selected={behavior} targetY={'—' if best is None else f'{best['targetLaneY']:.2f}'} "
                f"feas={len(feasible_candidates)}/{evaluated} steps={max(0, len(prediction_grid)-1)} "
                f"dt={rollout_dt:.4f}s ms={(time.perf_counter()-planner_started)*1000.0:.1f} "
                f"home={self._home_lane_y if self._home_lane_y is not None else '—'} "
                f"homeClear={home_lane_clear if home_lane_clear is not None else 'N/A'} "
                f"homeReady={home_return_ready if self._home_lane_y is not None else 'N/A'} "
                f"rej={rejected} top=[{top3}]",
                file=sys.stderr,
            )
        threat_risk = max((clamp(_finite(pred.get("risk")), 0.0, 1.0) for pred in predictions), default=0.0)
        return {
            "status": status,
            "behavior": behavior,
            "reason": reason,
            "mitigationOnly": mitigation_only,
            "decisionEvidence": evidence,
            "candidates": ranked_candidates,
            "evaluatedCandidates": evaluated,
            "feasibleCandidates": len(feasible_candidates),
            "fallbackTier": fallback_tier,
            "consideredTracks": len(relevant_predictions),
            "ignoredDistantTracks": ignored_track_count,
            "exactSatChecks": sum(int(c.get("satChecks", 0)) for c in candidates),
            "rejected": rejected,
            "selected": selected,
            "targetLaneY": None if best is None else best["targetLaneY"],
            "minClearanceM": round(min_clearance, 3),
            "requiredClearanceM": round(minimum_clearance, 3),
            "minTtcS": round(min_ttc, 3),
            "planningHorizonS": round(horizon, 3),
            "rolloutDtS": round(rollout_dt, 5),
            "rolloutSteps": max(0, len(prediction_grid) - 1),
            "plannerDurationMs": round((time.perf_counter() - planner_started) * 1000.0, 2),
            "homeLaneY": self._home_lane_y,
            "homeLaneClear": home_lane_clear,
            "homeLaneReturnReady": home_return_ready,
            "returningHome": self._returning_home,
            "laneCommitmentActive": commitment_active,
            "policyCommitmentActive": policy_commit_active if feasible_candidates else False,
            "committedLaneY": self._committed_lane_y,
            "committedBrakeFraction": self._committed_brake_fraction,
            # `risk` is the selected rollout's residual risk; `threatRisk` is the
            # strongest perceived object threat before the chosen response.
            # When every rollout violates a hard safety gate, the selected
            # least-harm action is not a verified safe trajectory. Do not render
            # its contact-only score as a reassuring 0.00 residual risk.
            "risk": round(risk_score, 4) if status == "ok" else None,
            "threatRisk": round(threat_risk, 4),
            "peakBrakingMps2": 0.0 if best is None else best["peakBrakingMps2"],
            "peakLateralMps2": 0.0 if best is None else best["peakLateralMps2"],
            "combinedPeakMps2": 0.0 if best is None else best["combinedPeakMps2"],
            "simTime": sim_time,
        }
