"""Phase 5: multi-object tracking.

A diagonal-covariance alpha-beta tracker with bounded acceleration estimates per track, with nearest-neighbour gating in
world coordinates. Track IDs are generated here; no simulator actor IDs are ever received. Tracks
need three associations before they are reported as confirmed, and are dropped after a configured
coasting interval. Everything is bounded by `max_tracks`.
"""
from __future__ import annotations

import math
import sys
from typing import Any, Dict, List, Mapping, Optional

from config.settings import Settings
from ai.geometry import Pose, clamp


class Track:
    def __init__(self, tid: str, x: float, y: float, vx: float, vy: float, sigma: float, t: float,
                 radial_velocity: float | None = None, radial_unit: tuple[float, float] | None = None,
                 radial_sigma: float = 1.5):
        self.id = tid
        self.x, self.y, self.vx, self.vy = x, y, vx, vy
        self.pxx = self.pyy = max(0.04, sigma * sigma)
        self.pxvx = self.pyvy = 0.0
        # A first LiDAR-only hit has no observed target velocity. Keep its velocity
        # covariance high so the second detection immediately initializes velocity
        # via the Kalman cross-covariance rather than lagging behind.
        # A radar radial measurement seeds the observed line-of-sight component,
        # while the tangential component remains intentionally uncertain.
        self.has_radial_velocity = radial_velocity is not None and radial_unit is not None
        if self.has_radial_velocity:
            ux, uy = radial_unit or (1.0, 0.0)
            self.vx, self.vy = float(radial_velocity) * ux, float(radial_velocity) * uy
            r_var = max(1.0, float(radial_sigma) ** 2)
            t_var = 400.0
            self.pvx = ux * ux * r_var + uy * uy * t_var
            self.pvy = uy * uy * r_var + ux * ux * t_var
        else:
            self.pvx = self.pvy = 400.0
        self.ax = self.ay = 0.0
        self.created = t
        self.updated = t
        self.hits = 1
        self.misses = 0
        self.sources: set[str] = set()
        self.object_class = "unknown"
        self.length_m = 4.6
        self.width_m = 1.9

    def predict(self, dt: float) -> None:
        if dt <= 0:
            return
        q = 2.5  # process acceleration variance (m^2/s^4)
        dt2 = dt * dt
        dt3 = dt2 * dt
        dt4 = dt2 * dt2
        self.x += self.vx * dt
        self.y += self.vy * dt
        self.pxx += 2.0 * self.pxvx * dt + self.pvx * dt2 + 0.25 * q * dt4
        self.pyy += 2.0 * self.pyvy * dt + self.pvy * dt2 + 0.25 * q * dt4
        self.pxvx += self.pvx * dt + 0.5 * q * dt3
        self.pyvy += self.pvy * dt + 0.5 * q * dt3
        self.pvx += q * dt2
        self.pvy += q * dt2
        self.misses += 1

    def update(self, det: Mapping[str, Any], t: float, dt: float) -> None:
        p = det.get("position")
        if not isinstance(p, Mapping):
            return
        zx, zy = p.get("x"), p.get("y")
        if not (isinstance(zx, (int, float)) and isinstance(zy, (int, float))):
            return
        innovation_x = float(zx) - self.x
        innovation_y = float(zy) - self.y
        old_vx, old_vy = self.vx, self.vy
        sigma = float(det.get("positionSigmaM") or 0.5)
        r = max(0.04, sigma * sigma)

        # 2x2 Kalman measurement update for X and Y [position, velocity].
        sx = max(1e-6, self.pxx + r)
        sy = max(1e-6, self.pyy + r)
        k_px, k_vx = self.pxx / sx, self.pxvx / sx
        k_py, k_vy = self.pyy / sy, self.pyvy / sy
        self.x += k_px * innovation_x
        self.y += k_py * innovation_y
        if dt > 1e-4:
            self.vx = clamp(self.vx + k_vx * innovation_x, -70.0, 70.0)
            self.vy = clamp(self.vy + k_vy * innovation_y, -70.0, 70.0)
        self.pxx = max(0.01, (1.0 - k_px) * self.pxx)
        self.pyy = max(0.01, (1.0 - k_py) * self.pyy)
        self.pvx = max(0.04, self.pvx - k_vx * self.pxvx)
        self.pvy = max(0.04, self.pvy - k_vy * self.pyvy)
        self.pxvx = (1.0 - k_px) * self.pxvx
        self.pyvy = (1.0 - k_py) * self.pyvy

        if dt > 1e-4:
            # Fuse radar's absolute radial-velocity component via Kalman update
            # projected onto the line-of-sight unit vector (ux, uy).
            radial_velocity = det.get("radialVelocityWorldMps")
            radial_unit = det.get("radialUnitWorld")
            if isinstance(radial_unit, Mapping) and isinstance(radial_velocity, (int, float)) and math.isfinite(float(radial_velocity)):
                ux, uy = radial_unit.get("x"), radial_unit.get("y")
                if isinstance(ux, (int, float)) and isinstance(uy, (int, float)) and math.isfinite(ux) and math.isfinite(uy):
                    norm = math.hypot(float(ux), float(uy))
                    if norm > 1e-6:
                        ux, uy = float(ux) / norm, float(uy) / norm
                        measured = clamp(float(radial_velocity), -70.0, 70.0)
                        current_radial = self.vx * ux + self.vy * uy
                        radial_sigma = det.get("radialVelocitySigmaMps", 1.5)
                        radial_sigma = max(0.5, float(radial_sigma)) if isinstance(radial_sigma, (int, float)) and math.isfinite(radial_sigma) else 1.5
                        sr = max(1e-6, ux * ux * self.pvx + uy * uy * self.pvy + radial_sigma * radial_sigma)
                        kr_vx = (ux * self.pvx) / sr
                        kr_vy = (uy * self.pvy) / sr
                        kr_px = (ux * self.pxvx) / sr
                        kr_py = (uy * self.pyvy) / sr
                        innov_r = measured - current_radial
                        self.vx = clamp(self.vx + kr_vx * innov_r, -70.0, 70.0)
                        self.vy = clamp(self.vy + kr_vy * innov_r, -70.0, 70.0)
                        self.x += kr_px * innov_r
                        self.y += kr_py * innov_r
                        self.pvx = max(0.04, self.pvx * (1.0 - ux * kr_vx))
                        self.pvy = max(0.04, self.pvy * (1.0 - uy * kr_vy))
                        self.pxvx *= (1.0 - ux * kr_vx)
                        self.pyvy *= (1.0 - uy * kr_vy)
                        self.has_radial_velocity = True
            # Only estimate acceleration once velocity has converged (hits >= 2 before
            # this update) so initial velocity acquisition does not create a +8 m/s^2 spike.
            if self.hits >= 2:
                raw_ax = clamp((self.vx - old_vx) / dt, -8.0, 8.0)
                raw_ay = clamp((self.vy - old_vy) / dt, -8.0, 8.0)
                accel_alpha = clamp(dt / (0.30 + dt), 0.08, 0.45)
                self.ax = clamp((1.0 - accel_alpha) * self.ax + accel_alpha * raw_ax, -8.0, 8.0)
                self.ay = clamp((1.0 - accel_alpha) * self.ay + accel_alpha * raw_ay, -8.0, 8.0)

        extent = det.get("extent") if isinstance(det.get("extent"), Mapping) else {}
        measured_length = extent.get("lengthM") if isinstance(extent, Mapping) else None
        measured_width = extent.get("widthM") if isinstance(extent, Mapping) else None
        if isinstance(measured_length, (int, float)) and math.isfinite(measured_length):
            target_l = clamp(float(measured_length), 3.2, 9.0)
            self.length_m = clamp(0.8 * self.length_m + 0.2 * target_l, 3.2, 9.0)
        if isinstance(measured_width, (int, float)) and math.isfinite(measured_width):
            target_w = clamp(float(measured_width), 1.6, 3.2)
            self.width_m = clamp(0.8 * self.width_m + 0.2 * target_w, 1.6, 3.2)
        self.updated = t
        self.hits += 1
        self.misses = 0
        for s in det.get("sources") or []:
            if isinstance(s, str):
                self.sources.add(s)
        if isinstance(det.get("objectClass"), str):
            self.object_class = det["objectClass"]

    # Noise deadbands. At 5 Hz a stationary obstacle measured with ~0.3-0.5 m position noise produces
    # apparent velocities of ~1 m/s and accelerations of ~2 m/s^2. If those are fed to the planner as
    # real motion, the predicted obstacle drifts toward/across the ego path, every candidate trajectory
    # overlaps the inflated footprint and the planner reports no_safe_trajectory.
    STATIONARY_SPEED_MPS = 2.5

    def output(self, now: float) -> dict:
        vx, vy, ax, ay = self.vx, self.vy, self.ax, self.ay
        if math.hypot(vx, vy) < self.STATIONARY_SPEED_MPS and self.hits >= 2:
            vx = vy = 0.0
            ax = ay = 0.0
        speed = math.hypot(vx, vy)
        state = "confirmed" if self.hits >= 3 and now - self.updated < 0.8 else "tentative" if self.hits < 3 else "coasting"
        return {
            "id": self.id,
            "state": state,
            "position": {"x": self.x, "y": self.y, "z": 0.0},
            "velocity": {"x": vx, "y": vy},
            "acceleration": {"x": ax, "y": ay},
            "speedMps": speed,
            "headingRad": math.atan2(vy, vx) if speed > 0.1 else 0.0,
            "ageS": max(0.0, now - self.created),
            "hits": self.hits,
            "misses": self.misses,
            "velocityInitialized": self.has_radial_velocity or self.hits >= 2,
            "confidence": clamp(0.35 + 0.05 * self.hits - 0.05 * self.misses, 0.05, 0.98),
            "positionSigmaM": math.sqrt(max(0.04, (self.pxx + self.pyy) / 2)),
            "velocitySigmaMps": math.sqrt(max(0.04, (self.pvx + self.pvy) / 2)),
            "accelerationSigmaMps2": clamp(0.6 + 0.5 * math.sqrt(max(0.04, (self.pvx + self.pvy) / 2)), 0.6, 2.0),
            "lengthM": self.length_m,
            "widthM": self.width_m,
            "sources": sorted(self.sources),
            "objectClass": self.object_class,
        }


class Tracker:
    def __init__(self, settings: Settings):
        self.settings = settings
        self.tracks: Dict[str, Track] = {}
        self._next = 1
        self.last_time: Optional[float] = None

    def reset(self) -> None:
        self.tracks.clear()
        self._next = 1
        self.last_time = None

    def update(self, detections: List[Mapping[str, Any]], sim_time: float) -> List[dict]:
        dt = 0.0 if self.last_time is None else clamp(sim_time - self.last_time, 0.0, 2.0)
        self.last_time = sim_time
        for tr in self.tracks.values():
            tr.predict(dt)

        # Keep aging tracks even when no detections arrive.
        stale = [tid for tid, tr in self.tracks.items() if sim_time - tr.updated > self.settings.track_coast_s]
        for tid in stale:
            del self.tracks[tid]
        new_ids: List[str] = []

        valid: List[Mapping[str, Any]] = []
        for det in detections:
            p = det.get("position")
            if (isinstance(p, Mapping)
                    and all(isinstance(p.get(k), (int, float)) and math.isfinite(float(p[k])) for k in ("x", "y"))):
                valid.append(det)

        # Build all gated detection/track pairs, then assign globally in ascending
        # normalized innovation cost. The old detection-order greedy loop could let
        # the first detection steal the best track and swap IDs in dense traffic.
        pairs: List[tuple[float, int, str]] = []
        for di, det in enumerate(valid):
            p = det["position"]
            zx, zy = float(p["x"]), float(p["y"])
            det_sigma = max(0.15, float(det.get("positionSigmaM") or 0.5))
            for tid, tr in self.tracks.items():
                sx2 = max(0.04, tr.pxx + det_sigma * det_sigma)
                sy2 = max(0.04, tr.pyy + det_sigma * det_sigma)
                dx, dy = tr.x - zx, tr.y - zy
                distance = math.hypot(dx, dy)
                dynamic_gate = min(15.0, max(self.settings.track_gate_m, 3.0 * math.sqrt(sx2 + sy2)))
                if distance <= dynamic_gate:
                    cost = (dx * dx / sx2) + (dy * dy / sy2)
                    radial = det.get("radialVelocityWorldMps")
                    unit = det.get("radialUnitWorld")
                    if isinstance(radial, (int, float)) and math.isfinite(float(radial)) and isinstance(unit, Mapping):
                        ux, uy = unit.get("x"), unit.get("y")
                        if isinstance(ux, (int, float)) and isinstance(uy, (int, float)):
                            norm = math.hypot(float(ux), float(uy))
                            if norm > 1e-6:
                                predicted_radial = tr.vx * float(ux) / norm + tr.vy * float(uy) / norm
                                sigma_r = max(1.0, float(det.get("radialVelocitySigmaMps") or 1.5))
                                cost += 0.12 * ((predicted_radial - float(radial)) / sigma_r) ** 2
                    pairs.append((cost, di, tid))

        assigned_detections: set[int] = set()
        assigned_tracks: set[str] = set()
        for _cost, di, tid in sorted(pairs, key=lambda item: (item[0], item[1], item[2])):
            if di in assigned_detections or tid in assigned_tracks:
                continue
            det = valid[di]
            self.tracks[tid].update(det, sim_time, dt)
            assigned_detections.add(di)
            assigned_tracks.add(tid)

        for di, det in enumerate(valid):
            if di in assigned_detections or len(self.tracks) >= self.settings.max_tracks:
                continue
            p = det["position"]
            radial = det.get("radialVelocityWorldMps")
            unit = det.get("radialUnitWorld")
            radial_valid = isinstance(radial, (int, float)) and math.isfinite(float(radial))
            unit_valid = (isinstance(unit, Mapping)
                          and isinstance(unit.get("x"), (int, float))
                          and isinstance(unit.get("y"), (int, float))
                          and math.isfinite(float(unit["x"])) and math.isfinite(float(unit["y"])))
            radial_unit = None
            if radial_valid and unit_valid:
                norm = math.hypot(float(unit["x"]), float(unit["y"]))
                if norm > 1e-6:
                    radial_unit = (float(unit["x"]) / norm, float(unit["y"]) / norm)
            tid = f"T{self._next}"
            self._next += 1
            radial_sigma = det.get("radialVelocitySigmaMps", 1.5)
            if not isinstance(radial_sigma, (int, float)) or not math.isfinite(float(radial_sigma)):
                radial_sigma = 1.5
            tr = Track(tid, float(p["x"]), float(p["y"]), 0.0, 0.0,
                       float(det.get("positionSigmaM") or 0.5), sim_time,
                       float(radial) if radial_valid and radial_unit is not None else None,
                       radial_unit, float(radial_sigma))
            extent = det.get("extent") if isinstance(det.get("extent"), Mapping) else {}
            measured_length = extent.get("lengthM") if isinstance(extent, Mapping) else None
            measured_width = extent.get("widthM") if isinstance(extent, Mapping) else None
            if isinstance(measured_length, (int, float)) and math.isfinite(measured_length):
                tr.length_m = clamp(max(3.2, float(measured_length)), 3.2, 9.0)
            if isinstance(measured_width, (int, float)) and math.isfinite(measured_width):
                tr.width_m = clamp(max(1.6, float(measured_width)), 1.6, 3.2)
            for source in det.get("sources") or []:
                if isinstance(source, str):
                    tr.sources.add(source)
            if isinstance(det.get("objectClass"), str):
                tr.object_class = det["objectClass"]
            self.tracks[tid] = tr
            new_ids.append(tid)

        outputs = [tr.output(sim_time) for tr in self.tracks.values()]
        outputs.sort(key=lambda t: (-t["confidence"], t["id"]))
        if getattr(self.settings, "ai_log_enabled", True) and (outputs or new_ids or stale):
            summary = ", ".join(
                f"{t['id']}({t['state']},h={t['hits']},m={t['misses']}) "
                f"pos=({t['position']['x']:.1f},{t['position']['y']:.1f}) "
                f"v=({t['velocity']['x']:.1f},{t['velocity']['y']:.1f}) "
                f"a=({t['acceleration']['x']:.1f},{t['acceleration']['y']:.1f}) "
                f"sig={t['positionSigmaM']:.2f}m"
                for t in outputs[:6]
            )
            events = ""
            if new_ids:
                events += f" +new={new_ids}"
            if stale:
                events += f" -expired={stale}"
            print(f"[ai.tracking] t={sim_time:.2f}s count={len(outputs)}{events}: [{summary}]", file=sys.stderr)
        return outputs
