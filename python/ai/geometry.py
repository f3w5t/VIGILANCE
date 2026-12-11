"""Geometry helpers shared by the AI pipeline. Pure, standard-library-only, SI units.

Frames (mirror of src/sensors/frames.ts; see docs/PHASE3.md):
  world   x forward/east, y left/north, z up; origin = simulator origin.
  vehicle x forward, y left, z up; origin = ego rear-axle centre.
  sensor  x forward, y left, z up; pose relative to vehicle given by calibration.extrinsic.
"""
from __future__ import annotations

import math
import struct
from typing import Any, Iterable, List, Mapping, Sequence, Tuple

Vec3 = Tuple[float, float, float]
Pose = Tuple[float, float, float]  # x, y, heading (rad)


def clamp(v: float, lo: float, hi: float) -> float:
    return hi if v > hi else lo if v < lo else v


def finite_number(v: Any) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def xyz(v: Any) -> Vec3 | None:
    if not isinstance(v, Mapping):
        return None
    x, y, z = v.get("x"), v.get("y"), v.get("z")
    if not (finite_number(x) and finite_number(y) and finite_number(z)):
        return None
    return float(x), float(y), float(z)


def extrinsic_from(data: Any) -> dict:
    e = data.get("extrinsic") if isinstance(data, Mapping) else None
    if not isinstance(e, Mapping):
        return {"x": 0.0, "y": 0.0, "z": 0.0, "roll": 0.0, "pitch": 0.0, "yaw": 0.0}
    keys = ("x", "y", "z", "roll", "pitch", "yaw")
    return {k: (float(e[k]) if finite_number(e.get(k)) else 0.0) for k in keys}


def rotate_xyz(p: Vec3, roll: float, pitch: float, yaw: float) -> Vec3:
    """Rz(yaw) * Ry(pitch) * Rx(roll) * p, matching the TypeScript calibration convention."""
    x, y, z = p
    cr, sr = math.cos(roll), math.sin(roll)
    y1, z1 = cr * y - sr * z, sr * y + cr * z
    cp, sp = math.cos(pitch), math.sin(pitch)
    x2, z2 = cp * x + sp * z1, -sp * x + cp * z1
    cy, sy = math.cos(yaw), math.sin(yaw)
    return cy * x2 - sy * y1, sy * x2 + cy * y1, z2


def sensor_to_vehicle(p: Vec3, ext: Mapping[str, float]) -> Vec3:
    r = rotate_xyz(p, ext["roll"], ext["pitch"], ext["yaw"])
    return r[0] + ext["x"], r[1] + ext["y"], r[2] + ext["z"]


def vehicle_to_world(p: Vec3, pose: Pose) -> Vec3:
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return pose[0] + c * p[0] - s * p[1], pose[1] + s * p[0] + c * p[1], p[2]


def world_to_vehicle(p: Vec3, pose: Pose) -> Vec3:
    dx, dy = p[0] - pose[0], p[1] - pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return c * dx + s * dy, -s * dx + c * dy, p[2]


def camera_to_vehicle(p: Vec3, ext: Mapping[str, float]) -> Vec3:
    """OpenCV optical (x right, y down, z forward) -> vehicle, then apply the camera extrinsic."""
    return sensor_to_vehicle((p[2], -p[0], -p[1]), ext)


def bearing_to_world(bearing_rad: float, heading: float) -> float:
    return heading + bearing_rad


def decode_float32_points(payload: bytes, shape: Sequence[int] | None = None) -> List[Vec3]:
    """Decode float32le [x,y,z,intensity] records. Never trusts shape beyond a sanity bound."""
    if len(payload) % 16:
        raise ValueError("LiDAR payload length is not a multiple of 16 bytes (4 float32 fields).")
    n = len(payload) // 16
    if shape and len(shape) == 2 and shape[1] == 4 and 0 <= shape[0] <= n:
        n = int(shape[0])
    out: List[Vec3] = []
    for i in range(n):
        x, y, z, _intensity = struct.unpack_from("<4f", payload, i * 16)
        if finite_number(x) and finite_number(y) and finite_number(z):
            out.append((x, y, z))
    return out


def cluster_grid(points: Iterable[Vec3], cell_m: float) -> List[List[Vec3]]:
    """2-D 8-connected grid clustering. Returns one list of points per cluster, largest first.

    This is an unsupervised geometric clustering of measured points. It does not use actor geometry,
    labels, IDs or any simulator data. Bounded by the measured point count.
    """
    buckets: dict[tuple[int, int], List[int]] = {}
    cells: List[tuple[int, int]] = []
    for i, (x, y, _z) in enumerate(points):
        key = (math.floor(x / cell_m), math.floor(y / cell_m))
        if key not in buckets:
            buckets[key] = []
            cells.append(key)
        buckets[key].append(i)
    parent = list(range(len(cells)))

    def find(a: int) -> int:
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    def union(a: int, b: int) -> None:
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[rb] = ra

    index = {key: i for i, key in enumerate(cells)}
    for i, key in enumerate(cells):
        cx, cy = key
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                other = index.get((cx + dx, cy + dy))
                if other is not None:
                    union(i, other)
    groups: dict[int, List[Vec3]] = {}
    for key in cells:
        groups.setdefault(find(index[key]), []).extend(points[i] for i in buckets[key])
    return sorted(groups.values(), key=len, reverse=True)


def closest_approach(p_rel: Tuple[float, float], v_rel: Tuple[float, float], horizon_s: float) -> Tuple[float, float]:
    """Return (time of closest approach, distance) for relative position/velocity, clamped to horizon."""
    rx, ry = p_rel
    vx, vy = v_rel
    vv = vx * vx + vy * vy
    t = clamp(-(rx * vx + ry * vy) / vv, 0.0, horizon_s) if vv > 1e-9 else 0.0
    return t, math.hypot(rx + vx * t, ry + vy * t)


def propagate_axis(p0: float, v0: float, a: float, t: float) -> Tuple[float, float]:
    """Propagate 1-D position and velocity over `t` seconds, clamping at rest when braking.

    Vehicles decelerating to zero velocity stop rather than spontaneously reversing.
    """
    if t <= 0.0:
        return p0, v0
    if v0 * a < 0.0 and abs(a) > 1e-4:
        t_stop = -v0 / a
        if t >= t_stop:
            return p0 + v0 * t_stop + 0.5 * a * t_stop * t_stop, 0.0
    return p0 + v0 * t + 0.5 * a * t * t, v0 + a * t
