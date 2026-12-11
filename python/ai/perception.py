"""Phase 4: perception from virtual-sensor measurements only.

LiDAR returns are decoded from the binary payload, filtered against the road plane, clustered in 2-D
without any object labels, and converted to world coordinates using the sensor's calibration and the
GNSS-estimated ego pose. Radar detections are converted from range/bearing with the same pose and
clustered by proximity. The two independent measurement sets are associated into fused detections.

The camera detector is OPTIONAL: it becomes ready only when ONNX Runtime, a numeric stack and explicit
model weights are available. Otherwise `status()` says exactly why it is unavailable and no camera
detections are emitted. Nothing is fabricated to make the pipeline look complete.
"""
from __future__ import annotations

import math
import os
import sys
import time
from typing import Any, Iterable, List, Mapping, Tuple

from config.settings import Settings
from ai.geometry import (Vec3, Pose, bearing_to_world, clamp, cluster_grid, closest_approach,
                         decode_float32_points, extrinsic_from, finite_number, sensor_to_vehicle,
                         vehicle_to_world, xyz)


class CameraDetector:
    """Optional ONNX camera detector. Unavailable by default; reports the exact reason."""

    def __init__(self, settings: Settings):
        self.settings = settings
        self.ready = False
        self.reason = ""
        self.session = None
        self.input_name = ""
        self.input_shape: Tuple[int, ...] = ()
        self.classes: List[str] = []
        self._np = None
        self._load()

    def _load(self) -> None:
        path = self.settings.camera_model_path
        if not path:
            self.reason = "no ONNX weights configured (COLLISION_RADAR_CAMERA_MODEL)"
            return
        if not os.path.isfile(path):
            self.reason = f"configured camera model does not exist: {path}"
            return
        try:
            import numpy as np  # type: ignore
            import onnxruntime as ort  # type: ignore
        except ImportError as e:
            self.reason = f"camera detector dependencies are not installed ({e.name}); install numpy and onnxruntime"
            return
        try:
            self.session = ort.InferenceSession(path, providers=["CPUExecutionProvider"])
            self.input_name = self.session.get_inputs()[0].name
            self.input_shape = tuple(self.session.get_inputs()[0].shape)
            self._np = np
            if self.settings.camera_labels_path and os.path.isfile(self.settings.camera_labels_path):
                with open(self.settings.camera_labels_path, "r", encoding="utf-8") as f:
                    self.classes = [line.strip() for line in f if line.strip()]
            self.ready = True
            self.reason = "ONNX detector loaded"
        except Exception as e:
            self.reason = f"could not load camera detector: {type(e).__name__}: {e}"
            self.session = None

    def status(self) -> dict:
        return {
            "ready": self.ready,
            "reason": self.reason,
            "model": self.settings.camera_model_path or None,
            "format": "ONNX RGB input; post-NMS [N,6], YOLOv5 [N,85], YOLOv8 [N,84] or [84,N]",
            "coordinateSpace": "image-normalized; no metric position without depth and camera calibration",
        }

    @staticmethod
    def _iou(a: Tuple[float, float, float, float], b: Tuple[float, float, float, float]) -> float:
        ix1, iy1 = max(a[0], b[0]), max(a[1], b[1])
        ix2, iy2 = min(a[2], b[2]), min(a[3], b[3])
        iw, ih = max(0.0, ix2 - ix1), max(0.0, iy2 - iy1)
        intersection = iw * ih
        area_a = max(0.0, a[2] - a[0]) * max(0.0, a[3] - a[1])
        area_b = max(0.0, b[2] - b[0]) * max(0.0, b[3] - b[1])
        union = area_a + area_b - intersection
        return intersection / union if union > 1e-9 else 0.0

    def _decode_output(self, raw: Any, input_width: int, input_height: int) -> List[dict]:
        """Decode common ONNX detector layouts into normalized image boxes.

        Supported layouts are post-NMS xyxy/conf/class, YOLOv5 cxcywh/objectness/
        class scores, and YOLOv8 cxcywh/class scores. This deliberately returns
        image-space boxes only; depth/calibration are required before metric fusion.
        """
        if hasattr(raw, "tolist"):
            raw = raw.tolist()
        if not isinstance(raw, (list, tuple)):
            return []
        while (isinstance(raw, (list, tuple)) and len(raw) == 1
               and isinstance(raw[0], (list, tuple)) and raw[0]
               and isinstance(raw[0][0], (list, tuple))):
            raw = raw[0]
        if not raw or not isinstance(raw[0], (list, tuple)):
            return []
        rows = [list(row) for row in raw if isinstance(row, (list, tuple))]
        if not rows:
            return []
        width = len(rows[0])
        if any(len(row) != width for row in rows):
            return []
        # YOLOv8 commonly exports [features, detections], e.g. [84, 8400].
        # A small leading feature axis is unambiguous for the supported formats.
        if len(rows) in (6, 7, 84, 85) and width != 6:
            rows = [list(column) for column in zip(*rows)]
            width = len(rows[0]) if rows else 0

        candidates: List[dict] = []
        for row in rows:
            try:
                values = [float(value) for value in row]
            except (TypeError, ValueError):
                continue
            if not all(math.isfinite(value) for value in values):
                continue
            if width == 6:
                x1, y1, x2, y2, confidence, class_value = values
                class_id = int(class_value)
            elif width >= 7:
                cx, cy, box_w, box_h = values[:4]
                # YOLOv5 uses objectness at index 4; YOLOv8 has class scores at 4+.
                yolo_v5_layout = (width >= 85 or
                                  (bool(self.classes) and width == 5 + len(self.classes)))
                if yolo_v5_layout:
                    objectness = clamp(values[4], 0.0, 1.0)
                    scores = values[5:]
                else:
                    objectness = 1.0
                    scores = values[4:]
                if not scores:
                    continue
                class_id = max(range(len(scores)), key=lambda index: scores[index])
                confidence = objectness * clamp(scores[class_id], 0.0, 1.0)
                x1, y1 = cx - box_w / 2.0, cy - box_h / 2.0
                x2, y2 = cx + box_w / 2.0, cy + box_h / 2.0
            else:
                continue
            if not math.isfinite(confidence) or confidence < self.settings.camera_confidence:
                continue
            if x2 <= x1 or y2 <= y1:
                continue
            # Some exports emit normalized coordinates; others emit model pixels.
            if max(abs(x1), abs(y1), abs(x2), abs(y2)) <= 2.0:
                x1, x2 = x1 * input_width, x2 * input_width
                y1, y2 = y1 * input_height, y2 * input_height
            x1 = clamp(x1 / max(1, input_width), 0.0, 1.0)
            x2 = clamp(x2 / max(1, input_width), 0.0, 1.0)
            y1 = clamp(y1 / max(1, input_height), 0.0, 1.0)
            y2 = clamp(y2 / max(1, input_height), 0.0, 1.0)
            if x2 <= x1 or y2 <= y1:
                continue
            label = self.classes[class_id] if 0 <= class_id < len(self.classes) else f"class_{class_id}"
            candidates.append({
                "box": (x1, y1, x2, y2), "confidence": float(confidence),
                "classId": class_id, "objectClass": label,
            })

        # Small class-aware NMS removes duplicate boxes from raw YOLO output.
        candidates.sort(key=lambda item: item["confidence"], reverse=True)
        kept: List[dict] = []
        for candidate in candidates:
            if any(candidate["classId"] == other["classId"]
                   and self._iou(candidate["box"], other["box"]) > 0.45 for other in kept):
                continue
            kept.append(candidate)
            if len(kept) >= 64:
                break
        return [{
            "id": f"C{index + 1}", "objectClass": item["objectClass"],
            "imageBox": [round(value, 5) for value in item["box"]],
            "confidence": round(item["confidence"], 5),
            "sources": ["camera"], "frame": "camera_optical", "position": None,
        } for index, item in enumerate(kept)]

    def process(self, data: Mapping[str, Any], payload: bytes) -> List[dict]:
        if not self.ready or self._np is None:
            return []
        width, height = data.get("width"), data.get("height")
        if not (isinstance(width, int) and isinstance(height, int) and width > 0 and height > 0):
            return []
        if len(payload) != width * height * 3:
            return []
        np = self._np
        src = np.frombuffer(payload, dtype=np.uint8).reshape(height, width, 3)
        # Support both NCHW and NHWC exports. Dynamic spatial dimensions fall back to 640.
        nchw = not (len(self.input_shape) > 3 and self.input_shape[-1] == 3)
        if nchw:
            mh = int(self.input_shape[2]) if len(self.input_shape) > 3 and isinstance(self.input_shape[2], int) else 640
            mw = int(self.input_shape[3]) if len(self.input_shape) > 3 and isinstance(self.input_shape[3], int) else 640
        else:
            mh = int(self.input_shape[1]) if isinstance(self.input_shape[1], int) else 640
            mw = int(self.input_shape[2]) if isinstance(self.input_shape[2], int) else 640
        ys = (np.arange(mh, dtype=np.float32) * (height / mh)).astype(np.int32)
        xs = (np.arange(mw, dtype=np.float32) * (width / mw)).astype(np.int32)
        resized = src[ys[:, None], xs[None, :]].astype(np.float32) / 255.0
        if nchw:
            tensor = np.ascontiguousarray(resized.transpose(2, 0, 1))[None, ...]
        else:
            tensor = np.ascontiguousarray(resized)[None, ...]
        raw = self.session.run(None, {self.input_name: tensor})[0]
        return self._decode_output(raw, mw, mh)


class Perception:
    def __init__(self, settings: Settings):
        self.settings = settings
        self.camera = CameraDetector(settings)
        self.last_counts = {"lidarClusters": 0, "radarGroups": 0, "cameraDetections": 0, "fused": 0}

    # ---- LiDAR ---------------------------------------------------------------------------
    def lidar_detections(self, data: Mapping[str, Any], payload: bytes, ego: Pose,
                         bin_meta: Mapping[str, Any] | None = None) -> List[dict]:
        ext = extrinsic_from(data.get("calibration"))
        shape = bin_meta.get("shape") if isinstance(bin_meta, Mapping) else None
        points = decode_float32_points(payload, shape)
        # Ground/road rejection uses only the measured height in the vehicle frame.
        kept = [p for p in points if sensor_to_vehicle(p, ext)[2] > self.settings.lidar_ground_z_m]
        clusters = cluster_grid(kept, self.settings.cluster_cell_m)
        out: List[dict] = []
        for idx, group in enumerate(clusters[: self.settings.max_detections]):
            if len(group) < self.settings.min_cluster_points:
                continue
            cx = sum(p[0] for p in group) / len(group)
            cy = sum(p[1] for p in group) / len(group)
            cz = sum(p[2] for p in group) / len(group)
            vp = sensor_to_vehicle((cx, cy, cz), ext)
            wp = vehicle_to_world(vp, ego)
            xs = [p[0] for p in group]
            ys = [p[1] for p in group]
            zs = [p[2] for p in group]
            # Extents are approximate sensor-frame spans, not claimed object dimensions.
            extent = {"lengthM": max(xs) - min(xs), "widthM": max(ys) - min(ys), "heightM": max(zs) - min(zs)}
            rng = math.hypot(cx, cy)
            out.append({
                "id": f"L{idx + 1}", "objectClass": "unknown",
                "position": {"x": wp[0], "y": wp[1], "z": wp[2]},
                "extent": extent, "confidence": min(0.95, 0.35 + 0.02 * len(group)),
                "sources": ["lidar"], "pointCount": len(group),
                "rangeM": rng, "bearingRad": math.atan2(cy, cx),
                "positionSigmaM": 0.20 + 0.015 * rng, "rangeRateMps": None,
            })
        self.last_counts["lidarClusters"] = len(out)
        return out

    # ---- Radar ---------------------------------------------------------------------------
    def radar_detections(self, data: Mapping[str, Any], ego: Pose,
                         ego_velocity: Tuple[float, float] = (0.0, 0.0)) -> List[dict]:
        ext = extrinsic_from(data.get("calibration"))
        raw = data.get("detections")
        if not isinstance(raw, list):
            self.last_counts["radarGroups"] = 0
            return []
        points: List[Tuple[Vec3, Mapping[str, Any]]] = []
        for d in raw:
            if not isinstance(d, Mapping):
                continue
            rng, bearing, elevation = d.get("rangeM"), d.get("bearingRad"), d.get("elevationRad")
            if not (finite_number(rng) and finite_number(bearing) and finite_number(elevation)):
                continue
            ce = math.cos(float(elevation))
            local = (ce * math.cos(float(bearing)) * float(rng), ce * math.sin(float(bearing)) * float(rng),
                     math.sin(float(elevation)) * float(rng))
            points.append((local, d))
        # Greedy proximity grouping in the sensor frame. Radar gives no shape information.
        groups: List[List[Tuple[Vec3, Mapping[str, Any]]]] = []
        for item in sorted(points, key=lambda p: p[0][0]):
            hit = None
            for g in groups:
                gcx = sum(p[0][0] for p in g) / len(g)
                gcy = sum(p[0][1] for p in g) / len(g)
                if math.hypot(item[0][0] - gcx, item[0][1] - gcy) <= 2.0:
                    hit = g
                    break
            if hit:
                hit.append(item)
            else:
                groups.append([item])
        out: List[dict] = []
        for idx, g in enumerate(groups[: self.settings.max_detections]):
            cx = sum(p[0][0] for p in g) / len(g)
            cy = sum(p[0][1] for p in g) / len(g)
            cz = sum(p[0][2] for p in g) / len(g)
            wp = vehicle_to_world(sensor_to_vehicle((cx, cy, cz), ext), ego)
            rates = [float(d["rangeRateMps"]) for _p, d in g if finite_number(d.get("rangeRateMps"))]
            rate = sum(rates) / len(rates) if rates else None
            rng = math.hypot(cx, cy)
            bearing = math.atan2(cy, cx)
            # Radar range-rate is relative radial velocity (positive = receding).
            # Add the measured ego velocity projected on the line of sight to obtain
            # the target's absolute radial component in world coordinates. The
            # unobserved tangential component is deliberately left to the tracker.
            world_bearing = ego[2] + ext["yaw"] + bearing
            ux, uy = math.cos(world_bearing), math.sin(world_bearing)
            radial_world = None
            if rate is not None:
                radial_world = (float(ego_velocity[0]) * ux + float(ego_velocity[1]) * uy) + rate
            out.append({
                "id": f"R{idx + 1}", "objectClass": "unknown",
                "position": {"x": wp[0], "y": wp[1], "z": wp[2]},
                "confidence": min(0.8, 0.3 + 0.05 * len(g)), "sources": ["radar"],
                "rangeM": rng, "bearingRad": bearing,
                "positionSigmaM": max(0.3, 0.02 * rng), "rangeRateMps": rate,
                "radialVelocityWorldMps": radial_world,
                "radialUnitWorld": {"x": ux, "y": uy} if radial_world is not None else None,
                "radialVelocitySigmaMps": 1.5 if radial_world is not None else None,
            })
        self.last_counts["radarGroups"] = len(out)
        return out

    # ---- Fusion ---------------------------------------------------------------------------
    def fuse(self, lidar: List[dict], radar: List[dict]) -> List[dict]:
        # Global minimum-distance 1-to-1 matching prevents an earlier LiDAR cluster
        # from stealing a radar detection that is closer to a neighbouring cluster.
        pairs: List[Tuple[float, int, int]] = []
        for li, ld in enumerate(lidar):
            lp = ld["position"]
            for ri, rd in enumerate(radar):
                rp = rd["position"]
                d = math.hypot(lp["x"] - rp["x"], lp["y"] - rp["y"])
                if d <= self.settings.fusion_gate_m:
                    pairs.append((d, li, ri))
        pairs.sort(key=lambda item: (item[0], item[1], item[2]))

        matched_radar: dict[int, int] = {}
        used_radar: set[int] = set()
        for _d, li, ri in pairs:
            if li in matched_radar or ri in used_radar:
                continue
            matched_radar[li] = ri
            used_radar.add(ri)

        fused: List[dict] = []
        for li, ld in enumerate(lidar):
            merged = dict(ld)
            ri = matched_radar.get(li)
            if ri is not None:
                rd = radar[ri]
                merged["rangeRateMps"] = rd.get("rangeRateMps")
                merged["radialVelocityWorldMps"] = rd.get("radialVelocityWorldMps")
                merged["radialUnitWorld"] = rd.get("radialUnitWorld")
                merged["radialVelocitySigmaMps"] = rd.get("radialVelocitySigmaMps")
                merged["sources"] = ["lidar", "radar"]
                merged["confidence"] = min(0.98, ld["confidence"] + 0.15)
                merged["positionSigmaM"] = min(ld["positionSigmaM"], rd["positionSigmaM"])
            fused.append(merged)
        for ri, rd in enumerate(radar):
            if ri not in used_radar:
                d = dict(rd)
                d["confidence"] *= 0.8   # unmatched radar is less certain without geometric shape
                fused.append(d)
        fused.sort(key=lambda d: d["rangeM"])
        fused = fused[: self.settings.max_detections]
        for i, d in enumerate(fused):
            d["id"] = f"D{i + 1}"
        self.last_counts["fused"] = len(fused)
        return fused

    def run(self, lidar_data: Mapping[str, Any] | None, lidar_payload: bytes | None,
            radar_data: Mapping[str, Any] | None, camera_data: Mapping[str, Any] | None,
            camera_payload: bytes | None, ego: Pose,
            lidar_bin: Mapping[str, Any] | None = None,
            ego_velocity: Tuple[float, float] = (0.0, 0.0)) -> Tuple[List[dict], List[dict]]:
        ld = self.lidar_detections(lidar_data, lidar_payload, ego, lidar_bin) if lidar_data is not None and lidar_payload is not None else []
        rd = self.radar_detections(radar_data, ego, ego_velocity) if radar_data is not None else []
        cd = self.camera.process(camera_data, camera_payload) if camera_data is not None and camera_payload is not None else []
        self.last_counts["cameraDetections"] = len(cd)
        fused = self.fuse(ld, rd)
        if getattr(self.settings, "ai_log_enabled", True):
            summary = ", ".join(
                f"{d['id']}({'+'.join(d.get('sources') or [])})@({d['position']['x']:.1f},{d['position']['y']:.1f}) "
                f"rng={d.get('rangeM', 0.0):.1f}m"
                + (f" rr={d['rangeRateMps']:.1f}m/s" if d.get("rangeRateMps") is not None else "")
                for d in fused[:6]
            )
            print(
                f"[ai.perception] lidar={len(ld)} radar={len(rd)} cam={len(cd)} fused={len(fused)}"
                + (f": [{summary}]" if summary else ""),
                file=sys.stderr,
            )
        return fused, cd
