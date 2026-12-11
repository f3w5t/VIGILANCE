/**
 * Coordinate-frame maths shared by every virtual sensor (Phase 3). Pure functions, SI units.
 *
 * Conventions (docs/PHASE3.md):
 *   vehicle: x forward, y left, z up (engine/live.ts convention).
 *   three:   x = x_vehicle, y = up, z = -y_vehicle.
 *   sensor:  same handedness as vehicle; extrinsic rotation is Rz(yaw) * Ry(pitch) * Rx(roll).
 *
 * The rendering layer maps one physics metre to one Three.js unit. Nothing here reads actor state.
 */
import * as THREE from 'three';
import type { LiveEgo } from '../engine/live.ts';
import type { Extrinsic, Vec3 } from './types.ts';

export interface Pose2 { x: number; y: number; heading: number }

export const DEG = Math.PI / 180;

export function wrapAngle(a: number): number {
  return Math.atan2(Math.sin(a), Math.cos(a));
}

/** Rotate a vehicle-frame vector by an extrinsic rotation (roll about x, pitch about y, yaw about z). */
export function rotateByExtrinsic(v: Vec3, e: Extrinsic): Vec3 {
  const cr = Math.cos(e.roll), sr = Math.sin(e.roll);
  const cp = Math.cos(e.pitch), sp = Math.sin(e.pitch);
  const cy = Math.cos(e.yaw), sy = Math.sin(e.yaw);
  // Rx
  const x1 = v.x, y1 = v.y * cr - v.z * sr, z1 = v.y * sr + v.z * cr;
  // Ry
  const x2 = x1 * cp + z1 * sp, y2 = y1, z2 = -x1 * sp + z1 * cp;
  // Rz
  return { x: x2 * cy - y2 * sy, y: x2 * sy + y2 * cy, z: z2 };
}

export function rotateByExtrinsicInverse(v: Vec3, e: Extrinsic): Vec3 {
  const cr = Math.cos(-e.roll), sr = Math.sin(-e.roll);
  const cp = Math.cos(-e.pitch), sp = Math.sin(-e.pitch);
  const cy = Math.cos(-e.yaw), sy = Math.sin(-e.yaw);
  const x1 = v.x * cy - v.y * sy, y1 = v.x * sy + v.y * cy, z1 = v.z;
  const x2 = x1 * cp + z1 * sp, y2 = y1, z2 = -x1 * sp + z1 * cp;
  return { x: x2, y: y2 * cr - z2 * sr, z: y2 * sr + z2 * cr };
}

/** Sensor-frame point -> vehicle-frame point. */
export function sensorToVehicle(p: Vec3, e: Extrinsic): Vec3 {
  const r = rotateByExtrinsic(p, e);
  return { x: r.x + e.x, y: r.y + e.y, z: r.z + e.z };
}

/** Vehicle-frame point -> sensor-frame point. */
export function vehicleToSensor(p: Vec3, e: Extrinsic): Vec3 {
  const r = rotateByExtrinsicInverse({ x: p.x - e.x, y: p.y - e.y, z: p.z - e.z }, e);
  return r;
}

/** Vehicle-frame point -> physics world point. */
export function vehicleToWorld(p: Vec3, pose: Pose2): Vec3 {
  const c = Math.cos(pose.heading), s = Math.sin(pose.heading);
  return { x: pose.x + p.x * c - p.y * s, y: pose.y + p.x * s + p.y * c, z: p.z };
}

/** Physics world point -> vehicle-frame point. */
export function worldToVehicle(p: Vec3, pose: Pose2): Vec3 {
  const c = Math.cos(pose.heading), s = Math.sin(pose.heading);
  const dx = p.x - pose.x, dy = p.y - pose.y;
  return { x: dx * c + dy * s, y: -dx * s + dy * c, z: p.z };
}

/** Vehicle-frame point -> Three.js world position (x, up, -y). */
export function vehicleToThree(p: Vec3, pose: Pose2): THREE.Vector3 {
  const w = vehicleToWorld(p, pose);
  return new THREE.Vector3(w.x, w.z, -w.y);
}

/** Physics world point -> Three.js world position. */
export function physicsToThree(x: number, y: number, z: number): THREE.Vector3 {
  return new THREE.Vector3(x, z, -y);
}

/**
 * Stable world-space up direction for a top-down camera. The camera looks
 * vertically downward, so its default +Y up vector is parallel to the view
 * direction and becomes singular. Use the ego's horizontal forward vector.
 */
export function topDownCameraUp(heading: number, out = new THREE.Vector3()): THREE.Vector3 {
  return out.set(Math.cos(heading), 0, -Math.sin(heading)).normalize();
}

/**
 * Unit direction in the vehicle frame -> unit direction in Three.js world coordinates, including heading.
 * Used to aim LiDAR/radar rays at the real scene.
 */
export function vehicleDirectionToThree(dir: Vec3, heading: number, out = new THREE.Vector3()): THREE.Vector3 {
  const c = Math.cos(heading), s = Math.sin(heading);
  const x = dir.x * c - dir.y * s;
  const y = dir.x * s + dir.y * c;
  const len = Math.hypot(x, y, dir.z) || 1;
  return out.set(x / len, dir.z / len, -y / len);
}

export function poseOf(ego: LiveEgo): Pose2 { return { x: ego.x, y: ego.y, heading: ego.heading }; }

/** Camera intrinsics for a pinhole camera, OpenCV convention. */
export interface CameraIntrinsics { width: number; height: number; fx: number; fy: number; cx: number; cy: number; hfovDeg: number; vfovDeg: number }
export function pinholeIntrinsics(width: number, height: number, hfovDeg: number): CameraIntrinsics {
  if (!Number.isInteger(width) || !Number.isInteger(height) || width <= 0 || height <= 0) throw new RangeError('Camera resolution must be positive integers.');
  if (!Number.isFinite(hfovDeg) || hfovDeg <= 0 || hfovDeg >= 180) throw new RangeError('Camera horizontal FOV must be in (0, 180) degrees.');
  const hfov = hfovDeg * DEG;
  const fx = (width / 2) / Math.tan(hfov / 2);
  const fy = fx;                                  // square pixels
  const vfov = 2 * Math.atan((height / 2) / fy);
  return { width, height, fx, fy, cx: width / 2, cy: height / 2, hfovDeg, vfovDeg: vfov / DEG };
}

/**
 * Three.js camera orientation for a forward-facing sensor mounted on the ego.
 * Three cameras look down local -Z with +Y up, so yaw = heading - 90 degrees puts optical +Z along vehicle +X.
 * Optional pitch (positive = up) is applied in the camera's local frame.
 */
export function cameraYawForHeading(heading: number): number { return heading - Math.PI / 2; }

export function eulerFromExtrinsic(e: Extrinsic): { yaw: number; pitch: number; roll: number } {
  return { yaw: e.yaw, pitch: e.pitch, roll: e.roll };
}
