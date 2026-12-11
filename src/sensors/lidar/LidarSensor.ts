/**
 * Virtual 3-D LiDAR (Phase 3).
 *
 * Each measurement is a real ray cast against the actual Three.js scene graph (GLB vehicles, procedural
 * obstacles, road, rails, ground). The nearest non-ego intersection is kept, so occlusion and empty space are
 * geometric facts rather than simulated labels. Points are returned in the LiDAR sensor frame.
 *
 * The ego visual root must have `userData.excludeFromSensors = true` (see raycast.excludeFromSensors).
 * No actor ID, position, velocity or scenario data is read.
 *
 * Cost: channels x horizontalSamples rays per scan. Defaults 16 x 256 = 4096 rays at 5 Hz. The point cloud is
 * transported as float32le [x, y, z, intensity] and is bounded by the ray count.
 */
import * as THREE from 'three';
import { BaseSensor, SENSOR_TYPE } from '../types.ts';
import type { Extrinsic, SensorCalibration, SensorContext, SensorSample } from '../types.ts';
import { DEG, poseOf, rotateByExtrinsic, vehicleDirectionToThree, vehicleToThree } from '../frames.ts';
import type { Pose2 } from '../frames.ts';
import { buildBroadPhase, castRay } from '../raycast.ts';
import type { RaycastCandidate } from '../raycast.ts';

export interface LidarConfig {
  id?: string;
  rateHz?: number;
  channels?: number;
  horizontalSamples?: number;
  hFovDeg?: number;
  vFovDeg?: number;
  maxRangeM?: number;
  nearM?: number;
  extrinsic?: Extrinsic;
}

export const DEFAULT_LIDAR_CONFIG: Readonly<Required<LidarConfig>> = Object.freeze({
  id: 'lidar0', rateHz: 5, channels: 16, horizontalSamples: 256,
  hFovDeg: 120, vFovDeg: 30, maxRangeM: 80, nearM: 0.15,
  extrinsic: Object.freeze({ x: 0.85, y: 0, z: 1.9, roll: 0, pitch: 0, yaw: 0 }),
});

export class LidarSensor extends BaseSensor {
  readonly config: Required<LidarConfig>;
  protected readonly calibration: SensorCalibration;
  private readonly raycaster = new THREE.Raycaster();
  private readonly origin = new THREE.Vector3();
  private readonly direction = new THREE.Vector3();
  private points = new Float32Array(0);
  private pointCount = 0;
  private pose: Pose2 | null = null;
  private hitsByObject = new Map<string, number>();
  private readonly broadPhase: RaycastCandidate[] = [];
  private readonly boundsBox = new THREE.Box3();

  constructor(config: LidarConfig = {}) {
    const c = { ...DEFAULT_LIDAR_CONFIG, ...config };
    super(c.id, SENSOR_TYPE.lidar, c.id, c.rateHz);
    if (!Number.isInteger(c.channels) || c.channels <= 0 || c.channels > 128) throw new RangeError('LiDAR channels must be an integer in 1..128.');
    if (!Number.isInteger(c.horizontalSamples) || c.horizontalSamples <= 0 || c.horizontalSamples > 4096) throw new RangeError('LiDAR horizontal samples must be an integer in 1..4096.');
    if (!(c.hFovDeg > 0 && c.hFovDeg <= 360) || !(c.vFovDeg > 0 && c.vFovDeg < 180)) throw new RangeError('LiDAR FOV is out of range.');
    if (!(c.maxRangeM > 0)) throw new RangeError('LiDAR max range must be positive.');
    this.config = c;
    this.calibration = {
      extrinsic: c.extrinsic,
      channels: c.channels, horizontalSamples: c.horizontalSamples,
      hFovDeg: c.hFovDeg, vFovDeg: c.vFovDeg, maxRangeM: c.maxRangeM,
      angularResolutionAzRad: (c.hFovDeg * DEG) / c.horizontalSamples,
      angularResolutionElRad: c.channels > 1 ? (c.vFovDeg * DEG) / (c.channels - 1) : 0,
      fields: ['x', 'y', 'z', 'intensity'],
      encoding: 'float32le',
    };
  }

  protected measure(ctx: SensorContext): SensorSample | null {
    const c = this.config;
    const pose = poseOf(ctx.ego);
    this.pose = pose;
    const origin = vehicleToThree({ x: c.extrinsic.x, y: c.extrinsic.y, z: c.extrinsic.z }, pose);
    this.origin.copy(origin);
    // Geometry-only broad phase (ego/hidden roots excluded). World transforms are updated by LiveScene
    // before sampling. Exact hit testing still happens against the original meshes via their BVH.
    buildBroadPhase(ctx.raycastRoots, this.broadPhase, this.boundsBox);
    const maxPoints = c.channels * c.horizontalSamples;
    if (this.points.length !== maxPoints * 4) this.points = new Float32Array(maxPoints * 4);
    let n = 0;
    this.hitsByObject.clear();

    const hStep = c.hFovDeg === 360 ? (2 * Math.PI) / c.horizontalSamples : (c.hFovDeg * DEG) / Math.max(1, c.horizontalSamples - 1);
    const hStart = c.hFovDeg === 360 ? -Math.PI : -(c.hFovDeg * DEG) / 2;
    const vStep = c.channels > 1 ? (c.vFovDeg * DEG) / (c.channels - 1) : 0;
    const vStart = c.channels > 1 ? -(c.vFovDeg * DEG) / 2 : 0;

    for (let ch = 0; ch < c.channels; ch++) {
      const el = vStart + ch * vStep;
      const ce = Math.cos(el), se = Math.sin(el);
      for (let i = 0; i < c.horizontalSamples; i++) {
        const az = hStart + i * hStep;
        // Direction in the sensor frame (x forward, y left, z up).
        const local = { x: ce * Math.cos(az), y: ce * Math.sin(az), z: se };
        const inVehicle = rotateByExtrinsic(local, c.extrinsic);
        vehicleDirectionToThree(inVehicle, pose.heading, this.direction);
        const hit = castRay(ctx.scene, this.origin, this.direction, c.maxRangeM, this.raycaster, c.nearM, ctx.raycastRoots, ctx.raycastRoots ? this.broadPhase : undefined);
        if (!hit) continue;
        const d = hit.distance;
        const o = n * 4;
        this.points[o] = local.x * d;
        this.points[o + 1] = local.y * d;
        this.points[o + 2] = local.z * d;
        this.points[o + 3] = 1;                       // geometric hit; no material reflectance is claimed
        n++;
        const key = hit.object.type + ':' + (hit.object.name || 'unnamed');
        this.hitsByObject.set(key, (this.hitsByObject.get(key) ?? 0) + 1);
      }
    }
    this.pointCount = n;
    const payload = new Uint8Array(this.points.buffer, 0, n * 4 * 4);
    return {
      data: {
        pointCount: n,
        fields: ['x', 'y', 'z', 'intensity'],
        encoding: 'float32le',
        channels: c.channels,
        horizontalSamples: c.horizontalSamples,
        hFovDeg: c.hFovDeg,
        vFovDeg: c.vFovDeg,
        maxRangeM: c.maxRangeM,
        nearM: c.nearM,
      },
      payload: payload.slice(),
      bin: { encoding: 'float32le', shape: [n, 4] },
    };
  }

  /** Latest point cloud in the LiDAR sensor frame, for visualisation only. Never mutated by the renderer. */
  get lastPoints(): Readonly<Float32Array> { return this.points.subarray(0, this.pointCount * 4); }
  get lastPose(): Pose2 | null { return this.pose; }
  get lastPointCount(): number { return this.pointCount; }
  /** Diagnostic counts of which scene objects were hit; object names are never included in packets. */
  hitSummary(): ReadonlyMap<string, number> { return this.hitsByObject; }

  protected resetState(): void { this.pointCount = 0; this.pose = null; this.hitsByObject.clear(); }
}
