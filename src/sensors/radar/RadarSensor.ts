/**
 * Simplified virtual automotive radar (Phase 3).
 *
 * A horizontal fan of real scene ray casts. One detection per azimuth beam (nearest of the configured
 * elevation beams). Range and bearing are geometric measurements. Closing speed is estimated from the change
 * of measured range between consecutive scans divided by the simulation-time interval — it is NOT copied from
 * any actor velocity. For a static object this correctly reports the ego's own closing motion, exactly as a
 * real radar measures relative radial velocity.
 *
 * Association across scans is by beam index and a range gate; the limitations are documented in
 * docs/PHASE3.md. No object IDs, actor positions or velocities are read or transmitted.
 */
import * as THREE from 'three';
import { BaseSensor, SENSOR_TYPE } from '../types.ts';
import type { Extrinsic, SensorCalibration, SensorContext, SensorSample } from '../types.ts';
import { DEG, poseOf, rotateByExtrinsic, vehicleDirectionToThree, vehicleToThree } from '../frames.ts';
import type { Pose2 } from '../frames.ts';
import { buildBroadPhase, castRay } from '../raycast.ts';
import type { RaycastCandidate } from '../raycast.ts';

export interface RadarConfig {
  id?: string;
  rateHz?: number;
  azimuthSamples?: number;
  hFovDeg?: number;
  elevationsDeg?: number[];
  maxRangeM?: number;
  nearM?: number;
  extrinsic?: Extrinsic;
}

export const DEFAULT_RADAR_CONFIG: Readonly<Required<RadarConfig>> = Object.freeze({
  id: 'radar0', rateHz: 10, azimuthSamples: 128, hFovDeg: 360, elevationsDeg: Object.freeze([-1, 0, 2]) as unknown as number[],
  maxRangeM: 120, nearM: 0.2,
  extrinsic: Object.freeze({ x: 1.0, y: 0, z: 0.65, roll: 0, pitch: 0, yaw: 0 }),
});

export interface RadarDetection {
  rangeM: number;
  bearingRad: number;
  elevationRad: number;
  heightM: number;
  rangeRateMps: number | null;
  closingSpeedMps: number | null;
  rangeSigmaM: number;
  bearingSigmaRad: number;
  beamIndex: number;
}

interface PreviousDetection { bearingRad: number; rangeM: number; beamIndex: number }

export class RadarSensor extends BaseSensor {
  readonly config: Required<RadarConfig>;
  protected readonly calibration: SensorCalibration;
  private readonly raycaster = new THREE.Raycaster();
  private readonly origin = new THREE.Vector3();
  private readonly direction = new THREE.Vector3();
  private previous: { simTime: number; detections: PreviousDetection[] } | null = null;
  private detections: RadarDetection[] = [];
  private pose: Pose2 | null = null;
  private readonly broadPhase: RaycastCandidate[] = [];
  private readonly boundsBox = new THREE.Box3();

  constructor(config: RadarConfig = {}) {
    const c = { ...DEFAULT_RADAR_CONFIG, ...config, elevationsDeg: [...(config.elevationsDeg ?? DEFAULT_RADAR_CONFIG.elevationsDeg)] };
    super(c.id, SENSOR_TYPE.radar, c.id, c.rateHz);
    if (!Number.isInteger(c.azimuthSamples) || c.azimuthSamples <= 0 || c.azimuthSamples > 1024) throw new RangeError('Radar azimuth samples must be an integer in 1..1024.');
    if (!(c.hFovDeg > 0 && c.hFovDeg <= 360)) throw new RangeError('Radar horizontal FOV must be in (0, 360].');
    if (!c.elevationsDeg.length || c.elevationsDeg.some((e) => !Number.isFinite(e) || Math.abs(e) > 45)) throw new RangeError('Radar elevations must be finite angles within +-45 degrees.');
    if (!(c.maxRangeM > 0)) throw new RangeError('Radar max range must be positive.');
    this.config = c;
    this.calibration = {
      extrinsic: c.extrinsic, azimuthSamples: c.azimuthSamples, hFovDeg: c.hFovDeg,
      elevationsDeg: c.elevationsDeg, maxRangeM: c.maxRangeM,
      angularResolutionRad: (c.hFovDeg * DEG) / c.azimuthSamples,
      measurement: 'range + bearing from scene ray hits; closing speed from consecutive range differences',
      limitations: 'No Doppler, no multi-path, no RCS, no weather; association is beam-index + range gate.',
    };
  }

  protected measure(ctx: SensorContext): SensorSample | null {
    const c = this.config;
    const pose = poseOf(ctx.ego);
    this.pose = pose;
    const origin = vehicleToThree({ x: c.extrinsic.x, y: c.extrinsic.y, z: c.extrinsic.z }, pose);
    this.origin.copy(origin);
    buildBroadPhase(ctx.raycastRoots, this.broadPhase, this.boundsBox);
    const hStep = (c.hFovDeg * DEG) / c.azimuthSamples;
    const hStart = -(c.hFovDeg * DEG) / 2 + hStep / 2;
    const detections: RadarDetection[] = [];
    const prev = this.previous;
    const dt = prev ? ctx.simTime - prev.simTime : 0;
    const usedPrevious = new Set<number>();
    const validAssociationInterval = dt >= 0.03 && dt <= 0.5;

    for (let i = 0; i < c.azimuthSamples; i++) {
      const az = hStart + i * hStep;
      let best: { distance: number; elevation: number; local: { x: number; y: number; z: number } } | null = null;
      for (const elDeg of c.elevationsDeg) {
        const el = elDeg * DEG;
        const ce = Math.cos(el);
        const local = { x: ce * Math.cos(az), y: ce * Math.sin(az), z: Math.sin(el) };
        const inVehicle = rotateByExtrinsic(local, c.extrinsic);
        vehicleDirectionToThree(inVehicle, pose.heading, this.direction);
        const hit = castRay(ctx.scene, this.origin, this.direction, c.maxRangeM, this.raycaster, c.nearM, ctx.raycastRoots, ctx.raycastRoots ? this.broadPhase : undefined);
        if (hit && (!best || hit.distance < best.distance)) best = { distance: hit.distance, elevation: el, local };
      }
      if (!best) continue;
      const rangeM = best.distance;
      let rangeRateMps: number | null = null;
      if (prev && validAssociationInterval) {
        let match: PreviousDetection | null = null, matchIndex = -1, bestD = Infinity;
        const beamGate = 1;
        const rangeGate = Math.max(1.5, 0.08 * rangeM);
        for (let j = 0; j < prev.detections.length; j++) {
          if (usedPrevious.has(j)) continue;
          const p = prev.detections[j];
          if (Math.abs(p.beamIndex - i) > beamGate) continue;
          const dAng = Math.abs(Math.atan2(Math.sin(p.bearingRad - az), Math.cos(p.bearingRad - az)));
          const dRange = Math.abs(p.rangeM - rangeM);
          if (dAng <= hStep * (beamGate + 0.25) && dRange <= rangeGate) {
            const score = dAng / Math.max(hStep, 1e-6) + dRange / Math.max(1, rangeM);
            if (score < bestD) { bestD = score; match = p; matchIndex = j; }
          }
        }
        if (match && matchIndex >= 0) {
          usedPrevious.add(matchIndex);
          rangeRateMps = (rangeM - match.rangeM) / dt;   // positive = receding
        }
      }
      const sigmaRange = 0.08 + 0.01 * rangeM;                     // engineering model, documented as such
      const sigmaBearing = Math.max(hStep / 2, 0.5 * DEG);
      detections.push({
        rangeM,
        bearingRad: az,
        elevationRad: best.elevation,
        heightM: best.local.z * rangeM,
        rangeRateMps,
        closingSpeedMps: rangeRateMps === null ? null : -rangeRateMps,
        rangeSigmaM: sigmaRange,
        bearingSigmaRad: sigmaBearing,
        beamIndex: i,
      });
    }
    this.previous = { simTime: ctx.simTime, detections: detections.map((d) => ({ bearingRad: d.bearingRad, rangeM: d.rangeM, beamIndex: d.beamIndex })) };
    this.detections = detections;
    return {
      data: {
        detectionCount: detections.length,
        detections,
        maxRangeM: c.maxRangeM,
        hFovDeg: c.hFovDeg,
        azimuthSamples: c.azimuthSamples,
        elevationsDeg: c.elevationsDeg,
        closingSpeedNote: 'relative radial closing rate from consecutive range measurements, includes ego motion',
      },
    };
  }

  /** Latest detections for visualisation only. */
  get lastDetections(): readonly RadarDetection[] { return this.detections; }
  get lastPose(): Pose2 | null { return this.pose; }

  protected resetState(): void { this.previous = null; this.detections = []; this.pose = null; }
}
