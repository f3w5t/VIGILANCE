/**
 * Virtual-sensor contracts (Phase 3).
 *
 * Coordinate frames (see docs/PHASE3.md):
 *   world      physics world: x forward/east, y left/north, z up. Metres. Origin = simulator origin.
 *   vehicle    x forward, y left, z up. Origin = ego rear-axle centre (same as engine/live.ts).
 *   sensor     x forward, y left, z up. Origin + orientation given by the sensor extrinsic relative to vehicle.
 *   camera     optical (OpenCV): x right, y down, z forward. Intrinsics are reported with every frame.
 *
 * Every packet carries the protocol version in the wire header (`v: 1`), plus sensorId, type, sequence,
 * simulation timestamp, coordinate frame and calibration metadata in `data`. Measurements are SI units.
 *
 * IMPORTANT: these packets are measurements only. They must never contain simulator actor IDs, actor
 * positions, actor velocities or scenario configuration. The scene is observed through geometry.
 */
import type * as THREE from 'three';
import type { LiveEgo } from '../engine/live.ts';

export type SensorKind = 'camera' | 'lidar' | 'radar' | 'imu' | 'gnss';
export type SensorType = `sensor.${SensorKind}`;

export const SENSOR_TYPE: Record<SensorKind, SensorType> = {
  camera: 'sensor.camera',
  lidar: 'sensor.lidar',
  radar: 'sensor.radar',
  imu: 'sensor.imu',
  gnss: 'sensor.gnss',
};

export const FRAMES = Object.freeze({
  world: 'world',
  vehicle: 'vehicle',
  cameraOptical: 'camera_optical',
});

export interface Vec3 { x: number; y: number; z: number }

/** Pose of a sensor in the vehicle frame: translation (m) + roll/pitch/yaw (rad), applied Rz*Ry*Rx. */
export interface Extrinsic {
  x: number; y: number; z: number;
  roll: number; pitch: number; yaw: number;
}

export const ZERO_EXTRINSIC: Extrinsic = Object.freeze({ x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0 });

export interface SensorCalibration {
  extrinsic: Extrinsic;
  /** Free-form, sensor-specific calibration (FOV, ray counts, noise, ...). */
  [key: string]: unknown;
}

export interface SensorSample {
  /** Measurement fields; `sensorId`, `frame` and `calibration` are added by the manager. */
  data: Record<string, unknown>;
  payload?: Uint8Array;
  bin?: { encoding: string; shape?: number[] };
}

export interface SensorPacket {
  type: SensorType;
  sensorId: string;
  frame: string;
  simTime: number;
  seq: number;
  data: Record<string, unknown>;
  payload?: Uint8Array;
  bin?: { encoding: string; shape?: number[] };
}

export interface SensorContext {
  /** Simulation time of the state being observed (seconds, never wall clock). */
  simTime: number;
  step: number;
  dt: number;
  /** Current and previous fixed-step ego states. Only the ego's own motion is used by IMU/GNSS. */
  ego: LiveEgo;
  previousEgo: LiveEgo;
  scene: THREE.Scene;
  /** Optional geometry roots eligible for physical LiDAR/radar intersections.
   * This is a rendering optimisation only: it contains the same obstacle/vehicle
   * meshes, while excluding lights, road decoration and sensor visualisation. */
  raycastRoots?: THREE.Object3D[];
  renderer: THREE.WebGLRenderer;
  /** Ego visual root, excluded from LiDAR/radar and hidden while the front camera renders. */
  egoRoot: THREE.Object3D | null;
  /** Visualisation-only objects hidden while the front camera renders (they are not world geometry). */
  cameraHidden?: THREE.Object3D[];
  /** Generate a browser-only RGBA preview only when the user has requested it. */
  cameraPreview?: boolean;
}

export interface SensorStats {
  id: string;
  type: SensorType;
  rateHz: number;
  samples: number;
  packets: number;
  dropped: number;
  lastSimTime: number | null;
  lastSampleMs: number | null;
  measuredRateHz: number | null;
  lastError: string | null;
}

export interface Sensor {
  readonly id: string;
  readonly type: SensorType;
  readonly frame: string;
  readonly rateHz: number;
  enabled: boolean;
  /** True when the sensor is due at this simulation time (cheap; checked before any rendering/raycasting). */
  due(simTime: number): boolean;
  /** Take one measurement. Returns null when the sensor has nothing valid to report (never a fabricated value). */
  sample(ctx: SensorContext): SensorSample | null;
  reset(): void;
  stats(): SensorStats;
  /** Sequence number that the next packet will carry. */
  readonly nextSeq: number;
  /** Count a packet that the transport refused. */
  markDropped(): void;
}

export type SensorSink = (packet: SensorPacket) => boolean;

export interface SensorManagerSnapshot {
  enabled: boolean;
  sensors: SensorStats[];
  packets: number;
  dropped: number;
}

const now = (): number => (typeof performance !== 'undefined' ? performance.now() : Date.now());

/** Shared scheduling, sequence numbering and honest statistics for all sensors. */
export abstract class BaseSensor implements Sensor {
  readonly id: string;
  readonly type: SensorType;
  readonly frame: string;
  readonly rateHz: number;
  enabled = true;
  protected abstract readonly calibration: SensorCalibration;

  private seq = 0;
  private lastSimTime = Number.NEGATIVE_INFINITY;
  private lastSampleAt: number | null = null;
  private sampleIntervals: number[] = [];
  private counters = { samples: 0, packets: 0, dropped: 0 };
  private lastSampleMs: number | null = null;
  private lastError: string | null = null;

  constructor(id: string, type: SensorType, frame: string, rateHz: number) {
    if (!id || id.length > 64) throw new RangeError('Sensor id must be 1..64 characters.');
    if (!Number.isFinite(rateHz) || rateHz <= 0 || rateHz > 200) throw new RangeError('Sensor rate must be in (0, 200] Hz.');
    this.id = id; this.type = type; this.frame = frame; this.rateHz = rateHz;
  }

  get intervalS(): number { return 1 / this.rateHz; }

  due(simTime: number): boolean {
    if (!this.enabled) return false;
    return simTime + 1e-9 >= this.lastSimTime + this.intervalS || this.lastSimTime === Number.NEGATIVE_INFINITY;
  }

  sample(ctx: SensorContext): SensorSample | null {
    if (!this.due(ctx.simTime)) return null;
    const t0 = now();
    let measurement: SensorSample | null;
    try { measurement = this.measure(ctx); this.lastError = null; }
    catch (e) { this.lastError = e instanceof Error ? e.message : String(e); this.lastSampleMs = now() - t0; throw e; }
    this.lastSampleMs = now() - t0;
    this.lastSimTime = ctx.simTime;                    // schedule from the observed time, never a catch-up burst
    if (this.lastSampleAt !== null) {
      this.sampleIntervals.push(ctx.simTime - this.lastSampleAt);
      if (this.sampleIntervals.length > 20) this.sampleIntervals.shift();
    }
    this.lastSampleAt = ctx.simTime;
    this.counters.samples++;
    if (!measurement) return null;
    const packet: SensorSample = {
      ...measurement,
      data: { sensorId: this.id, frame: this.frame, calibration: this.calibration, ...measurement.data },
    };
    this.counters.packets++;
    this.seq++;
    return packet;
  }

  protected abstract measure(ctx: SensorContext): SensorSample | null;

  /** Sequence number that the NEXT packet will carry. */
  get nextSeq(): number { return this.seq; }
  markDropped(): void { this.counters.dropped++; }

  stats(): SensorStats {
    const intervals = this.sampleIntervals;
    const mean = intervals.length ? intervals.reduce((a, b) => a + b, 0) / intervals.length : null;
    return {
      id: this.id, type: this.type, rateHz: this.rateHz,
      samples: this.counters.samples, packets: this.counters.packets, dropped: this.counters.dropped,
      lastSimTime: Number.isFinite(this.lastSimTime) ? this.lastSimTime : null,
      lastSampleMs: this.lastSampleMs,
      measuredRateHz: mean && mean > 0 ? 1 / mean : null,
      lastError: this.lastError,
    };
  }

  reset(): void {
    this.seq = 0; this.lastSimTime = Number.NEGATIVE_INFINITY; this.lastSampleAt = null; this.sampleIntervals = [];
    this.counters = { samples: 0, packets: 0, dropped: 0 }; this.lastSampleMs = null; this.lastError = null;
    this.resetState();
  }

  /** Sensors with internal filter state (noise RNG, previous scan) override this. */
  protected resetState(): void { /* default: stateless */ }
}

/** Deterministic noise source: same seed and same call order reproduce the same measurements. */
export class SeededRandom {
  private state: number;
  constructor(seed: number) { this.state = seed >>> 0 || 1; }
  next(): number {
    // mulberry32
    let t = (this.state += 0x6d2b79f5);
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  }
  /** Approximately zero-mean Gaussian (Irwin–Hall, 4 uniforms). */
  gaussian(): number { return (this.next() + this.next() + this.next() + this.next() - 2) * 1.7320508075688772; }
  reset(seed: number): void { this.state = seed >>> 0 || 1; }
}
