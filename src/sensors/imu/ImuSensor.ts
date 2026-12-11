/**
 * Virtual IMU (Phase 3): accelerometer + gyroscope derived from the ego's own simulated motion.
 *
 * The readings are NOT a copy of internal state: longitudinal acceleration is the finite difference of speed,
 * yaw rate is the finite difference of heading, and configurable bias + deterministic Gaussian noise are added.
 * The accelerometer reports specific force on the z axis (gravity) as a real planar IMU would.
 *
 * Only the ego's own motion is used. No other actor or scenario data is read.
 */
import { BaseSensor, SENSOR_TYPE, SeededRandom, ZERO_EXTRINSIC } from '../types.ts';
import type { SensorCalibration, SensorContext, SensorSample } from '../types.ts';
import { G } from '../../engine/physics.ts';
import { wrapAngle } from '../frames.ts';

export interface ImuConfig {
  id?: string;
  rateHz?: number;
  accelNoiseMps2?: number;
  gyroNoiseRadS?: number;
  accelBiasMps2?: { x: number; y: number; z: number };
  gyroBiasRadS?: { x: number; y: number; z: number };
  seed?: number;
}

export const DEFAULT_IMU_CONFIG: Readonly<Required<ImuConfig>> = Object.freeze({
  id: 'imu0', rateHz: 50, accelNoiseMps2: 0.04, gyroNoiseRadS: 0.0015,
  accelBiasMps2: Object.freeze({ x: 0.01, y: -0.015, z: 0.02 }),
  gyroBiasRadS: Object.freeze({ x: 0.0002, y: -0.0001, z: 0.0003 }),
  seed: 0x1a2b3c4d,
});

export class ImuSensor extends BaseSensor {
  readonly config: Required<ImuConfig>;
  protected readonly calibration: SensorCalibration;
  private rng: SeededRandom;
  private last: { simTime: number; speed: number; heading: number } | null = null;

  constructor(config: ImuConfig = {}) {
    const c = { ...DEFAULT_IMU_CONFIG, ...config, accelBiasMps2: { ...DEFAULT_IMU_CONFIG.accelBiasMps2, ...config.accelBiasMps2 }, gyroBiasRadS: { ...DEFAULT_IMU_CONFIG.gyroBiasRadS, ...config.gyroBiasRadS } };
    super(c.id, SENSOR_TYPE.imu, c.id, c.rateHz);
    for (const [k, v] of Object.entries({ accelNoiseMps2: c.accelNoiseMps2, gyroNoiseRadS: c.gyroNoiseRadS })) if (!Number.isFinite(v) || v < 0) throw new RangeError(`IMU ${k} must be finite and non-negative.`);
    this.config = c;
    this.rng = new SeededRandom(c.seed);
    this.calibration = {
      extrinsic: ZERO_EXTRINSIC,
      frame: 'vehicle', accelNoiseMps2: c.accelNoiseMps2, gyroNoiseRadS: c.gyroNoiseRadS,
      accelBiasMps2: c.accelBiasMps2, gyroBiasRadS: c.gyroBiasRadS, gravityMps2: G,
      note: 'accel z includes gravity (specific force); accelerations are finite differences of ego motion',
    };
  }

  protected measure(ctx: SensorContext): SensorSample | null {
    const e = ctx.ego;
    const prev = this.last;
    let ax = 0, ay = 0, yawRate = 0;
    if (prev) {
      const dt = ctx.simTime - prev.simTime;
      if (dt > 0) {
        ax = (e.speed - prev.speed) / dt;
        yawRate = wrapAngle(e.heading - prev.heading) / dt;
        ay = e.speed * yawRate;
      }
    }
    this.last = { simTime: ctx.simTime, speed: e.speed, heading: e.heading };
    const b = this.config.accelBiasMps2, gb = this.config.gyroBiasRadS;
    const an = this.config.accelNoiseMps2, gn = this.config.gyroNoiseRadS;
    const accel = { x: ax + b.x + an * this.rng.gaussian(), y: ay + b.y + an * this.rng.gaussian(), z: G + b.z + an * this.rng.gaussian() };
    const gyro = { x: gb.x + gn * this.rng.gaussian(), y: gb.y + gn * this.rng.gaussian(), z: yawRate + gb.z + gn * this.rng.gaussian() };
    return {
      data: {
        accelMps2: accel,
        gyroRadS: gyro,
        units: { accel: 'm/s^2', gyro: 'rad/s' },
        sampleRateHz: this.rateHz,
      },
    };
  }

  protected resetState(): void { this.rng.reset(this.config.seed); this.last = null; }
}
