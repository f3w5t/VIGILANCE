/**
 * Virtual GNSS (Phase 3): ego position, velocity and course over ground in the simulator's world frame.
 *
 * World frame (documented in docs/PHASE3.md): x forward/east, y left/north, z up, metres, origin at the
 * simulator origin. This is an ENU-like frame; it is not WGS-84 and no latitude/longitude is fabricated.
 * Configurable bias + deterministic Gaussian noise are added to position, velocity and heading.
 *
 * Only the ego's own motion is used. No other actor or scenario data is read. The packet also carries a
 * separately labelled simulator-actuator feedback field so Python can seed its rate-limited control rollout
 * from the controls actually applied by the browser; this is not represented as a GNSS measurement.
 */
import { BaseSensor, SENSOR_TYPE, SeededRandom, ZERO_EXTRINSIC } from '../types.ts';
import type { SensorCalibration, SensorContext, SensorSample } from '../types.ts';
import { G } from '../../engine/physics.ts';
import { wrapAngle } from '../frames.ts';

export interface GnssConfig {
  id?: string;
  rateHz?: number;
  positionNoiseM?: number;
  velocityNoiseMps?: number;
  headingNoiseRad?: number;
  positionBiasM?: { x: number; y: number; z: number };
  velocityBiasMps?: { x: number; y: number };
  seed?: number;
}

export const DEFAULT_GNSS_CONFIG: Readonly<Required<GnssConfig>> = Object.freeze({
  id: 'gnss0', rateHz: 10, positionNoiseM: 0.25, velocityNoiseMps: 0.04, headingNoiseRad: 0.002,
  positionBiasM: Object.freeze({ x: 0.15, y: -0.1, z: 0.2 }),
  velocityBiasMps: Object.freeze({ x: 0.02, y: -0.01 }),
  seed: 0x5e6f7a8b,
});

export class GnssSensor extends BaseSensor {
  readonly config: Required<GnssConfig>;
  protected readonly calibration: SensorCalibration;
  private rng: SeededRandom;

  constructor(config: GnssConfig = {}) {
    const c = { ...DEFAULT_GNSS_CONFIG, ...config, positionBiasM: { ...DEFAULT_GNSS_CONFIG.positionBiasM, ...config.positionBiasM }, velocityBiasMps: { ...DEFAULT_GNSS_CONFIG.velocityBiasMps, ...config.velocityBiasMps } };
    super(c.id, SENSOR_TYPE.gnss, c.id, c.rateHz);
    for (const [k, v] of Object.entries({ positionNoiseM: c.positionNoiseM, velocityNoiseMps: c.velocityNoiseMps, headingNoiseRad: c.headingNoiseRad })) if (!Number.isFinite(v) || v < 0) throw new RangeError(`GNSS ${k} must be finite and non-negative.`);
    this.config = c;
    this.rng = new SeededRandom(c.seed);
    this.calibration = {
      extrinsic: ZERO_EXTRINSIC,
      frame: 'world', reference: 'simulator world frame: x forward/east, y left/north, z up, metres, origin at simulator origin',
      positionNoiseM: c.positionNoiseM, velocityNoiseMps: c.velocityNoiseMps, headingNoiseRad: c.headingNoiseRad,
      positionBiasM: c.positionBiasM, velocityBiasMps: c.velocityBiasMps,
    };
  }

  protected measure(ctx: SensorContext): SensorSample | null {
    const e = ctx.ego;
    const pb = this.config.positionBiasM, vb = this.config.velocityBiasMps;
    const pn = this.config.positionNoiseM, vn = this.config.velocityNoiseMps, hn = this.config.headingNoiseRad;
    const x = e.x + pb.x + pn * this.rng.gaussian();
    const y = e.y + pb.y + pn * this.rng.gaussian();
    const z = pb.z + pn * this.rng.gaussian();
    const vx = e.speed * Math.cos(e.heading) + vb.x + vn * this.rng.gaussian();
    const vy = e.speed * Math.sin(e.heading) + vb.y + vn * this.rng.gaussian();
    const heading = wrapAngle(e.heading + hn * this.rng.gaussian());
    return {
      data: {
        positionM: { x, y, z },
        velocityMps: { x: vx, y: vy, z: 0 },
        speedMps: Math.hypot(vx, vy),
        headingRad: heading,
        fixType: '3d',
        positionSigmaM: pn,
        velocitySigmaMps: vn,
        headingSigmaRad: hn,
        referenceFrame: 'world',
        units: 'si',
        gravityMps2: G,
        // Synchronized simulator actuator feedback (not a GNSS measurement).
        // Python uses it only as the starting state for rate-limited candidate rollouts.
        actuatorFeedback: {
          steering: e.applied.steering,
          throttle: e.applied.throttle,
          brake: e.applied.brake,
          roadWheelAngleRad: e.effectiveSteer,
          steeringActuatorAngleRad: e.steerAngle,
        },
      },
    };
  }

  protected resetState(): void { this.rng.reset(this.config.seed); }
}
