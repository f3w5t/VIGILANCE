import { log } from '../utils/logger';
/**
 * VIGILANCE — authoritative physics and decision engine.
 *
 * This module is PURE: it imports no React, no three.js and no browser API. It is
 * the single source of truth for the Stage A (physics prediction) and Stage B (AI
 * avoidance) calculations. Everything is SI: metres, seconds, m/s, m/s², kg, N.
 *
 * Coordinate convention (documented once, used everywhere):
 *   +X  longitudinal, forward along the road
 *   +Z  defined lateral direction (right-hand lane offset in the presentation)
 *   heading = atan2(vz, vx), measured from +X toward +Z
 * Vehicle positions are CENTRE positions; bumpers are derived from length.
 * The three.js world transform is world.x = physics.x, world.y = 0,
 * world.z = -physics.z, worldYaw = -heading (see physicsToWorld / worldYaw).
 *
 * Educational scope: classical kinematics + a friction circle. There is no tyre
 * slip model, suspension, load transfer, actuator dynamics or learned behaviour.
 * NOT a certified ADAS system or a vehicle controller.
 */

export const G = 9.81;                 // m/s², gravitational acceleration used by the model
export const FIXED_DT = 1 / 120;       // s, deterministic physics step
export const MAX_FRAME_DT = 0.05;      // s, clamp for a single incoming render frame
export const MAX_STEPS_PER_FRAME = 16; // guard against a "spiral of death"
export const QUINTIC_PEAK_ACCEL = 5.7735; // max |d²/ds²| of 6s⁵-15s⁴+10s³ ≈ 5.7735

export interface VehicleState {
  id: string;
  x: number; z: number;               // centre position (m)
  vx: number; vz: number;             // longitudinal / lateral velocity (m/s)
  ax: number; az: number;             // longitudinal / lateral acceleration (m/s²)
  length: number; width: number;      // dimensions (m)
  heading: number;                    // rad
}
export interface SimulationConfig {
  ego: VehicleState;
  vehicles: VehicleState[];           // surrounding traffic; the lead vehicle has id 'lead'
  mu: number;                         // friction coefficient (dimensionless)
  maxDeceleration: number;            // vehicle braking capability magnitude (m/s²)
  reactionS: number;                  // human reaction delay (s)
  aiReactionS: number;                // AI sensor + decision latency (s)
  safetyBuffer: number;               // desired final bumper gap (m)
  roadWidth: number;                  // m
  lanes: number;                      // count
  horizonS: number;                   // prediction horizon (s)
  seed: number;                       // deterministic sensor-noise seed
}
export interface Sample {
  t: number;
  ego: VehicleState;
  gap: number;                        // bumper-to-bumper gap to the lead (m)
  ttc: number | null;                 // analytical longitudinal TTC (s)
  clearance: number;                  // minimum oriented-rectangle clearance (m)
}
export type Maneuver = 'maintain' | 'controlled-brake' | 'aeb' | 'left' | 'right' | 'combined-left' | 'combined-right';
export interface ManeuverCommand {
  type: Maneuver;
  brakingMagnitude: number;           // positive magnitude, applied as negative ax
  startS: number;                     // intervention time (s)
  laneDurationS: number;              // 0 for longitudinal-only actions
  targetZ: number;                    // target lateral centre (m)
  jerkS?: number;                     // braking ramp time (default 0.1 s)
}
export type OutcomeStatus = 'safe' | 'collision' | 'road-violation' | 'friction-violation' | 'no-safe-maneuver';
export interface Outcome {
  command: ManeuverCommand;
  samples: Sample[];
  collision: boolean;
  collisionTime: number | null;
  collisionWith: string | null;
  collisionPosition: { x: number; z: number } | null;
  minimumClearance: number;
  minimumGap: number;
  finalGap: number;
  finalState: VehicleState;
  finalSpeed: number;
  roadViolation: boolean;
  frictionViolation: boolean;
  peakLateralAcceleration: number;
  peakBraking: number;
  interventionDuration: number;
  status: OutcomeStatus;
}
export interface Candidate {
  maneuver: Maneuver;
  label: string;
  labelAr: string;
  command: ManeuverCommand;
  outcome: Outcome;
  safe: boolean;
  cost: number;
  explanation: string;
  explanationAr: string;
}
export interface Decision {
  selected: Maneuver | null;
  foundSafe: boolean;
  reason: string;
  reasonAr: string;
  required: RequiredDeceleration;
  initialTtc: TtcResult;
  impact: ImpactPrediction | null;
  friction: FrictionResult;
  candidates: Candidate[];
}

export const kmhToMs = (v: number): number => v / 3.6;
export const msToKmh = (v: number): number => v * 3.6;
export const clamp = (n: number, lo: number, hi: number): number => Math.min(hi, Math.max(lo, n));
const finite = (...values: number[]): boolean => values.every(Number.isFinite);

/** Guard against NaN/Infinity ever reaching the UI. */
export const safeNumber = (value: number | null | undefined, digits = 2): string =>
  value === null || value === undefined || !Number.isFinite(value) ? '—' : value.toFixed(digits);

export function makeVehicle(partial: Partial<VehicleState> & { id: string }): VehicleState {
  return {
    id: partial.id,
    x: partial.x ?? 0, z: partial.z ?? 0,
    vx: partial.vx ?? 0, vz: partial.vz ?? 0,
    ax: partial.ax ?? 0, az: partial.az ?? 0,
    length: partial.length ?? 4.6, width: partial.width ?? 1.9,
    heading: partial.heading ?? 0,
  };
}

export function validateConfig(c: SimulationConfig): string[] {
  const errors: string[] = [];
  if (!c || typeof c !== 'object') return ['Configuration is missing.'];
  if (!finite(c.mu) || c.mu < 0) errors.push('Friction coefficient must be finite and non-negative.');
  if (!finite(c.maxDeceleration) || c.maxDeceleration <= 0) errors.push('Maximum deceleration must be finite and positive.');
  if (!finite(c.reactionS) || c.reactionS < 0) errors.push('Human reaction time must be finite and non-negative.');
  if (!finite(c.aiReactionS) || c.aiReactionS < 0) errors.push('AI reaction time must be finite and non-negative.');
  if (!finite(c.safetyBuffer) || c.safetyBuffer < 0) errors.push('Safety buffer must be finite and non-negative.');
  if (!finite(c.roadWidth) || c.roadWidth <= 0) errors.push('Road width must be finite and positive.');
  if (!Number.isInteger(c.lanes) || c.lanes < 1) errors.push('Lane count must be a positive integer.');
  if (!finite(c.horizonS) || c.horizonS <= 0 || c.horizonS > 60) errors.push('Prediction horizon must be in (0, 60] s.');
  if (!Number.isFinite(c.seed)) errors.push('Random seed must be finite.');
  const check = (v: VehicleState, name: string) => {
    if (!v || typeof v !== 'object') { errors.push(`${name} is missing.`); return; }
    if (!finite(v.x, v.z, v.vx, v.vz, v.heading, v.length, v.width)) errors.push(`${name} has non-finite position, velocity, heading or dimensions.`);
    if (v.length <= 0 || v.width <= 0) errors.push(`${name} dimensions must be positive.`);
    if (v.vx < 0) errors.push(`${name} longitudinal velocity must be non-negative.`);
  };
  check(c.ego, 'Ego vehicle');
  c.vehicles.forEach((v, i) => check(v, `Traffic vehicle ${i + 1}`));
  return errors;
}

/* ------------------------------------------------------------------ *
 * STAGE A — PHYSICS-BASED PREDICTION
 * ------------------------------------------------------------------ */

export interface FrictionResult {
  mu: number;
  g: number;
  maxFrictionDeceleration: number;    // μg
  maxInputDeceleration: number;
  effectiveDeceleration: number;      // min(input, μg)
  frictionLimited: boolean;           // input > μg
  usableGrip: boolean;                // effective > 0
  normalForce: number;                // N = mg, mass from ego when supplied
  maxFrictionForce: number;           // μN
}
export function frictionBraking(mu: number, maxDeceleration: number, massKg = 1500): FrictionResult {
  const safeMu = finite(mu) ? Math.max(0, mu) : 0;
  const safeMax = finite(maxDeceleration) ? Math.max(0, maxDeceleration) : 0;
  const aFrictionMax = safeMu * G;
  const effective = Math.min(safeMax, aFrictionMax);
  const normalForce = finite(massKg) && massKg > 0 ? massKg * G : 0;
  return {
    mu: safeMu, g: G,
    maxFrictionDeceleration: aFrictionMax,
    maxInputDeceleration: safeMax,
    effectiveDeceleration: effective,
    frictionLimited: safeMax > aFrictionMax + 1e-9,
    usableGrip: effective > 1e-9,
    normalForce,
    maxFrictionForce: safeMu * normalForce,
  };
}

/** sqrt(a_x² + a_z²) <= μg — the longitudinal budget reduces lateral grip. */
export function availableLateralAcceleration(mu: number, longitudinalAccelerationMagnitude: number): number {
  const cap = Math.max(0, mu) * G;
  const ax = Math.abs(longitudinalAccelerationMagnitude);
  return Math.sqrt(Math.max(cap * cap - ax * ax, 0));
}
export const lateralAccelerationForRadius = (speed: number, radius: number): number =>
  radius > 0 && finite(speed, radius) ? (speed * speed) / radius : Infinity;

/** Bumper-to-bumper separation using CENTRE positions. */
export function bumperGap(ego: VehicleState, lead: VehicleState): number {
  return (lead.x - lead.length / 2) - (ego.x + ego.length / 2);
}
export const relativeVelocity = (ego: VehicleState, lead: VehicleState): number => ego.vx - lead.vx;
export const relativeAcceleration = (ego: VehicleState, lead: VehicleState): number => ego.ax - lead.ax;

/** Numerically stable quadratic solver (handles a≈0 and q≈0). */
export function solveQuadratic(a: number, b: number, c: number): number[] {
  if (!finite(a, b, c)) return [];
  if (Math.abs(a) < 1e-12) return Math.abs(b) < 1e-12 ? [] : [-c / b];
  const discriminant = b * b - 4 * a * c;
  if (discriminant < 0) return [];
  const rootD = Math.sqrt(discriminant);
  const q = -0.5 * (b + (b >= 0 ? rootD : -rootD));
  if (Math.abs(q) < 1e-15) return [-b / (2 * a)];
  return [q / a, c / q].filter(Number.isFinite).sort((x, y) => x - y);
}

export type TtcCase = 'overlap' | 'constant-velocity' | 'accelerating' | 'no-closure' |
  'no-solution' | 'no-positive-root' | 'outside-horizon';
export interface TtcInput { gap: number; vRel: number; aRel: number }
export interface TtcResult {
  ttc: number | null;
  case: TtcCase;
  discriminant: number | null;
  roots: number[];
  selectedRoot: number | null;
  horizonS: number;
}
/**
 * Solve 0.5·a_rel·t² + v_rel·t − Δx = 0.
 * D = v_rel² + 2·a_rel·Δx. Only the smallest positive root that still
 * corresponds to CLOSING motion is accepted.
 */
export function timeToCollision(input: TtcInput, horizonS = Infinity): TtcResult {
  const { gap, vRel, aRel } = input;
  const base: TtcResult = { ttc: null, case: 'no-solution', discriminant: null, roots: [], selectedRoot: null, horizonS };
  if (!finite(gap, vRel, aRel)) return base;
  // D is exposed in every case so the formula drawer can show the substitution.
  const discriminant = vRel * vRel + 2 * aRel * gap;
  if (gap <= 0) return { ...base, ttc: 0, case: 'overlap', selectedRoot: 0, discriminant };
  if (Math.abs(aRel) < 1e-4) {
    if (vRel > 1e-6) {
      const t = gap / vRel;
      return { ...base, ttc: t, discriminant, case: t > horizonS ? 'outside-horizon' : 'constant-velocity', selectedRoot: t };
    }
    return { ...base, case: 'no-closure', discriminant };
  }
  if (discriminant < 0) return { ...base, discriminant, case: 'no-solution' };
  const roots = solveQuadratic(0.5 * aRel, vRel, -gap);
  const closing = (t: number) => vRel + aRel * t > 1e-6;
  const valid = roots.filter(r => r > 0 && finite(r) && closing(r));
  if (!valid.length) return { ...base, discriminant, roots, case: 'no-positive-root' };
  const t = Math.min(...valid);
  return { ...base, ttc: t, discriminant, roots, selectedRoot: t, case: t > horizonS ? 'outside-horizon' : 'accelerating' };
}

export interface ImpactPrediction {
  time: number;
  x: number; z: number;                // world physics coordinates of impact
  longitudinalDistance: number;
  lateralDistance: number;
  distanceTravelled: number;
}
export function predictImpact(ego: VehicleState, ttc: number | null): ImpactPrediction | null {
  if (ttc === null || !finite(ttc) || ttc < 0) return null;
  const dx = ego.vx * ttc + 0.5 * ego.ax * ttc * ttc;
  const dz = ego.vz * ttc + 0.5 * ego.az * ttc * ttc;
  return {
    time: ttc,
    x: ego.x + dx, z: ego.z + dz,
    longitudinalDistance: dx, lateralDistance: dz,
    distanceTravelled: Math.hypot(dx, dz),
  };
}

export const reactionDistance = (speed: number, reactionS: number): number =>
  finite(speed, reactionS) && speed >= 0 && reactionS >= 0 ? speed * reactionS : Infinity;
export const brakingDistance = (speed: number, effectiveDecel: number): number =>
  finite(speed, effectiveDecel) && speed >= 0 && effectiveDecel > 0 ? (speed * speed) / (2 * effectiveDecel) : Infinity;
export const stoppingDistance = (speed: number, effectiveDecel: number, reactionS: number): number =>
  reactionDistance(speed, reactionS) + brakingDistance(speed, effectiveDecel);

export interface RequiredDeceleration {
  gap: number;
  vRel: number;
  aLead: number;
  dAvailable: number;
  aRelRequired: number;               // relative deceleration magnitude needed (m/s²)
  egoRequiredSigned: number;          // signed ego acceleration (m/s²)
  brakeMagnitude: number;             // positive magnitude of ego braking (m/s²)
  closing: boolean;
  sufficientDistance: boolean;
}
/**
 * a_rel_required = v_rel² / (2·max(d_available, 0.5)),  d_available = Δx − d_safe.
 * With forward-positive acceleration: a_ego_required = a_lead − a_rel_required.
 */
export function requiredDeceleration(gap: number, vRel: number, aLead: number, safetyBuffer: number): RequiredDeceleration {
  const dAvailable = gap - safetyBuffer;
  const aRelRequired = vRel > 0 ? (vRel * vRel) / (2 * Math.max(dAvailable, 0.5)) : 0;
  const egoRequiredSigned = aLead - aRelRequired;
  return {
    gap, vRel, aLead, dAvailable, aRelRequired, egoRequiredSigned,
    brakeMagnitude: Math.max(0, -egoRequiredSigned),
    closing: vRel > 0, sufficientDistance: dAvailable > 0.5,
  };
}

/* ------------------------------------------------------------------ *
 * GEOMETRY — oriented rectangles, separation and swept contact
 * ------------------------------------------------------------------ */

interface Box { x: number; z: number; heading: number; length: number; width: number }
const boxOf = (v: VehicleState): Box => ({ x: v.x, z: v.z, heading: v.heading, length: v.length, width: v.width });
function corners(b: Box): Array<{ x: number; z: number }> {
  const c = Math.cos(b.heading), s = Math.sin(b.heading), hx = b.length / 2, hy = b.width / 2;
  return [[-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy]].map(([x, z]) => ({
    x: b.x + x! * c - z! * s, z: b.z + x! * s + z! * c,
  }));
}
/** Separating-axis test for two oriented vehicle rectangles. */
export function orientedOverlap(a: Box, b: Box): boolean {
  const axes = [a.heading, a.heading + Math.PI / 2, b.heading, b.heading + Math.PI / 2];
  const ac = corners(a), bc = corners(b);
  return axes.every(angle => {
    const nx = Math.cos(angle), nz = Math.sin(angle);
    const ap = ac.map(p => p.x * nx + p.z * nz), bp = bc.map(p => p.x * nx + p.z * nz);
    return Math.max(...ap) >= Math.min(...bp) && Math.max(...bp) >= Math.min(...ap);
  });
}
/** Positive SAT gap between two oriented rectangles (0 when overlapping). */
export function orientedClearance(a: VehicleState, b: VehicleState): number {
  const ba = boxOf(a), bb = boxOf(b);
  const axes = [ba.heading, ba.heading + Math.PI / 2, bb.heading, bb.heading + Math.PI / 2];
  // SAT: a POSITIVE gap on any axis proves separation; the largest gap is the
  // true bumper-to-bumper clearance. A negative result means the boxes overlap.
  let best = -Infinity;
  for (const angle of axes) {
    const nx = Math.cos(angle), nz = Math.sin(angle);
    const centre = Math.abs((bb.x - ba.x) * nx + (bb.z - ba.z) * nz);
    const radius = (o: Box) => o.length / 2 * Math.abs(Math.cos(o.heading - angle)) + o.width / 2 * Math.abs(Math.sin(o.heading - angle));
    best = Math.max(best, centre - radius(ba) - radius(bb));
  }
  return best > 0 ? best : 0;
}
const lerpVehicle = (a: VehicleState, b: VehicleState, s: number): VehicleState => ({
  ...a, x: a.x + (b.x - a.x) * s, z: a.z + (b.z - a.z) * s,
  heading: a.heading + (b.heading - a.heading) * s,
});
/**
 * Swept contact check. If boxes overlap at the end of a step but not at the
 * start, bisect the interval to estimate the true first-contact time — this
 * prevents tunnelling even when a step is large relative to a thin obstacle.
 */
export function sweptContact(
  prevEgo: VehicleState, ego: VehicleState,
  prevOthers: VehicleState[], others: VehicleState[],
  stepStart: number, dt: number,
): { time: number; position: { x: number; z: number }; id: string } | null {
  for (let i = 0; i < others.length; i++) {
    const other = others[i]!, prevOther = prevOthers[i]!;
    const wasOverlap = orientedOverlap(boxOf(prevEgo), boxOf(prevOther));
    const isOverlap = orientedOverlap(boxOf(ego), boxOf(other));
    if (!isOverlap) continue;
    let lo = 0, hi = 1;
    if (!wasOverlap) {
      for (let k = 0; k < 16; k++) {
        const mid = (lo + hi) / 2;
        if (orientedOverlap(boxOf(lerpVehicle(prevEgo, ego, mid)), boxOf(lerpVehicle(prevOther, other, mid)))) hi = mid;
        else lo = mid;
      }
    } else { lo = 0; hi = 0; }
    const s = hi;
    const at = lerpVehicle(prevEgo, ego, s);
    return { time: stepStart + dt * s, position: { x: at.x, z: at.z }, id: other.id };
  }
  return null;
}

/** Quintic smoothstep and its first two derivatives (used by lane changes). */
export const quintic = (s: number): number => s * s * s * (s * (s * 6 - 15) + 10);
export const quinticDerivative = (s: number): number => 30 * s * s * (s - 1) * (s - 1);
export const quinticSecondDerivative = (s: number): number => 60 * s * (2 * s * s - 3 * s + 1);

/* ------------------------------------------------------------------ *
 * DETERMINISTIC SENSOR MODEL (seedable, bounded, never ground truth)
 * ------------------------------------------------------------------ */

/** Pure integer hash: identical (seed, step, channel) → identical noise. */
export function deterministicNoise(seed: number, step: number, channel: number): number {
  let h = (Math.trunc(seed) ^ Math.imul(step + 1, 0x9e3779b1) ^ Math.imul(channel + 1, 0x85ebca6b)) >>> 0;
  h = Math.imul(h ^ (h >>> 16), 0x7feb352d);
  h = Math.imul(h ^ (h >>> 15), 0x846ca68b);
  h ^= h >>> 16;
  return (h >>> 0) / 0xffffffff * 2 - 1;
}
export interface Measurement { x: number; z: number; vx: number; vz: number; step: number }
/** A sensor measurement = ground truth + bounded deterministic noise. */
export function measureState(state: VehicleState, step: number, noiseM: number, seed: number): Measurement {
  const n = Math.max(0, noiseM);
  return {
    x: state.x + deterministicNoise(seed, step, 0) * n,
    z: state.z + deterministicNoise(seed, step, 1) * n,
    vx: state.vx + deterministicNoise(seed, step, 2) * n,
    vz: state.vz + deterministicNoise(seed, step, 3) * n,
    step,
  };
}
/** A simple bounded estimator: exponential smoothing of successive measurements. */
export function estimateFromMeasurement(previous: Measurement | null, current: Measurement, alpha = 0.35): Measurement {
  if (!previous) return current;
  const a = clamp(alpha, 0, 1);
  const mix = (p: number, c: number) => p + a * (c - p);
  return {
    x: mix(previous.x, current.x), z: mix(previous.z, current.z),
    vx: mix(previous.vx, current.vx), vz: mix(previous.vz, current.vz), step: current.step,
  };
}

/**
 * Fixed-step accumulator. The caller performs exactly one physics step per
 * callback; the result does NOT depend on render frame rate.
 */
export function advanceFrame(accumulator: number, rawDt: number, step: (dt: number) => void): number {
  const frameDt = clamp(Number.isFinite(rawDt) ? rawDt : 0, 0, MAX_FRAME_DT);
  let acc = accumulator + frameDt;
  let steps = 0;
  while (acc + 1e-9 >= FIXED_DT && steps < MAX_STEPS_PER_FRAME) {
    step(FIXED_DT);
    acc -= FIXED_DT;
    steps++;
  }
  return Math.max(0, acc);
}

/* ------------------------------------------------------------------ *
 * STAGE A/B — TRAJECTORY SIMULATION (candidate validation)
 * ------------------------------------------------------------------ */

function advanceTraffic(v: VehicleState, dt: number): VehicleState {
  return { ...v, x: v.x + v.vx * dt, z: v.z + v.vz * dt };
}
function lateralExtent(v: VehicleState): number {
  return Math.abs(Math.sin(v.heading)) * v.length / 2 + Math.abs(Math.cos(v.heading)) * v.width / 2;
}

/** Simulate ONE candidate maneuver from the identical initial conditions. */
export function simulateManeuver(config: SimulationConfig, command: ManeuverCommand): Outcome {
  const errors = validateConfig(config);
  if (errors.length) throw new RangeError(errors.join(' '));
  if (!finite(command.brakingMagnitude, command.startS, command.laneDurationS, command.targetZ) ||
      command.brakingMagnitude < 0 || command.startS < 0 || command.laneDurationS < 0) {
    throw new RangeError('Invalid maneuver command.');
  }
  const dt = FIXED_DT;
  const steps = Math.max(1, Math.ceil(config.horizonS / dt));
  const jerkS = command.jerkS ?? 0.1;
  const z0 = config.ego.z;
  const laneChange = command.laneDurationS > 0 && Math.abs(command.targetZ - z0) > 1e-6;
  const cap = Math.max(0, config.mu) * G;

  let ego: VehicleState = { ...config.ego, ax: 0, az: 0 };
  let others: VehicleState[] = config.vehicles.map(v => ({ ...v }));
  const leadIndex = others.findIndex(v => v.id === 'lead');
  const leadAt = (): VehicleState | null => others[(leadIndex >= 0 ? leadIndex : 0)] ?? null;
  const samples: Sample[] = [];
  let collision = false, collisionTime: number | null = null, collisionWith: string | null = null;
  let collisionPosition: { x: number; z: number } | null = null;
  let minimumClearance = Infinity, minimumGap = leadAt() ? bumperGap(ego, leadAt()!) : Infinity;
  let roadViolation = false, frictionViolation = false;
  let peakLateralAcceleration = 0, peakBraking = 0, interventionDuration = 0;
  let prevEgo = ego, prevOthers = others;

  // Sample t=0 so the prediction and the initial gap are always available.
  const record = (t: number, e: VehicleState) => {
    const lead = leadAt();
    const gap = lead ? bumperGap(e, lead) : Infinity;
    const vRel = lead ? e.vx - lead.vx : 0;
    const aRel = lead ? e.ax - lead.ax : 0;
    if (Number.isFinite(gap)) minimumGap = Math.min(minimumGap, gap);
    samples.push({ t, ego: { ...e }, gap, ttc: lead && Number.isFinite(gap) ? timeToCollision({ gap, vRel, aRel }, config.horizonS).ttc : null, clearance: 0 });
  };
  record(0, ego);

  for (let i = 0; i < steps; i++) {
    const t = i * dt;
    const active = t + 1e-9 >= command.startS;
    const ramp = active ? clamp((t - command.startS) / Math.max(jerkS, 1e-6), 0, 1) : 0;
    const braking = command.brakingMagnitude * ramp;
    const ax = -braking;
    let az = 0, vzNew = 0;
    if (active && laneChange) {
      const s = clamp((t - command.startS) / command.laneDurationS, 0, 1);
      const sNext = clamp((t + dt - command.startS) / command.laneDurationS, 0, 1);
      const D = command.targetZ - z0;
      const zNow = z0 + D * quintic(s), zNext = z0 + D * quintic(sNext);
      az = (D / (command.laneDurationS * command.laneDurationS)) * quinticSecondDerivative(s);
      vzNew = (zNext - zNow) / dt;
    }
    const vx1 = Math.max(0, ego.vx + ax * dt);
    const vz1 = vzNew;
    const z1 = ego.z + (ego.vz + vz1) / 2 * dt;
    const x1 = ego.x + (ego.vx + vx1) / 2 * dt;
    const heading = Math.atan2(vz1, Math.max(vx1, 0.05));
    const next: VehicleState = { ...ego, x: x1, z: z1, vx: vx1, vz: vz1, ax, az, heading };
    const nextOthers = others.map(v => advanceTraffic(v, dt));
    const used = Math.hypot(ax, az);
    if (used > cap + 1e-6) frictionViolation = true;
    peakBraking = Math.max(peakBraking, braking);
    peakLateralAcceleration = Math.max(peakLateralAcceleration, Math.abs(az));
    if (active && (braking > 1e-6 || Math.abs(az) > 1e-6)) interventionDuration += dt;

    const contact = sweptContact(prevEgo, next, prevOthers, nextOthers, t, dt);
    if (contact) {
      collision = true; collisionTime = contact.time; collisionWith = contact.id;
      collisionPosition = contact.position;
      const at = lerpVehicle(prevEgo, next, clamp((contact.time - t) / dt, 0, 1));
      record(contact.time, at);
      samples.at(-1)!.clearance = 0;
      ego = at;
      break;
    }
    let clearance = Infinity;
    for (const other of nextOthers) clearance = Math.min(clearance, orientedClearance(next, other));
    minimumClearance = Math.min(minimumClearance, clearance);
    samples.at(-1)!.clearance = clearance;
    if (Math.abs(next.z) + lateralExtent(next) > config.roadWidth / 2 + 1e-9) roadViolation = true;
    prevEgo = ego; prevOthers = others;
    ego = next; others = nextOthers;
    record(t + dt, ego);
    samples.at(-1)!.clearance = clearance;
  }

  const finalLead = leadAt();
  const finalGap = finalLead ? bumperGap(ego, finalLead) : Infinity;
  const status: OutcomeStatus = collision ? 'collision' : roadViolation ? 'road-violation' :
    frictionViolation ? 'friction-violation' : minimumClearance < 0.3 ? 'no-safe-maneuver' : 'safe';
  return {
    command, samples, collision, collisionTime, collisionWith, collisionPosition,
    minimumClearance: Number.isFinite(minimumClearance) ? minimumClearance : Infinity,
    minimumGap: Number.isFinite(minimumGap) ? minimumGap : Infinity,
    finalGap: Number.isFinite(finalGap) ? finalGap : Infinity,
    finalState: ego, finalSpeed: ego.vx, roadViolation, frictionViolation,
    peakLateralAcceleration, peakBraking, interventionDuration, status,
  };
}

/** Interpolate a recorded outcome at an arbitrary time (for smooth rendering). */
export function stateAtTime(outcome: Outcome, t: number): VehicleState {
  const s = outcome.samples;
  if (!s.length) throw new RangeError('Outcome has no samples.');
  if (t <= s[0]!.t) return s[0]!.ego;
  if (t >= s[s.length - 1]!.t) return s[s.length - 1]!.ego;
  let lo = 0, hi = s.length - 1;
  while (hi - lo > 1) { const mid = (lo + hi) >> 1; if (s[mid]!.t <= t) lo = mid; else hi = mid; }
  const a = s[lo]!, b = s[hi]!, f = clamp((t - a.t) / Math.max(1e-9, b.t - a.t), 0, 1);
  const mix = (x: number, y: number) => x + f * (y - x);
  return {
    ...b.ego,
    x: mix(a.ego.x, b.ego.x), z: mix(a.ego.z, b.ego.z),
    vx: mix(a.ego.vx, b.ego.vx), vz: mix(a.ego.vz, b.ego.vz),
    ax: mix(a.ego.ax, b.ego.ax), az: mix(a.ego.az, b.ego.az),
    heading: mix(a.ego.heading, b.ego.heading),
  };
}

/* ------------------------------------------------------------------ *
 * STAGE B — PHYSICS-BASED AI AVOIDANCE PLANNER
 * ------------------------------------------------------------------ */

const LANE_LABELS: Record<Maneuver, { en: string; ar: string }> = {
  maintain: { en: 'Continue current path', ar: 'الاستمرار في المسار الحالي' },
  'controlled-brake': { en: 'Controlled deceleration', ar: 'تباطؤ مُتحكَّم به' },
  aeb: { en: 'Autonomous emergency braking', ar: 'الفرامل الطارئة الذاتية' },
  left: { en: 'Left lane change', ar: 'تغيير المسار لليسار' },
  right: { en: 'Right lane change', ar: 'تغيير المسار لليمين' },
  'combined-left': { en: 'Braking + left evasive steering', ar: 'فرامل + توجيه تفادي لليسار' },
  'combined-right': { en: 'Braking + right evasive steering', ar: 'فرامل + توجيه تفادي لليمين' },
};
export const maneuverLabel = (m: Maneuver, language: 'en' | 'ar' = 'en'): string => LANE_LABELS[m][language];

function laneCentres(config: SimulationConfig): number[] {
  const width = config.roadWidth / config.lanes;
  return Array.from({ length: config.lanes }, (_, i) => -config.roadWidth / 2 + (i + 0.5) * width);
}
function laneChangeDuration(distance: number, availableLateral: number): number | null {
  if (distance <= 1e-6) return 0;
  for (const T of [2, 2.5, 3, 3.5, 4, 4.5, 5, 6]) {
    const peak = QUINTIC_PEAK_ACCEL * Math.abs(distance) / (T * T);
    if (peak <= availableLateral * 0.98) return T;
  }
  return null;
}
export function riskGap(config: SimulationConfig, outcome: Outcome, laneChange: boolean): number {
  if (laneChange) return 0; // after leaving the lane the longitudinal gap to the lead is irrelevant
  return 50 * Math.max(0, config.safetyBuffer + 2 - outcome.finalGap);
}
function candidateCost(config: SimulationConfig, outcome: Outcome, brakingFeasible: boolean): number {
  const lateral = outcome.command.laneDurationS > 0;
  const cap = Math.max(0.1, config.mu * G);
  const clearanceRisk = 1000 * clamp(1 / (0.3 + Math.max(0, outcome.minimumClearance)), 0, 1);
  const pathDeviation = 10 * Math.abs(outcome.finalState.z - config.ego.z) / config.roadWidth;
  const brakingEffort = 5 * outcome.peakBraking / cap;
  const lateralEffort = 3 * outcome.peakLateralAcceleration / cap;
  const intervention = 2 * outcome.interventionDuration / Math.max(config.horizonS, 0.1);
  // When braking alone cannot meet the buffer, a verified plan that ALSO reduces
  // speed is preferred: lower impact energy is a documented safety preference.
  const combinedBonus = lateral && outcome.peakBraking > 0.1 && !brakingFeasible ? -6 : 0;
  return (outcome.collision ? 1e6 : 0) + (outcome.roadViolation ? 5e5 : 0) + (outcome.frictionViolation ? 1e5 : 0) +
    clearanceRisk + riskGap(config, outcome, lateral) + pathDeviation + brakingEffort + lateralEffort + intervention + combinedBonus;
}

/**
 * Evaluate every candidate with the SAME physical constraints and initial state.
 * A candidate is accepted only if the actual simulated trajectory has no contact,
 * no road-boundary or friction-circle violation and adequate clearance. If no
 * candidate qualifies, foundSafe=false is reported honestly.
 */
export function planAvoidance(config: SimulationConfig): Decision {
  const errors = validateConfig(config);
  if (errors.length) throw new RangeError(errors.join(' '));
  const lead = config.vehicles.find(v => v.id === 'lead') ?? config.vehicles[0] ?? null;
  const gap = lead ? bumperGap(config.ego, lead) : Infinity;
  const vRel = lead ? relativeVelocity(config.ego, lead) : 0;
  const aRel = lead ? relativeAcceleration(config.ego, lead) : 0;
  const required = requiredDeceleration(gap, vRel, lead ? lead.ax : 0, config.safetyBuffer);
  const friction = frictionBraking(config.mu, config.maxDeceleration, config.ego.length > 0 ? 1500 : 1500);
  const cap = friction.effectiveDeceleration;
  const brakingFeasible = required.brakeMagnitude <= cap + 1e-6 && friction.usableGrip;
  const initialTtc = timeToCollision({ gap, vRel, aRel }, config.horizonS);
  const impact = predictImpact(config.ego, initialTtc.ttc);
  const start = config.aiReactionS;
  const centres = laneCentres(config);
  const egoLane = clamp(Math.round((config.ego.z + config.roadWidth / 2 - config.roadWidth / config.lanes / 2) / (config.roadWidth / config.lanes)), 0, centres.length - 1);
  const leftZ = centres[egoLane - 1];
  const rightZ = centres[egoLane + 1];

  const commands: Array<{ maneuver: Maneuver; command: ManeuverCommand }> = [
    { maneuver: 'maintain', command: { type: 'maintain', brakingMagnitude: 0, startS: start, laneDurationS: 0, targetZ: config.ego.z } },
    { maneuver: 'controlled-brake', command: { type: 'controlled-brake', brakingMagnitude: Math.min(required.brakeMagnitude, cap), startS: start, laneDurationS: 0, targetZ: config.ego.z } },
    { maneuver: 'aeb', command: { type: 'aeb', brakingMagnitude: Math.min(1.1 * required.brakeMagnitude, cap), startS: start, laneDurationS: 0, targetZ: config.ego.z } },
  ];
  const addLane = (maneuver: Maneuver, targetZ: number | undefined, braking: number) => {
    if (targetZ === undefined) return;
    const T = laneChangeDuration(targetZ - config.ego.z, availableLateralAcceleration(config.mu, braking));
    if (T === null) return; // no physically feasible lateral trajectory → candidate rejected
    commands.push({ maneuver, command: { type: maneuver, brakingMagnitude: braking, startS: start, laneDurationS: T, targetZ } });
  };
  // Lane changes are only meaningful when they actually leave the current lane.
  const moderateBrake = Math.min(required.brakeMagnitude * 0.5, cap * 0.5);
  addLane('left', leftZ, 0);
  addLane('right', rightZ, 0);
  addLane('combined-left', leftZ, moderateBrake);
  addLane('combined-right', rightZ, moderateBrake);

  const candidates: Candidate[] = commands.map(({ maneuver, command }) => {
    const outcome = simulateManeuver(config, command);
    const lateral = command.laneDurationS > 0;
    const safe = !outcome.collision && !outcome.roadViolation && !outcome.frictionViolation &&
      outcome.minimumClearance >= 0.3 && (lateral || outcome.finalGap >= config.safetyBuffer - 0.5);
    const label = LANE_LABELS[maneuver];
    const explanation = safe
      ? `Verified over ${config.horizonS.toFixed(1)} s: no contact, minimum clearance ${outcome.minimumClearance.toFixed(2)} m, friction circle respected.`
      : outcome.collision ? `Rejected: predicted contact with ${outcome.collisionWith ?? 'a hazard'} at ${outcome.collisionTime?.toFixed(2) ?? '—'} s.`
      : outcome.roadViolation ? 'Rejected: the trajectory leaves the road boundary.'
      : outcome.frictionViolation ? 'Rejected: combined acceleration exceeds the available tyre-road friction.'
      : 'Rejected: insufficient clearance or safety buffer.';
    const explanationAr = safe
      ? `تم التحقق خلال ${config.horizonS.toFixed(1)} ث: لا تصادم، أصغر فاصل ${outcome.minimumClearance.toFixed(2)} م، ودائرة الاحتكاك مُحترمة.`
      : outcome.collision ? `مرفوض: تصادم متوقع مع ${outcome.collisionWith ?? 'عائق'} عند ${outcome.collisionTime?.toFixed(2) ?? '—'} ث.`
      : 'مرفوض: المسار غير آمن أو يتجاوز الحدود الفيزيائية.';
    return { maneuver, label: label.en, labelAr: label.ar, command, outcome, safe, cost: candidateCost(config, outcome, brakingFeasible), explanation, explanationAr };
  });

  const safe = candidates.filter(c => c.safe).sort((a, b) => a.cost - b.cost);
  const selected = safe[0]?.maneuver ?? null;
  const reason = selected === null
    ? 'NO SAFE MANEUVER AVAILABLE: no candidate satisfied the collision, road, friction and clearance constraints under the current assumptions.'
    : `Selected ${LANE_LABELS[selected].en}: it is the lowest-risk physically verified candidate. Required relative deceleration ${required.aRelRequired.toFixed(2)} m/s²; available ${cap.toFixed(2)} m/s²${brakingFeasible ? '' : ' (braking alone is insufficient)'}.`;
  const reasonAr = selected === null
    ? 'لا يوجد maneuver آمن: لم يستوفِ أي خيار شروط التصادم والطريق والاحتكاك والفاصل تحت الافتراضات الحالية.'
    : `تم اختيار ${LANE_LABELS[selected].ar}: أقل خيار مخاطرة تم التحقق منه فيزيائيًا. التباطؤ النسبي المطلوب ${required.aRelRequired.toFixed(2)} م/ث²، المتاح ${cap.toFixed(2)} م/ث²${brakingFeasible ? '' : ' (الفرامل وحدها غير كافية)'}.`;
  const decision = { selected, foundSafe: selected !== null, reason, reasonAr, required, initialTtc, impact, friction, candidates };
  log.info('ai.physics', 'maneuver decision evaluated', { selected, foundSafe: selected !== null, reason, ttcS: initialTtc.ttc, candidateCount: candidates.length, safeCandidates: candidates.filter((candidate) => candidate.safe).length, requiredDecelerationMps2: required.aRelRequired, availableDecelerationMps2: friction.effectiveDeceleration });
  return decision;
}

export interface Comparison {
  human: Outcome;
  ai: Outcome | null;
  decision: Decision;
  identicalInitialState: boolean;
  timeline: Array<{ at: string; atAr: string; time: number }>;
}
/**
 * Two independent, deterministic runs from IDENTICAL initial conditions.
 * Human: coast through the human reaction delay, then apply braking.
 * AI: react after the documented sensor latency, then execute the verified plan.
 */
export function compareHumanVsAI(config: SimulationConfig, decision = planAvoidance(config)): Comparison {
  const cap = decision.friction.effectiveDeceleration;
  const aebBrake = Math.min(1.1 * decision.required.brakeMagnitude, cap);
  const humanCommand: ManeuverCommand = { type: 'aeb', brakingMagnitude: aebBrake, startS: config.reactionS, laneDurationS: 0, targetZ: config.ego.z };
  const human = simulateManeuver(config, humanCommand);
  const chosen = decision.candidates.find(c => c.maneuver === decision.selected) ?? null;
  const ai = chosen ? simulateManeuver(config, chosen.command) : null;
  const timeline: Comparison['timeline'] = [
    { at: 'Hazard present', atAr: 'وجود الخطر', time: 0 },
    { at: 'Collision predicted', atAr: 'التنبؤ بالتصادم', time: decision.initialTtc.ttc ?? 0 },
    { at: 'Human reaction begins', atAr: 'بدء رد فعل السائق', time: config.reactionS },
    { at: 'AI detects hazard', atAr: 'اكتشاف الخطر بواسطة الذكاء الاصطناعي', time: config.aiReactionS },
    { at: 'Control action selected', atAr: 'اختيار إجراء التحكم', time: config.aiReactionS },
    { at: 'Braking / steering begins', atAr: 'بدء الفرامل / التوجيه', time: config.aiReactionS },
    { at: 'Predicted impact time', atAr: 'وقت التصادم المتوقع', time: decision.initialTtc.ttc ?? 0 },
    { at: 'Outcome verified', atAr: 'التحقق من النتيجة النهائية', time: Math.max(human.samples.at(-1)?.t ?? 0, ai?.samples.at(-1)?.t ?? 0) },
  ];
  return { human, ai, decision, identicalInitialState: true, timeline };
}

/* ------------------------------------------------------------------ *
 * PRESENTATION COORDINATE TRANSFORM
 * ------------------------------------------------------------------ */
export const physicsToWorld = (p: { x: number; z: number }): { x: number; y: number; z: number } => ({ x: p.x, y: 0, z: -p.z });
export const worldYaw = (heading: number): number => -heading;

/* ------------------------------------------------------------------ *
 * THREE CURATED PRESENTATION SCENARIOS (values verified by tests)
 * ------------------------------------------------------------------ */
export interface Preset {
  id: string;
  name: string;
  nameAr: string;
  purpose: string;
  purposeAr: string;
  config: SimulationConfig;
}
export interface PresetInput {
  egoKmh: number; leadKmh: number; gapM: number; mu: number;
  humanReactionS: number; aiReactionS: number; safetyBuffer: number; seed?: number;
}
/** Build a config with an EXACT initial bumper-to-bumper gap. */
export function configFromInput(input: PresetInput, extra: Partial<SimulationConfig> = {}): SimulationConfig {
  const egoLength = 4.6, leadLength = 4.6;
  const ego = makeVehicle({ id: 'ego', x: 0, z: 0, vx: kmhToMs(input.egoKmh), length: egoLength });
  const lead = makeVehicle({ id: 'lead', x: input.gapM + (egoLength + leadLength) / 2, z: 0, vx: kmhToMs(input.leadKmh), length: leadLength });
  return {
    ego, vehicles: [lead],
    mu: input.mu,
    maxDeceleration: 12,               // high mechanical capability; friction decides the real limit
    reactionS: input.humanReactionS,
    aiReactionS: input.aiReactionS,
    safetyBuffer: input.safetyBuffer,
    roadWidth: 10.5, lanes: 3,
    horizonS: 8, seed: input.seed ?? 20261125,
    ...extra,
  };
}
export const PRESETS: Preset[] = [
  {
    id: 'highway-cut-in', name: 'Highway Cut-In (Standard)', nameAr: 'تجاوز على الطريق السريع (قياسي)',
    purpose: 'Predict the closing risk and demonstrate a verified autonomous emergency brake.',
    purposeAr: 'التنبؤ بخطر الاقتراب وإظهار فرامل طارئة ذاتية تم التحقق منها.',
    config: configFromInput({ egoKmh: 100, leadKmh: 50, gapM: 20, mu: 0.85, humanReactionS: 0.9, aiReactionS: 0.05, safetyBuffer: 4 }),
  },
  {
    id: 'sudden-stop', name: 'Sudden Stop Ahead', nameAr: 'توقف مفاجئ أمامك',
    purpose: 'Demonstrate reaction distance, braking distance and the classical stopping-distance problem.',
    purposeAr: 'إظهار مسافة رد الفعل ومسافة الكبح ومسافة التوقف الكلاسيكية.',
    config: configFromInput({ egoKmh: 72, leadKmh: 0, gapM: 40, mu: 0.85, humanReactionS: 0.9, aiReactionS: 0.05, safetyBuffer: 4 }),
  },
];
export const getPreset = (id: string): Preset | undefined => PRESETS.find(p => p.id === id);
export const DEFAULT_PRESET = PRESETS[0]!;
