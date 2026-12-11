import { log } from '../utils/logger';
/**
 * Live (incremental, closed-loop-capable) simulation runtime for "AI Live Simulation".
 *
 * Unlike `simulate()` in physics.ts (which precomputes a whole trajectory for the Legacy Physics Lab),
 * this module advances the world ONE FIXED TIMESTEP at a time from externally supplied controls
 * (steering, throttle, brake). It does not modify or depend on `simulate()`; it only reuses the
 * legacy geometry helpers and scenario definitions.
 *
 * Conventions (SI units): x forward, y LEFT, heading counter-clockwise from +x, as in physics.ts.
 * Steering +1 = full left (counter-clockwise), -1 = full right.
 *
 * Model limits (honest scope): a 2-D kinematic bicycle model with a rate-limited steering actuator,
 * a friction-circle cap on combined braking/driving + lateral demand, simple rolling/aerodynamic
 * resistance and a top-speed cap. There is NO tyre slip, suspension, load transfer or reversing.
 * On the first collision the ego is stopped in place (no impact dynamics). Not safety-certified.
 *
 * Everything here is pure TypeScript (no DOM, no three.js) so it is unit-testable in Node.
 * NOTE: LiveState contains simulator GROUND TRUTH. It must never be sent to the AI worker.
 */
import { G, SCENARIOS, SCENARIO_PRESETS, kmhToMs, rectanglesOverlap, rectangularClearance, validateScenario } from './physics.ts';
import type { Scenario, Vehicle } from './physics.ts';

export const LIVE_DT = 0.01;               // fixed simulation step: 100 Hz
export const MAX_FRAME_S = 0.1;            // longest wall-clock gap simulated in one browser frame
export const MAX_STEPS_PER_ADVANCE = 64;   // spiral-of-death guard
const ACCUMULATOR_EPS = 1e-9;
export const MAX_EVENTS = 50;

export interface LiveControls { steering: number; throttle: number; brake: number }
export const ZERO_CONTROLS: LiveControls = Object.freeze({ steering: 0, throttle: 0, brake: 0 });

/**
 * Minimum surface clearance requested by the scenario for the Python planner.
 * The planner separately inflates tracked OBBs using sensor uncertainty and adds
 * its own numerical reserve. Do not replace this with a multi-metre lane gap:
 * that makes an adjacent lane physically impossible on the modeled road.
 */
export function plannerRequiredClearanceM(scenario: Pick<Scenario, 'marginM'>): number {
  return Number.isFinite(scenario.marginM) && scenario.marginM > 0 ? scenario.marginM : 0.35;
}

export interface LiveParams {
  wheelbase: number;         // m
  maxSteerRad: number;       // rad, full-lock road-wheel angle
  steerRateRadS: number;     // rad/s, steering actuator slew limit
  maxLateralAccel: number;   // m/s^2 comfort/handling cap
  friction: number;          // tyre-road coefficient used for the friction circle
  maxBrakeDecel: number;     // m/s^2 at brake = 1 (before the friction cap)
  maxAccel: number;          // m/s^2 at throttle = 1 from rest (before the friction cap)
  maxSpeed: number;          // m/s hard cap; drive force fades to zero toward it
  rollingResistance: number; // m/s^2 while moving
  dragCoeff: number;         // 1/m, aerodynamic decel = dragCoeff * v^2
}
export const DEFAULT_LIVE_EXTRAS = Object.freeze({ steerRateRadS: 0.6, maxAccel: 5, maxSpeed: 70, rollingResistance: 0.15, dragCoeff: 0.0004 });

export function paramsFromScenario(s: Scenario, overrides: Partial<LiveParams> = {}): LiveParams {
  const p: LiveParams = {
    wheelbase: s.wheelbase, maxSteerRad: (s.maxSteerDeg * Math.PI) / 180, maxLateralAccel: s.maxLateralAccel,
    friction: s.friction, maxBrakeDecel: s.maxBrake, ...DEFAULT_LIVE_EXTRAS, ...overrides,
  };
  const positive: (keyof LiveParams)[] = ['wheelbase', 'steerRateRadS', 'maxLateralAccel', 'maxBrakeDecel', 'maxAccel', 'maxSpeed'];
  for (const k of positive) if (!Number.isFinite(p[k]) || p[k] <= 0) throw new RangeError(`Live parameter ${k} must be finite and positive.`);
  for (const k of ['maxSteerRad', 'friction', 'rollingResistance', 'dragCoeff'] as const) if (!Number.isFinite(p[k]) || p[k] < 0) throw new RangeError(`Live parameter ${k} must be finite and non-negative.`);
  return p;
}

export interface LiveVehicle { id: string; x: number; y: number; heading: number; speed: number; length: number; width: number; massKg: number; distanceTravelled: number }
export interface LiveEgo extends LiveVehicle {
  steerAngle: number;          // rad, steering actuator state (rate-limited command)
  effectiveSteer: number;      // rad, road-wheel angle actually used after the grip limit (what the wheels show)
  acceleration: number;        // m/s^2 along heading, net
  lateralAcceleration: number; // m/s^2
  applied: LiveControls;       // sanitised controls used in the most recent step
}
export type LiveStatus = 'running' | 'collided';
export interface LiveEvent { t: number; step: number; type: 'collision' | 'road-departure' | 'road-return'; with?: string; impactSpeed?: number }
export interface LiveState { step: number; time: number; ego: LiveEgo; traffic: LiveVehicle[]; status: LiveStatus; offRoad: boolean; events: LiveEvent[] }

const clamp = (n: number, lo: number, hi: number) => Math.min(hi, Math.max(lo, n));

/** Finite values are clamped to their range; non-finite values are rejected (never applied). */
export function sanitizeControls(c: LiveControls): LiveControls {
  if (!c || !Number.isFinite(c.steering) || !Number.isFinite(c.throttle) || !Number.isFinite(c.brake)) throw new RangeError('Live controls must be finite numbers.');
  return { steering: clamp(c.steering, -1, 1), throttle: clamp(c.throttle, 0, 1), brake: clamp(c.brake, 0, 1) };
}

const lateralHalfExtent = (v: { heading: number; length: number; width: number }) => (v.length / 2) * Math.abs(Math.sin(v.heading)) + (v.width / 2) * Math.abs(Math.cos(v.heading));
const toLive = (v: Vehicle): LiveVehicle => ({ id: v.id, x: v.x, y: v.y, heading: v.heading, speed: v.speed, length: v.length, width: v.width, massKg: v.massKg, distanceTravelled: 0 });

export function createLiveState(s: Scenario): LiveState {
  const errors = validateScenario(s); if (errors.length) throw new RangeError(errors.join(' '));
  const ego: LiveEgo = { ...toLive(s.ego), steerAngle: 0, effectiveSteer: 0, acceleration: 0, lateralAcceleration: 0, applied: { ...ZERO_CONTROLS } };
  const offRoad = Math.abs(ego.y) + lateralHalfExtent(ego) > s.roadWidth / 2;
  return { step: 0, time: 0, ego, traffic: s.vehicles.map(toLive), status: 'running', offRoad, events: [] };
}

/** Advance only the ego by one step. Pure. */
function advanceEgo(e: LiveEgo, c: LiveControls, dt: number, p: LiveParams): LiveEgo {
  // Steering actuator: slew toward the commanded angle at a bounded rate.
  const target = c.steering * p.maxSteerRad;
  const steerAngle = e.steerAngle + clamp(target - e.steerAngle, -p.steerRateRadS * dt, p.steerRateRadS * dt);
  // Grip limit on the effective road-wheel angle: v^2/L * tan(delta) <= min(comfort cap, mu*g).
  const frictionCap = p.friction * G;
  const lateralCap = Math.min(p.maxLateralAccel, frictionCap);
  const v0 = e.speed;
  const gripAngle = Math.atan((lateralCap * p.wheelbase) / Math.max(v0 * v0, 1e-6));
  const effectiveSteer = clamp(steerAngle, -gripAngle, gripAngle);
  const aLat0 = (v0 * v0 / p.wheelbase) * Math.tan(effectiveSteer);
  // Friction circle: whatever lateral grip is used is unavailable for longitudinal force.
  const longCap = Math.sqrt(Math.max(0, frictionCap * frictionCap - aLat0 * aLat0));
  const fade = Math.max(0, 1 - (v0 / p.maxSpeed) ** 2);
  const drive = Math.min(c.throttle * p.maxAccel * fade, longCap);
  const brake = Math.min(c.brake * p.maxBrakeDecel, longCap);
  const resist = v0 > 0 ? p.rollingResistance + p.dragCoeff * v0 * v0 : 0;
  const net = drive - brake - resist;
  // Longitudinal update, never reversing: if the car would stop mid-step it moves only until it stops.
  let v1 = v0 + net * dt, moveTime = dt;
  if (v1 <= 0) { v1 = 0; moveTime = net < 0 && v0 > 0 ? v0 / -net : 0; }
  if (v1 > p.maxSpeed) v1 = p.maxSpeed;
  const yawRate = (v1 / p.wheelbase) * Math.tan(effectiveSteer);
  const heading = e.heading + yawRate * moveTime;
  const mean = (v0 + v1) / 2;
  return {
    ...e, x: e.x + mean * Math.cos(heading) * moveTime, y: e.y + mean * Math.sin(heading) * moveTime, heading, speed: v1,
    steerAngle, effectiveSteer, acceleration: moveTime > 0 ? net : 0, lateralAcceleration: v1 * yawRate,
    distanceTravelled: e.distanceTravelled + mean * moveTime, applied: c,
  };
}

const advanceTraffic = (v: LiveVehicle, dt: number): LiveVehicle => ({ ...v, x: v.x + v.speed * Math.cos(v.heading) * dt, y: v.y + v.speed * Math.sin(v.heading) * dt, distanceTravelled: v.distanceTravelled + v.speed * dt });

/** One fixed step of the whole world. Pure: returns a new state and never mutates `prev`. */
export function stepLive(prev: LiveState, controls: LiveControls, dt: number, p: LiveParams, scenario: Scenario): LiveState {
  if (!Number.isFinite(dt) || dt <= 0 || dt > 0.1) throw new RangeError('Live step dt must be finite and in (0, 0.1] s.');
  const c = sanitizeControls(controls);
  const step = prev.step + 1, time = prev.time + dt;
  const frozen = prev.status === 'collided';
  let ego = frozen ? { ...prev.ego, applied: c } : advanceEgo(prev.ego, c, dt, p);
  const traffic = prev.traffic.map((v) => advanceTraffic(v, dt));
  let status: LiveStatus = prev.status, events = prev.events;
  const push = (ev: LiveEvent) => { events = [...events, ev].slice(-MAX_EVENTS); };
  if (!frozen) {
    const egoBox = { x: ego.x, y: ego.y, heading: ego.heading, length: ego.length, width: ego.width };
    const hit = traffic.find((v) => rectanglesOverlap(egoBox, v)) ?? scenario.obstacles.find((o) => rectanglesOverlap(egoBox, { ...o, heading: 0 }));
    if (hit) {
      push({ t: time, step, type: 'collision', with: hit.id, impactSpeed: ego.speed });
      status = 'collided'; ego = { ...ego, speed: 0, acceleration: 0, lateralAcceleration: 0 };
    }
  }
  const offRoad = Math.abs(ego.y) + lateralHalfExtent(ego) > scenario.roadWidth / 2;
  if (offRoad !== prev.offRoad) push({ t: time, step, type: offRoad ? 'road-departure' : 'road-return' });
  return { step, time, ego, traffic, status, offRoad, events };
}

/** Simulator GROUND TRUTH, for the dashboard only (clearly labelled there). Never an AI input. */
export function groundTruthNearest(state: LiveState, scenario: Scenario): { id: string; gapM: number } | null {
  let best: { id: string; gapM: number } | null = null;
  for (const v of state.traffic) { const gapM = rectangularClearance(state.ego, v); if (!best || gapM < best.gapM) best = { id: v.id, gapM }; }
  for (const o of scenario.obstacles) { const gapM = rectangularClearance(state.ego, o); if (!best || gapM < best.gapM) best = { id: o.id, gapM }; }
  return best;
}

export type ControlProvider = (time: number, dt: number) => LiveControls;
export interface LiveRenderVehicle { id: string; x: number; y: number; heading: number; speed: number; distanceTravelled: number }
export interface LiveRenderState { time: number; step: number; status: LiveStatus; alpha: number; ego: LiveRenderVehicle & { effectiveSteer: number }; traffic: LiveRenderVehicle[] }

const lerp = (a: number, b: number, t: number) => a + (b - a) * t;
const lerpAngle = (a: number, b: number, t: number) => { const d = Math.atan2(Math.sin(b - a), Math.cos(b - a)); return a + d * t; };
const lerpVehicle = (a: LiveVehicle, b: LiveVehicle, t: number): LiveRenderVehicle => ({ id: b.id, x: lerp(a.x, b.x, t), y: lerp(a.y, b.y, t), heading: lerpAngle(a.heading, b.heading, t), speed: lerp(a.speed, b.speed, t), distanceTravelled: lerp(a.distanceTravelled, b.distanceTravelled, t) });

export interface LiveSimOptions { dt?: number; params?: Partial<LiveParams>; maxFrameS?: number; maxStepsPerAdvance?: number }

/**
 * Fixed-timestep driver with an accumulator ("fix your timestep"). The simulated state depends ONLY on the
 * number of fixed steps taken and the controls supplied at each step, never on browser frame timing.
 * Rendering interpolates between the last two states using the leftover accumulator (alpha).
 */
export class LiveSimulation {
  readonly scenario: Scenario;
  readonly dt: number;
  readonly params: LiveParams;
  readonly maxFrameS: number;
  readonly maxStepsPerAdvance: number;
  state: LiveState;
  previous: LiveState;
  accumulator = 0;
  stats = { advances: 0, steps: 0, clampedFrames: 0, droppedSimSeconds: 0 };
  private initial: LiveState;

  constructor(scenario: Scenario, opts: LiveSimOptions = {}) {
    this.scenario = structuredClone(scenario);
    this.dt = opts.dt ?? LIVE_DT;
    if (!Number.isFinite(this.dt) || this.dt <= 0 || this.dt > 0.1) throw new RangeError('Live dt must be in (0, 0.1] s.');
    this.maxFrameS = opts.maxFrameS ?? MAX_FRAME_S; this.maxStepsPerAdvance = opts.maxStepsPerAdvance ?? MAX_STEPS_PER_ADVANCE;
    this.params = paramsFromScenario(this.scenario, opts.params);
    this.initial = createLiveState(this.scenario); this.state = this.initial; this.previous = this.initial;
  }

  /** Apply exactly one fixed step with the given controls. */
  step(controls: LiveControls): void {
    this.previous = this.state;
    this.state = stepLive(this.state, controls, this.dt, this.params, this.scenario);
    this.stats.steps++;
    if (this.state.status !== this.previous.status) log.warn('physics', 'simulation status changed', { from: this.previous.status, to: this.state.status, simTime: this.state.time, speedMps: this.state.ego.speed, positionM: { x: this.state.ego.x, y: this.state.ego.y } });
    if (this.state.offRoad !== this.previous.offRoad) log.warn('physics', this.state.offRoad ? 'vehicle left road bounds' : 'vehicle returned within road bounds', { simTime: this.state.time, lateralPositionM: this.state.ego.y });
    if (this.state.events.length > this.previous.events.length) log.info('physics', 'simulation event', this.state.events.at(-1));
  }

  /**
   * Convert elapsed wall-clock time into whole fixed steps. `provider` is called once per fixed step.
   * Wall gaps longer than maxFrameS (e.g. a background tab) are clamped, not simulated, and counted.
   */
  advance(wallDeltaS: number, provider: ControlProvider, timeScale = 1): number {
    if (!Number.isFinite(wallDeltaS) || wallDeltaS < 0) throw new RangeError('Wall-clock delta must be finite and non-negative.');
    if (!Number.isFinite(timeScale) || timeScale < 0) throw new RangeError('timeScale must be finite and non-negative.');
    this.stats.advances++;
    let wall = wallDeltaS;
    if (wall > this.maxFrameS) { this.stats.clampedFrames++; wall = this.maxFrameS; }
    this.accumulator += wall * timeScale;
    let n = 0;
    while (this.accumulator + ACCUMULATOR_EPS >= this.dt && n < this.maxStepsPerAdvance) { this.step(provider(this.state.time, this.dt)); this.accumulator -= this.dt; n++; }
    if (n === this.maxStepsPerAdvance && this.accumulator + ACCUMULATOR_EPS >= this.dt) { this.stats.droppedSimSeconds += this.accumulator; this.accumulator = 0; }
    if (this.accumulator < 0) this.accumulator = 0;
    return n;
  }

  get alpha(): number { return clamp(this.accumulator / this.dt, 0, 1); }

  /** Interpolated pose for smooth rendering at any display rate; does not alter the simulation. */
  renderState(): LiveRenderState {
    const a = this.alpha, s0 = this.previous, s1 = this.state;
    const ego = lerpVehicle(s0.ego, s1.ego, a);
    return { time: s1.time, step: s1.step, status: s1.status, alpha: a, ego: { ...ego, effectiveSteer: lerp(s0.ego.effectiveSteer, s1.ego.effectiveSteer, a) }, traffic: s1.traffic.map((v, i) => lerpVehicle(s0.traffic[i] ?? v, v, a)) };
  }

  /** Restore the exact initial state. Deterministic: the same controls then reproduce the same trajectory bit-for-bit. */
  reset(): void { this.state = this.initial; this.previous = this.initial; this.accumulator = 0; this.stats = { advances: 0, steps: 0, clampedFrames: 0, droppedSimSeconds: 0 }; }
}

// ---- Continuous road ("treadmill") helpers ------------------------------------------------------------------
// The road mesh is a long strip that follows the ego in whole multiples of the pattern period. Because every
// road marking is periodic with that period, shifting the strip by one period is visually identical: no pop,
// no teleport. These pure functions are unit-tested; the three.js code in components/liveRoad.ts uses them.
export const ROAD_PERIOD_M = 18;
export const ROAD_HALF_LENGTH_M = 450;

export function roadAnchorX(egoX: number, period = ROAD_PERIOD_M): number { return Math.round(egoX / period) * period + 0; }

/** Local x-centres of periodic dashes whose full length lies inside [-halfLength, +halfLength]. */
export function roadDashCenters(halfLength: number, period: number, dashLength: number): number[] {
  const out: number[] = [];
  for (let k = Math.ceil((-halfLength + dashLength / 2) / period); k * period + dashLength / 2 <= halfLength; k++) out.push(k * period);
  return out;
}

/** True when the strip anchored at `anchorX` spans at least `viewDistance` ahead of and behind the ego. */
export function roadCoversView(anchorX: number, egoX: number, viewDistance: number, halfLength = ROAD_HALF_LENGTH_M): boolean {
  return egoX - viewDistance >= anchorX - halfLength && egoX + viewDistance <= anchorX + halfLength;
}

// ---- Scenarios for live mode --------------------------------------------------------------------------------
const [stationary] = SCENARIOS;
const car = (id: string, x: number, y: number, speed: number): Vehicle => ({ id, x, y, speed, heading: 0, length: 4.6, width: 1.9, massKg: 1500 });
/** Empty road, ego at rest, two cars in the other lanes moving at constant speed, so manual control and traffic are both visible. */
export const LIVE_TEST_SCENARIO: Scenario = {
  ...stationary!, id: 'live-test-drive', name: 'Live test drive (empty road)',
  description: 'The ego starts at rest on an open road. Two cars travel at constant speed in the other lanes. For verifying live control.',
  ego: car('ego', 0, 0, 0), vehicles: [car('traffic-left', 40, 3.5, kmhToMs(50)), car('traffic-right', -25, -3.5, kmhToMs(80))], obstacles: [],
};
export const LIVE_REAR_APPROACH_SCENARIO: Scenario = {
  ...LIVE_TEST_SCENARIO,
  id: 'rear-approach',
  name: 'Rear approach — fast closing vehicle',
  description: 'A faster vehicle approaches from behind in the ego lane. The 360-degree radar should classify it as REAR and report positive closing speed.',
  ego: car('ego', 0, 0, kmhToMs(70)),
  vehicles: [car('fast-rear-approach', -38, 0, kmhToMs(110))],
  obstacles: [],
  horizonS: 5.0, durationS: 10.0,
};
export const LIVE_SCENARIOS: Scenario[] = [LIVE_TEST_SCENARIO, ...SCENARIO_PRESETS, LIVE_REAR_APPROACH_SCENARIO];
