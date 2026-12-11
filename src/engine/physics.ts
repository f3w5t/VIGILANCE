import { log } from '../utils/logger';
/**
 * Explainable 2-D collision avoidance model. SI units are used internally.
 * The ego vehicle follows a kinematic bicycle model; surrounding vehicles
 * follow constant longitudinal speed. This is a teaching model, not a tire,
 * suspension, or safety-certified vehicle model.
 */
export type Strategy = 'maintain' | 'brake' | 'steer-left' | 'steer-right' | 'combined' | 'controller';
export interface Vehicle { id: string; x: number; y: number; speed: number; heading: number; length: number; width: number; massKg: number; }
export interface Obstacle { id: string; x: number; y: number; length: number; width: number; }
export interface Scenario {
  id: string; name: string; description: string; ego: Vehicle; vehicles: Vehicle[]; obstacles: Obstacle[];
  roadWidth: number; lanes: number; reactionS: number; friction: number; maxBrake: number;
  maxSteerDeg: number; wheelbase: number; horizonS: number; durationS: number; dt: number; marginM: number; maxLateralAccel: number;
}
export interface VehicleState extends Vehicle { acceleration: number; lateralAcceleration: number; distanceTravelled: number; }
export interface MotionSample { t: number; ego: VehicleState; separationM: number; ttcS: number | null; }
export interface SimulationResult {
  scenario: Scenario; strategy: Strategy; samples: MotionSample[]; egoSamples: MotionSample[];
  collision: boolean; collisionTime: number | null; collisionWith: string | null; roadViolation: boolean;
  minimumSeparation: number; closestTime: number; finalSpeed: number; stoppingDistance: number;
  actualStoppingDistance: number | null; actualStoppingTime: number | null;
  brakingDistance: number; reactionDistance: number; stoppingTime: number; maxAcceleration: number;
  maxLateralAcceleration: number; interventionDuration: number; status: 'safe' | 'collision' | 'road-violation' | 'no-safe-maneuver';
}
export interface Candidate { strategy: Strategy; label: string; result: SimulationResult; safe: boolean; cost: number; explanation: string; }
export interface Decision { selected: Strategy | null; foundSafe: boolean; reason: string; candidates: Candidate[]; evaluations: number; }

export const G = 9.80665;
const clamp = (n: number, lo: number, hi: number) => Math.min(hi, Math.max(lo, n));
export const kmhToMs = (v: number) => Math.max(0, v) / 3.6;
export const msToKmh = (v: number) => Math.max(0, v) * 3.6;
export const maxFrictionBrake = (mu: number) => Math.max(0, mu) * G;

const ego = (x: number, y: number, speed: number, heading = 0): Vehicle => ({ id: 'ego', x, y, speed, heading, length: 4.6, width: 1.9, massKg: 1500 });
const other = (id: string, x: number, y: number, speed: number, heading = 0): Vehicle => ({ id, x, y, speed, heading, length: 4.6, width: 1.9, massKg: 1500 });
const block = (id: string, x: number, y: number, length = 1.2, width = 1.2): Obstacle => ({ id, x, y, length, width });
const base = (id: string, name: string, description: string, e: Vehicle, vehicles: Vehicle[] = [], obstacles: Obstacle[] = []): Scenario => ({
  id, name, description, ego: e, vehicles, obstacles, roadWidth: 10.5, lanes: 3, reactionS: 0.7,
  friction: 0.85, maxBrake: 8.0, maxSteerDeg: 28, wheelbase: 2.8, horizonS: 5, durationS: 8, dt: 0.05, marginM: 0.35, maxLateralAccel: 3.2,
});
export const SCENARIOS: Scenario[] = [
  base('stationary', 'Sudden stationary obstacle', 'A stopped hazard blocks the ego lane.', ego(0, 0, kmhToMs(72)), [], [block('debris', 45, 0)]),
  base('rear-end', 'Rear-end risk', 'A slower vehicle is moving ahead in the same lane.', ego(0, 0, kmhToMs(90)), [other('lead', 29, 0, kmhToMs(35))]),
  base('multi-hazard', 'Multiple moving vehicles', 'Two moving vehicles and a stationary obstacle constrain the available paths.', ego(0, 0, kmhToMs(70)), [other('traffic', 25, 3.5, kmhToMs(60)),other('traffic-2',42,-3.5,kmhToMs(52))], [block('debris', 29, 0)]),
  base('safe', 'Safe following', 'A clear road tests whether the controller avoids unnecessary intervention.', ego(0, 0, kmhToMs(55)), [other('lead', 80, 0, kmhToMs(55))]),
  { ...base('emergency', 'Emergency braking', 'A fast-closing hazard tests full-pressure braking and stopping-distance limits.', ego(0,0,kmhToMs(100)),[],[block('debris',46,0)]), reactionS:0.45 },
  { ...base('high-speed', 'High-speed obstacle avoidance', 'A high-speed approach tests the combined braking and steering envelope.', ego(0,0,kmhToMs(120)),[],[block('barrier',67,0,1,2)]), reactionS:0.5 },
];
export const DEFAULT_SCENARIO = SCENARIOS[0];
export const SCENARIO_PRESETS: Scenario[] = [...SCENARIOS];
export const cloneScenario = (scenario: Scenario): Scenario => structuredClone(scenario);

export function validateScenario(s: Scenario): string[] {
  const errors: string[] = [];
  const finite = (value: number) => Number.isFinite(value);
  if (!finite(s.ego.speed) || s.ego.speed < 0) errors.push('Ego speed must be finite and non-negative.');
  if (![s.ego.x, s.ego.y, s.ego.heading, s.ego.length, s.ego.width, s.ego.massKg].every(finite) || s.ego.length <= 0 || s.ego.width <= 0 || s.ego.massKg<=0) errors.push('Ego position, heading, dimensions, and mass must be finite and physically positive.');
  for (const vehicle of s.vehicles) if (![vehicle.x, vehicle.y, vehicle.speed, vehicle.heading, vehicle.length, vehicle.width,vehicle.massKg].every(finite) || vehicle.speed < 0 || vehicle.length <= 0 || vehicle.width <= 0 || vehicle.massKg<=0) errors.push(`Vehicle ${vehicle.id} has invalid state, mass, or dimensions.`);
  for (const hazard of s.obstacles) if (![hazard.x, hazard.y, hazard.length, hazard.width].every(finite) || hazard.length <= 0 || hazard.width <= 0) errors.push(`Obstacle ${hazard.id} has invalid position or dimensions.`);
  if (!finite(s.reactionS) || s.reactionS < 0 || !finite(s.friction) || s.friction < 0 || !finite(s.maxBrake) || s.maxBrake <= 0) errors.push('Reaction time, friction, and braking capability are outside their valid ranges.');
  if (!finite(s.roadWidth) || s.roadWidth <= 0 || !Number.isInteger(s.lanes) || s.lanes < 1) errors.push('Road width and lane count are invalid.');
  if (!finite(s.dt) || s.dt <= 0 || s.dt > 0.2 || !finite(s.durationS) || s.durationS <= 0 || s.durationS > 120 || !finite(s.horizonS) || s.horizonS <= 0 || s.horizonS > 120) errors.push('Time step must be in (0, 0.2] s; duration and horizon must be in (0, 120] s.');
  if (!finite(s.wheelbase) || s.wheelbase <= 0 || !finite(s.maxSteerDeg) || s.maxSteerDeg < 0 || s.maxSteerDeg > 45) errors.push('Wheelbase and steering limits are invalid.');
  if (!finite(s.maxLateralAccel) || s.maxLateralAccel <= 0) errors.push('Maximum lateral acceleration must be finite and positive.');
  return errors;
}

type Box = { x: number; y: number; heading: number; length: number; width: number };
/** Oriented-rectangle overlap using the separating-axis theorem. */
export function rectanglesOverlap(a: Box, b: Box): boolean {
  const axes = [a.heading, a.heading + Math.PI / 2, b.heading, b.heading + Math.PI / 2];
  const corners = (o: Box) => {
    const c = Math.cos(o.heading), si = Math.sin(o.heading), hx = o.length / 2, hy = o.width / 2;
    return [[-hx,-hy],[hx,-hy],[hx,hy],[-hx,hy]].map(([x,y]) => [o.x + x! * c - y! * si, o.y + x! * si + y! * c]);
  };
  const ac = corners(a), bc = corners(b);
  return axes.every(angle => {
    const nx = Math.cos(angle), ny = Math.sin(angle);
    const ap = ac.map(p => p[0]! * nx + p[1]! * ny), bp = bc.map(p => p[0]! * nx + p[1]! * ny);
    return Math.max(...ap) >= Math.min(...bp) && Math.max(...bp) >= Math.min(...ap);
  });
}
const boxOf = (v: Vehicle | VehicleState): Box => ({ x: v.x, y: v.y, heading: v.heading, length: v.length, width: v.width });
function separation(a: Box, b: Box): number {
  const axes = [a.heading, a.heading + Math.PI/2, b.heading, b.heading + Math.PI/2];
  const gaps = axes.map(angle => {
    const nx=Math.cos(angle), ny=Math.sin(angle);
    const center=Math.abs((b.x-a.x)*nx+(b.y-a.y)*ny);
    const radius=(o:Box)=>o.length/2*Math.abs(Math.cos(o.heading-angle))+o.width/2*Math.abs(Math.sin(o.heading-angle));
    return center-radius(a)-radius(b);
  });
  const positiveGaps=gaps.filter(gap=>gap>0);
  return positiveGaps.length ? Math.min(...positiveGaps) : 0;
}
export function rectangularClearance(a: Vehicle | VehicleState, b: Vehicle | VehicleState | Obstacle): number {
  const second='heading' in b?boxOf(b):{...b,heading:0};
  return separation(boxOf(a),second);
}
export function timeToCollision(gap: number, closingSpeed: number): number | null {
  if (gap <= 0) return 0;
  if (closingSpeed <= 0 || !Number.isFinite(gap) || !Number.isFinite(closingSpeed)) return null;
  return gap / closingSpeed;
}
export function stoppingDistance(speed: number, decel: number, reactionS = 0): number {
  if (![speed, decel, reactionS].every(Number.isFinite) || speed < 0 || decel <= 0 || reactionS < 0) return Infinity;
  return speed * reactionS + speed ** 2 / (2 * decel);
}

function advanceVehicle(v: VehicleState, dt: number, brake: number, steerRad: number, wheelbase: number): VehicleState {
  // Semi-implicit speed/yaw update with mean-speed translational distance.
  const a = v.speed > 0 ? -brake : 0;
  const moveTime = brake > 0 ? Math.min(dt,v.speed/brake) : dt;
  const speed = Math.max(0, v.speed + a * moveTime);
  const yawRate = (speed / wheelbase) * Math.tan(steerRad);
  const heading = v.heading + yawRate * moveTime;
  const meanSpeed = (v.speed + speed) / 2;
  return { ...v, x: v.x + meanSpeed * Math.cos(heading) * moveTime, y: v.y + meanSpeed * Math.sin(heading) * moveTime, speed, heading, acceleration: a, lateralAcceleration: speed * yawRate, distanceTravelled: v.distanceTravelled + meanSpeed * moveTime };
}
function initialize(v: Vehicle): VehicleState { return { ...v, acceleration: 0, lateralAcceleration: 0, distanceTravelled: 0 }; }
export function relativeClosingSpeed(egoState: Vehicle, otherState: Vehicle): number {
  const dx = otherState.x - egoState.x, dy = otherState.y - egoState.y, distance = Math.hypot(dx,dy);
  if (distance < 1e-8) return Infinity;
  const ownVx = egoState.speed * Math.cos(egoState.heading), ownVy = egoState.speed * Math.sin(egoState.heading);
  const otherVx = otherState.speed * Math.cos(otherState.heading), otherVy = otherState.speed * Math.sin(otherState.heading);
  return ((ownVx-otherVx)*dx+(ownVy-otherVy)*dy)/distance;
}
function ttcFor(egoState: VehicleState, others: VehicleState[], obstacles: Obstacle[] = []): number | null {
  const ownVx = egoState.speed * Math.cos(egoState.heading), ownVy = egoState.speed * Math.sin(egoState.heading);
  let best: number | null = null;
  const staticTargets: VehicleState[] = obstacles.map(o => ({ id:o.id,x:o.x,y:o.y,speed:0,heading:0,length:o.length,width:o.width,massKg:0,acceleration:0,lateralAcceleration:0,distanceTravelled:0 }));
  for (const otherState of [...others,...staticTargets]) {
    const dx = otherState.x - egoState.x, dy = otherState.y - egoState.y;
    const distance = Math.hypot(dx, dy); if (distance < 1e-8) return 0;
    const closing = ((ownVx - otherState.speed * Math.cos(otherState.heading)) * dx + (ownVy - otherState.speed * Math.sin(otherState.heading)) * dy) / distance;
    const ttc = timeToCollision(distance - (egoState.length + otherState.length) / 2, closing);
    if (ttc !== null && (best === null || ttc < best)) best = ttc;
  }
  return best;
}

export function simulate(scenario: Scenario, strategy: Strategy, durationS = scenario.horizonS): SimulationResult {
  const errors = validateScenario(scenario); if (errors.length) throw new RangeError(errors.join(' '));
  if (!Number.isFinite(durationS) || durationS <= 0) throw new RangeError('Simulation duration must be finite and positive.');
  const minFeature = Math.min(scenario.ego.length, scenario.ego.width, ...scenario.vehicles.flatMap(v => [v.length, v.width]), ...scenario.obstacles.flatMap(o => [o.length, o.width]));
  const maxRelativeSpeed = Math.max(scenario.ego.speed + Math.max(0, ...scenario.vehicles.map(v => v.speed)), 0.1);
  const geometryStep = minFeature / (4 * maxRelativeSpeed);
  const dt = Math.max(1e-4, Math.min(scenario.dt, 0.05, geometryStep)), horizon = Math.min(durationS, 120);
  const e0 = initialize(scenario.ego), moving = scenario.vehicles.map(initialize);
  let e = e0, traffic = moving, collision = false, collisionTime: number | null = null, collisionWith: string | null = null, roadViolation = false;
  let minimumSeparation = Infinity, closestTime = Number.NaN, maxAcceleration = 0, maxLateralAcceleration = 0, interventionDuration = 0;
  let brakingDistanceValue = Infinity;
  const samples: MotionSample[] = [{ t: 0, ego: e, separationM: Infinity, ttcS: ttcFor(e, traffic, scenario.obstacles) }];
  let elapsed=0;
  while (elapsed < horizon-1e-12) {
    let stepDt=Math.min(dt,horizon-elapsed);
    if(elapsed<scenario.reactionS && elapsed+stepDt>scenario.reactionS) stepDt=scenario.reactionS-elapsed;
    const t=elapsed+stepDt; const active = elapsed + 1e-9 >= scenario.reactionS;
    const steerSign = strategy === 'steer-left' ? -1 : strategy === 'steer-right' ? 1 : strategy === 'combined' ? (scenario.ego.y >= 0 ? -1 : 1) : 0;
    const useBrake = active && (strategy === 'brake' || strategy === 'combined' || strategy === 'controller');
    // A bounded steering pulse followed by counter-steer straightens the bicycle model
    // after a lane-change maneuver; holding full lock for the entire horizon is not a
    // plausible lane-change action and would drive the vehicle in a tight circle.
    const maneuverElapsed = t - scenario.reactionS;
    const steeringPhase = maneuverElapsed < 1.0 ? 1 : maneuverElapsed < 2.0 ? -1 : 0;
    const frictionCap=maxFrictionBrake(scenario.friction);
    const lateralCap=Math.min(scenario.maxLateralAccel,frictionCap);
    const requestedSteer=steerSign*steeringPhase*scenario.maxSteerDeg*Math.PI/180;
    const speedForSteer=Math.max(e.speed,0.1);
    const lateralSteerCap=Math.atan(lateralCap*scenario.wheelbase/(speedForSteer*speedForSteer));
    const steer=active?clamp(requestedSteer,-lateralSteerCap,lateralSteerCap):0;
    const plannedLateralAccel=speedForSteer*speedForSteer/scenario.wheelbase*Math.abs(Math.tan(steer));
    const combinedBrakeCap=Math.sqrt(Math.max(0,frictionCap*frictionCap-plannedLateralAccel*plannedLateralAccel));
    const brake = useBrake ? Math.min(scenario.maxBrake, combinedBrakeCap) : 0;
    const nextE = advanceVehicle(e, stepDt, brake, steer, scenario.wheelbase);
    const nextTraffic = traffic.map(v => advanceVehicle(v, stepDt, 0, 0, scenario.wheelbase));
    const halfRoad = scenario.roadWidth / 2;
    const lateralHalfExtent = Math.abs(Math.sin(nextE.heading)) * nextE.length / 2 + Math.abs(Math.cos(nextE.heading)) * nextE.width / 2;
    if (Math.abs(nextE.y) + lateralHalfExtent > halfRoad + 1e-9) roadViolation = true;
    const hazards: Array<{ id: string; box: Box }> = [
      ...scenario.obstacles.map(o => ({ id: o.id, box: { ...o, heading: 0 } })),
      ...nextTraffic.map(v => ({ id: v.id, box: boxOf(v) })),
    ];
    for (const hazard of hazards) {
      const gap = separation(boxOf(nextE), hazard.box);
      if (gap < minimumSeparation) { minimumSeparation = gap; closestTime = t; }
      if (rectanglesOverlap(boxOf(nextE), hazard.box) && !collision) { collision = true; collisionTime = t; collisionWith = hazard.id; }
    }
    if (brake > 0 || Math.abs(steer) > 1e-9) interventionDuration += stepDt;
    maxAcceleration = Math.max(maxAcceleration, Math.abs(nextE.acceleration));
    maxLateralAcceleration = Math.max(maxLateralAcceleration, Math.abs(nextE.lateralAcceleration));
    e = nextE; traffic = nextTraffic;
    samples.push({ t, ego: e, separationM: minimumSeparation, ttcS: ttcFor(e, traffic, scenario.obstacles) });
    elapsed=t;
    if (collision) break;
  }
  const effectiveBrake = Math.min(scenario.maxBrake, maxFrictionBrake(scenario.friction));
  const reactionDistance = e0.speed * scenario.reactionS;
  brakingDistanceValue = e0.speed<=0 ? 0 : effectiveBrake > 0 ? e0.speed ** 2 / (2 * effectiveBrake) : Infinity;
  const stoppingTime = e0.speed<=0 ? 0 : scenario.reactionS + (effectiveBrake > 0 ? e0.speed / effectiveBrake : Infinity);
  let actualStoppingDistance:number|null=null,actualStoppingTime:number|null=null;
  if(e0.speed<=1e-9){actualStoppingDistance=0;actualStoppingTime=0;}
  else for(let i=1;i<samples.length;i++){
    const previous=samples[i-1]!,sample=samples[i]!;
    if(sample.ego.speed<=1e-9&&previous.ego.speed>0){
      actualStoppingDistance=sample.ego.distanceTravelled;
      const deceleration=-sample.ego.acceleration;
      const stopWithin=deceleration>0?previous.ego.speed/deceleration:sample.t-previous.t;
      actualStoppingTime=previous.t+Math.min(sample.t-previous.t,stopWithin);
      break;
    }
  }
  const foundCollision = collision;
  const status = foundCollision ? 'collision' : roadViolation ? 'road-violation' : minimumSeparation < scenario.marginM ? 'no-safe-maneuver' : 'safe';
  return { scenario, strategy, samples, egoSamples: samples, collision: foundCollision, collisionTime, collisionWith, roadViolation,
    minimumSeparation: Number.isFinite(minimumSeparation) ? minimumSeparation : Infinity, closestTime,
    finalSpeed: e.speed, stoppingDistance: reactionDistance + brakingDistanceValue,
    actualStoppingDistance, actualStoppingTime, brakingDistance: brakingDistanceValue,
    reactionDistance, stoppingTime, maxAcceleration, maxLateralAcceleration, interventionDuration, status };
}

const LABELS: Record<Strategy, string> = { maintain: 'Maintain', brake: 'Brake', 'steer-left': 'Steer left', 'steer-right': 'Steer right', combined: 'Brake + steer', controller: 'Physics controller' };
export function compareStrategies(s: Scenario): Candidate[] {
  const strategies: Strategy[] = ['maintain', 'brake', 'steer-left', 'steer-right', 'combined'];
  return strategies.map(strategy => {
    const result = simulate(s, strategy);
    const safe = !result.collision && !result.roadViolation && result.minimumSeparation >= s.marginM;
    // Collision and boundary penalties dominate normalized deviation and effort.
    const clearanceRisk=Number.isFinite(result.minimumSeparation)?Math.min(1,Math.max(s.marginM,0.1)/(Math.max(s.marginM,0.1)+Math.max(0,result.minimumSeparation))):0;
    const pathDeviation=Math.abs(result.samples.at(-1)!.ego.y-s.ego.y)/s.roadWidth;
    const longitudinalEffort=result.maxAcceleration/Math.max(s.maxBrake,0.1);
    const lateralEffort=result.maxLateralAcceleration/Math.max(s.maxLateralAccel,0.1);
    const interventionEffort=result.interventionDuration/Math.max(s.horizonS,0.1);
    const cost = (result.collision ? 1_000_000 : 0) + (result.roadViolation ? 500_000 : 0) +
      1_000*clearanceRisk + 10*pathDeviation + 5*longitudinalEffort + 3*lateralEffort + 2*interventionEffort;
    return { strategy, label: LABELS[strategy], result, safe, cost, explanation: safe ? 'No collision, clearance-margin breach, or road-boundary violation in the prediction horizon.' : result.collision ? `Collision predicted with ${result.collisionWith ?? 'a hazard'} at ${result.collisionTime?.toFixed(2)} s.` : result.roadViolation ? 'Candidate leaves the modeled road boundary.' : `Minimum clearance is below the ${s.marginM.toFixed(2)} m configured margin.` };
  });
}
export function planManeuver(s: Scenario, evaluated = compareStrategies(s)): Decision {
  const candidates = evaluated; const safe = candidates.filter(c => c.safe).sort((a,b) => a.cost-b.cost);
  const selected = safe[0]?.strategy ?? null;
  const decision = { selected, foundSafe: selected !== null, reason: selected === null ? 'No safe candidate exists in the tested action set and prediction horizon; collision avoidance is not guaranteed.' : `Selected ${LABELS[selected]}: it is safe over the tested horizon and has the lowest cost under the stated penalties and effort weights.`, candidates, evaluations: candidates.length };
  log.info('ai.strategy', 'maneuver decision evaluated', { selected, foundSafe: decision.foundSafe, evaluations: decision.evaluations, reason: decision.reason });
  return decision;
}
export function stateAtTime(result: SimulationResult, t: number): VehicleState {
  if (t <= result.samples[0]!.t) return result.samples[0]!.ego;
  const hi = result.samples.findIndex(s => s.t >= t);
  if (hi < 0) return result.samples.at(-1)!.ego;
  const a = result.samples[hi - 1]!, b = result.samples[hi]!; const f = (t - a.t) / Math.max(1e-9, b.t-a.t);
  return { ...b.ego, x: a.ego.x + f * (b.ego.x-a.ego.x), y: a.ego.y + f * (b.ego.y-a.ego.y), speed: a.ego.speed + f*(b.ego.speed-a.ego.speed), heading: a.ego.heading+f*(b.ego.heading-a.ego.heading), acceleration:a.ego.acceleration+f*(b.ego.acceleration-a.ego.acceleration), lateralAcceleration:a.ego.lateralAcceleration+f*(b.ego.lateralAcceleration-a.ego.lateralAcceleration), distanceTravelled:a.ego.distanceTravelled+f*(b.ego.distanceTravelled-a.ego.distanceTravelled) };
}
export function formatNumber(value: number, digits = 1): string { return Number.isFinite(value) ? new Intl.NumberFormat('en-US', { maximumFractionDigits: digits, minimumFractionDigits: digits }).format(value) : '—'; }
