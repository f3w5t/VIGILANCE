import { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import type { ReactNode } from 'react';
import { Activity, AlertTriangle, Calculator, Camera, CheckCircle2, Cpu, Crosshair, Eye, Loader2, Navigation, Pause, Play, Radar, RotateCcw, ShieldAlert, ShieldCheck, Sliders, Waves, XCircle } from 'lucide-react';
import LiveScene from './components/LiveScene';
import type { CameraMode } from './components/RoadScene';
import type { SensorViewToggles } from './components/LiveScene';
import { LIVE_SCENARIOS, LIVE_TEST_SCENARIO, LiveSimulation, groundTruthNearest, plannerRequiredClearanceM } from './engine/live';
import type { LiveEvent } from './engine/live';
import type { Scenario } from './engine/physics';
import { AiCommandArbiter } from './engine/aiControl';
import type { AiControlCommand } from './engine/aiControl';
import { ManualController } from './engine/manualControl';
import type { ManualKey } from './engine/manualControl';
import { cloneScenario, formatNumber, msToKmh } from './engine/physics';
import { brakingDistance, bumperGap, frictionBraking, makeVehicle, predictImpact, reactionDistance, relativeAcceleration, relativeVelocity, safeNumber, stoppingDistance, timeToCollision } from './engine/physicsEngine';
import { SensorManager, createDefaultSensors } from './sensors';
import { CameraSensor } from './sensors';
import type { SensorManagerSnapshot } from './sensors';
import { useBackendStatus } from './live/useBackendStatus';
import './live/live.css';
import { log } from './utils/logger';

const SPEEDS = [0.5, 1, 2];
const SCENARIO_CHOICES = LIVE_SCENARIOS.filter((s) => s.id !== LIVE_TEST_SCENARIO.id);
const KEYMAP: Record<string, ManualKey> = { ArrowUp: 'throttle', KeyW: 'throttle', ArrowDown: 'brake', KeyS: 'brake', ArrowLeft: 'steerLeft', KeyA: 'steerLeft', ArrowRight: 'steerRight', KeyD: 'steerRight', Space: 'emergency', KeyX: 'emergency' };
const CAPABILITY_LABELS: Record<string, string> = { cameraDetector: 'Camera detector', lidarPerception: 'LiDAR perception', radarPerception: 'Radar perception', fusionAndTracking: 'Sensor fusion + tracking', predictionAndPlanning: 'Prediction + planning', control: 'Autonomous control' };
const EMPTY_AI: AiSnapshot = { perception: null, tracking: null, prediction: null, planning: null, control: null, status: null, frames: 0, lastAt: null };

type Dict = Record<string, unknown>;
interface AiSnapshot {
  perception: Dict | null; tracking: Dict | null; prediction: Dict | null; planning: Dict | null; control: Dict | null; status: Dict | null;
  frames: number; lastAt: number | null;
}
interface Hud {
  step: number; time: number; x: number; y: number; heading: number; speed: number; steerCmd: number; throttle: number; brake: number;
  steerDeg: number; accel: number; aLat: number; status: string; offRoad: boolean; nearest: { id: string; gapM: number } | null; events: LiveEvent[];
  clamped: number; dropped: number; fps: number; stepsPerSec: number; running: boolean; traffic: number[];
  sensors: SensorManagerSnapshot; ai: AiSnapshot; controlMode: 'manual' | 'autonomous'; aiEnabled: boolean; emergencyStop: boolean;
  arbiterStatus: string; arbiterAgeS: number | null; arbiterReason: string;
}

const asArray = (v: unknown): Dict[] => (Array.isArray(v) ? (v.filter((x) => x && typeof x === 'object') as Dict[]) : []);
const asDict = (v: unknown): Dict | null => (v && typeof v === 'object' && !Array.isArray(v) ? (v as Dict) : null);
const num = (v: unknown, d = NaN): number => (typeof v === 'number' && Number.isFinite(v) ? v : d);
const str = (v: unknown, d = '—'): string => (typeof v === 'string' ? v : d);

function Gauge({ label, value, signed = false }: { label: string; value: number; signed?: boolean }) {
  const pct = signed ? 50 + value * 50 : value * 100;
  return <div className="live-gauge"><span>{label}<b>{formatNumber(value, 2)}</b></span><i><u style={signed ? { left: `${Math.min(pct, 50)}%`, width: `${Math.abs(pct - 50)}%` } : { left: 0, width: `${pct}%` }} /></i></div>;
}
function Stat({ label, value, unit = '', warn = false }: { label: string; value: string; unit?: string; warn?: boolean }) {
  return <div className={`telemetry-value ${warn ? 'warn' : ''}`}><span>{label}</span><strong>{value}<small>{unit}</small></strong></div>;
}
function Toggle({ label, checked, onChange, icon }: { label: string; checked: boolean; onChange: (v: boolean) => void; icon?: ReactNode }) {
  return <label className="sensor-toggle"><input type="checkbox" checked={checked} onChange={(e) => onChange(e.target.checked)} />{icon}<span>{label}</span></label>;
}

interface PhysicsReadout {
  targetId: string | null; egoSpeed: number; egoAcceleration: number; leadSpeed: number | null; leadAcceleration: number | null; gap: number | null;
  vRel: number | null; aRel: number | null; ttc: number | null; ttcCase: string; discriminant: number | null; roots: number[];
  impactDistance: number | null; impactX: number | null; impactY: number | null; muG: number; effectiveDecel: number;
  frictionLimited: boolean; reactionM: number; brakingM: number; stoppingM: number;
}

function buildPhysicsReadout(sim: LiveSimulation, scenario: Scenario): PhysicsReadout {
  const e = sim.state.ego;
  const c = Math.cos(e.heading), sn = Math.sin(e.heading);
  const ego = makeVehicle({ id: 'ego', x: 0, z: 0, vx: e.speed, vz: 0, ax: e.acceleration, az: 0,
    length: e.length, width: e.width, heading: 0 });
  const candidates = [
    ...sim.state.traffic.map((v) => {
      const dx = v.x - e.x, dy = v.y - e.y;
      const x = dx * c + dy * sn, z = -dx * sn + dy * c;
      const relativeHeading = v.heading - e.heading;
      return makeVehicle({ id: v.id, x, z, vx: v.speed * Math.cos(relativeHeading), vz: v.speed * Math.sin(relativeHeading),
        length: v.length, width: v.width, heading: relativeHeading });
    }),
    ...scenario.obstacles.map((o) => {
      const dx = o.x - e.x, dy = o.y - e.y;
      return makeVehicle({ id: o.id, x: dx * c + dy * sn, z: -dx * sn + dy * c,
        length: o.length, width: o.width, heading: -e.heading });
    }),
  ].filter((v) => v.x > -2 && Math.abs(v.z) <= (ego.width + v.width) / 2 + 1.8)
    .sort((a, b) => bumperGap(ego, a) - bumperGap(ego, b));
  const target = candidates[0] ?? null;
  const gap = target ? bumperGap(ego, target) : null;
  const vRel = target ? relativeVelocity(ego, target) : null;
  const aRel = target ? relativeAcceleration(ego, target) : null;
  const ttcResult = target && gap !== null && vRel !== null && aRel !== null
    ? timeToCollision({ gap, vRel, aRel }, scenario.horizonS) : null;
  const impact = ttcResult ? predictImpact(ego, ttcResult.ttc) : null;
  const impactX = impact ? e.x + impact.x * c - impact.z * sn : null;
  const impactY = impact ? e.y + impact.x * sn + impact.z * c : null;
  const friction = frictionBraking(scenario.friction, scenario.maxBrake, e.massKg);
  const reactionM = reactionDistance(e.speed, scenario.reactionS);
  const brakingM = brakingDistance(e.speed, friction.effectiveDeceleration);
  const stoppingM = stoppingDistance(e.speed, friction.effectiveDeceleration, scenario.reactionS);
  return { targetId: target?.id ?? null, egoSpeed: e.speed, egoAcceleration: e.acceleration,
    leadSpeed: target ? Math.hypot(target.vx, target.vz) : null, leadAcceleration: target?.ax ?? null,
    gap, vRel, aRel, ttc: ttcResult?.ttc ?? null, ttcCase: ttcResult?.case ?? 'no-target',
    discriminant: ttcResult?.discriminant ?? null, roots: ttcResult?.roots ?? [],
    impactDistance: impact?.longitudinalDistance ?? null, impactX, impactY, muG: friction.maxFrictionDeceleration, effectiveDecel: friction.effectiveDeceleration,
    frictionLimited: friction.frictionLimited, reactionM, brakingM, stoppingM };
}

function PhysicsAnalytics({ readout: p, scenario }: { readout: PhysicsReadout; scenario: Scenario }) {
  const vLead = p.leadSpeed ?? 0;
  const fmt = (v: number | null, digits = 2) => safeNumber(v, digits);
  return <section className="live-panel physics-analytics" data-testid="physics-analytics">
    <div className="physics-head"><div><h2><span className="live-panel-title"><Calculator size={16} className="panel-heading-icon" aria-hidden="true" /> Live Physics Analysis</span> <small>Live physics · SI units · simulator ground truth</small></h2>
      <p>These calculations explain the current simulator state. Python makes decisions from sensor measurements and estimated tracks, not these ground-truth values.</p></div>
      <span className={`pill ${p.frictionLimited ? 'warn' : 'info'}`}>{p.frictionLimited ? 'FRICTION-LIMITED BRAKING' : 'VEHICLE-LIMITED BRAKING'}</span></div>
    <div className="live-stats physics-stats">
      <Stat label="Ego speed" value={formatNumber(msToKmh(p.egoSpeed), 1)} unit={` km/h · ${formatNumber(p.egoSpeed, 2)} m/s`} />
      <Stat label="Relative speed" value={p.vRel === null ? '—' : formatNumber(p.vRel, 2)} unit=" m/s" />
      <Stat label="Bumper gap" value={fmt(p.gap)} unit=" m" />
      <Stat label="TTC" value={p.ttc === null ? (p.ttcCase === 'no-target' ? 'No target' : 'No closure') : fmt(p.ttc)} unit={p.ttc === null ? '' : ' s'} warn={p.ttc !== null && p.ttc < 2.5} />
      <Stat label="μ × g" value={formatNumber(p.muG, 2)} unit=" m/s²" />
      <Stat label="Effective braking" value={formatNumber(p.effectiveDecel, 2)} unit=" m/s²" />
      <Stat label="Human reaction distance" value={fmt(p.reactionM)} unit=" m" />
      <Stat label="Braking distance" value={fmt(p.brakingM)} unit=" m" />
      <Stat label="Total stopping distance" value={fmt(p.stoppingM)} unit=" m" warn={Number.isFinite(p.stoppingM) && p.gap !== null && p.stoppingM > p.gap} />
    </div>
    <div className="physics-formula-grid">
      <article><b>Relative motion</b><code>v_rel = v_ego − v_lead</code><span>{formatNumber(p.egoSpeed, 2)} − {formatNumber(vLead, 2)} = {p.vRel === null ? '—' : formatNumber(p.vRel, 2)} m/s</span><code>a_rel = a_ego − a_lead</code><span>{p.aRel === null ? '—' : `${formatNumber(p.egoAcceleration, 2)} − ${formatNumber(p.leadAcceleration ?? 0, 2)} = ${formatNumber(p.aRel, 2)} m/s²`}</span></article>
      <article><b>Friction-limited braking</b><code>a_max = μ · g</code><span>{formatNumber(scenario.friction, 2)} × 9.81 = {formatNumber(p.muG, 2)} m/s²</span><code>a_effective = min(a_input, μg)</code><span>{formatNumber(scenario.maxBrake, 2)} → {formatNumber(p.effectiveDecel, 2)} m/s²</span></article>
      <article><b>Stopping distance</b><code>d_reaction = v · t_r</code><span>{formatNumber(p.egoSpeed, 2)} × {formatNumber(scenario.reactionS, 2)} = {fmt(p.reactionM)} m</span><code>d_braking = v² / (2a)</code><span>{p.effectiveDecel > 0 ? `${formatNumber(p.egoSpeed, 2)}² / (2 × ${formatNumber(p.effectiveDecel, 2)}) = ${fmt(p.brakingM)} m` : 'No usable braking grip'}</span><code>d_stop = d_reaction + d_braking</code><span>{fmt(p.reactionM)} + {fmt(p.brakingM)} = {fmt(p.stoppingM)} m</span></article>
      <article><b>Collision prediction</b><code>0.5 a_rel t² + v_rel t − Δx = 0</code><span>{p.targetId && p.gap !== null && p.vRel !== null && p.aRel !== null ? `0.5(${formatNumber(p.aRel, 2)})t² + (${formatNumber(p.vRel, 2)})t − ${formatNumber(p.gap, 2)} = 0` : 'No relevant forward target detected'}</span><code>Discriminant D = v_rel² + 2 a_rel Δx</code><span>{p.discriminant === null ? p.ttcCase : `D = ${formatNumber(p.discriminant, 3)} · roots: ${p.roots.map((r) => formatNumber(r, 3)).join(', ') || 'none'} · TTC: ${p.ttc === null ? p.ttcCase : `${formatNumber(p.ttc, 2)} s`}`}</span><code>d_impact = v_ego·TTC + ½a_ego·TTC²</code><span>{p.impactDistance === null || p.ttc === null ? 'No finite impact distance' : `${formatNumber(p.egoSpeed, 2)}×${formatNumber(p.ttc, 2)} + 0.5×${formatNumber(p.egoAcceleration, 2)}×${formatNumber(p.ttc, 2)}² = ${formatNumber(p.impactDistance, 2)} m`}</span><code>World impact position</code><span>{p.impactX === null || p.impactY === null ? 'No finite impact point' : `X ${formatNumber(p.impactX, 2)} m · Y ${formatNumber(p.impactY, 2)} m`}</span></article>
    </div>
    <p className="live-hint">TTC here is a constant-acceleration longitudinal estimate for the nearest forward corridor object. The Python planner separately checks predicted oriented vehicle footprints and lane-changing paths.</p>
  </section>;
}

export default function LiveApp() {
  const [scenarioId, setScenarioId] = useState('rear-end');
  const scenario = useMemo(() => cloneScenario(LIVE_SCENARIOS.find((s) => s.id === scenarioId) ?? LIVE_TEST_SCENARIO), [scenarioId]);
  useEffect(() => { log.info('scenario', 'scenario selected', { id: scenario.id, name: scenario.name, frictionMu: scenario.friction, roadWidthM: scenario.roadWidth, lanes: scenario.lanes }); }, [scenario]);
  const sim = useMemo(() => new LiveSimulation(scenario), [scenario]);
  const manual = useRef(new ManualController());
  const arbiter = useRef(new AiCommandArbiter());
  const sensorManager = useMemo(() => new SensorManager({ sensors: createDefaultSensors() }), []);
  const workerConfig = useMemo(() => ({
    client: 'collision-radar-unified-dashboard', phase: 9,
    plannerSettings: {
      roadWidthM: scenario.roadWidth, laneCount: scenario.lanes, frictionMu: scenario.friction,
      maxBrakeDecelerationMps2: scenario.maxBrake, predictionHorizonS: scenario.horizonS,
      maxLateralAccelerationMps2: scenario.maxLateralAccel,
      maxSteerRad: (scenario.maxSteerDeg * Math.PI) / 180,
      steerActuatorRateRadS: 0.6,
      // Pass the scenario's physical surface-clearance requirement. Python adds
      // its 0.25 m model reserve and inflates each tracked footprint for sensor
      // uncertainty. A hard-coded 4 m gate rejected every adjacent-lane path and
      // stranded the vehicle after an otherwise successful evasive manoeuvre.
      minimumClearanceM: plannerRequiredClearanceM(scenario),
      egoLengthM: scenario.ego.length, egoWidthM: scenario.ego.width, wheelbaseM: scenario.wheelbase,
    },
  }), [scenario]);
  const [running, setRunning] = useState(false); const [timeScale, setTimeScale] = useState(1);
  const [resetting, setResetting] = useState(false);
  const resettingRef = useRef(false);
  const [pauseAtPrediction, setPauseAtPrediction] = useState(false);
  const [predictionPauseNotice, setPredictionPauseNotice] = useState(false);
  const predictionPauseTriggered = useRef(false);
  const [cameraMode, setCameraMode] = useState<CameraMode>('follow');
  const [sliders, setSliders] = useState({ steering: 0, throttle: 0, brake: 0 });
  const [aiEnabled, setAiEnabled] = useState(true);
  const [controlMode, setControlMode] = useState<'manual' | 'autonomous'>('autonomous');
  const [emergencyStop, setEmergencyStop] = useState(false);
  // Visual overlays are optional debugging aids. Keeping them off by default means
  // perception cost is not multiplied by a second point-cloud/radar rendering path.
  const [sensorViews, setSensorViews] = useState<SensorViewToggles>({ camera: false, lidarPoints: false, lidarRays: false, radar: false });
  const [ai, setAi] = useState<AiSnapshot>(EMPTY_AI);
  const aiRef = useRef(ai); aiRef.current = ai;
  const [aiLogs, setAiLogs] = useState<Array<{ id: number; t: number; kind: string; text: string }>>([]);
  const aiLogSeq = useRef(0);
  const lastLogSig = useRef('');
  const [hud, setHud] = useState<Hud | null>(null);
  const { status: backend, reconnect, notifyReset, subscribe, sendSensor } = useBackendStatus(undefined, workerConfig);

  // The front camera has two honest modes: AI RGB packets when a detector/model
  // is ready, or a local visual preview when the user explicitly enables Camera.
  // Preview-only captures never emit fake/unused measurements to Python.
  useEffect(() => {
    const camera = sensorManager.byId('camera0');
    const ready = backend.worker?.capabilities?.cameraDetector?.ready === true;
    if (camera instanceof CameraSensor) {
      camera.previewOnly = !ready;
      camera.enabled = ready || sensorViews.camera;
    }
  }, [backend.worker?.capabilities, sensorManager, sensorViews.camera]);

  const simRef = useRef(sim); simRef.current = sim;
  const runningRef = useRef(running); runningRef.current = running;
  const scaleRef = useRef(timeScale); scaleRef.current = timeScale;
  const aiEnabledRef = useRef(aiEnabled); aiEnabledRef.current = aiEnabled;
  const controlModeRef = useRef(controlMode); controlModeRef.current = controlMode;
  const emergencyRef = useRef(emergencyStop); emergencyRef.current = emergencyStop;
  const sessionRef = useRef<string | null>(null); sessionRef.current = backend.session;
  const arbiterStatusRef = useRef({ status: 'waiting', ageS: null as number | null, reason: 'no autonomous command received yet' });
  const perf = useRef({ lastFrame: 0, fps: 0, lastSteps: 0, lastStepT: 0, stepsPerSec: 0 });

  const sensorSink = useCallback((p: { type: string; simTime: number; sensorId: string; frame: string; seq: number; data: Record<string, unknown>; payload?: Uint8Array; bin?: { encoding: string; shape?: number[] } }) => {
    // Do not let a render already in flight enqueue new-run sensors while the
    // old Python pipeline is being reset and acknowledged.
    if (resettingRef.current) return false;
    // Keep command-arbiter state beside the separately labelled actuator feedback.
    // This lets Python logs distinguish a requested command from a stale fallback
    // actually applied by the browser, without treating it as a GNSS measurement.
    if (p.type === 'sensor.gnss') {
      const feedback = asDict(p.data.actuatorFeedback) ?? {};
      const arbiter = arbiterStatusRef.current;
      const data = {
        ...p.data,
        actuatorFeedback: {
          ...feedback,
          arbiterStatus: arbiter.status,
          arbiterAgeS: arbiter.ageS,
          arbiterReason: arbiter.reason,
        },
      };
      return sendSensor({ ...p, data } as Parameters<typeof sendSensor>[0]);
    }
    return sendSensor(p as Parameters<typeof sendSensor>[0]);
  }, [sendSensor]);

  const readHud = useCallback((): Hud => {
    const s = simRef.current, st = s.state, e = st.ego;
    return {
      step: st.step, time: st.time, x: e.x, y: e.y, heading: e.heading, speed: e.speed, steerCmd: e.applied.steering, throttle: e.applied.throttle, brake: e.applied.brake,
      steerDeg: (e.effectiveSteer * 180) / Math.PI, accel: e.acceleration, aLat: e.lateralAcceleration, status: st.status, offRoad: st.offRoad,
      nearest: groundTruthNearest(st, s.scenario), events: st.events.slice(-4), clamped: s.stats.clampedFrames, dropped: s.stats.droppedSimSeconds,
      fps: perf.current.fps, stepsPerSec: perf.current.stepsPerSec, running: runningRef.current, traffic: st.traffic.map((v) => v.x),
      sensors: sensorManager.snapshot(), ai: aiRef.current, controlMode: controlModeRef.current, aiEnabled: aiEnabledRef.current, emergencyStop: emergencyRef.current,
      arbiterStatus: arbiterStatusRef.current.status, arbiterAgeS: arbiterStatusRef.current.ageS, arbiterReason: arbiterStatusRef.current.reason,
    };
  }, [sensorManager]);

  // The one simulation loop: wall-clock frames -> whole fixed steps. Independent of rendering and of display refresh rate.
  useEffect(() => {
    let raf = 0, hudAt = 0; const p = perf.current; p.lastFrame = performance.now(); p.lastStepT = p.lastFrame;
    const provider = (t: number, dt: number) => {
      if (emergencyRef.current) return { steering: 0, throttle: 0, brake: 1 };
      if (controlModeRef.current === 'autonomous') {
        if (!aiEnabledRef.current) { arbiterStatusRef.current = { status: 'invalid', ageS: null, reason: 'AI disabled in autonomous mode; conservative fallback' }; return { steering: 0, throttle: 0, brake: 0.45 }; }
        const r = arbiter.current.controlsAt(t, performance.now(), dt);
        arbiterStatusRef.current = { status: r.status, ageS: r.ageS, reason: r.reason };
        return r.controls;
      }
      return manual.current.step(dt);
    };
    const frame = (now: number) => {
      const wall = Math.max(0, (now - p.lastFrame) / 1000); p.lastFrame = now;
      if (wall > 0) p.fps = p.fps === 0 ? 1 / wall : p.fps * 0.9 + (1 / wall) * 0.1;
      if (runningRef.current) simRef.current.advance(wall, provider, scaleRef.current);
      if (now - hudAt >= 100) {
        const steps = simRef.current.stats.steps; if (now - p.lastStepT >= 500) { p.stepsPerSec = ((steps - p.lastSteps) * 1000) / (now - p.lastStepT); p.lastSteps = steps; p.lastStepT = now; }
        hudAt = now; setHud(readHud());
      }
      raf = requestAnimationFrame(frame);
    };
    raf = requestAnimationFrame(frame);
    return () => cancelAnimationFrame(raf);
  }, [readHud]);

  // AI output frames. Control commands are validated by the arbiter before they can reach the physics.
  useEffect(() => subscribe((f) => {
    // Any command emitted before the reset acknowledgement belongs to the old
    // clock epoch. It must not be allowed to repopulate a freshly reset arbiter.
    if (resettingRef.current) return;
    const d = f.header.data;
    if (f.header.type === 'ai.control') {
      const command = asDict(d.command) ?? asDict(d);
      if (command) {
        const result = arbiter.current.ingest(command, performance.now(), f.header.simTime, sessionRef.current, f.header.session, simRef.current.state.time);
        if (result.accepted) log.info('ai.control', 'autonomous command accepted', { steering: command.steering, throttle: command.throttle, brake: command.brake, behavior: command.behavior ?? command.maneuver, simTime: f.header.simTime, seq: command.seq });
        else log.warn('ai.control', 'autonomous command rejected', { reason: result.reason, simTime: f.header.simTime, seq: command.seq });
      }
    }
    if (f.header.type.startsWith('ai.')) {
      setAi((prev) => {
        const next: AiSnapshot = { ...prev, frames: prev.frames + 1, lastAt: performance.now() };
        if (f.header.type === 'ai.perception') next.perception = d;
        else if (f.header.type === 'ai.tracking') next.tracking = d;
        else if (f.header.type === 'ai.prediction') next.prediction = d;
        else if (f.header.type === 'ai.planning') {
          next.planning = d;
          const p = asDict(d.plan);
          if (p) {
            const behavior = str(p.behavior, 'unknown');
            const status = str(p.status, 'unknown');
            const tracksCount = num(p.consideredTracks, 0);
            const sig = `${behavior}|${status}|${tracksCount}`;
            if (sig !== lastLogSig.current) {
              lastLogSig.current = sig;
              const t = typeof f.header.simTime === 'number' ? f.header.simTime : 0;
              const clr = formatNumber(num(p.minClearanceM), 2);
              const risk = formatNumber(num(p.risk), 2);
              const sel = asDict(p.selected);
              const cmdText = sel ? `steer ${formatNumber(num(sel.steering), 2)}, thr ${formatNumber(num(sel.throttle), 2)}, brk ${formatNumber(num(sel.brake), 2)}` : '—';
              const entry = {
                id: ++aiLogSeq.current,
                t,
                kind: status === 'no_safe_trajectory' ? 'warn' : 'info',
                text: `${behavior} (${status}) · clr ${clr} m · risk ${risk} · tracks ${tracksCount} · ${cmdText}`,
              };
              setAiLogs((logs) => [entry, ...logs].slice(0, 40));
            }
          }
        }
        else if (f.header.type === 'ai.control') next.control = d;
        return next;
      });
    } else if (f.header.type === 'system.status' && d.event === 'ai.status') {
      setAi((prev) => ({ ...prev, status: d }));
    }
  }), [subscribe]);

  // A lost backend/worker must immediately make autonomous commands stale.
  useEffect(() => {
    if (backend.link === 'connected' && backend.worker?.state === 'ready') arbiter.current.markConnected();
    else arbiter.current.markDisconnected();
  }, [backend.link, backend.worker?.state]);

  const resetAll = useCallback(async () => {
    if (resettingRef.current) return;
    log.info('simulation', 'reset requested', { scenarioId, simTime: simRef.current.state.time });
    // Stop the simulation synchronously (before React commits setRunning) and
    // hold sensor/AI traffic until Python confirms that its pipeline was flushed.
    resettingRef.current = true;
    setResetting(true);
    runningRef.current = false;
    setRunning(false); predictionPauseTriggered.current = false; setPredictionPauseNotice(false);
    simRef.current.reset(); manual.current.reset(); arbiter.current.reset(); sensorManager.reset();
    setSliders({ steering: 0, throttle: 0, brake: 0 }); setEmergencyStop(false);
    setAi(EMPTY_AI); setAiLogs([]); lastLogSig.current = '';
    arbiterStatusRef.current = { status: 'waiting', ageS: null, reason: 'waiting for acknowledged simulation reset' };
    perf.current.lastSteps = 0;
    try {
      await notifyReset();
      log.info('simulation', 'reset acknowledged by backend', { scenarioId });
      // WebSocket delivery is ordered: by the time the reset response resolves,
      // pre-reset Python output frames have already passed the frame handlers.
      // Reset once more to discard anything that arrived during the handshake.
      arbiter.current.reset();
      sensorManager.reset();
      setAi(EMPTY_AI); setAiLogs([]); lastLogSig.current = '';
      arbiterStatusRef.current = { status: 'waiting', ageS: null, reason: 'no autonomous command received yet' };
    } catch (error) {
      log.error('simulation', 'reset failed; reconnecting backend', error);
      // Do not resume against a session whose reset was not acknowledged. Reconnect
      // gives the next run a fresh backend session and therefore a new command epoch.
      arbiter.current.reset(); arbiter.current.markDisconnected();
      arbiterStatusRef.current = { status: 'disconnected', ageS: null, reason: 'reset was not acknowledged; reconnecting backend' };
      reconnect();
    } finally {
      resettingRef.current = false;
      setResetting(false);
      setHud(readHud());
    }
  }, [notifyReset, reconnect, readHud, sensorManager, scenarioId]);
  useEffect(() => { setRunning(false); predictionPauseTriggered.current = false; setPredictionPauseNotice(false); manual.current.reset(); arbiter.current.reset(); sensorManager.reset(); setSliders({ steering: 0, throttle: 0, brake: 0 }); setAi(EMPTY_AI); setAiLogs([]); lastLogSig.current = ''; perf.current.lastSteps = 0; setHud(readHud()); }, [sim, readHud, sensorManager]);
  useEffect(() => { setHud(readHud()); }, [running, readHud]);

  // Keyboard test controls. Released on blur/hidden so a key can never stay "stuck" down.
  useEffect(() => {
    const typing = (t: EventTarget | null) => t instanceof HTMLSelectElement || t instanceof HTMLTextAreaElement || (t instanceof HTMLInputElement && t.type !== 'range' && t.type !== 'checkbox');
    const onKey = (down: boolean) => (e: KeyboardEvent) => {
      const k = KEYMAP[e.code]; if (!k || e.ctrlKey || e.metaKey || e.altKey || typing(e.target)) return;
      e.preventDefault(); if (e.repeat) return; manual.current.setKey(k, down);
    };
    const kd = onKey(true), ku = onKey(false), release = () => manual.current.clearKeys();
    const vis = () => { if (document.visibilityState === 'hidden') release(); };
    window.addEventListener('keydown', kd, true); window.addEventListener('keyup', ku, true); window.addEventListener('blur', release); document.addEventListener('visibilitychange', vis);
    return () => { window.removeEventListener('keydown', kd, true); window.removeEventListener('keyup', ku, true); window.removeEventListener('blur', release); document.removeEventListener('visibilitychange', vis); release(); };
  }, []);

  const setSlider = (axis: 'steering' | 'throttle' | 'brake', v: number) => { setSliders((s) => ({ ...s, [axis]: v })); manual.current.setSlider(axis, v); };
  const toggle = (e: React.MouseEvent<HTMLButtonElement>) => { if (resettingRef.current) { e.currentTarget.blur(); return; } const next = !runningRef.current; log.info('simulation', next ? 'simulation resumed' : 'simulation paused', { simTime: simRef.current.state.time, scenarioId }); setRunning(next); e.currentTarget.blur(); };
  const h = hud, w = backend.worker;
  const pythonUp = w?.state === 'ready';
  const crash = h?.events.find((e) => e.type === 'collision');
  const link = backend.link === 'connected' ? 'ok' : backend.link === 'connecting' ? 'wait' : 'bad';
  const detections = asArray(h?.ai.perception?.fused ?? h?.ai.perception?.detections);
  const tracks = asArray(h?.ai.tracking?.tracks);
  const predictions = asArray(h?.ai.prediction?.predictions);
  const plan = asDict(h?.ai.planning?.plan) ?? h?.ai.planning;
  const command = asDict(h?.ai.control?.command) ?? h?.ai.control;
  const aiStatus = h?.ai.status;
  const caps = (aiStatus?.capabilities ?? w?.capabilities) as Record<string, { ready: boolean; reason?: string }> | null;
  const physicsReadout = useMemo(() => buildPhysicsReadout(sim, scenario), [sim, scenario, h?.step]);

  useEffect(() => {
    predictionPauseTriggered.current = false;
    setPredictionPauseNotice(false);
  }, [scenarioId, sim]);
  useEffect(() => {
    if (pauseAtPrediction && running && !predictionPauseTriggered.current && physicsReadout.ttc !== null && physicsReadout.ttc < 2.5) {
      predictionPauseTriggered.current = true;
      setRunning(false);
      setPredictionPauseNotice(true);
    }
  }, [pauseAtPrediction, running, physicsReadout.ttc]);

  return <main className="live-app" data-testid="live-app">
    <header className="live-header">
      <div className="live-brand">
        <div className={`live-brand-badge ${running ? 'is-running' : ''}`} aria-hidden="true"><img src="/branding/vigilance-mark-64.png" alt="" /></div>
        <div>
          <h1>VIGILANCE</h1>
          <small>Intelligent Collision Prediction System</small>
          <small className="live-brand-tagline">Predict the Danger. Prevent the Impact. · NEUROX</small>
        </div>
      </div>
      <div className="live-header-controls">
        <label className="scenario-picker"><span>SCENARIO</span><select value={scenarioId} disabled={resetting} onChange={(e) => setScenarioId(e.target.value)} aria-label="Live scenario">{SCENARIO_CHOICES.map((s) => <option key={s.id} value={s.id}>{s.name}</option>)}</select></label>
        <div className="live-actions">
          <label className="pause-prediction-toggle"><input type="checkbox" checked={pauseAtPrediction} onChange={(e) => setPauseAtPrediction(e.target.checked)} /> Pause at prediction</label>
          <button className={`primary-action ${running ? 'is-running' : ''}`} disabled={resetting} onClick={(e) => { if (!running) setPredictionPauseNotice(false); toggle(e); }} data-testid="start-pause">{running ? <><Pause size={15} /> Pause</> : <><Play size={15} /> Start</>}</button>
          <button disabled={resetting} onClick={(e) => { void resetAll(); e.currentTarget.blur(); }} data-testid="reset">{resetting ? <Loader2 size={15} className="spin" aria-hidden="true" /> : <RotateCcw size={15} aria-hidden="true" />} {resetting ? 'Resetting…' : 'Reset'}</button>
          <label className="rate-picker"><span>SPEED</span><select value={timeScale} disabled={resetting} onChange={(e) => setTimeScale(Number(e.target.value))} aria-label="Simulation speed">{SPEEDS.map((s) => <option key={s} value={s}>{s}×</option>)}</select></label>
        </div>
      </div>
    </header>

    {predictionPauseNotice && <div className="live-banner prediction-paused" role="status"><Crosshair size={16} /><span><b>PAUSED AT PREDICTION.</b> The physics readout and predicted impact marker are frozen for explanation. Resume to continue; this hazard will not immediately pause again.</span></div>}
    <div className={`live-banner ${emergencyStop ? 'emergency' : !aiEnabled ? 'is-disabled' : controlMode === 'manual' ? 'is-observation' : ''}`} role="status">
      {emergencyStop ? <><AlertTriangle size={16} /><span><b>EMERGENCY STOP ACTIVE.</b> Full braking is applied directly by the browser; AI and manual commands are ignored until released.</span><button onClick={() => setEmergencyStop(false)}>Release</button></> :
        !aiEnabled ? <><ShieldAlert size={16} /><span><b>AI disabled.</b> No sensor measurements are transmitted. The car is driven only by the manual test controls.</span></> :
        controlMode === 'manual' ? <><ShieldCheck size={16} /><span><b>AI observation mode.</b> Sensors are streaming to Python and its outputs are shown, but manual controls still drive the car.</span></> :
        <><ShieldCheck size={16} /><span><b>Autonomous mode.</b> Python control commands drive the existing live physics. A stale-command fallback applies conservative braking. Not safety-certified.</span></>}
    </div>

    <div className="live-layout">
      <section className="live-stage-shell" aria-label="Live 3D view">
        <LiveScene sim={sim} cameraMode={cameraMode} onCameraModeChange={setCameraMode} sensorManager={sensorManager} sensorSink={sensorSink} aiEnabled={aiEnabled} running={running} sensorViews={sensorViews} predictedImpact={physicsReadout.ttc !== null && physicsReadout.ttc <= scenario.horizonS && physicsReadout.impactX !== null && physicsReadout.impactY !== null ? { x: physicsReadout.impactX, y: physicsReadout.impactY } : null} />
        {h && <div className="live-overlay" aria-hidden="true">
          <div className="live-overlay-speed"><b>{formatNumber(msToKmh(h.speed), 0)}</b><small>km/h</small></div>
          <span className="live-overlay-divider" />
          <div className="live-overlay-meta">
            <span className={`live-overlay-meta-mode ${emergencyStop ? 'danger' : controlMode === 'autonomous' ? '' : 'warn'}`}>{running && !emergencyStop && <i className="live-pulse-dot" />}{emergencyStop ? 'E-STOP' : controlMode === 'autonomous' ? 'AUTO' : 'MANUAL'}</span>
            <span>t = {formatNumber(h.time, 2)} s</span>
          </div>
        </div>}
        {h && h.status !== 'collided' && <div className="live-stage-hud" aria-hidden="true">
          <div className={`live-stage-hud-item ${physicsReadout.ttc !== null && physicsReadout.ttc < 2.5 ? 'warn' : ''}`}>
            <span>TTC</span>
            <strong>{physicsReadout.ttc === null ? '—' : `${formatNumber(physicsReadout.ttc, 2)}s`}</strong>
          </div>
          <div className={`live-stage-hud-item ${physicsReadout.gap !== null && Number.isFinite(physicsReadout.stoppingM) && physicsReadout.stoppingM > physicsReadout.gap ? 'warn' : ''}`}>
            <span>GAP</span>
            <strong>{physicsReadout.gap === null ? '—' : `${formatNumber(physicsReadout.gap, 1)}m`}</strong>
          </div>
          <div className="live-stage-hud-item">
            <span>STEER</span>
            <strong>{formatNumber(h.steerDeg, 1)}°</strong>
          </div>
          <div className={`live-stage-hud-item ${h.arbiterStatus === 'stale' || h.arbiterStatus === 'invalid' ? 'warn' : ''}`}>
            <span>PLANNER</span>
            <strong>{str(plan?.behavior, 'idle').replaceAll('_', ' ')}</strong>
          </div>
        </div>}
        {h?.status === 'collided' && crash && <div className="live-crash" role="alert">COLLISION with “{crash.with}” at {formatNumber(crash.t, 2)} s · impact {formatNumber(msToKmh(crash.impactSpeed ?? 0), 0)} km/h · vehicle stopped. Press Reset.</div>}
      </section>

      <aside className="live-side">
        <section className="live-panel" data-testid="backend-status">
          <h2><span className="live-panel-title"><Cpu size={16} className="panel-heading-icon" aria-hidden="true" /> AI &amp; Connection Status</span> <small>Python runtime</small></h2>
          <dl className="live-status">
            <dt>Node.js backend</dt><dd className={`pill ${link}`} data-testid="node-status">{backend.link === 'connected' ? 'Connected' : backend.link === 'connecting' ? 'Connecting…' : 'Offline'}</dd>
            <dt>Python worker</dt><dd className={`pill ${pythonUp ? 'ok' : backend.link === 'connected' ? 'wait' : 'bad'}`} data-testid="python-status">{pythonUp ? `Connected · Python ${w?.python ?? '?'}` : w ? `Worker ${w.state}` : backend.link === 'connected' ? 'Starting…' : 'Unavailable'}</dd>
            {pythonUp && <><dt>Worker link</dt><dd className="mono">pid {w?.pid ?? '—'} · RTT {w?.rttMs != null ? `${formatNumber(w.rttMs, 1)} ms` : '—'} · heartbeat {backend.heartbeatAgeS != null ? `${formatNumber(backend.heartbeatAgeS, 0)} s ago` : '—'}</dd></>}
            <dt>AI pipeline</dt><dd className={`pill ${aiStatus ? 'ok' : 'wait'}`} data-testid="ai-status">{aiStatus ? 'Running' : aiEnabled ? 'Waiting for frames' : 'Disabled'}</dd>
            <dt>Control mode</dt><dd className="mono" data-testid="control-mode">{emergencyStop ? 'EMERGENCY STOP' : controlMode === 'autonomous' ? 'Autonomous (Python)' : 'Manual test'}</dd>
            <dt>Arbiter</dt><dd className="mono" data-testid="arbiter-status">{h?.arbiterStatus ?? 'waiting'}{h?.arbiterAgeS != null ? ` · age ${formatNumber(h.arbiterAgeS, 2)} s` : ''}</dd>
          </dl>
          {caps && <ul className="live-caps" aria-label="Python AI stages as reported by the worker">{Object.entries(caps).map(([k, v]) => <li key={k}><span>{CAPABILITY_LABELS[k] ?? k}</span><em className={v.ready ? 'ready' : ''}>{v.ready ? 'ready' : `not ready — ${v.reason ?? 'unknown'}`}</em></li>)}</ul>}
          {aiStatus && <p className="live-hint mono">AI frames {String(aiStatus.frames ?? '—')} · processing {formatNumber(num(aiStatus.processingMs), 1)} ms · dropped {String(aiStatus.dropped ?? 0)} · last {formatNumber(num(aiStatus.lastSimTime), 2)} s</p>}
          {backend.error && <p className="live-error" role="alert">{backend.error}</p>}
          {backend.link === 'offline' && <p className="live-hint">The backend is not running, so Python status is unavailable. The live simulation and manual test controls still work. Start everything with <code>npm run dev:all</code>. <button onClick={reconnect}>Retry connection</button></p>}
        </section>

        <section className="live-panel" data-testid="ai-panel">
          <h2><span className="live-panel-title"><Sliders size={16} className="panel-heading-icon" aria-hidden="true" /> Autonomous Control</span> <small>Python decision → vehicle control</small> <span className="pill warn">SIMULATION ONLY</span></h2>
          <div className="ai-actions">
            <label className="sensor-toggle"><input type="checkbox" checked={aiEnabled} onChange={(e) => setAiEnabled(e.target.checked)} /> <span>Enable AI + sensors</span></label>
            <div className="mode-switch" role="group" aria-label="Control mode">
              <button className={controlMode === 'manual' ? 'active' : ''} onClick={() => setControlMode('manual')} data-testid="mode-manual">Manual</button>
              <button className={controlMode === 'autonomous' ? 'active' : ''} onClick={() => setControlMode('autonomous')} data-testid="mode-autonomous">Autonomous</button>
            </div>
            <button className={`estop ${emergencyStop ? 'active' : ''}`} onClick={() => setEmergencyStop((v) => !v)} data-testid="emergency-stop"><AlertTriangle size={14} /> {emergencyStop ? 'Release E-stop' : 'Emergency stop'}</button>
          </div>
          <p className="live-hint">Manual keys: <kbd>W</kbd>/<kbd>↑</kbd> throttle · <kbd>S</kbd>/<kbd>↓</kbd> brake · <kbd>A</kbd>/<kbd>←</kbd> left · <kbd>D</kbd>/<kbd>→</kbd> right · <kbd>Space</kbd> emergency brake.</p>
          {h && <div className="live-gauges"><Gauge label="Applied steering" value={h.steerCmd} signed /><Gauge label="Applied throttle" value={h.throttle} /><Gauge label="Applied brake" value={h.brake} /></div>}
          {command && <div className="ai-command mono" data-testid="ai-command">Python command: steer {formatNumber(num(command.steering), 2)} · throttle {formatNumber(num(command.throttle), 2)} · brake {formatNumber(num(command.brake), 2)} · t={formatNumber(num(command.timestamp), 2)} s</div>}
          {h?.arbiterStatus !== 'ai' && controlMode === 'autonomous' && aiEnabled && <p className="live-error" role="alert">Fallback active: {h?.arbiterReason}. The car is braking conservatively.</p>}
        </section>

        <section className="live-panel" data-testid="sensor-panel">
          <h2><span className="live-panel-title"><Radar size={16} className="panel-heading-icon" aria-hidden="true" /> Virtual Sensors</span> <small>Virtual sensor suite</small></h2>
          <div className="sensor-toggles">
            <Toggle label="Camera" checked={sensorViews.camera} onChange={(v) => setSensorViews((s) => ({ ...s, camera: v }))} icon={<Camera size={14} />} />
            <Toggle label="LiDAR points" checked={sensorViews.lidarPoints} onChange={(v) => setSensorViews((s) => ({ ...s, lidarPoints: v }))} icon={<Waves size={14} />} />
            <Toggle label="LiDAR rays" checked={sensorViews.lidarRays} onChange={(v) => setSensorViews((s) => ({ ...s, lidarRays: v }))} />
            <Toggle label="Radar" checked={sensorViews.radar} onChange={(v) => setSensorViews((s) => ({ ...s, radar: v }))} icon={<Radar size={14} />} />
          </div>
          {h && <div className="sensor-table">
            {h.sensors.sensors.map((s) => <div key={s.id} className="sensor-row" data-testid={`sensor-${s.id}`}>
              <b>{s.id}</b><span>{formatNumber(s.measuredRateHz ?? s.rateHz, 1)} Hz</span><span>{s.packets} pkt</span><span>t={s.lastSimTime != null ? formatNumber(s.lastSimTime, 2) : '—'} s</span><span className={s.lastError ? 'warn' : ''}>{s.lastError ? 'error' : s.dropped ? `${s.dropped} dropped` : 'ok'}</span>
            </div>)}
            <div className="sensor-row total"><b>total</b><span>{h.sensors.packets} sent</span><span>{h.sensors.dropped} dropped</span></div>
          </div>}
          {h?.sensors.sensors.some((s) => s.lastError) && <p className="live-error">Sensor error: {h.sensors.sensors.find((s) => s.lastError)?.lastError}</p>}
          <p className="live-hint">LiDAR and a 360° radar cast real rays against the rendered scene, including rear traffic. The camera renders a dedicated 640×360 view; it is independent of the player camera. IMU/GNSS derive from ego motion with configured noise.</p>
          {caps?.cameraDetector?.ready !== true && <p className="live-hint">Camera AI detector unavailable: Camera toggle shows a local preview only. Configure COLLISION_RADAR_CAMERA_MODEL and install the optional ONNX dependencies to enable image-space detections. Camera boxes are not metric 3-D tracks; depth and calibration are still required before collision-planner fusion.</p>}
        </section>
      </aside>
    </div>

    <div className="live-dashboard">
      <section className="live-panel" data-testid="perception-panel">
        <h2><span className="live-panel-title"><Eye size={16} className="panel-heading-icon" aria-hidden="true" /> Environment Perception</span> <small>Python perception — sensor estimates only</small></h2>
        <div className="ai-grid">
          <Stat label="Fused detections" value={String(detections.length)} />
          <Stat label="Tracks" value={String(tracks.length)} />
          <Stat label="Predictions" value={String(predictions.length)} />
          <Stat label="Camera detector" value={caps?.cameraDetector?.ready ? 'ready' : 'unavailable'} warn={!caps?.cameraDetector?.ready} />
          <Stat label="AI latency" value={aiStatus ? formatNumber(num(aiStatus.processingMs), 1) : '—'} unit=" ms" />
          <Stat label="Measurement age" value={h?.arbiterAgeS != null ? formatNumber(h.arbiterAgeS, 2) : '—'} unit=" s" warn={(h?.arbiterAgeS ?? 0) > 1.0 || h?.arbiterStatus === 'stale'} />
        </div>
        <div className="ai-table">
          {tracks.length === 0 && <p className="live-hint">No AI tracks yet. Enable AI, start the simulation, and keep an object in LiDAR range.</p>}
          {tracks.map((t) => {
            const pos = asDict(t.position) ?? asDict(t.positionM) ?? {};
            const vel = asDict(t.velocity) ?? asDict(t.velocityMps) ?? {};
            const prediction = predictions.find((item) => String(item.trackId) === String(t.id));
            const direction = str(prediction?.approachDirection, 'unknown');
            const closing = num(prediction?.radialClosingSpeedMps, NaN);
            const motion = Number.isFinite(closing)
              ? `${direction.toUpperCase()} · ${closing > 0.25 ? 'closing' : closing < -0.25 ? 'receding' : 'steady'} ${closing > 0 ? '+' : ''}${formatNumber(closing, 1)} m/s`
              : direction.toUpperCase();
            return <div className="ai-track" key={String(t.id)} data-testid={`track-${String(t.id)}`}>
              <span className="track-id">{str(t.id)}</span>
              <span>{str(t.state, '?')}</span>
              <span>x {formatNumber(num(pos.x), 1)} m · y {formatNumber(num(pos.y), 1)} m</span>
              <span>v {formatNumber(Math.hypot(num(vel.x, 0), num(vel.y, 0)), 1)} m/s</span>
              <span className={direction === 'rear' ? 'warn' : ''}>{motion}</span>
              <span>conf {formatNumber(num(t.confidence), 2)}</span>
              <span>age {formatNumber(num(t.ageS), 2)} s</span>
              <span>σ {formatNumber(num(t.positionSigmaM), 2)} m</span>
            </div>;
          })}
        </div>
        {detections.length > 0 && <details className="ai-details"><summary>Raw/fused detections ({detections.length})</summary><div className="ai-table">{detections.map((d, i) => {
          const pos = asDict(d.position) ?? {};
          return <div className="ai-track" key={String(d.id ?? i)}><span className="track-id">{str(d.id, String(i))}</span><span>{str(d.objectClass, 'unknown')}</span><span>{(Array.isArray(d.sources) ? d.sources.filter((source): source is string => typeof source === 'string').join('+') : '') || str(d.source)}</span><span>x {formatNumber(num(pos.x), 1)} · y {formatNumber(num(pos.y), 1)} m</span><span>conf {formatNumber(num(d.confidence), 2)}</span></div>;
        })}</div></details>}
      </section>

      <section className="live-panel" data-testid="planning-panel">
        <h2><span className="live-panel-title"><Navigation size={16} className="panel-heading-icon" aria-hidden="true" /> Risk Prediction &amp; Maneuver Selection</span> <small>Python planner</small></h2>
        <div className="ai-grid">
          <Stat label="Behavior" value={str(plan?.behavior, 'none')} />
          <Stat label="Planner" value={str(plan?.status, 'idle')} warn={str(plan?.status) === 'no_safe_trajectory'} />
          <Stat label="Envelope TTC estimate" value={formatNumber(num(plan?.minTtcS), 2)} unit=" s" warn={num(plan?.minTtcS) < 2} />
          <Stat label="Robust clearance" value={formatNumber(num(plan?.minClearanceM), 2)} unit=" m" warn={num(plan?.minClearanceM) < num(plan?.requiredClearanceM, 4)} />
          <Stat label="Required clearance" value={formatNumber(num(plan?.requiredClearanceM, 4), 2)} unit=" m" />
          <Stat label="Planning horizon" value={formatNumber(num(plan?.planningHorizonS), 2)} unit=" s" />
          <Stat label="Candidates evaluated" value={String(num(plan?.evaluatedCandidates, asArray(plan?.candidates).length))} />
          <Stat label="Tracks considered" value={`${num(plan?.consideredTracks, 0)} / ${num(plan?.consideredTracks, 0) + num(plan?.ignoredDistantTracks, 0)}`} />
          <Stat label="Detected threat risk" value={formatNumber(num(plan?.threatRisk), 2)} warn={num(plan?.threatRisk) >= 0.4} />
          <Stat label="Selected-action residual risk" value={str(plan?.status) === 'ok' ? formatNumber(num(plan?.risk), 2) : 'UNVERIFIED'} warn={str(plan?.status) !== 'ok' || num(plan?.risk) >= 0.4} />
        </div>
        {plan && <p className="ai-reason"><Crosshair size={14} /> {str(plan.reason, 'no reason reported')} {Number.isFinite(num(plan.requiredClearanceM, NaN)) ? ` · required robust clearance ${formatNumber(num(plan.requiredClearanceM), 2)} m` : ''} · TTC is a conservative envelope estimate; candidate rollouts use oriented-box geometry.</p>}
        {asDict(h?.ai.planning?.actuatorFeedback) && <p className="ai-reason">Browser arbiter: {str(asDict(h?.ai.planning?.actuatorFeedback)?.arbiterStatus, 'unknown')} · {str(asDict(h?.ai.planning?.actuatorFeedback)?.arbiterReason, 'no reason')} · applied steer {formatNumber(num(asDict(h?.ai.planning?.actuatorFeedback)?.steering), 2)}, throttle {formatNumber(num(asDict(h?.ai.planning?.actuatorFeedback)?.throttle), 2)}, brake {formatNumber(num(asDict(h?.ai.planning?.actuatorFeedback)?.brake), 2)} · feedback age {formatNumber(num(asDict(h?.ai.planning?.actuatorFeedback)?.ageS), 2)} s. Python starts each rollout from the measured simulator-applied state.</p>}
        {asArray(plan?.candidates).length > 0 && <div className="ai-candidate-list" data-testid="python-candidates">
          <h3>Top Python-Evaluated Candidates <small>Safety-gated candidate search; showing {asArray(plan?.candidates).length} of {num(plan?.evaluatedCandidates, asArray(plan?.candidates).length)} evaluated candidates; selected action is highlighted</small></h3>
          {[...asArray(plan?.candidates)].sort((a, b) => Number(b.chosen === true) - Number(a.chosen === true) || Number(b.feasible === true) - Number(a.feasible === true) || num(a.score, Infinity) - num(b.score, Infinity)).slice(0, 5).map((c, i) => {
            const feasible = c.feasible === true;
            const chosen = c.chosen === true;
            const maneuver = str(c.maneuver, 'candidate').replaceAll('_', ' ');
            return <div className={`ai-candidate ${feasible ? 'feasible' : 'rejected'} ${chosen ? 'chosen' : ''}`} key={`${maneuver}-${i}`}>
              <b>{i + 1}. {maneuver}</b><span>{chosen ? <CheckCircle2 size={12} aria-hidden="true" /> : !feasible ? <XCircle size={12} aria-hidden="true" /> : null}{chosen ? 'SELECTED' : feasible ? 'FEASIBLE' : 'REJECTED'}</span>
              <small>Score {formatNumber(num(c.score), 2)} · robust clearance {formatNumber(num(c.minClearanceM), 2)} m · modelled conflict score {formatNumber(num(c.riskScore), 2)} · brake {formatNumber(num(c.brakingFraction), 2)} · combined accel {formatNumber(num(c.combinedPeakMps2), 2)} / μg {formatNumber(scenario.friction * 9.81, 2)} m/s² · {Array.isArray(c.rejectionReasons) && c.rejectionReasons.every((reason) => typeof reason === 'string') ? c.rejectionReasons.join(', ') : '—'}</small>
            </div>;
          })}
        </div>}
        {str(plan?.status) === 'no_safe_trajectory' && <p className="live-error" role="alert"><b>NO VERIFIED SAFE TRAJECTORY.</b> Every evaluated candidate violates at least one modeled safety constraint. Python is executing the lowest-predicted-harm mitigation; collision avoidance is not guaranteed.</p>}
        {predictions.length > 0 && <details className="ai-details"><summary>Predicted tracks ({predictions.length})</summary><div className="ai-table">{predictions.map((p, i) => <div className="ai-track" key={String(p.trackId ?? i)}><span className="track-id">{str(p.trackId, String(i))}</span><span>Envelope TTC {formatNumber(num(p.ttcS), 2)} s</span><span>CPA {formatNumber(num(p.cpaM), 2)} m</span><span>{str(p.approachDirection, 'front')} · radial closing {formatNumber(num(p.radialClosingSpeedMps), 1)} m/s</span><span>risk {formatNumber(num(p.risk), 2)}</span></div>)}</div></details>}
        <details className="ai-details" data-testid="ai-log" open>
          <summary>AI decision log ({aiLogs.length})</summary>
          {aiLogs.length === 0 ? <p className="live-hint">No AI transitions logged yet.</p> : <ul className="live-events mono">{aiLogs.map((l) => <li key={l.id} className={l.kind === 'warn' ? 'warn' : ''}>t={formatNumber(l.t, 2)} s · {l.text}</li>)}</ul>}
        </details>
      </section>
    </div>

    {h && <PhysicsAnalytics readout={physicsReadout} scenario={scenario} />}

    {h && <section className="live-panel live-telemetry" data-testid="telemetry" data-step={h.step} data-time={h.time} data-x={h.x} data-y={h.y} data-heading={h.heading} data-speed={h.speed} data-status={h.status} data-running={String(h.running)} data-scenario={scenarioId} data-steer={h.steerCmd} data-throttle={h.throttle} data-brake={h.brake} data-clamped={h.clamped} data-traffic={h.traffic.join(',')} data-control-mode={h.controlMode} data-ai-enabled={String(h.aiEnabled)} data-arbiter={h.arbiterStatus}>
      <h2><span className="live-panel-title"><Activity size={16} className="panel-heading-icon" aria-hidden="true" /> Vehicle Telemetry</span> <small>Vehicle telemetry · simulator state</small></h2>
      <div className="live-stats">
        <Stat label="Sim time" value={formatNumber(h.time, 2)} unit=" s" /><Stat label="Fixed steps" value={String(h.step)} /><Stat label="Speed" value={formatNumber(msToKmh(h.speed), 1)} unit=" km/h" />
        <Stat label="Position x" value={formatNumber(h.x, 1)} unit=" m" /><Stat label="Lateral y" value={formatNumber(h.y, 2)} unit=" m" warn={h.offRoad} /><Stat label="Heading" value={formatNumber((h.heading * 180) / Math.PI, 1)} unit="°" />
        <Stat label="Wheel angle" value={formatNumber(h.steerDeg, 1)} unit="°" /><Stat label="Accel." value={formatNumber(h.accel, 2)} unit=" m/s²" /><Stat label="Lateral accel." value={formatNumber(h.aLat, 2)} unit=" m/s²" />
      </div>
      <div className="live-truth"><span className="pill info">SIMULATOR GROUND TRUTH — not sensor data, never sent to the AI</span> Nearest object: {h.nearest ? <b>{h.nearest.id} · gap {formatNumber(h.nearest.gapM, 1)} m</b> : 'none'}{h.offRoad && <b className="warn"> · ego is off the road</b>}</div>
      <div className="live-truth"><span className="pill warn">AI OUTPUT</span> {tracks.length ? `${tracks.length} AI track(s), nearest ${formatNumber(num(tracks[0]?.distanceM), 1)} m` : 'none yet'}{command ? ` · last command t=${formatNumber(num(command.timestamp), 2)} s` : ''}</div>
      <div className="live-perf mono">Runtime: fixed step {formatNumber(sim.dt * 1000, 0)} ms · {formatNumber(h.stepsPerSec, 0)} steps/s · display {formatNumber(h.fps, 0)} fps · clamped frames {h.clamped}{h.dropped > 0 ? ` · dropped ${formatNumber(h.dropped, 1)} sim-s` : ''}</div>
      {h.events.length > 0 && <ul className="live-events">{h.events.map((e, i) => <li key={i}>t={formatNumber(e.t, 2)} s · {e.type}{e.with ? ` · ${e.with}` : ''}</li>)}</ul>}
    </section>}
  </main>;
}
