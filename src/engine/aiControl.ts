/**
 * Applies Python-generated autonomous commands to the existing live physics, with a conservative fallback.
 *
 * This is the last line of defence in the browser: even if Python sends nothing, sends garbage, or stops
 * answering, the car never keeps an old throttle command. Commands are bounded, rate-limited and only accepted
 * if they are finite, correctly sequenced, from the current session and fresh in simulation time.
 *
 * It is not a safety certification and makes no claim about real vehicles.
 */
import type { LiveControls } from './live.ts';

export interface AiControlCommand {
  steering: number; throttle: number; brake: number;
  timestamp: number;                 // simulation time the command was computed for
  mode: string;                      // must be "autonomous" to be applied
  session?: string | null;
  seq?: number;
  basedOnSimTime?: number;
  ttlMs?: number;
  status?: string;
  reason?: string;
}

export type ArbiterState = 'ai' | 'waiting' | 'stale' | 'disconnected' | 'invalid' | 'rate-limited';

export interface ArbiterOptions {
  /** Maximum simulation-time age of an accepted command. */
  staleSimS?: number;
  /** Maximum wall-clock age (covers a paused simulation / stuck worker). */
  staleWallMs?: number;
  /** Brake applied when no fresh command exists. */
  fallbackBrake?: number;
  maxSteerRatePerS?: number;
  maxThrottleRatePerS?: number;
  maxBrakeRatePerS?: number;
  /** Largest permitted command/header timestamp skew in simulation seconds. */
  maxTimestampSkewS?: number;
  /** Largest permitted future command timestamp in simulation seconds. */
  maxFutureSimS?: number;
  /** Maximum future lead accepted into the command buffer before the sim catches up. */
  maxQueuedFutureSimS?: number;
  /** Longest accepted command TTL. */
  maxTtlMs?: number;
}

const DEFAULTS: Required<ArbiterOptions> = {
  staleSimS: 1.0, staleWallMs: 1500, fallbackBrake: 0.45,
  maxSteerRatePerS: 2.5, maxThrottleRatePerS: 3, maxBrakeRatePerS: 4,
  maxTimestampSkewS: 0.05, maxFutureSimS: 0.05, maxQueuedFutureSimS: 0.5, maxTtlMs: 1000,
};

const clamp = (n: number, lo: number, hi: number) => Math.min(hi, Math.max(lo, n));
const finiteIn = (n: unknown, lo: number, hi: number): n is number => typeof n === 'number' && Number.isFinite(n) && n >= lo && n <= hi;
const moveToward = (cur: number, target: number, maxDelta: number) => (Math.abs(target - cur) <= maxDelta ? target : cur + Math.sign(target - cur) * maxDelta);

export interface IngestResult { accepted: boolean; reason?: string }

export class AiCommandArbiter {
  readonly options: Required<ArbiterOptions>;
  private latest: { command: AiControlCommand; receivedWallMs: number; headerSimTime: number } | null = null;
  private current: LiveControls = { steering: 0, throttle: 0, brake: 0 };
  private lastSeq = -1;
  private connected = true;
  private lastStatus: ArbiterState = 'waiting';
  private lastAgeS: number | null = null;
  private rejected = 0;

  constructor(options: ArbiterOptions = {}) {
    this.options = { ...DEFAULTS, ...options };
    for (const [k, v] of Object.entries(this.options)) if (!Number.isFinite(v) || v < 0) throw new RangeError(`Arbiter option ${k} must be finite and non-negative.`);
  }

  markDisconnected(): void { this.connected = false; this.latest = null; this.lastStatus = 'disconnected'; }
  markConnected(): void { this.connected = true; }
  reset(): void { this.latest = null; this.current = { steering: 0, throttle: 0, brake: 0 }; this.lastSeq = -1; this.connected = true; this.lastStatus = 'waiting'; this.lastAgeS = null; this.rejected = 0; }

  get status(): ArbiterState { return this.lastStatus; }
  get ageS(): number | null { return this.lastAgeS; }
  get rejectedCount(): number { return this.rejected; }
  get command(): AiControlCommand | null { return this.latest?.command ?? null; }

  /** Accept a validated command frame. Invalid commands are rejected and never replace a good one. */
  ingest(raw: unknown, receivedWallMs: number, headerSimTime: number | null, expectedSession: string | null = null, headerSession: string | null = expectedSession, currentSimTime: number | null = null): IngestResult {
    if (!raw || typeof raw !== 'object') { this.rejected++; return { accepted: false, reason: 'not an object' }; }
    const c = raw as Partial<AiControlCommand>;
    if (!finiteIn(c.steering, -1, 1) || !finiteIn(c.throttle, 0, 1) || !finiteIn(c.brake, 0, 1)) { this.rejected++; return { accepted: false, reason: 'controls outside [-1,1]/[0,1] or non-finite' }; }
    if (!finiteIn(c.timestamp, 0, Number.MAX_SAFE_INTEGER)) { this.rejected++; return { accepted: false, reason: 'invalid timestamp' }; }
    if (!finiteIn(headerSimTime, 0, Number.MAX_SAFE_INTEGER)) { this.rejected++; return { accepted: false, reason: 'invalid header simulation timestamp' }; }
    if (!finiteIn(c.basedOnSimTime, 0, Number.MAX_SAFE_INTEGER)) { this.rejected++; return { accepted: false, reason: 'invalid basedOnSimTime' }; }
    if (!finiteIn(c.ttlMs, 1, this.options.maxTtlMs)) { this.rejected++; return { accepted: false, reason: 'invalid ttlMs' }; }
    if (Math.abs(c.timestamp - c.basedOnSimTime) > this.options.maxTimestampSkewS || Math.abs(c.timestamp - headerSimTime) > this.options.maxTimestampSkewS) { this.rejected++; return { accepted: false, reason: 'command and header timestamps disagree' }; }
    if (c.mode !== 'autonomous') { this.rejected++; return { accepted: false, reason: 'mode is not autonomous' }; }
    if (!expectedSession || typeof c.session !== 'string' || c.session !== expectedSession || headerSession !== c.session) { this.rejected++; return { accepted: false, reason: 'session missing or mismatch' }; }
    // A previous run can still have an AI frame in flight when the browser resets
    // its simulation clock to zero. Reject that old-epoch frame BEFORE updating
    // lastSeq, otherwise its high sequence number can poison the new run and make
    // every new command look stale. A small future lead is buffered below until
    // the fixed-step clock catches up; commands from a prior epoch are not.
    if (currentSimTime !== null && finiteIn(currentSimTime, 0, Number.MAX_SAFE_INTEGER)
      && c.timestamp - currentSimTime > this.options.maxQueuedFutureSimS) {
      this.rejected++;
      return { accepted: false, reason: 'command is too far ahead of the current simulation clock (possible prior-run frame)' };
    }
    if (typeof c.seq !== 'number' || !Number.isSafeInteger(c.seq) || c.seq < 0) { this.rejected++; return { accepted: false, reason: 'invalid or missing seq' }; }
    const seq = c.seq;
    if (seq <= this.lastSeq) { this.rejected++; return { accepted: false, reason: 'stale seq' }; }
    this.lastSeq = seq;
    this.latest = { command: { ...(c as AiControlCommand) }, receivedWallMs, headerSimTime };
    return { accepted: true };
  }

  /**
   * Controls for the next fixed step. `simTime` is the pre-step simulation time, `wallNowMs` the current
   * wall clock. If the command is stale/invalid/disconnected the conservative fallback is returned.
   */
  controlsAt(simTime: number, wallNowMs: number, dt: number): { controls: LiveControls; status: ArbiterState; ageS: number | null; reason: string } {
    if (!Number.isFinite(dt) || dt <= 0) throw new RangeError('dt must be finite and positive.');
    let target: LiveControls = { steering: 0, throttle: 0, brake: this.options.fallbackBrake };
    let status: ArbiterState = 'waiting';
    let reason = 'no autonomous command received yet';
    this.lastAgeS = null;

    if (!this.connected) { status = 'disconnected'; reason = 'backend/worker disconnected; conservative fallback'; }
    else if (this.latest) {
      const { command, receivedWallMs, headerSimTime } = this.latest;
      const ageS = simTime - command.timestamp;
      const wallAge = Math.max(0, wallNowMs - receivedWallMs);
      this.lastAgeS = ageS;
      if (ageS < -this.options.maxFutureSimS) { status = 'waiting'; reason = `AI command is scheduled ${(-ageS).toFixed(2)} s ahead of the simulation clock`; }
      else if (Math.abs(command.timestamp - headerSimTime) > this.options.maxTimestampSkewS || Math.abs(command.timestamp - command.basedOnSimTime!) > this.options.maxTimestampSkewS) { status = 'invalid'; reason = 'AI command timestamps disagree'; }
      else if (ageS * 1000 > command.ttlMs!) { status = 'stale'; reason = `AI command exceeded its ${command.ttlMs} ms TTL`; }
      else if (ageS > this.options.staleSimS) { status = 'stale'; reason = `AI command is ${ageS.toFixed(2)} s old in simulation time`; }
      else if (wallAge > this.options.staleWallMs) { status = 'stale'; reason = `AI command is ${Math.round(wallAge)} ms old in wall time`; }
      else {
        target = { steering: command.steering, throttle: command.throttle, brake: command.brake };
        status = 'ai'; reason = command.reason ?? 'fresh autonomous command';
      }
    }

    const o = this.options;
    this.current = {
      steering: moveToward(this.current.steering, target.steering, o.maxSteerRatePerS * dt),
      throttle: moveToward(this.current.throttle, target.throttle, o.maxThrottleRatePerS * dt),
      brake: moveToward(this.current.brake, target.brake, o.maxBrakeRatePerS * dt),
    };
    this.current = { steering: clamp(this.current.steering, -1, 1), throttle: clamp(this.current.throttle, 0, 1), brake: clamp(this.current.brake, 0, 1) };
    this.lastStatus = status;
    return { controls: { ...this.current }, status, ageS: this.lastAgeS, reason };
  }
}
