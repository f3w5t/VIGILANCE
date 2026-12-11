/**
 * TEMPORARY manual test controls for AI Live Simulation (Phase 2).
 * Their only purpose is to prove that live commands change the vehicle's real simulated motion.
 * They are not an autonomous driver and make no decisions: every output is a direct function of the
 * human's keys/sliders. Pure and deterministic: ramping advances per FIXED simulation step.
 */
import type { LiveControls } from './live.ts';

export type ManualKey = 'steerLeft' | 'steerRight' | 'throttle' | 'brake' | 'emergency';
export type ManualAxis = keyof LiveControls;

/** Units: input-fraction per second. */
export const MANUAL_RATES = Object.freeze({
  throttleUp: 2.0, throttleDown: 6.0, brakeUp: 4.0, brakeDown: 8.0, emergencyBrakeUp: 25.0,
  steerToward: 2.4, steerReturn: 3.5,
});

const moveToward = (cur: number, target: number, maxDelta: number) => (Math.abs(target - cur) <= maxDelta ? target : cur + Math.sign(target - cur) * maxDelta);
const clamp = (n: number, lo: number, hi: number) => Math.min(hi, Math.max(lo, n));

export class ManualController {
  private keys = new Set<ManualKey>();
  private sliders: Partial<LiveControls> = {};
  private value: LiveControls = { steering: 0, throttle: 0, brake: 0 };

  setKey(key: ManualKey, down: boolean): void { if (down) this.keys.add(key); else this.keys.delete(key); }
  clearKeys(): void { this.keys.clear(); }
  /** Slider targets apply to an axis only while no key is driving that axis. `undefined` releases the slider. */
  setSlider(axis: ManualAxis, value: number | undefined): void {
    if (value === undefined) { delete this.sliders[axis]; return; }
    if (!Number.isFinite(value)) throw new RangeError('Slider value must be finite.');
    this.sliders[axis] = axis === 'steering' ? clamp(value, -1, 1) : clamp(value, 0, 1);
  }
  get current(): LiveControls { return { ...this.value }; }
  isEmergency(): boolean { return this.keys.has('emergency'); }

  /** Advance the input ramps by one fixed step and return the controls to apply for that step. */
  step(dt: number): LiveControls {
    if (!Number.isFinite(dt) || dt <= 0) throw new RangeError('dt must be finite and positive.');
    const k = this.keys, s = this.sliders, r = MANUAL_RATES;
    const braking = k.has('brake') || k.has('emergency');
    const steerKey = (k.has('steerLeft') ? 1 : 0) - (k.has('steerRight') ? 1 : 0);
    const steerTarget = steerKey !== 0 ? steerKey : (s.steering ?? 0);
    const throttleTarget = braking ? 0 : k.has('throttle') ? 1 : (s.throttle ?? 0);
    const brakeTarget = braking ? 1 : (s.brake ?? 0);
    const v = this.value;
    const steerRate = Math.abs(steerTarget) > Math.abs(v.steering) && Math.sign(steerTarget) === Math.sign(v.steering || steerTarget) ? r.steerToward : r.steerReturn;
    this.value = {
      steering: moveToward(v.steering, steerTarget, steerRate * dt),
      throttle: moveToward(v.throttle, throttleTarget, (throttleTarget > v.throttle ? r.throttleUp : r.throttleDown) * dt),
      brake: moveToward(v.brake, brakeTarget, (brakeTarget > v.brake ? (k.has('emergency') ? r.emergencyBrakeUp : r.brakeUp) : r.brakeDown) * dt),
    };
    return { ...this.value };
  }

  /** Release everything and zero the ramps (used on simulation reset and when the window loses focus). */
  reset(): void { this.keys.clear(); this.sliders = {}; this.value = { steering: 0, throttle: 0, brake: 0 }; }
}
