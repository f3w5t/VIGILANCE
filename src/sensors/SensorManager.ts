/**
 * Schedules all virtual sensors against simulation time and emits protocol packets through a sink.
 *
 * The manager never inspects measurements and never touches the scene: it only asks each sensor whether it is
 * due, takes one sample, attaches identity/metadata and hands the packet to the transport. A failed send is
 * counted as a dropped packet, never silently ignored. Sensor errors are counted and surfaced in the UI.
 */
import type { Sensor, SensorContext, SensorManagerSnapshot, SensorPacket, SensorSample, SensorSink } from './types.ts';
import { log } from '../utils/logger';

export interface SensorManagerOptions { sensors: Sensor[] }

export class SensorManager {
  readonly sensors: Sensor[];
  enabled = true;
  private totals = { packets: 0, dropped: 0, errors: 0 };
  private errors: string[] = [];

  constructor(options: SensorManagerOptions) {
    if (!options.sensors.length) throw new RangeError('SensorManager needs at least one sensor.');
    const ids = new Set<string>();
    for (const s of options.sensors) {
      if (ids.has(s.id)) throw new RangeError(`Duplicate sensor id ${s.id}.`);
      ids.add(s.id);
    }
    this.sensors = options.sensors;
    log.info('sensors', 'sensor manager initialized', { sensors: this.sensors.map((sensor) => ({ id: sensor.id, type: sensor.type, frame: sensor.frame })) });
  }

  byId(id: string): Sensor | undefined { return this.sensors.find((s) => s.id === id); }

  /** Called once per rendered frame with the CURRENT fixed-step state. Only due sensors take measurements. */
  update(ctx: SensorContext, sink: SensorSink): void {
    if (!this.enabled) return;
    for (const sensor of this.sensors) {
      if (!sensor.due(ctx.simTime)) continue;
      let sample: SensorSample | null = null;
      try { sample = sensor.sample(ctx); }
      catch (e) {
        this.totals.errors++;
        this.errors.push(`${sensor.id}: ${e instanceof Error ? e.message : String(e)}`);
        log.error('sensors', `sample failed: ${sensor.id}`, e);
        if (this.errors.length > 10) this.errors.shift();
        continue;
      }
      if (!sample) continue;
      const packet: SensorPacket = {
        type: sensor.type, sensorId: sensor.id, frame: sensor.frame, simTime: ctx.simTime,
        seq: sensor.nextSeq - 1, data: sample.data, payload: sample.payload, bin: sample.bin,
      };
      let accepted = false;
      try { accepted = sink(packet); }
      catch (e) { this.totals.errors++; this.errors.push(`${sensor.id} sink: ${e instanceof Error ? e.message : String(e)}`); log.error('sensors', `packet sink failed: ${sensor.id}`, e); }
      if (accepted) { this.totals.packets++; if (this.totals.packets === 1 || this.totals.packets % 100 === 0) log.debug('sensors', 'sensor packet transmitted', { sensorId: sensor.id, type: sensor.type, simTime: ctx.simTime, totalPackets: this.totals.packets }); } else { this.totals.dropped++; sensor.markDropped(); log.warn('sensors', 'sensor packet dropped', { sensorId: sensor.id, simTime: ctx.simTime, dropped: this.totals.dropped }); }
    }
  }

  reset(): void { log.info('sensors', 'sensor manager reset', { previousTotals: this.totals }); for (const s of this.sensors) s.reset(); this.totals = { packets: 0, dropped: 0, errors: 0 }; this.errors = []; }

  snapshot(): SensorManagerSnapshot {
    return { enabled: this.enabled, sensors: this.sensors.map((s) => s.stats()), packets: this.totals.packets, dropped: this.totals.dropped };
  }

  get errorsTail(): readonly string[] { return this.errors; }
  get errorCount(): number { return this.totals.errors; }
}
