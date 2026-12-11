/**
 * Synchronises the virtual sensor streams before forwarding them to Python.
 *
 * LiDAR drives the AI planning cadence (5 Hz). Higher-rate GNSS/IMU/radar/camera
 * packets are therefore coalesced per sensor and session, then the latest fresh
 * sample is flushed immediately before the next LiDAR packet. This prevents a
 * fast sensor from building a FIFO of obsolete measurements in the child-process
 * stdin pipe. Measurements are never inspected, modified, or fabricated here.
 */
const SENSOR_PRIORITY = Object.freeze({
  'sensor.gnss': 0,   // pose must be cached before LiDAR triggers planning
  'sensor.imu': 1,
  'sensor.radar': 2,
  'sensor.camera': 3,
  'sensor.lidar': 4,  // last: this is the planner trigger in Python
});

const MAX_AUX_AGE_S = 0.5;
const MAX_FUTURE_SKEW_S = 0.02;

export class SensorRouter {
  constructor(worker, options = {}) {
    this.worker = worker;
    this.maxAuxAgeS = options.maxAuxAgeS ?? MAX_AUX_AGE_S;
    this.maxFutureSkewS = options.maxFutureSkewS ?? MAX_FUTURE_SKEW_S;
    this.streams = new Map();
    this.pending = new Map();
    this.stats = {
      received: 0, forwarded: 0, coalesced: 0,
      droppedStale: 0, droppedExpired: 0,
      droppedBackpressure: 0, droppedNoWorker: 0,
      flushes: 0, lastFlushPackets: 0, lastFlushMs: 0,
    };
  }

  reset(session = null) {
    if (session === null) {
      this.streams.clear();
      this.pending.clear();
      return;
    }
    const prefix = `${session}:`;
    for (const key of this.streams.keys()) if (key.startsWith(prefix)) this.streams.delete(key);
    for (const key of this.pending.keys()) if (key.startsWith(prefix)) this.pending.delete(key);
  }

  #key(session, header) {
    return `${session}:${header.type}:${header.data.sensorId}`;
  }

  route(session, header, payload) {
    this.stats.received++;
    const key = this.#key(session, header);
    const previous = this.streams.get(key);
    if (previous && (header.seq <= previous.seq || header.simTime < previous.simTime)) {
      this.stats.droppedStale++;
      return { sent: false, reason: 'stale' };
    }

    // Mark the newest accepted sample immediately. A subsequent packet for the
    // same sensor replaces the pending sample instead of extending a FIFO.
    this.streams.set(key, { seq: header.seq, simTime: header.simTime });
    const packet = { header: { ...header, session }, payload, key };
    if (header.type !== 'sensor.lidar') {
      if (this.pending.has(key)) this.stats.coalesced++;
      this.pending.set(key, packet);
      return { sent: true, reason: 'coalesced' };
    }

    this.pending.set(key, packet);
    return this.#flushSession(session, header.simTime);
  }

  #flushSession(session, lidarTime) {
    const prefix = `${session}:`;
    const items = [...this.pending.entries()]
      .filter(([key]) => key.startsWith(prefix))
      .map(([key, value]) => ({ ...value, key }))
      .sort((a, b) => (SENSOR_PRIORITY[a.header.type] ?? 99) - (SENSOR_PRIORITY[b.header.type] ?? 99)
        || a.header.simTime - b.header.simTime
        || a.header.data.sensorId.localeCompare(b.header.data.sensorId));

    if (!items.length) return { sent: false, reason: 'empty_flush' };

    const started = performance.now();
    let sent = 0;
    for (const item of items) {
      const age = lidarTime - item.header.simTime;
      // Future-dated samples indicate a clock/order problem; do not present
      // them as data for an earlier LiDAR scan.
      if (age < -this.maxFutureSkewS) {
        this.pending.delete(item.key);
        this.stats.droppedStale++;
        continue;
      }
      // Aux sensors may not be sampled on every LiDAR tick. Retain only a
      // bounded recent cache; old camera/IMU/radar/GNSS packets are discarded.
      if (item.header.type !== 'sensor.lidar' && age > this.maxAuxAgeS) {
        this.pending.delete(item.key);
        this.stats.droppedExpired++;
        continue;
      }
      const result = this.worker.send(item.header, item.payload);
      if (!result.sent) {
        const remaining = items.filter((candidate) => this.pending.has(candidate.key));
        if (result.reason === 'backpressure') this.stats.droppedBackpressure += remaining.length;
        else this.stats.droppedNoWorker += remaining.length;
        // Do not retry old measurements on the next tick. New sensor samples
        // will repopulate this latest-value cache and a later LiDAR frame flushes it.
        for (const candidate of remaining) this.pending.delete(candidate.key);
        this.stats.flushes++;
        this.stats.lastFlushPackets = sent;
        this.stats.lastFlushMs = performance.now() - started;
        return { sent: false, reason: result.reason };
      }
      this.pending.delete(item.key);
      this.stats.forwarded++;
      sent++;
    }

    this.stats.flushes++;
    this.stats.lastFlushPackets = sent;
    this.stats.lastFlushMs = performance.now() - started;
    return { sent: sent > 0, reason: sent > 0 ? 'flushed' : 'no_fresh_packets', forwarded: sent };
  }

  snapshot() {
    return { ...this.stats, pending: this.pending.size, streams: this.streams.size };
  }
}
