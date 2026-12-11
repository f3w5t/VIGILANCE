import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { DEFAULT_LIMITS } from './protocol/codec.js';
import { resolvePython } from './python-resolver.js';

export const PROJECT_ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..', '..');
const int = (v, d, min = 0) => { const n = Number.parseInt(v ?? '', 10); return Number.isFinite(n) && n >= min ? n : d; };

export function loadConfig(env = process.env, overrides = {}) {
  const cfg = {
    host: env.COLLISION_RADAR_HOST || '127.0.0.1',
    port: int(env.COLLISION_RADAR_PORT, 8787),
    allowedOrigins: (env.COLLISION_RADAR_ALLOWED_ORIGINS || 'http://localhost:5173,http://127.0.0.1:5173,http://localhost:4173,http://127.0.0.1:4173').split(',').map((s) => s.trim()).filter(Boolean),
    limits: { maxHeaderBytes: int(env.COLLISION_RADAR_MAX_HEADER_BYTES, DEFAULT_LIMITS.maxHeaderBytes, 1024), maxPayloadBytes: int(env.COLLISION_RADAR_MAX_PAYLOAD_BYTES, DEFAULT_LIMITS.maxPayloadBytes, 1024) },
    workerScript: env.COLLISION_RADAR_WORKER_SCRIPT || path.join(PROJECT_ROOT, 'python', 'main.py'),
    workerIdleStopMs: int(env.COLLISION_RADAR_WORKER_IDLE_MS, 1000),
    startupTimeoutMs: int(env.COLLISION_RADAR_WORKER_STARTUP_MS, 15000, 100),
    ...overrides,
  };
  cfg.python = overrides.python ?? (() => resolvePython({ projectRoot: PROJECT_ROOT, env }));
  return cfg;
}
