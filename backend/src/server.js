import http from 'node:http';
import { fileURLToPath } from 'node:url';
import path from 'node:path';
import { loadConfig, PROJECT_ROOT } from './config.js';
import { PythonWorker } from './python-worker.js';
import { SimulationManager } from './simulation-manager.js';
import { attachWebSocket, isOriginAllowed } from './websocket.js';
import { healthRoute } from './routes/health.js';

/** Build (but do not start listening) the backend. Used by both the CLI entry point and the tests. */
export function createBackend(cfg = loadConfig(), logger = console) {
  const startedAt = Date.now();
  const createWorker = () => {
    const py = typeof cfg.python === 'function' ? cfg.python() : cfg.python; // resolved lazily so a missing Python is a session error, not a boot failure
    logger.log?.(`[backend] using Python from ${py.source}: ${py.command}`);
    return new PythonWorker({ command: py.command, args: [...(py.prefixArgs ?? []), '-u', cfg.workerScript], cwd: path.dirname(cfg.workerScript), env: py.env, limits: cfg.limits, startupTimeoutMs: cfg.startupTimeoutMs, ...(cfg.workerOptions ?? {}), logger });
  };
  const manager = new SimulationManager({ createWorker, logger, idleStopMs: cfg.workerIdleStopMs, ...(cfg.managerOptions ?? {}) });
  const health = healthRoute(manager, startedAt);
  const httpServer = http.createServer((req, res) => {
    const origin = req.headers.origin;
    const headers = { 'Content-Type': 'application/json; charset=utf-8', 'Cache-Control': 'no-store' };
    if (origin && isOriginAllowed(origin, cfg.allowedOrigins)) headers['Access-Control-Allow-Origin'] = origin;
    const route = req.method === 'GET' && req.url?.split('?')[0] === '/health' ? health : null;
    const { status, body } = route ? route() : { status: 404, body: { error: 'not_found' } };
    res.writeHead(status, headers); res.end(JSON.stringify(body));
  });
  const wss = attachWebSocket({ httpServer, manager, limits: cfg.limits, allowedOrigins: cfg.allowedOrigins, logger });
  return {
    httpServer, wss, manager, cfg,
    listen: () => new Promise((resolve, reject) => { httpServer.once('error', reject); httpServer.listen(cfg.port, cfg.host, () => { httpServer.off('error', reject); resolve(httpServer.address()); }); }),
    async close() { for (const c of wss.clients) c.terminate(); await new Promise((r) => wss.close(r)); await new Promise((r) => httpServer.close(r)); await manager.shutdown(); },
  };
}

if (process.argv[1] && path.resolve(process.argv[1]) === fileURLToPath(import.meta.url)) {
  const backend = createBackend();
  backend.listen().then((addr) => {
    console.log(`[backend] listening on http://${addr.address}:${addr.port} (health: /health, websocket: /ws); project root ${PROJECT_ROOT}`);
    if (typeof process.send === 'function') process.send({ type: 'backend-ready', port: addr.port });
  }).catch((e) => { console.error(`[backend] failed to start: ${e.code === 'EADDRINUSE' ? `port ${backend.cfg.port} is already in use (set COLLISION_RADAR_PORT)` : e.message}`); process.exit(1); });
  let closing = false;
  const stop = async (sig) => { if (closing) return; closing = true; console.log(`[backend] ${sig}: shutting down`); await backend.close(); process.exit(0); };
  process.on('message', (message) => { if (message?.type === 'shutdown') void stop('desktop request'); });
  process.on('SIGINT', () => stop('SIGINT')); process.on('SIGTERM', () => stop('SIGTERM'));
}
