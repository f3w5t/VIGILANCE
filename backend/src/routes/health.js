import { PROTOCOL_VERSION } from '../protocol/codec.js';

/** GET /health -> 200 JSON. `ok` means the HTTP server is up; the worker may legitimately be "stopped" between sessions. */
export function healthRoute(manager, startedAt) {
  return () => ({ status: 200, body: { status: 'ok', protocol: PROTOCOL_VERSION, uptimeS: Math.round((Date.now() - startedAt) / 100) / 10, ...manager.snapshot() } });
}
