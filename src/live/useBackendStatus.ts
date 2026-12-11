import { useCallback, useEffect, useRef, useState } from 'react';
import { BackendClient } from './backendClient';
import type { Frame, SensorType } from './protocol';

export const BACKEND_URL: string = (import.meta.env.VITE_BACKEND_URL as string | undefined) || 'ws://127.0.0.1:8787/ws';

declare global {
  interface Window {
    vigilance?: {
      getBackendUrl: () => Promise<string>;
    };
  }
}

export interface WorkerInfo { state: string; pid: number | null; healthy: boolean; rttMs: number | null; python: string | null; capabilities: Record<string, { ready: boolean; reason?: string }> | null }
export interface BackendStatus {
  link: 'connecting' | 'connected' | 'offline';
  worker: WorkerInfo | null;
  session: string | null;
  error: string | null;
  heartbeatAgeS: number | null;
}
const initial: BackendStatus = { link: 'connecting', worker: null, session: null, error: null, heartbeatAgeS: null };

function toWorkerInfo(raw: unknown): WorkerInfo | null {
  if (!raw || typeof raw !== 'object') return null;
  const w = raw as Record<string, unknown>;
  return {
    state: String(w.state ?? 'unknown'), pid: typeof w.pid === 'number' ? w.pid : null, healthy: w.healthy !== false,
    rttMs: typeof w.rttMs === 'number' ? w.rttMs : null, python: typeof w.python === 'string' ? w.python : null,
    capabilities: w.capabilities && typeof w.capabilities === 'object' ? (w.capabilities as WorkerInfo['capabilities']) : null,
  };
}

export interface SensorSend {
  type: SensorType; simTime: number; sensorId: string; frame: string; seq: number;
  data: Record<string, unknown>;
  payload?: Uint8Array;
  bin?: { encoding: string; shape?: number[] };
}

/**
 * Connects to the Node backend on mount, starts a session (which makes Node launch the Python worker) and
 * mirrors the backend's REAL reports. Nothing here is inferred or simulated: if the backend is down the UI says so.
 * The simulation itself never depends on this connection.
 */
export function useBackendStatus(url: string | undefined = undefined, sessionConfig: Record<string, unknown> = { client: 'collision-radar-unified-dashboard', phase: 9 }) {
  const [status, setStatus] = useState<BackendStatus>(initial);
  const [attempt, setAttempt] = useState(0);
  const clientRef = useRef<BackendClient | null>(null);
  const lastBeat = useRef<number | null>(null);
  const frameHandlers = useRef(new Set<(f: Frame) => void>());
  // Stable primitive dependency: scenario-derived planner settings restart the Python session safely.
  const configKey = JSON.stringify(sessionConfig);

  useEffect(() => {
    let cancelled = false; lastBeat.current = null;
    setStatus(initial);
    let client: BackendClient | null = null;
    let off = () => {};
    let offState = () => {};
    const patch = (p: Partial<BackendStatus>) => { if (!cancelled) setStatus((s) => ({ ...s, ...p })); };
    // React StrictMode intentionally performs a mount -> cleanup -> mount cycle
    // in development. Defer the side effect by one task so the throwaway mount is
    // cancelled before it opens a socket or asks Node to spawn a Python worker.
    const connectTimer = window.setTimeout(() => {
      void (async () => {
        try {
          const backendUrl = url ?? (window.vigilance ? await window.vigilance.getBackendUrl() : BACKEND_URL);
          if (cancelled) return;
          client = new BackendClient({ url: backendUrl }); clientRef.current = client;
          off = client.onFrame((f) => {
            const d = f.header.data;
            frameHandlers.current.forEach((h) => { try { h(f); } catch (e) { console.error('[backend] frame handler failed:', e); } });
            if (f.header.type === 'system.status' && d.event === 'heartbeat') { lastBeat.current = performance.now(); patch({ worker: toWorkerInfo(d.worker), heartbeatAgeS: 0 }); }
            else if (f.header.type === 'system.error' && !d.requestId) {
              const code = String(d.code);
              patch({ error: `${code}: ${String(d.message)}`, ...(code === 'worker_exit' ? { session: null, worker: { state: 'crashed', pid: null, healthy: false, rttMs: null, python: null, capabilities: null } } : {}) });
            }
          });
          offState = client.onState((s) => { if (s === 'closed') patch({ link: 'offline', session: null }); });
          await client.connect(); if (cancelled) return; patch({ link: 'connected', error: null });
          const config = JSON.parse(configKey) as Record<string, unknown>;
          const session = await client.startSession(config); if (cancelled) return;
          patch({ session });
          const snap = await client.ping('backend'); if (cancelled) return;
          patch({ worker: toWorkerInfo(snap.data.worker) });
        } catch (e) {
          if (!cancelled) patch({ error: e instanceof Error ? e.message : String(e), ...(client?.state !== 'open' ? { link: 'offline' as const } : {}) });
        }
      })();
    }, 0);
    const timer = window.setInterval(() => { if (!cancelled && lastBeat.current !== null) setStatus((s) => ({ ...s, heartbeatAgeS: (performance.now() - lastBeat.current!) / 1000 })); }, 1000);
    return () => { cancelled = true; window.clearTimeout(connectTimer); off(); offState(); window.clearInterval(timer); client?.close(); if (clientRef.current === client) clientRef.current = null; };
  }, [url, attempt, configKey]);

  const reconnect = useCallback(() => setAttempt((n) => n + 1), []);
  /** Subscribe to every backend/worker frame. Returns an unsubscribe function. */
  const subscribe = useCallback((handler: (f: Frame) => void) => { frameHandlers.current.add(handler); return () => { frameHandlers.current.delete(handler); }; }, []);
  /** Fire-and-forget sensor packet. Returns false when there is no live session (the packet is dropped, not queued). */
  const sendSensor = useCallback((p: SensorSend): boolean => {
    const c = clientRef.current;
    if (!c || c.state !== 'open' || !c.session) return false;
    try { return c.sendSensor(p.type, { simTime: p.simTime, sensorId: p.sensorId, frame: p.frame, seq: p.seq, meta: p.data, payload: p.payload, bin: p.bin }); }
    catch (e) { console.error('[backend] sensor send failed:', e); return false; }
  }, []);
  /** Wait for the Python reset acknowledgement before allowing a new run to start. */
  const notifyReset = useCallback(async () => {
    const c = clientRef.current;
    if (!c || c.state !== 'open' || !c.session) throw new Error('Cannot reset the AI session: backend is not connected.');
    try { await c.resetSession(); }
    catch (e) {
      const message = e instanceof Error ? e.message : String(e);
      setStatus((s) => ({ ...s, error: message }));
      throw e;
    }
  }, []);
  return { status, reconnect, notifyReset, subscribe, sendSensor };
}
