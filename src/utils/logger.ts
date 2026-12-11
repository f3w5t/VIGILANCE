/**
 * Console-only diagnostics for VIGILANCE.
 * No UI panel and no file persistence; logs are emitted to DevTools Console.
 */
type LogLevel = 'debug' | 'info' | 'warn' | 'error';

const PREFIX = '[CollisionRadar]';

function write(level: LogLevel, area: string, event: string, details?: unknown): void {
  const method = console[level] ?? console.log;
  const stamp = new Date().toISOString();
  if (details === undefined) method(`${PREFIX} ${stamp} [${area}] ${event}`);
  else method(`${PREFIX} ${stamp} [${area}] ${event}`, details);
}

export const log = {
  debug: (area: string, event: string, details?: unknown) => write('debug', area, event, details),
  info: (area: string, event: string, details?: unknown) => write('info', area, event, details),
  warn: (area: string, event: string, details?: unknown) => write('warn', area, event, details),
  error: (area: string, event: string, details?: unknown) => write('error', area, event, details),
};
