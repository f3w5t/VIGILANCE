/**
 * Locate a Python interpreter without assuming it is called "python".
 * Order: COLLISION_RADAR_PYTHON -> project-local venv (python/.venv) -> Windows "py -3" launcher -> python3 -> python.
 * Dependencies are injectable so the logic is unit-testable for win32 and posix on any OS.
 */
import { existsSync } from 'node:fs';
import { spawnSync } from 'node:child_process';
import path from 'node:path';

export function venvInterpreter(projectRoot, platform = process.platform) {
  return platform === 'win32'
    ? path.win32.join(projectRoot, 'python', '.venv', 'Scripts', 'python.exe')
    : path.posix.join(projectRoot, 'python', '.venv', 'bin', 'python');
}

function probeWorks(command, args = [], spawn = spawnSync) {
  const r = spawn(command, [...args, '--version'], { encoding: 'utf8', windowsHide: true, timeout: 8000 });
  return !r.error && r.status === 0;
}

export function resolvePython({ projectRoot, env = process.env, platform = process.platform, exists = existsSync, probe = probeWorks } = {}) {
  const explicit = env.COLLISION_RADAR_PYTHON?.trim();
  if (explicit) return { command: explicit, prefixArgs: [], source: 'COLLISION_RADAR_PYTHON' };
  const venv = venvInterpreter(projectRoot, platform);
  if (exists(venv)) return { command: venv, prefixArgs: [], source: 'project virtual environment' };
  const candidates = platform === 'win32'
    ? [['py', ['-3']], ['python', []], ['python3', []]]
    : [['python3', []], ['python', []]];
  for (const [command, prefixArgs] of candidates) if (probe(command, prefixArgs)) return { command, prefixArgs, source: `PATH (${[command, ...prefixArgs].join(' ')})` };
  throw new Error(`No Python interpreter found. See README.md for setup details or set COLLISION_RADAR_PYTHON. Looked for ${venv} and ${candidates.map(([c, a]) => [c, ...a].join(' ')).join(', ')}.`);
}
