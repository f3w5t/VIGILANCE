import { spawn } from 'node:child_process';
import { setTimeout as delay } from 'node:timers/promises';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { createServer } from 'node:net';

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const viteEntry = path.join(root, 'node_modules', 'vite', 'bin', 'vite.js');
const electronEntry = path.join(root, 'node_modules', 'electron', 'cli.js');
const viteUrl = 'http://127.0.0.1:5173';
const children = [];
let stopping = false;

function start(command, args, options = {}) {
  const child = spawn(command, args, { cwd: root, stdio: 'inherit', windowsHide: true, ...options });
  children.push(child);
  child.on('error', (error) => {
    console.error(`[desktop] unable to start ${command}: ${error.message}`);
    void stop(1);
  });
  return child;
}

async function waitForVite(child) {
  for (let attempt = 0; attempt < 100; attempt += 1) {
    if (child.exitCode !== null) throw new Error(`Vite exited with code ${child.exitCode}.`);
    try {
      const response = await fetch(viteUrl);
      if (response.ok) return;
    } catch {}
    await delay(250);
  }
  throw new Error('Vite did not become ready within 25 seconds.');
}

function stop(code = 0) {
  if (stopping) return;
  stopping = true;
  for (const child of children) if (child.exitCode === null) child.kill();
  setTimeout(() => process.exit(code), 250).unref();
}

for (const port of [5173]) {
  const server = createServer();
  await new Promise((resolve, reject) => {
    server.once('error', reject);
    server.listen(port, '127.0.0.1', () => server.close(resolve));
  }).catch((error) => {
    throw new Error(`Port ${port} is unavailable. Stop the process using it and retry: ${error.message}`);
  });
}

try {
  const vite = start(process.execPath, [viteEntry, '--host', '127.0.0.1']);
  await waitForVite(vite);
  const electron = start(process.execPath, [electronEntry, '.'], {
    env: { ...process.env, VITE_DEV_SERVER_URL: viteUrl },
  });
  electron.once('exit', (code) => stop(code || 0));
  vite.once('exit', (code) => {
    if (!stopping) {
      console.error(`[desktop] Vite exited unexpectedly (${code}).`);
      stop(code || 1);
    }
  });
  process.once('SIGINT', () => stop(0));
  process.once('SIGTERM', () => stop(0));
} catch (error) {
  console.error(`[desktop] ${error.message}`);
  stop(1);
}
