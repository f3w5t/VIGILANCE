import { app, BrowserWindow, Menu, dialog, ipcMain, protocol } from 'electron';
import { spawn } from 'node:child_process';
import { readFile, mkdir, writeFile } from 'node:fs/promises';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

protocol.registerSchemesAsPrivileged([
  { scheme: 'app', privileges: { standard: true, secure: true, supportFetchAPI: true, corsEnabled: true } },
]);

const here = path.dirname(fileURLToPath(import.meta.url));
const projectRoot = path.resolve(here, '..');
const devUrl = process.env.VITE_DEV_SERVER_URL;
const isDev = Boolean(devUrl);
const mimeTypes = {
  '.css': 'text/css; charset=utf-8',
  '.glb': 'model/gltf-binary',
  '.gltf': 'model/gltf+json',
  '.html': 'text/html; charset=utf-8',
  '.ico': 'image/x-icon',
  '.jpg': 'image/jpeg',
  '.js': 'text/javascript; charset=utf-8',
  '.json': 'application/json; charset=utf-8',
  '.png': 'image/png',
  '.svg': 'image/svg+xml',
  '.wasm': 'application/wasm',
  '.webp': 'image/webp',
};

app.setName('VIGILANCE');
app.setAppUserModelId('com.neurox.vigilance');
app.commandLine.appendSwitch('ignore-gpu-blocklist');
app.commandLine.appendSwitch('enable-webgl');
app.commandLine.appendSwitch('enable-gpu-rasterization');

let mainWindow;
let backendProcess;
let backendPort;
let backendStatus = { state: 'starting' };
let isShuttingDown = false;
let shutdownComplete = false;

function setBackendStatus(state, details = {}) {
  backendStatus = { state, ...details };
  mainWindow?.webContents.send('backend:status', backendStatus);
}

function startBackend() {
  const backendEntry = path.join(projectRoot, 'backend', 'src', 'server.js');
  const resourcesPath = process.resourcesPath;
  const env = {
    ...process.env,
    ELECTRON_RUN_AS_NODE: '1',
    COLLISION_RADAR_HOST: '127.0.0.1',
    COLLISION_RADAR_PORT: '0',
    COLLISION_RADAR_ALLOWED_ORIGINS: 'http://localhost:5173,http://127.0.0.1:5173,app://vigilance',
    COLLISION_RADAR_WORKER_SCRIPT: isDev
      ? path.join(projectRoot, 'python', 'main.py')
      : path.join(resourcesPath, 'python', 'main.py'),
  };
  if (!isDev) {
    env.COLLISION_RADAR_PYTHON = path.join(resourcesPath, 'python-runtime', 'python.exe');
  }

  setBackendStatus('starting');
  return new Promise((resolve) => {
    let isReady = false;
    const startupTimer = setTimeout(() => {
      if (isReady) return;
      const message = 'The local backend did not become ready within 15 seconds.';
      console.error(`[backend] ${message}`);
      setBackendStatus('error', { message });
      resolve(null);
    }, 15000);
    const failStartup = (message) => {
      if (isReady) return;
      clearTimeout(startupTimer);
      setBackendStatus('error', { message });
      resolve(null);
    };

    backendProcess = spawn(process.execPath, [backendEntry], {
      cwd: isDev ? projectRoot : resourcesPath,
      env,
      stdio: ['ignore', 'pipe', 'pipe', 'ipc'],
      windowsHide: true,
    });
    backendProcess.stdout.on('data', (data) => console.log(`[backend] ${data.toString().trimEnd()}`));
    backendProcess.stderr.on('data', (data) => console.error(`[backend] ${data.toString().trimEnd()}`));
    backendProcess.on('message', (message) => {
      if (message?.type !== 'backend-ready' || !Number.isInteger(message.port) || message.port < 1 || message.port > 65535) return;
      isReady = true;
      backendPort = message.port;
      clearTimeout(startupTimer);
      setBackendStatus('running', { pid: backendProcess.pid, port: backendPort });
      resolve(backendPort);
    });
    backendProcess.on('error', (error) => {
      console.error(`[backend] failed to start: ${error.message}`);
      failStartup(error.message);
    });
    backendProcess.on('exit', (code, signal) => {
      if (!isReady) {
        failStartup(`Backend exited before becoming ready (${signal || `code ${code}`}).`);
      } else if (!isShuttingDown) {
        const message = `Backend stopped unexpectedly (${signal || `code ${code}`}).`;
        console.error(`[backend] ${message}`);
        setBackendStatus('error', { message, code, signal });
      } else {
        setBackendStatus('stopped');
      }
    });
  });
}

async function loadAppProtocol() {
  const distRoot = path.resolve(projectRoot, 'dist');
  await protocol.handle('app', async (request) => {
    try {
      const url = new URL(request.url);
      if (url.hostname !== 'vigilance') return new Response('Not found', { status: 404 });
      let pathname = decodeURIComponent(url.pathname);
      if (pathname === '/' || pathname.endsWith('/')) pathname += 'index.html';
      const target = path.resolve(distRoot, `.${pathname}`);
      if (target !== distRoot && !target.startsWith(`${distRoot}${path.sep}`)) {
        return new Response('Forbidden', { status: 403 });
      }
      const body = await readFile(target);
      return new Response(body, {
        headers: { 'Content-Type': mimeTypes[path.extname(target).toLowerCase()] || 'application/octet-stream' },
      });
    } catch (error) {
      if (error?.code === 'ENOENT') return new Response('Not found', { status: 404 });
      console.error(`[app protocol] ${error.message}`);
      return new Response('Unable to load application asset', { status: 500 });
    }
  });
}

async function readWindowState() {
  try {
    const statePath = path.join(app.getPath('userData'), 'window-state.json');
    const state = JSON.parse(await readFile(statePath, 'utf8'));
    if (Number.isFinite(state.width) && Number.isFinite(state.height)) return state;
  } catch (error) {
    if (error?.code !== 'ENOENT' && !(error instanceof SyntaxError)) {
      console.warn(`[window] unable to read saved size: ${error.message}`);
    }
  }
  return { width: 1440, height: 960 };
}

async function saveWindowState(window) {
  if (window.isDestroyed() || window.isMaximized() || window.isFullScreen()) return;
  const bounds = window.getBounds();
  const statePath = path.join(app.getPath('userData'), 'window-state.json');
  try {
    await mkdir(path.dirname(statePath), { recursive: true });
    await writeFile(statePath, JSON.stringify({ width: bounds.width, height: bounds.height }), 'utf8');
  } catch (error) {
    console.warn(`[window] unable to save size: ${error.message}`);
  }
}

async function createWindow() {
  const state = await readWindowState();
  mainWindow = new BrowserWindow({
    title: 'VIGILANCE',
    width: Math.max(1024, state.width),
    height: Math.max(680, state.height),
    minWidth: 1024,
    minHeight: 680,
    show: false,
    autoHideMenuBar: true,
    icon: path.join(projectRoot, 'build', 'app.ico'),
    webPreferences: {
      preload: path.join(here, 'preload.cjs'),
      contextIsolation: true,
      nodeIntegration: false,
      sandbox: true,
      webSecurity: true,
      webgl: true,
    },
  });

  mainWindow.once('ready-to-show', () => mainWindow.show());
  mainWindow.webContents.setWindowOpenHandler(() => ({ action: 'deny' }));
  mainWindow.webContents.on('will-navigate', (event, url) => {
    const allowed = isDev ? url.startsWith(devUrl) : url.startsWith('app://vigilance/');
    if (!allowed) event.preventDefault();
  });
  mainWindow.webContents.on('before-input-event', (event, input) => {
    if (input.type === 'keyDown' && input.key === 'F11') {
      event.preventDefault();
      mainWindow.setFullScreen(!mainWindow.isFullScreen());
    }
  });
  mainWindow.on('resize', () => void saveWindowState(mainWindow));
  mainWindow.on('close', () => void saveWindowState(mainWindow));
  mainWindow.on('closed', () => { mainWindow = null; });

  if (isDev) await mainWindow.loadURL(devUrl);
  else await mainWindow.loadURL('app://vigilance/');
}

ipcMain.handle('app:get-version', () => app.getVersion());
ipcMain.handle('backend:get-url', () => {
  if (!backendPort) throw new Error('The local backend is unavailable.');
  return `ws://127.0.0.1:${backendPort}/ws`;
});
ipcMain.handle('backend:get-status', () => backendStatus);

async function stopBackend() {
  if (!backendProcess || backendProcess.exitCode !== null) return;
  await new Promise((resolve) => {
    const timer = setTimeout(() => {
      if (backendProcess.exitCode === null) backendProcess.kill();
      resolve();
    }, 8000);
    backendProcess.once('exit', () => {
      clearTimeout(timer);
      resolve();
    });
    try {
      backendProcess.send({ type: 'shutdown' }, (error) => {
        if (error) console.warn(`[backend] graceful shutdown request failed: ${error.message}`);
      });
    } catch (error) {
      console.warn(`[backend] graceful shutdown request failed: ${error.message}`);
    }
  });
}

app.on('before-quit', (event) => {
  if (shutdownComplete) return;
  event.preventDefault();
  if (isShuttingDown) return;
  isShuttingDown = true;
  void stopBackend().finally(() => {
    shutdownComplete = true;
    app.quit();
  });
});

app.whenReady().then(async () => {
  if (!isDev) await loadAppProtocol();
  Menu.setApplicationMenu(Menu.buildFromTemplate([
    { label: 'View', submenu: [{ role: 'togglefullscreen' }] },
  ]));
  await createWindow();
  void startBackend().catch((error) => {
    const message = error instanceof Error ? error.message : String(error);
    console.error(`[backend] failed to initialize: ${message}`);
    setBackendStatus('error', { message });
  });
  app.on('activate', () => { if (BrowserWindow.getAllWindows().length === 0) void createWindow(); });
}).catch((error) => {
  const message = error instanceof Error ? error.stack || error.message : String(error);
  console.error(`[app] failed to initialize: ${message}`);
  dialog.showErrorBox('VIGILANCE could not start', message);
  app.quit();
});

app.on('window-all-closed', () => {
  if (process.platform !== 'darwin') app.quit();
});
