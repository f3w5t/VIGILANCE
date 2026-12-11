# VIGILANCE Production Source

This folder contains the production VIGILANCE application source: the React and Three.js frontend, Electron desktop wrapper, Node.js backend, and Python AI worker. The original interface, simulation, physics, and AI implementations are included unchanged.

## Requirements

- Windows 10 or later, x64
- Node.js 22 or later and npm
- PowerShell
- Internet access for the first desktop build to download the pinned Python embeddable runtime and packaging dependencies

The default AI worker uses Python's standard library. Camera inference is optional and requires a separately supplied ONNX model and the packages listed in `python/requirements-camera.txt`; model weights are not included.

## Setup and run

From this directory, install the JavaScript dependencies and start the Electron development build:

```powershell
npm run desktop:setup
npm run desktop:dev
```

`desktop:setup` installs the root and backend dependencies from their lockfiles. The development launcher starts Vite and Electron; Electron supervises the local backend, which starts the Python worker when needed.

## Build Windows releases

```powershell
npm run desktop:build
```

The command type-checks and builds the frontend, generates the multi-resolution VIGILANCE icon, prepares the pinned Python 3.12.10 embeddable runtime, and packages an NSIS installer and portable executable under `release\`.

The installer is unsigned unless you configure a Windows code-signing certificate. Windows may display its standard unsigned-app warning.

## Configuration

Copy `.env.example` to `.env` when running the backend directly with `npm run backend`. Desktop builds use safe local defaults; Electron supplies the backend's loopback address, available port, packaged Python executable, and worker path. Do not put credentials in the source package.

To enable optional camera inference, provide your own compatible `.onnx` model and labels file, install the optional dependencies, and configure `COLLISION_RADAR_CAMERA_MODEL` and `COLLISION_RADAR_CAMERA_LABELS`. The application does not fabricate camera detections when a model is unavailable.

## Source layout

- `src/`, `public/` — React UI, Three.js simulation, vehicle models, and public assets
- `backend/src/` — local WebSocket/HTTP backend and Python-worker supervision
- `python/` — AI, perception, tracking, prediction, planning, and worker protocol
- `electron/` — secure Electron main process and preload bridge
- `branding/`, `build/app.ico` — supplied logo assets and Windows application icon
- `scripts/` — development launcher and production build preparation scripts

Tests, development-only experiments, installed dependencies, Python virtual environments, generated bundles, installers, and previous releases are intentionally not part of this source package.
