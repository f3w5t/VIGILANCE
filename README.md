<div align="center">
  <img src="branding/assets/Neon%20Radar%20Shield%20Car%20Icon.png" alt="VIGILANCE app icon" width="160" />
  <h1>VIGILANCE</h1>
  <h3>Intelligent Collision Prediction &amp; Prevention System</h3>
  <p><strong>Predict the Danger. Prevent the Impact.</strong></p>
  <p>Developed by <strong>NEUROX</strong> — Intelligent Systems &amp; Technology Team</p>

  <p>
    <a href="https://github.com/f3w5t/VIGILANCE/stargazers"><img src="https://img.shields.io/github/stars/f3w5t/VIGILANCE?style=for-the-badge&color=00c8e8" alt="GitHub stars" /></a>
    <a href="https://github.com/f3w5t/VIGILANCE/network/members"><img src="https://img.shields.io/github/forks/f3w5t/VIGILANCE?style=for-the-badge&color=64748b" alt="GitHub forks" /></a>
    <a href="https://github.com/f3w5t/VIGILANCE/blob/main/LICENSE"><img src="https://img.shields.io/github/license/f3w5t/VIGILANCE?style=for-the-badge&color=22c55e" alt="MIT License" /></a>
  </p>
  <p>
    <img src="https://img.shields.io/badge/React-18.3-61DAFB?logo=react&logoColor=111827" alt="React" />
    <img src="https://img.shields.io/badge/TypeScript-5.7-3178C6?logo=typescript&logoColor=white" alt="TypeScript" />
    <img src="https://img.shields.io/badge/Python-AI%20Worker-3776AB?logo=python&logoColor=white" alt="Python" />
    <img src="https://img.shields.io/badge/Electron-Desktop-47848F?logo=electron&logoColor=white" alt="Electron" />
    <img src="https://img.shields.io/badge/Three.js-3D%20Visualization-black?logo=threedotjs&logoColor=white" alt="Three.js" />
    <img src="https://img.shields.io/badge/Platform-Windows-0078D4?logo=windows&logoColor=white" alt="Windows" />
  </p>
</div>

---

## Table of Contents

- [Overview](#overview)
- [Why VIGILANCE](#why-vigilance)
- [Core Capabilities](#core-capabilities)
- [How It Works](#how-it-works)
- [System Architecture](#system-architecture)
- [Technology Stack](#technology-stack)
- [Project Structure](#project-structure)
- [Getting Started](#getting-started)
- [Development Commands](#development-commands)
- [Building for Windows](#building-for-windows)
- [Safety and Project Scope](#safety-and-project-scope)
- [Team](#team)
- [License](#license)

---

## Overview

**VIGILANCE** is an AI-powered intelligent driving and collision-prevention system. It is designed to anticipate potentially dangerous driving situations by analyzing vehicle movement, forecasting trajectories, and evaluating possible safety maneuvers before a collision occurs.

The project combines a physics-based simulation layer, an interactive 3D environment, and a dedicated Python AI worker. Together, these components demonstrate how an intelligent driving system can assess a developing road hazard and evaluate responses such as **emergency braking** and **obstacle avoidance**.

VIGILANCE is delivered as a Windows desktop application built with Electron, while its interface and 3D visualization are developed with React, TypeScript, and Three.js.

## Why VIGILANCE

A collision-prevention system should do more than display an impact. It should help anticipate risk, understand how a situation is developing, and evaluate a response.

VIGILANCE brings these ideas into one interactive project:

- **Anticipate:** analyze the current simulated driving situation and estimate what may happen next.
- **Understand:** visualize vehicle movement and predicted trajectories in a 3D scene.
- **Evaluate:** use the AI worker to assess potential safety actions.
- **Demonstrate:** connect software engineering, AI decision-making, physics, and real-time visualization in a single desktop application.

## Core Capabilities

| Capability | Description |
|---|---|
| **Collision Risk Prediction** | Analyze the state and movement of the ego vehicle and surrounding obstacles to identify developing collision risks. |
| **Trajectory Forecasting** | Estimate future movement and display predicted paths to make potential conflicts easier to understand. |
| **AI-Assisted Maneuver Selection** | Evaluate candidate safety responses, including braking and obstacle avoidance. |
| **Physics-Based Simulation** | Use motion and vehicle-dynamics calculations to support scenario behavior. |
| **Interactive 3D Visualization** | Explore driving situations, vehicles, obstacles, and predicted trajectories through a Three.js scene. |
| **Desktop Application** | Run the project in a dedicated Electron desktop window with a locally managed backend and AI worker. |

## How It Works

At a high level, the application follows this workflow:

1. **Scenario input** — A simulated driving situation defines the ego vehicle and its surrounding environment.
2. **State analysis** — The application processes the available vehicle and obstacle states.
3. **Prediction** — The system estimates future movement and evaluates possible collision risks.
4. **Decision evaluation** — The Python AI worker assesses candidate maneuvers and returns its decision information.
5. **Simulation and visualization** — The application presents the driving situation, predicted trajectories, and the resulting response.

## System Architecture

```mermaid
flowchart TD
    U[User] --> E[Electron Desktop Shell]
    E --> R[React + TypeScript UI]
    R --> V[Three.js 3D Visualization]
    R --> S[Simulation and Physics Layer]
    S --> W[Local WebSocket Backend]
    W --> M[Simulation Manager]
    M --> P[Python AI Worker]
    P --> D[AI Decision / Maneuver Evaluation]
    D --> W
    W --> R
```

### Main Components

| Component | Responsibility |
|---|---|
| **Electron** | Creates the desktop window, loads the application, and manages the local backend lifecycle. |
| **React + TypeScript** | Implements the user interface, application state, and interaction flow. |
| **Three.js** | Renders the interactive 3D driving environment. |
| **Node.js Backend** | Hosts the local HTTP/WebSocket service and coordinates simulation sessions. |
| **Python AI Worker** | Runs the AI-side processing and communicates with the backend through a framed standard-I/O protocol. |
| **Vite** | Provides the frontend development server and production build. |

## Technology Stack

| Technology | Role in VIGILANCE |
|---|---|
| [React](https://react.dev/) | User interface |
| [TypeScript](https://www.typescriptlang.org/) | Frontend application logic and type safety |
| [Three.js](https://threejs.org/) | 3D scene rendering |
| [Python](https://www.python.org/) | AI worker |
| [Node.js](https://nodejs.org/) | Local backend and process management |
| [WebSocket](https://developer.mozilla.org/en-US/docs/Web/API/WebSockets_API) (`ws`) | Local real-time communication |
| [Electron](https://www.electronjs.org/) | Desktop application framework |
| [Vite](https://vite.dev/) | Development server and frontend bundling |
| [Electron Builder](https://www.electron.build/) | Windows installer and portable packaging |

## Project Structure

The repository is organized into the following main areas:

```text
VIGILANCE/
├── backend/                 # Local Node.js backend and WebSocket/session handling
│   ├── package.json
│   └── package-lock.json
├── branding/
│   └── assets/              # Application branding and source icon assets
├── build/                   # Desktop build resources and generated runtime assets
├── electron/                # Electron main process and preload bridge
├── public/                  # Static files served by the frontend
├── python/                  # Python AI worker, communication, and configuration
├── scripts/                 # Development, icon-generation, and packaging scripts
├── src/                     # React, TypeScript, simulation, and visualization source
├── LICENSE                  # MIT License
├── package.json             # Root dependencies and application scripts
├── package-lock.json        # Locked root JavaScript dependencies
├── index.html               # Frontend HTML entry point
├── tsconfig.json            # TypeScript configuration
└── vite.config.ts           # Vite configuration
```

## Getting Started

These instructions describe the **Windows desktop development workflow** represented by the current project scripts.

### Prerequisites

Install the following tools:

- **Windows** with PowerShell.
- **Node.js 22 or newer** and npm.
- **Python 3.10 or newer** for running the AI worker during development.
- An internet connection for installing dependencies and, when building the desktop package, downloading the Python embeddable runtime.

> The Windows packaging script currently prepares Python **3.12.10** as an embedded runtime for the packaged application.

### 1. Clone the Repository

```bash
git clone https://github.com/f3w5t/VIGILANCE.git
cd VIGILANCE
```

### 2. Install Project Dependencies

From the repository root, run:

```bash
npm run desktop:setup
```

This command installs the root JavaScript dependencies and the backend dependencies using the lockfiles included in the repository.

### 3. Check Python

```bash
python --version
```

The development backend resolves Python from `COLLISION_RADAR_PYTHON` when configured; otherwise, it checks the project-local `python/.venv` environment and then available Python launchers on `PATH`.

To specify a particular Python executable in **PowerShell**:

```powershell
$env:COLLISION_RADAR_PYTHON = "C:\Path\To\Python\python.exe"
```

Set this in the same terminal session before launching VIGILANCE. Make sure that interpreter has the Python packages required by the worker.

### 4. Launch VIGILANCE in Development Mode

```bash
npm run desktop:dev
```

This starts the Vite development server and opens the Electron desktop application. Electron starts the local backend, which supervises the Python worker when a simulation session requires it.

## Development Commands

Run these commands from the project root:

| Command | Description |
|---|---|
| `npm run desktop:setup` | Install root and backend Node.js dependencies. |
| `npm run desktop:dev` | Start the Vite development server and Electron desktop app. |
| `npm run dev` | Start the Vite frontend development server. |
| `npm run build` | Run the TypeScript check and create the Vite production build. |
| `npm run preview` | Preview the Vite production build. |
| `npm run backend` | Start the local Node.js backend directly. |
| `npm run desktop:build` | Prepare assets and Python runtime, build the frontend, and package Windows applications. |

## Building for Windows

To create the Windows installer and portable application:

```powershell
npm run desktop:build
```

The script performs the following steps:

1. Installs backend dependencies.
2. Generates the Windows application icon from the source branding asset.
3. Runs the TypeScript check and Vite production build.
4. Prepares the Python 3.12.10 embeddable runtime.
5. Runs Electron Builder for the **NSIS installer** and **portable executable** targets.

Build artifacts are written to:

```text
release/
```

The first packaged build downloads the Python embeddable runtime from Python.org, so an internet connection is required during that step.

## Safety and Project Scope

VIGILANCE is a software simulation and decision-support project. It is intended for experimentation, demonstration, and educational purposes. **It is not a certified automotive safety system** and must not be used as the sole basis for real-world driving decisions or vehicle control.

Real-world deployment would require extensive validation, suitable sensors and hardware integration, safety engineering, and compliance testing against applicable automotive standards.

## Team

<div align="center">
  <h3>NEUROX</h3>
  <p><strong>Intelligent Systems &amp; Technology Team</strong></p>
  <p><em>Building intelligent systems that anticipate risk and act before impact.</em></p>
</div>

## License

This project is licensed under the **MIT License**. See the [`LICENSE`](LICENSE) file for the full license text.

---

<div align="center">
  <strong>VIGILANCE</strong><br />
  <em>Predict the Danger. Prevent the Impact.</em><br /><br />
  Made by <strong>NEUROX</strong> with a focus on intelligent systems and safer decision-making.
</div>
