# HAL_HACK — Helicopter Fuel Injection Digital Twin

A real-time interactive 3D digital twin of the **Bendix RSA helicopter fuel injection system**, modeled in **Blender** and rendered in the browser with **Three.js** and **Vite**.

**Live Demo:** [halhack.vercel.app](https://halhack.vercel.app/)

---

## Overview

**HAL_HACK** visualizes internal fuel metering, impact-air pressure dynamics, and mechanical throttle/mixture linkages inside a Bendix RSA fuel injection unit from ground idle through cruise. Custom GLSL shaders animate pulsing fluid and air streams through curved multi-bend manifolds while a live telemetry HUD tracks chamber pressures, air-to-fuel ratio, altitude, velocity, and cumulative fuel burn.

---

## Key Features

- **BFS Ring-Centerline Flow Shader (`computePipeFlowDistances` & `createFlowMaterial`):**
  Computes geodesic along-pipe distances (`aFlowDist` vertex attribute) using Breadth-First Search ring-centerline arc lengths—with a bridged Dijkstra fallback for segmented meshes—so shader pulses stay cleanly perpendicular around every 90° bend without UV twist or stretching.
- **5 Color-Coded Fluid & Airflow Channels:**
  - **Tank Inlet** (`inlet`) — Violet
  - **Unmetered Fuel** (`pipe1`, `pipe1_1`) — Sky Blue
  - **Metered Fuel** (`pipe3`, `pipe3_1`) — Rose
  - **Impact Air** (`pipe2`, `pipe4`) — Teal
  - **Fuel Outlet** (`outlet_pipe`) — Orange
- **Interactive Engine & Linkage Controls:**
  Toggle **Engine ON / OFF** and drag vertical **Throttle** and **Mixture** levers (`0%–100%`) to animate mechanical linkages (`t_lever`, `l2`, `l1`, `connecting_lever`, `ball_lever`, `air_diaphragm`) and modulate flow velocity in real time.
- **3-Mode Metering Telemetry Chart (`METERING TELEMETRY`):**
  Rolling 15-second HiDPI canvas plot (120 samples at 125 ms intervals) with live mode switching:
  1. **Fuel & Air** — Fuel Flow Rate (`kg/s`), Mass Air Flow (`kg/s`), and Air/Fuel ratio (`A/F`)
  2. **Chamber ΔP** — Impact Pressure (`Chamber B`), Venturi Pressure (`Chamber A`), and differential pressure (`ΔP kPa`)
  3. **Flight** — Altitude (`m`), Airspeed (`m/s`), and automatic flight phase (`Ground Idle`, `Takeoff Roll`, `Climb`, `Cruise`, `Descent`)
- **Simulation Telemetry Readout & Studio PBR Scene:**
  Live HUD displaying Flight Phase, Height, Velocity, Chambers A–D (`kPa`), Mass Air Flow, Fuel Flow Rate, Elapsed Time, and Total Fuel Consumed (`kg`), rendered with `RoomEnvironment` PMREM reflections, three-point directional lighting, `ACESFilmicToneMapping`, and `OrbitControls`.

---

## Tech Stack

- **3D Rendering & Shaders:** [Three.js](https://threejs.org/) (`^0.172.0`), GLSL `ShaderMaterial`, `GLTFLoader`, `OrbitControls`, `RoomEnvironment`
- **3D Modeling:** Blender (`public/Main_model.glb`)
- **Build & Tooling:** Vite (`^6.2.2`), Vanilla ES Modules, HTML5 Canvas 2D
- **Deployment:** Vercel (`vercel.json`)

---

## Repository Structure

```text
HAL_HACK/
├── public/
│   └── Main_model.glb   # Blender-authored Bendix RSA assembly & pipe geometry
├── index.html           # Viewport entry page
├── main.js              # Three.js scene, BFS flow-distance solver, HUD & flight/metering math
├── package.json         # Dependencies & Vite scripts
├── vercel.json          # Vercel Vite build configuration
└── README.md            # Project documentation
```

---

## Local Development

### Prerequisites

- **Node.js** 18+ and **npm**

### Setup & Run

```bash
git clone https://github.com/tejasnaikj/HAL_HACK.git
cd HAL_HACK
npm install
npm run dev
```

Open `http://localhost:5173/` in a modern desktop browser.

### Usage

1. Click **Engine OFF** to toggle the engine **ON** (initializes Throttle and Mixture at 10%).
2. Drag the **Throttle** (orange) and **Mixture** (teal) levers vertically to drive mechanical linkages and adjust fuel/air flow.
3. Switch between **Fuel & Air**, **Chamber ΔP**, and **Flight** in the telemetry panel to inspect live curves.
4. Drag the 3D viewport to orbit, scroll to zoom, and right-drag to pan.

---

## Production Build & Deployment

```bash
npm run build
npm run preview
```

For Vercel, the included [`vercel.json`](vercel.json) configures the **Vite** framework preset with build command `npm run build` and output directory `dist`.
