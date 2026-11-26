# plotter-alive

Real-time kinetic dialogue between a human artist and a **Line-us** robotic drawing arm.

The system captures paper markings via computer vision, extracts obstacle surfaces, signed distance fields, and gravitational masses in **< 2 ms** using a hand-written **4.5 KB WebAssembly Text (WAT) SIMD128** kernel (`wat/cv_hand_simd.wat`), and streams 1-move-pipelined `G01` motion segments to the Line-us directly over WebSockets (`ws://line-us.local`) with zero backend required in production.

---

## Architecture & Multi-Page Utilities

Built with **Vite + TypeScript (`strict`) + Vitest + WABT (`wat2wasm`)** as a minimalist black-on-white multi-page engineering workbench:

| Page | Entry Point | Purpose |
| :--- | :--- | :--- |
| **01 Studio** | `/index.html` | Consolidated 3-workload interactive system (*1. Ricochet Dialogue*, *2. Erosion & Memory*, *3. Refraction & Gravity Wells*). Supports simulated tilted overhead camera or live webcam (`getUserMedia`), in-browser hardware twin, or live WebSocket (`ws://localhost:1338` emulator / `ws://line-us.local`). |
| **02 Diagnostics** | `/diagnostics.html` | Pre-flight physical integration console: connects to real Line-us or local emulator, runs automated **60×90 mm Boundary Sweep**, **CW/CCW Servo Backlash Test**, **Pen-Lift Cam Timing**, **48-seg Streaming Circle**, **30× RTT/DTIM Spike Probe**, and a safety-validated G-code REPL. |
| **03 Calibration** | `/calibration.html` | Interactive 4-corner perspective homography calibration with live RMS reprojection error, HSV/Value/Persistence threshold tuning (persisted to `localStorage` for Studio), and a **printable 1:1 60×90 mm SVG registration target**. |
| **04 Benchmark** | `/benchmark.html` | In-browser WAT SIMD128 correctness assertions and 60 FPS (`≤ 16.67 ms`) performance profiler across `120×180`, `240×360`, and `480×720`. |

---

## Quick Start

### Prerequisites
- **Node.js 20+** (`npm`)
- Optional (only if editing `wat/cv_hand_simd.wat`): **WABT** (`wat2wasm`) — e.g. `sudo apt-get install wabt` or `brew install wabt`. The compiled `public/cv_hand_simd.wasm` is checked into the repo so `npm run dev` works out of the box without WABT.

### Install & Run
```bash
npm install
npm run dev
```
Open `http://localhost:5173` in Chrome/Edge/Firefox.

### Run the Line-us Firmware 3.2.0 Network Emulator (No Hardware Needed)
Test the exact browser WebSocket protocol (`hello`, `G01`, `G28`, `ok`/`error`, 1-deep command buffer, Wi-Fi RTT/jitter/DTIM spikes) locally in a second terminal:

```bash
# Default: shared Wi-Fi with realistic ESP8266 DTIM beacon spikes
npm run emulator

# Or choose a specific network chaos profile:
npx tsx emulator/lineus-emulator.ts --profile=dedicated   # 4±3ms RTT, 0% DTIM
npx tsx emulator/lineus-emulator.ts --profile=shared      # 14±8ms RTT + 3% DTIM spikes
npx tsx emulator/lineus-emulator.ts --profile=nagle       # +40ms Nagle delayed-ACK stalls
npx tsx emulator/lineus-emulator.ts --profile=lossy       # 25±15ms + 8% DTIM + 2% TCP retx
```
The emulator listens on **`ws://localhost:1338`** (WebSocket) and **`127.0.0.1:1337`** (raw TCP with `\r\n\0` terminators). Connect to `ws://localhost:1338` from **01 Studio** (`TARGET = LIVE WEBSOCKET`) or **02 Diagnostics**.

---

## Development Commands

```bash
npm test              # Run all Vitest unit, WAT SIMD128 WASM, and live WS emulator tests
npm run test:watch    # Watch mode during development
npm run build:wasm    # Recompile wat/cv_hand_simd.wat -> public/cv_hand_simd.wasm (requires wat2wasm)
npm run build         # Strict TypeScript type-check (tsc --noEmit) + multi-page Vite production build
npm run preview       # Preview production build
```

---

## Repository Structure

```text
plotter-alive/
├── index.html, diagnostics.html, calibration.html, benchmark.html
├── wat/cv_hand_simd.wat          # Hand-written WAT SIMD128 CV kernel source
├── public/cv_hand_simd.wasm      # Compiled 4.5 KB WASM SIMD128 binary
├── emulator/lineus-emulator.ts   # Standalone Line-us Firmware 3.2.0 WS (:1338) + TCP (:1337) emulator
├── src/
│   ├── core/
│   │   ├── kinematics.ts         # 2-link IK/FK, safe 60x90mm bounds (X:700..1900, Y:-900..900)
│   │   ├── homography.ts         # 3x3 DLT projective homography solver & RMS error
│   │   ├── protocol.ts           # Line-us G-code formatter, parser & collision safety validator
│   │   ├── patterns.ts           # Physical integration test patterns (boundary, CW/CCW backlash, Z-cam)
│   │   ├── hardware-twin.ts      # 50Hz servo plant (backlash/slew/lag), UVC delay queue, Wi-Fi chaos model
│   │   ├── transport.ts          # Production WebSocketLineUsTransport (hello, FIFO acks, watchdog, RTT)
│   │   ├── wasm-cv.ts            # Zero-copy TypeScript wrapper for cv_hand_simd.wasm
│   │   ├── planner.ts            # 3-workload kinetic reflection / memory / gravity planner
│   │   └── calibration-store.ts  # localStorage bridge between Calibration and Studio pages
│   ├── styles/minimal.css        # < 2 KB high-contrast black-on-white monospace CSS
│   ├── ui/nav.ts                 # Shared multi-page navigation bar
│   └── pages/                    # Entry points for Studio, Diagnostics, Calibration, Benchmark
└── tests/                        # Vitest suite (kinematics, homography, protocol, twin, WASM CV, WS emulator)
```

---

## Physical Line-us Integration Checklist

When your physical Line-us arrives, follow this sequence to validate hardware before running live artwork:

1. **Network Setup**: Connect your computer and Line-us (Firmware ≥ `3.0.0`) to a dedicated **2.4 GHz Wi-Fi AP** (`DTIM = 1`, quiet channel). Serve the app over `http://localhost:5173` (or `http://localhost:4173`) — **do not** serve over `https://`, as browsers block unencrypted `ws://line-us.local` under Mixed Content rules while `http://localhost` allows both `getUserMedia` (Secure Context) and `ws://`.
2. **Protocol & Latency Check (`02 DIAGNOSTICS`)**: Click **USE `ws://line-us.local`** → **CONNECT**, verify the `hello VERSION:...` banner, then run **30× RTT PROBE** to confirm low jitter and minimal `> 60 ms` DTIM spikes.
3. **Mechanical & Backlash Check (`02 DIAGNOSTICS`)**: Run **60×90mm Boundary & Crosshair** (pen-up first or with scrap paper) to verify safe paper bounds (`X: 700..1900`, `Y: -900..900`), then run **CW/CCW Servo Backlash Test** to measure real servo deadband.
4. **Optical Registration (`03 CALIBRATION`)**: Print the **1:1 60×90mm Registration Target** at 100% scale, align it on the Line-us steel plate, switch camera source to **LIVE WEBCAM**, drag the 4 handles (`TL, TR, BR, BL`) onto the black corner fiducials, tune `SAT THR` / `VAL THR` / `PERSIST`, and click **SAVE TO STUDIO**.
5. **Run Live (`01 STUDIO`)**: Switch `TARGET` to **LIVE WEBSOCKET**, connect to `ws://line-us.local`, switch `INPUT` to **LIVE WEBCAM**, select Workload 1/2/3, and click **START**.
