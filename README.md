# plotter-alive

Modular real-time computer vision and robotics workbench for interactive art with the **Line-us** robotic drawing arm.

The system separates reusable **Computer Vision (`src/cv`)** and **Robotics (`src/robotics`)** libraries from experimental **Prototypes (`src/prototypes`)**, powered by a hand-written **4.5 KB WebAssembly Text (WAT) SIMD128** kernel (`wat/cv_hand_simd.wat`) that runs fused lens undistortion + perspective homography + color ink segmentation + Chamfer SDF normal extraction in **< 2 ms** per frame.

**Ink tracking** is plain color segmentation: a pixel is ink if it is saturated (chroma/max > 0.31, chroma ≥ 20) and its hue is within ±14° of an ink color — red = human (default), blue = plotter. Ink is assumed additive: a pixel seen as ink for ~8 frames latches permanently, so the plotter arm (black), pen clamp (white), hand and pen can occlude ink but never erase it, and moving occluders never latch. Ink colors can be re-sampled on the CV Sandbox page.

---

## Multi-Page Architecture

All pages share a minimalist black-on-white monospace technical aesthetic and are linked from the root navigation hub (`index.html`):

| Page | Entry Point | Role |
| :--- | :--- | :--- |
| **00 Index** | `/index.html` | Minimal navigation hub + live readout of active camera, projection quad, optional intrinsics, and Line-us endpoint. |
| **01 Studio** | `/studio.html` | Kinetic Dialogue 3-workload prototype (*Ricochet Dialogue*, *Erosion & Memory*, *Refraction & Gravity*). Supports any connected webcam, optional intrinsics, in-browser hardware twin, or live WebSocket (`ws://localhost:1338` / `ws://line-us.local`). |
| **02 Growth** | `/growth.html` | **Procedural Growth** prototype uniting 4 evolution-aware organic growth algorithms (*Organic Silk Suture*, *Differential Lichen*, *Evolving Contours*, *Geodesic Voronoi*). Incrementally grows curved organic structures around hand-drawn crystal seeds while preserving permanent ink and open white space. |
| **03 Projection** | `/projection.html` | Fixed-camera projection mapping utility. Select any webcam, pick or drag 4 paper corners with a **4× precision crosshair loupe**, preview optional barrel undistortion, print a **1:1 60×90 mm registration sheet**, and save homography. |
| **04 Intrinsics** | `/intrinsics.html` | **Optional** camera intrinsics calibration utility. Print a **1:1 7×5 chessboard sheet** (`6×4` inner corners, `12 mm` squares), capture tilted poses (or simulate 6 barrel-distorted poses), solve `(fx, fy, cx, cy, k1, k2)` via **Zhang's planar calibration**, export/import JSON, and toggle intrinsics on/off in the CV pipeline. |
| **05 CV Sandbox** | `/cv-utility.html` | Stand-alone real-time CV exerciser for any webcam. Re-sample the human/plotter ink colors, tune the `LATCH` frames, inspect live **Chamfer SDF normal vectors** and gravity-well centroids, and run a 120-frame 60 FPS kernel stress matrix. |
| **06 Robotics** | `/robotics.html` | Stand-alone real-time Line-us exerciser & diagnostics (real hardware or local emulator). Includes an interactive **Click-to-Jog 60×90 mm pad** (Pen-Up/Pen-Down), 4 hardware test patterns (Boundary Sweep, CW/CCW Backlash, Pen-Lift Cam, 48-seg Circle), 30× RTT/DTIM Spike Probe, and safety-checked G-code REPL. |

---

## Quick Start

### Prerequisites
- **Node.js 20+** (`npm`)
- Optional (only if editing `wat/cv_hand_simd.wat`): **WABT** (`wat2wasm`) — `sudo apt-get install wabt` or `brew install wabt`. The compiled `public/cv_hand_simd.wasm` is committed so `npm run dev` works immediately.

### Install & Run
```bash
npm install
npm run dev
```
Open `http://localhost:5173` (starts on **00 INDEX**).

### Run the Line-us Firmware 3.2.0 Network Emulator
Test real WebSocket (`ws://localhost:1338`) and raw TCP (`127.0.0.1:1337`) integration without physical hardware:

```bash
npm run emulator

# Optional network chaos profiles:
npx tsx emulator/lineus-emulator.ts --profile=dedicated   # 4±3ms RTT, 0% DTIM
npx tsx emulator/lineus-emulator.ts --profile=shared      # 14±8ms RTT + 3% DTIM spikes
npx tsx emulator/lineus-emulator.ts --profile=nagle       # +40ms Nagle stalls
npx tsx emulator/lineus-emulator.ts --profile=lossy       # 25±15ms + 8% DTIM + 2% TCP retx
```

### Development Commands
```bash
npm test              # Run all Vitest suites (kinematics, homography, intrinsics, protocol, twin, WASM CV, kinetic planner, procedural growth, WS emulator)
npm run test:watch    # Watch mode
npm run build:wasm    # Recompile wat/cv_hand_simd.wat -> public/cv_hand_simd.wasm
npm run build         # Strict TypeScript check (tsc --noEmit) + 7-page Vite production build
```

---

## Modular Codebase Layout

```text
plotter-alive/
├── index.html, studio.html, growth.html, projection.html, intrinsics.html, cv-utility.html, robotics.html
├── wat/cv_hand_simd.wat          # Hand-written WAT SIMD128 kernel (5.4 KB compiled)
├── public/cv_hand_simd.wasm      # Prebuilt WASM SIMD128 binary
├── emulator/lineus-emulator.ts   # Standalone Line-us Firmware 3.2.0 WS (:1338) + TCP (:1337) emulator
├── src/
│   ├── cv/                       # Reusable Computer Vision module (import from 'src/cv/index.ts')
│   │   ├── camera.ts             # Multi-webcam CameraManager + device selector dropdown
│   │   ├── homography.ts         # 3x3 projective DLT solver & RMS reprojection error
│   │   ├── intrinsics.ts         # Optional Zhang planar solver, Brown-Conrady distortion, chessboard detector & SVG
│   │   ├── wasm-cv.ts            # Zero-copy WAT SIMD128 wrapper with 0ms-overhead fused intrinsics+homography LUT
│   │   └── calibration-store.ts  # localStorage persistence + intrinsics JSON import/export
│   ├── robotics/                 # Reusable Robotics module (import from 'src/robotics/index.ts')
│   │   ├── kinematics.ts         # 2-link IK/FK & safe 60x90mm workspace (X:700..1900, Y:-900..900)
│   │   ├── protocol.ts           # Line-us G-code formatter, parser & collision safety validator
│   │   ├── hardware-twin.ts      # 50Hz RC servo plant (backlash/slew/lag), UVC delay queue, Wi-Fi chaos model
│   │   ├── transport.ts          # Production WebSocketLineUsTransport (hello, FIFO acks, watchdog, RTT)
│   │   └── patterns.ts           # Physical integration test G-code patterns
│   ├── prototypes/
│   │   ├── kinetic-planner.ts    # 3-workload kinetic reflection / memory / gravity planner
│   │   └── procedural-growth.ts  # 4-mode evolution-aware Procedural Growth engine (Silk, Lichen, Contours, Geodesic Voronoi)
│   ├── styles/minimal.css        # < 2 KB high-contrast black-on-white monospace CSS
│   ├── ui/nav.ts                 # Shared 7-page navigation bar
│   └── pages/                    # Entry points for index, studio, growth, projection, intrinsics, cv-utility, robotics
└── tests/                        # 9 Vitest suites (33 tests)
```

---

## Physical Line-us Integration Workflow

1. **Network**: Put host PC and Line-us (Firmware ≥ `3.0.0`) on a dedicated **2.4 GHz AP** (`DTIM = 1`). Run from `http://localhost:5173` (Secure Context for `getUserMedia` while permitting unencrypted `ws://line-us.local`).
2. **Robotics Bring-Up (`05 ROBOTICS`)**: Connect to `ws://line-us.local`, run **30× PROBE** to inspect RTT/DTIM spikes, test live XY **Click-to-Jog**, then run **60×90mm Boundary** and **CW/CCW Servo Backlash**.
3. **Optional Lens Intrinsics (`03 INTRINSICS`)**: If your wide-angle webcam shows bowed paper edges, print the 1:1 chessboard, capture 4–6 tilted poses, click **SOLVE INTRINSICS (ZHANG)**, and toggle **ENABLE INTRINSICS IN CV PIPELINE**. Skip this step if your camera has negligible lens distortion.
4. **Fixed-Camera Projection Mapping (`02 PROJECTION`)**: Select your webcam, click **CLICK 4 CORNERS** (or drag the 4 handles using the 4× loupe) onto the physical paper corners, and click **SAVE PROJECTION**.
5. **Optical Verification (`04 CV SANDBOX`)**: Select your webcam, verify clean ink masks (red = human, blue = plotter) and SDF normal arrows under your room lighting, re-sample ink colors if you use different pens, and click **SAVE TUNING**.
6. **Run Live (`01 STUDIO`)**: Select your webcam, set `ROBOT = WEBSOCKET`, connect to `ws://line-us.local`, choose Workload 1/2/3, and click **START**.
