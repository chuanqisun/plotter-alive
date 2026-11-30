# plotter-alive

Modular real-time computer vision and robotics workbench for interactive art with the **Line-us** robotic drawing arm.

The system separates reusable **Computer Vision (`src/cv`)** and **Robotics (`src/robotics`)** libraries from experimental **Prototypes (`src/prototypes`)**, powered by a hand-written **4.5 KB WebAssembly Text (WAT) SIMD128** kernel (`wat/cv_hand_simd.wat`) that runs fused lens undistortion + perspective homography + color ink segmentation + Chamfer SDF normal extraction in **< 2 ms** per frame.

**Ink tracking** is plain color segmentation: a pixel is ink if it is saturated (chroma/max > 0.45, chroma ≥ 20) and its hue is within ±14° of an ink color — blue = human (default), red = plotter. Ink is assumed additive: a pixel seen as ink for ~2 s latches permanently, so the plotter arm (black), pen clamp (white), hand and pen can occlude ink but never erase it, while things that come and go (hands, pens, shadows) never latch. Both thresholds were tuned on a live recording of a hand, a blue-tipped pen and shadows moving over the sheet. Ink colors can be re-sampled in 03 Calibrate, step 4.

---

## Multi-Page Architecture

All pages share a minimalist black-on-white monospace technical aesthetic and are linked from the root navigation hub (`index.html`):

| Page | Entry Point | Role |
| :--- | :--- | :--- |
| **00 Index** | `/index.html` | Minimal navigation hub + live readout of active camera, projection quad, optional intrinsics, and Line-us endpoint. |
| **01 Studio** | `/studio.html` | Kinetic Dialogue 3-workload prototype (*Ricochet Dialogue*, *Erosion & Memory*, *Refraction & Gravity*). Supports any connected webcam, optional intrinsics, in-browser hardware twin, or live WebSocket (`ws://localhost:1338` / `ws://line-us.local`). |
| **02 Growth** | `/growth.html` | **Procedural Growth** prototype uniting 4 evolution-aware organic growth algorithms (*Organic Silk Suture*, *Differential Lichen*, *Evolving Contours*, *Geodesic Voronoi*). Incrementally grows curved organic structures around hand-drawn crystal seeds while preserving permanent ink and open white space. |
| **03 Calibrate** | `/calibrate.html` | One page, five steps, auto-saved: **1. camera focus** (manual focus + live sharpness), **2. lens correction** (optional Zhang chessboard calibration), **3. paper corners** (4-corner projection mapping with loupe; printable 1:1 registration sheet, 2 per US Letter), **4. ink colors** (re-sample blue human / red plotter ink when lighting changes), **5. arm position** (manual: the arm stops above each of 9 crosshairs printed on the registration sheet inside a 20% padding; you lower/raise the pen and click where it touched on the rectified camera view; an affine arm mapping is fitted so camera space and arm motion overlap; VERIFY repeats at 4 points and reports the error in mm; optional G31 pen height). |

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
├── index.html, studio.html, growth.html, calibrate.html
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
│   └── pages/                    # Entry points for index, studio, growth, calibrate
└── tests/                        # 9 Vitest suites (33 tests)
```

---

## Physical Line-us Integration Workflow

1. **Network**: Put host PC and Line-us (Firmware ≥ `3.0.0`) on a dedicated **2.4 GHz AP** (`DTIM = 1`). Run from `http://localhost:5173` (Secure Context for `getUserMedia` while permitting unencrypted `ws://line-us.local`).
2. **Calibrate (`03 CALIBRATE`)**, in order (each step saves automatically):
   1. **Camera focus**: pick the webcam, turn on MANUAL focus and maximize SHARPNESS.
   2. **Lens (optional)**: only if paper edges look bowed — print the chessboard, capture 3+ tilted poses, SOLVE.
   3. **Paper corners**: print the registration sheet at 100%, fix it under the plotter, CLICK 4 CORNERS of the 60×90 mm rectangle.
   4. **Ink colors**: check blue = human, red = plotter in the INK view; re-sample when the lighting changes.
   5. **Arm position**: connect the Line-us, CALIBRATE: at each of the 9 printed crosshairs press PEN DOWN / PEN UP and click where the pen touched; then VERIFY at 4 points (aim for ≤ 0.5 mm).
3. **Run Live (`01 STUDIO`)**: Select your webcam, set `ROBOT = WEBSOCKET`, connect to `ws://line-us.local`, choose Workload 1/2/3, and click **START**.
