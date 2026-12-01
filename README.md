![Cover](./public/assets/cover-01.webp)

# Plotter Alive

Turn your [Line-us](https://www.line-us.com/) plotter into a realtime creative partner.

## Concepts

- **Reflection**: the human draws obstacles, and the plotter bounces off them.
- **Isolation**: the human draws islands, and the plotter draws contour lines around them.
- **Connection**: the human draws cores, and the plotter connects them like a spider web.

| Concept    | Process                                     | Result                                    |
| ---------- | ------------------------------------------- | ----------------------------------------- |
| Reflection | ![Process](./public/assets/bounce.gif)      | ![Output](./public/assets/bounce-01.webp) |
| Isolation  | ![Island mode](./public/assets/island.gif)  | ![Output](./public/assets/island-01.webp) |
| Connection | ![Spider web mode](./public/assets/web.gif) | ![Output](./public/assets/web-01.webp)    |

## UI

![UI](./public/assets/ui.gif)

The UI includes these calibration tools:

- Drag-and-drop calibration of the projection matrix
- An eyedropper for picking the exact ink color the webcam sees
- Camera intrinsics calibration with a checkerboard pattern (focal length, principal point, distortion coefficients)
- Arm kinematics calibration that fits a transformation matrix from 9 points

## Design notes

- Inspired by [Sougwen Chung](https://sougwen.com/), I wanted to explore realtime interaction with a drawing robot arm.
- I'm using a [Line-us](https://www.line-us.com/) plotter I found in our lab's storage bin. It seems to be an old gadget that others had abandoned. Let's give it a new life!
- I spent a ton of time trying to upgrade the plotter's firmware so a web app could control it directly over WebSocket. (With Claude's help, I found an undocumented G-code that triggers a firmware update.)
- The first prototype worked, but the plotter is too cheap to be precise. I ended up writing a lot of software calibration tools so that what the webcam sees lines up exactly with where the arm goes.
- The limits of the computer vision and the robot's kinematics decide where the drawing's edge falls.
  - For human artists: can we draw what we can't see? Can we see what we can't draw? How will a machine help us see and draw beyond our own physical limits?

## Developer Notes

### Run

Requires Node.js 20+.

```bash
npm install
npm run dev          # http://localhost:5173
npm test             # Vitest suites
npm run build        # tsc --noEmit + Vite build
npm run build:wasm   # only if you edit wat/cv_hand_simd.wat (needs WABT's wat2wasm)
npm run emulator     # Line-us firmware emulator: ws://localhost:1338, tcp 127.0.0.1:1337
```

The emulator accepts `--profile=dedicated|shared|nagle|lossy` to simulate network conditions (`npx tsx emulator/lineus-emulator.ts --profile=shared`).

### Pages

| Page             | Role                                                                         |
| ---------------- | ---------------------------------------------------------------------------- |
| `index.html`     | Navigation hub and status of the active camera and calibration               |
| `studio.html`    | Reflection prototype (kinetic planner)                                       |
| `growth.html`    | Isolation and connection prototypes (procedural growth around human ink)     |
| `calibrate.html` | Five steps, saved automatically: focus, lens, paper corners, ink colors, arm |

### Layout

- `src/cv/`: camera, homography, lens intrinsics, WASM wrapper, calibration storage
- `src/robotics/`: 2-link kinematics, G-code protocol, WebSocket transport, hardware twin
- `src/prototypes/`: the drawing behaviors
- `wat/cv_hand_simd.wat`: a hand-written WASM SIMD kernel that does undistortion, homography, ink segmentation and the SDF in under 2 ms per frame. The prebuilt `public/cv_hand_simd.wasm` is committed.

### Ink tracking

A pixel counts as ink if it is saturated and its hue is within ±14° of an ink color (blue = human, red = plotter). Ink is additive: a pixel that stays ink for about 2 s latches permanently. That way the arm, hands and shadows can hide ink but never erase it.

### Hardware setup

1. Put the host and the Line-us (firmware ≥ 3.0.0) on a dedicated 2.4 GHz access point.
2. In **Calibrate**, work through the steps in order: manual focus, optional chessboard lens calibration, 4 paper corners on the printed registration sheet, ink colors, then 9-point arm calibration. Aim for a VERIFY error of 0.5 mm or less.
3. In **Studio** or **Growth**, set the robot to WebSocket, connect to `ws://line-us.local`, and start.
