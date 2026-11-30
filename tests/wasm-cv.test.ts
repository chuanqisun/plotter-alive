import fs from 'node:fs';
import path from 'node:path';
import { beforeAll, describe, expect, it } from 'vitest';
import { solveHomography, type CVProcessOptions, type QuadPoints, type RGB } from '../src/cv/index.ts';
import { WatSimdCVEngine } from '../src/cv/index.ts';

// Pixel values measured on the Logitech C930e rig (white paper). Pens: BLUE human marker, RED plotter pen.
const PAPER: RGB = [155, 154, 151];
const HUMAN_BLUE: RGB = [4, 20, 80];
const PLOTTER_RED: RGB = [141, 2, 0];
// Transients from a 15 s live recording (hand, blue-tipped pen, shadows): washed-out bluish grays
const BLUISH_SHADOW: RGB = [71, 80, 104];
const FAINT_PINK: RGB = [140, 104, 103]; // old, faded red lines on the paper
const GRAY_PENCIL: RGB = [148, 152, 148];
// Occluders that must never become ink
const BLACK_ARM: RGB = [22, 22, 24];
const WHITE_CLAMP: RGB = [235, 235, 232];
const SKIN: RGB = [200, 140, 110];

describe('Hand-Written WAT SIMD128 Kernel (cv_hand_simd.wasm)', () => {
  const engine = new WatSimdCVEngine();
  const W = 240;
  const H = 360;
  const identityH = solveHomography(
    [[0, 0], [W, 0], [W, H], [0, H]] as QuadPoints,
    [[0, 0], [W, 0], [W, H], [0, H]] as QuadPoints,
  );

  beforeAll(async () => {
    const wasmPath = path.resolve(process.cwd(), 'public/cv_hand_simd.wasm');
    const bytes = new Uint8Array(fs.readFileSync(wasmPath));
    await engine.initFromBytes(bytes);
    engine.configure(W, H);
  });

  function frame(fill: RGB = PAPER): Uint8ClampedArray {
    const buf = new Uint8ClampedArray(W * H * 4);
    for (let i = 0; i < W * H; i++) buf.set([...fill, 255], i * 4);
    return buf;
  }

  function rect(buf: Uint8ClampedArray, x0: number, y0: number, x1: number, y1: number, rgb: RGB): void {
    for (let y = y0; y < y1; y++) for (let x = x0; x < x1; x++) buf.set([...rgb, 255], (y * W + x) * 4);
  }

  const run = (buf: Uint8ClampedArray, opts: Partial<CVProcessOptions> = {}) =>
    engine.process(buf, W, H, identityH, { workload: 0, persistFrames: 1, ...opts });

  it('loads compact < 6 KB WAT SIMD binary cleanly', () => {
    expect(engine.ready).toBe(true);
    expect(engine.binaryBytes).toBeGreaterThan(1000);
    expect(engine.binaryBytes).toBeLessThan(6000);
  });

  it('segments blue human ink and red plotter ink by color with default refs; rejects everything else', () => {
    const f = frame();
    rect(f, 80, 100, 88, 200, HUMAN_BLUE);
    rect(f, 150, 100, 158, 200, PLOTTER_RED);
    rect(f, 20, 20, 40, 40, FAINT_PINK);
    rect(f, 50, 20, 70, 40, GRAY_PENCIL);
    rect(f, 80, 20, 100, 40, BLACK_ARM);
    rect(f, 110, 20, 130, 40, WHITE_CLAMP);
    rect(f, 140, 20, 160, 40, SKIN);

    engine.resetPersistence();
    const res = run(f);

    expect(res.grid[150 * W + 84]).toBe(1); // human blue -> obstacle
    expect(res.plotterMask[150 * W + 84]).toBe(0);
    expect(res.grid[150 * W + 154]).toBe(0); // plotter red never an obstacle
    expect(res.plotterMask[150 * W + 154]).toBe(255); // ...but tracked as plotter ink
    for (const x of [30, 60, 90, 120, 150]) {
      expect(res.grid[30 * W + x]).toBe(0);
      expect(res.plotterMask[30 * W + x]).toBe(0);
    }
    expect(res.grid[300 * W + 120]).toBe(0); // paper

    // Chamfer SDF normals point outward from the human stroke
    expect(res.normX[150 * W + 92]).toBeGreaterThan(0.85);
    expect(res.normX[150 * W + 76]).toBeLessThan(-0.85);
    expect(Math.abs(res.normY[150 * W + 92])).toBeLessThan(0.25);
  });

  it('tolerates lighting changes and thin strokes blended with paper; follows custom ink refs', () => {
    const f = frame();
    rect(f, 40, 100, 48, 200, [30, 57, 119]); // blue under brighter exposure
    rect(f, 100, 100, 108, 200, [2, 12, 50]); // blue in arm shadow
    rect(f, 160, 100, 168, 200, [85, 1, 0]); // red in shadow
    // Thin strokes, moderately blended with paper (saturation ~0.55)
    rect(f, 60, 250, 62, 300, [62, 78, 132]); // thin blue stroke
    rect(f, 120, 250, 122, 300, [160, 70, 78]); // thin red stroke
    // Shadow / blurred pen-tip edge (saturation 0.32): must be rejected outright
    rect(f, 180, 250, 200, 300, BLUISH_SHADOW);
    engine.resetPersistence();
    let res = run(f);
    expect(res.grid[150 * W + 44]).toBe(1);
    expect(res.grid[150 * W + 104]).toBe(1);
    expect(res.plotterMask[150 * W + 164]).toBe(255);
    expect(res.grid[270 * W + 61]).toBe(1);
    expect(res.plotterMask[270 * W + 121]).toBe(255);
    expect(res.grid[270 * W + 190]).toBe(0);

    // Swapped pens: red human marker, blue plotter pen
    engine.resetPersistence();
    res = run(f, { inkColors: { human: PLOTTER_RED, plotter: HUMAN_BLUE } });
    expect(res.grid[150 * W + 44]).toBe(0);
    expect(res.plotterMask[150 * W + 44]).toBe(255);
    expect(res.grid[150 * W + 164]).toBe(1);
  });

  it('treats ink as additive: latches after N frames, survives occlusion, ignores transient color', () => {
    const empty = frame();
    const inked = frame();
    rect(inked, 40, 40, 60, 60, HUMAN_BLUE);
    rect(inked, 100, 40, 104, 80, PLOTTER_RED);
    const opts = { persistFrames: 3, denoise: false };

    engine.resetPersistence();
    // Transient blue (e.g. the human's pen tip passing by) for 2 frames never latches
    run(inked, opts);
    run(inked, opts);
    let res = run(empty, opts);
    expect(res.grid[50 * W + 50]).toBe(0);

    // Stationary for 3 consecutive frames -> latched
    run(inked, opts);
    run(inked, opts);
    res = run(inked, opts);
    expect(res.grid[50 * W + 50]).toBe(1);
    expect(res.plotterMask[60 * W + 102]).toBe(255);

    // Arm, clamp and hand cover the ink for many frames: it must never be erased
    const occluded = frame();
    rect(occluded, 30, 30, 110, 50, BLACK_ARM);
    rect(occluded, 30, 50, 110, 56, WHITE_CLAMP);
    rect(occluded, 30, 56, 110, 90, SKIN);
    for (let i = 0; i < 20; i++) res = run(occluded, opts);
    expect(res.grid[50 * W + 50]).toBe(1);
    expect(res.plotterMask[60 * W + 102]).toBe(255);
    // ...and the hand itself never became ink
    expect(res.grid[70 * W + 80]).toBe(0);
    expect(res.plotterMask[70 * W + 80]).toBe(0);

    // A new mapping (homography change) clears latched ink
    const shifted = solveHomography(
      [[1, 0], [W, 0], [W, H], [0, H]] as QuadPoints,
      [[0, 0], [W, 0], [W, H], [0, H]] as QuadPoints,
    );
    res = engine.process(empty, W, H, shifted, { workload: 0, ...opts });
    expect(res.grid[50 * W + 50]).toBe(0);
  });

  it('extracts a blue human ink blob as a Gravity Well in Workload 2 and runs under 10 ms at 240x360', () => {
    const f = frame();
    // Thick blue blob centered at (120 px, 180 px) = (30 mm, 45 mm), radius 20 px (5 mm)
    for (let y = 155; y <= 205; y++) {
      for (let x = 95; x <= 145; x++) {
        if (Math.hypot(x - 120, y - 180) <= 20) f.set([...HUMAN_BLUE, 255], (y * W + x) * 4);
      }
    }
    engine.resetPersistence();
    const res = run(f, { workload: 2 });

    expect(res.wells.length).toBe(1);
    expect(res.wells[0].x).toBeCloseTo(30.0, 0);
    expect(res.wells[0].y).toBeCloseTo(45.0, 0);
    expect(res.grid[180 * W + 120]).toBe(3); // tagged as non-blocking gravity lens
    expect(res.timings.totalMs).toBeLessThan(10.0);
  });
});

describe('Native 1280x720 camera frames', () => {
  it('warps a 720p frame (with lens intrinsics) and finds ink anywhere in the frame', async () => {
    const engine = new WatSimdCVEngine();
    await engine.initFromBytes(new Uint8Array(fs.readFileSync(path.resolve(process.cwd(), 'public/cv_hand_simd.wasm'))));
    engine.configure(240, 360);
    const CW = 1280, CH = 720;
    const cam = new Uint8ClampedArray(CW * CH * 4);
    for (let i = 0; i < CW * CH; i++) cam.set([155, 154, 151, 255], i * 4);
    // Paper quad in the right half of the frame (pixels beyond the old 640x480 buffer)
    const quad: QuadPoints = [[800, 60], [1160, 60], [1160, 660], [800, 660]];
    // Blue human ink blob near the bottom-right paper corner: paper mm (50, 80) -> camera px
    const bx = Math.round(800 + (50 / 60) * 360), by = Math.round(60 + (80 / 90) * 600);
    for (let y = by - 8; y <= by + 8; y++) for (let x = bx - 8; x <= bx + 8; x++) cam.set([4, 20, 80, 255], (y * CW + x) * 4);
    const Hm = solveHomography(quad, [[0, 0], [240, 0], [240, 360], [0, 360]]);
    const res = engine.process(cam, CW, CH, Hm, { workload: 0, persistFrames: 1 });
    expect(res.grid[Math.round(80 * 4) * 240 + Math.round(50 * 4)]).toBe(1);
    expect(res.grid[40 * 240 + 40]).toBe(0);
    // Outside-frame lookups hit the white sentinel, not garbage memory
    const outside = solveHomography([[1200, 600], [1500, 600], [1500, 1000], [1200, 1000]], [[0, 0], [240, 0], [240, 360], [0, 360]]);
    const res2 = engine.process(cam, CW, CH, outside, { workload: 0, persistFrames: 1 });
    expect(Array.from(res2.warpRgba.slice((300 * 240 + 200) * 4, (300 * 240 + 200) * 4 + 3))).toEqual([255, 255, 255]);
    // Lens intrinsics calibrated at 1280x720 apply without rescaling and still run fast
    const intr = { width: 1280, height: 720, fx: 1000, fy: 1000, cx: 640, cy: 360, k1: -0.1, k2: 0.02, p1: 0, p2: 0, rmsError: 0, sampleCount: 6, timestamp: '' };
    const res3 = engine.process(cam, CW, CH, Hm, { workload: 0, persistFrames: 1, intrinsics: intr });
    expect(res3.timings.totalMs).toBeLessThan(15);
    expect(() => engine.process(new Uint8ClampedArray(1920 * 1080 * 4), 1920, 1080, Hm, { workload: 0 })).toThrow();
  });
});
