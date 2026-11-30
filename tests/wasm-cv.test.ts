import fs from 'node:fs';
import path from 'node:path';
import { beforeAll, describe, expect, it } from 'vitest';
import { solveHomography, type QuadPoints } from '../src/cv/index.ts';
import { WatSimdCVEngine } from '../src/cv/index.ts';

describe('Hand-Written WAT SIMD128 Kernel (cv_hand_simd.wasm)', () => {
  const engine = new WatSimdCVEngine();
  const W = 240;
  const H = 360;
  const CAM_W = 240;
  const CAM_H = 360;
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

  function makeWhiteFrame(): Uint8ClampedArray {
    const buf = new Uint8ClampedArray(CAM_W * CAM_H * 4);
    buf.fill(255);
    return buf;
  }

  function paintRect(
    buf: Uint8ClampedArray,
    x0: number,
    y0: number,
    x1: number,
    y1: number,
    r: number,
    g: number,
    b: number,
  ): void {
    for (let y = y0; y < y1; y++) {
      for (let x = x0; x < x1; x++) {
        const p = (y * CAM_W + x) * 4;
        buf[p] = r;
        buf[p + 1] = g;
        buf[p + 2] = b;
        buf[p + 3] = 255;
      }
    }
  }

  it('loads compact < 6 KB WAT SIMD binary cleanly', () => {
    expect(engine.ready).toBe(true);
    expect(engine.binaryBytes).toBeGreaterThan(1000);
    expect(engine.binaryBytes).toBeLessThan(6000);
  });

  it('separates blue human ink from black plotter ink via both Chroma and Trajectory Mask modes', () => {
    const frame = makeWhiteFrame();
    // Blue human vertical wall at x=80..88, y=100..200
    paintRect(frame, 80, 100, 88, 200, 25, 75, 220);
    // Black plotter line at x=150..158, y=100..200
    paintRect(frame, 150, 100, 158, 200, 18, 18, 18);

    const trajMask = new Uint8Array(W * H);
    // Mark plotter line in known trajectory mask
    for (let y = 98; y < 202; y++) {
      for (let x = 148; x < 160; x++) trajMask[y * W + x] = 255;
    }
    const zero = new Uint8Array(W * H);

    // Hybrid mode: blue detected, black plotter ink suppressed by trajectory mask
    engine.resetPersistence();
    const res = engine.process(frame, CAM_W, CAM_H, identityH, trajMask, zero, zero, {
      workload: 0,
      sepMode: 0,
      satThresh: 72,
      valThresh: 195,
      persistFrames: 1,
      useArmMask: false,
      denoise: true,
    });

    expect(res.grid[150 * W + 84]).toBe(1); // human blue wall detected
    expect(res.grid[150 * W + 154]).toBe(0); // plotter black ink masked out

    // Verify Chamfer SDF normal points outward (+X on right side, -X on left side of vertical wall)
    expect(res.normX[150 * W + 92]).toBeGreaterThan(0.85);
    expect(res.normX[150 * W + 76]).toBeLessThan(-0.85);
    expect(Math.abs(res.normY[150 * W + 92])).toBeLessThan(0.25);
  });

  it('uses sampled ink color refs to separate a colored plotter pen from black human ink', () => {
    const frame = makeWhiteFrame();
    // Plotter draws in blue, human draws in black (the opposite of the default chroma heuristic)
    paintRect(frame, 80, 100, 88, 200, 30, 70, 210); // plotter blue
    paintRect(frame, 150, 100, 158, 200, 20, 20, 24); // human black
    const zero = new Uint8Array(W * H);
    const base = {
      workload: 0 as const, satThresh: 72, valThresh: 195, persistFrames: 1, useArmMask: false, denoise: true,
    };

    // Without refs, chroma mode mislabels the blue plotter line as human and misses the black stroke
    engine.resetPersistence();
    let res = engine.process(frame, CAM_W, CAM_H, identityH, zero, zero, zero, { ...base, sepMode: 1 });
    expect(res.grid[150 * W + 84]).toBe(1);
    expect(res.grid[150 * W + 154]).toBe(0);

    const inkColors = { plotter: [25, 75, 200] as [number, number, number], human: [30, 30, 30] as [number, number, number], tolerance: 120 };
    for (const sepMode of [0, 1] as const) {
      // Hybrid (0) with an empty trajectory mask would normally accept all ink; refs still reject plotter blue
      engine.resetPersistence();
      res = engine.process(frame, CAM_W, CAM_H, identityH, zero, zero, zero, { ...base, sepMode, inkColors });
      expect(res.grid[150 * W + 84]).toBe(0); // plotter blue rejected
      expect(res.grid[150 * W + 154]).toBe(1); // human black detected
      expect(res.grid[20 * W + 20]).toBe(0); // white paper stays empty
    }
  });

  it('rejects transient hand occlusion via temporal persistence and freezes arm-masked pixels', () => {
    const empty = makeWhiteFrame();
    const withTransient = makeWhiteFrame();
    paintRect(withTransient, 40, 40, 60, 60, 200, 60, 60);

    const zero = new Uint8Array(W * H);
    const armMask = new Uint8Array(W * H);
    for (let y = 40; y < 60; y++) {
      for (let x = 40; x < 60; x++) armMask[y * W + x] = 255;
    }

    engine.resetPersistence();
    // 1st frame with persistFrames=3 must NOT commit transient mark
    let res = engine.process(withTransient, CAM_W, CAM_H, identityH, zero, zero, zero, {
      workload: 0,
      sepMode: 1,
      satThresh: 72,
      valThresh: 195,
      persistFrames: 3,
      useArmMask: false,
      denoise: false,
    });
    expect(res.grid[50 * W + 50]).toBe(0);

    // 2nd & 3rd consecutive frames commit the stationary mark
    engine.process(withTransient, CAM_W, CAM_H, identityH, zero, zero, zero, {
      workload: 0, sepMode: 1, satThresh: 72, valThresh: 195, persistFrames: 3, useArmMask: false, denoise: false,
    });
    res = engine.process(withTransient, CAM_W, CAM_H, identityH, zero, zero, zero, {
      workload: 0, sepMode: 1, satThresh: 72, valThresh: 195, persistFrames: 3, useArmMask: false, denoise: false,
    });
    expect(res.grid[50 * W + 50]).toBe(1);

    // Now cover that area with armMask while passing an empty frame: committed wall must stay frozen!
    res = engine.process(empty, CAM_W, CAM_H, identityH, zero, armMask, zero, {
      workload: 0, sepMode: 1, satThresh: 72, valThresh: 195, persistFrames: 3, useArmMask: true, denoise: false,
    });
    expect(res.grid[50 * W + 50]).toBe(1);
  });

  it('extracts thick ink blob centroid as a Gravity Well in Workload 2 and runs under 10 ms at 240x360', () => {
    const frame = makeWhiteFrame();
    // Paint a thick purple circle centered at (120 px, 180 px) = (30 mm, 45 mm), radius 20 px (5 mm)
    for (let y = 155; y <= 205; y++) {
      for (let x = 95; x <= 145; x++) {
        if (Math.hypot(x - 120, y - 180) <= 20) {
          const p = (y * CAM_W + x) * 4;
          frame[p] = 124; frame[p + 1] = 58; frame[p + 2] = 237; frame[p + 3] = 255;
        }
      }
    }
    const zero = new Uint8Array(W * H);
    engine.resetPersistence();
    const res = engine.process(frame, CAM_W, CAM_H, identityH, zero, zero, zero, {
      workload: 2,
      sepMode: 1,
      satThresh: 72,
      valThresh: 195,
      persistFrames: 1,
      useArmMask: false,
      denoise: true,
    });

    expect(res.wells.length).toBe(1);
    expect(res.wells[0].x).toBeCloseTo(30.0, 0);
    expect(res.wells[0].y).toBeCloseTo(45.0, 0);
    expect(res.grid[180 * W + 120]).toBe(3); // tagged as non-blocking gravity lens
    expect(res.timings.totalMs).toBeLessThan(10.0);
  });
});
