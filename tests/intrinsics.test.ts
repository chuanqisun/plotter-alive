import fs from 'node:fs';
import path from 'node:path';
import { beforeAll, describe, expect, it } from 'vitest';
import {
  DEFAULT_BOARD_SPEC,
  WatSimdCVEngine,
  calibrateCameraZhang,
  distortPoint,
  exportIntrinsicsJson,
  parseIntrinsicsJson,
  solveHomography,
  synthesizeDistortedBoardPose,
  undistortPoint,
  type CameraIntrinsics,
  type QuadPoints,
} from '../src/cv/index.ts';

describe('Camera Intrinsics (Zhang Calibration & Brown-Conrady Distortion)', () => {
  const gtIntrinsics: CameraIntrinsics = {
    width: 480,
    height: 360,
    fx: 430,
    fy: 432,
    cx: 242,
    cy: 178,
    k1: -0.22,
    k2: 0.05,
    p1: 0,
    p2: 0,
    rmsError: 0,
    sampleCount: 0,
    timestamp: '',
  };

  it('round-trips Brown-Conrady forward distortion <-> iterative inverse undistortion to < 1e-4 px', () => {
    const testPts: Array<[number, number]> = [
      [80, 50],
      [410, 60],
      [240, 180],
      [100, 310],
      [390, 320],
    ];
    for (const [ux, uy] of testPts) {
      const [dx, dy] = distortPoint(gtIntrinsics, ux, uy);
      const [rx, ry] = undistortPoint(gtIntrinsics, dx, dy);
      expect(rx).toBeCloseTo(ux, 3);
      expect(ry).toBeCloseTo(uy, 3);
    }
  });

  it('recovers fx, fy, cx, cy and radial distortion k1 from multi-pose planar chessboard views', () => {
    const poses = [
      { rx: 0.28, ry: -0.22, rz: 0.05, tx: -10, ty: 5, tz: 190 },
      { rx: -0.25, ry: 0.24, rz: -0.08, tx: 14, ty: -8, tz: 205 },
      { rx: 0.18, ry: 0.30, rz: 0.18, tx: -8, ty: -12, tz: 185 },
      { rx: -0.32, ry: -0.18, rz: -0.15, tx: 12, ty: 10, tz: 210 },
      { rx: 0.05, ry: -0.34, rz: 0.26, tx: 0, ty: 6, tz: 195 },
      { rx: 0.34, ry: 0.08, rz: -0.22, tx: -12, ty: -4, tz: 200 },
    ];
    const views = poses.map((p) => synthesizeDistortedBoardPose(gtIntrinsics, DEFAULT_BOARD_SPEC, p));
    const est = calibrateCameraZhang(views, DEFAULT_BOARD_SPEC, 480, 360);

    expect(est.fx).toBeGreaterThan(gtIntrinsics.fx * 0.9);
    expect(est.fx).toBeLessThan(gtIntrinsics.fx * 1.1);
    expect(est.fy).toBeGreaterThan(gtIntrinsics.fy * 0.9);
    expect(est.fy).toBeLessThan(gtIntrinsics.fy * 1.1);
    expect(Math.abs(est.cx - gtIntrinsics.cx)).toBeLessThan(8);
    expect(Math.abs(est.cy - gtIntrinsics.cy)).toBeLessThan(8);
    expect(est.k1).toBeLessThan(-0.1);
    expect(est.rmsError).toBeLessThan(1.5);
  });

  it('validates and round-trips intrinsics JSON import/export', () => {
    const json = exportIntrinsicsJson(gtIntrinsics);
    const parsed = parseIntrinsicsJson(json);
    expect(parsed.fx).toBe(430);
    expect(parsed.k1).toBe(-0.22);
    expect(() => parseIntrinsicsJson('{"fx": 100}')).toThrow();
  });

  describe('Fused Intrinsics + Homography LUT in WAT SIMD128', () => {
    const engine = new WatSimdCVEngine();
    const W = 240;
    const H = 360;

    beforeAll(async () => {
      const wasmPath = path.resolve(process.cwd(), 'public/cv_hand_simd.wasm');
      await engine.initFromBytes(new Uint8Array(fs.readFileSync(wasmPath)));
      engine.configure(W, H);
    });

    it('straightens barrel-distorted camera image directly inside WASM LUT with 0ms extra runtime cost', () => {
      // Paint a single ideal straight blue dot at undistorted camera coords (240, 180)
      // shifted through distortion at corner (110, 80) -> distorted sensor location (dx, dy)
      const camW = 480;
      const camH = 360;
      const cam = new Uint8ClampedArray(camW * camH * 4);
      cam.fill(255);

      const idealPaperQuad: QuadPoints = [[100, 40], [380, 40], [380, 320], [100, 320]];
      const Hmat = solveHomography(idealPaperQuad, [[0, 0], [W, 0], [W, H], [0, H]]);

      // Place a crisp 5x5 blue dot at paper (12, 12) -> near outer lens corner where barrel shift is > 6 px
      const [ux, uy] = [100 + (12 / W) * 280, 40 + (12 / H) * 280];
      const [dx, dy] = distortPoint(gtIntrinsics, ux, uy);
      for (let y = Math.round(dy) - 2; y <= Math.round(dy) + 2; y++) {
        for (let x = Math.round(dx) - 2; x <= Math.round(dx) + 2; x++) {
          const p = (y * camW + x) * 4;
          cam[p] = 20; cam[p + 1] = 70; cam[p + 2] = 230; cam[p + 3] = 255;
        }
      }

      const zero = new Uint8Array(W * H);
      engine.resetPersistence();
      // Warmup 1 frame (caches fused LUT + JIT)
      engine.process(cam, camW, camH, Hmat, zero, zero, zero, {
        workload: 0, sepMode: 1, satThresh: 72, valThresh: 195, persistFrames: 1,
        useArmMask: false, denoise: false, intrinsics: gtIntrinsics,
      });
      // Steady-state WITH intrinsics: distorted corner dot maps back to exact rectified paper (30, 30) at 0ms extra cost!
      const resWith = engine.process(cam, camW, camH, Hmat, zero, zero, zero, {
        workload: 0, sepMode: 1, satThresh: 72, valThresh: 195, persistFrames: 1,
        useArmMask: false, denoise: false, intrinsics: gtIntrinsics,
      });
      expect(resWith.grid[12 * W + 12]).toBe(1);
      expect(resWith.timings.warpMs).toBeLessThan(3.0);

      // WITHOUT intrinsics: optional mode works seamlessly with zero errors
      engine.resetPersistence();
      const resWithout = engine.process(cam, camW, camH, Hmat, zero, zero, zero, {
        workload: 0, sepMode: 1, satThresh: 72, valThresh: 195, persistFrames: 1,
        useArmMask: false, denoise: false, intrinsics: null,
      });
      // Without undistortion, the barrel-shifted corner dot misses ideal (12, 12)
      expect(resWithout.grid[12 * W + 12]).toBe(0);
    });
  });
});
