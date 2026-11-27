import { describe, expect, it } from 'vitest';
import { readFileSync } from 'node:fs';
import { resolve } from 'node:path';
import { WatSimdCVEngine, solveHomography, type QuadPoints } from '../src/cv/index.ts';
import {
  createPlannerState,
  planNextSegment,
  sampleDistMm,
  type PlannerConfig,
} from '../src/prototypes/kinetic-planner.ts';

const WASM_PATH = resolve(process.cwd(), 'public/cv_hand_simd.wasm');
const W = 240;
const H = 360;
const PX_PER_MM = W / 60; // 4 px/mm
const IDENTITY_QUAD: QuadPoints = [[0, 0], [W, 0], [W, H], [0, H]];
const H_ID = solveHomography(IDENTITY_QUAD, IDENTITY_QUAD);

function makeWhiteFrame(): Uint8ClampedArray {
  const rgba = new Uint8ClampedArray(W * H * 4);
  rgba.fill(250);
  return rgba;
}

function drawDisk(
  rgba: Uint8ClampedArray,
  cxMm: number,
  cyMm: number,
  rMm: number,
  rgb: [number, number, number],
): void {
  const cx = cxMm * PX_PER_MM;
  const cy = cyMm * PX_PER_MM;
  const r = rMm * PX_PER_MM;
  const r2 = r * r;
  for (let y = Math.max(0, Math.floor(cy - r)); y <= Math.min(H - 1, Math.ceil(cy + r)); y++) {
    for (let x = Math.max(0, Math.floor(cx - r)); x <= Math.min(W - 1, Math.ceil(cx + r)); x++) {
      if ((x - cx) * (x - cx) + (y - cy) * (y - cy) <= r2) {
        const i = (y * W + x) * 4;
        rgba[i] = rgb[0];
        rgba[i + 1] = rgb[1];
        rgba[i + 2] = rgb[2];
        rgba[i + 3] = 255;
      }
    }
  }
}

function drawThickSegment(
  rgba: Uint8ClampedArray,
  x1Mm: number,
  y1Mm: number,
  x2Mm: number,
  y2Mm: number,
  widthMm: number,
  rgb: [number, number, number],
): void {
  const len = Math.hypot(x2Mm - x1Mm, y2Mm - y1Mm);
  const steps = Math.max(1, Math.ceil(len * 4));
  const r = widthMm * 0.5;
  for (let s = 0; s <= steps; s++) {
    const t = s / steps;
    drawDisk(rgba, x1Mm + (x2Mm - x1Mm) * t, y1Mm + (y2Mm - y1Mm) * t, r, rgb);
  }
}

async function createEngine(): Promise<WatSimdCVEngine> {
  const bytes = new Uint8Array(readFileSync(WASM_PATH));
  const engine = new WatSimdCVEngine();
  await engine.initFromBytes(bytes);
  engine.configure(W, H);
  return engine;
}

const DEFAULT_CFG: PlannerConfig = {
  workload: 0,
  segmentMm: 2.0,
  speedMmS: 45,
  gravityG: 180,
};

describe('Kinetic Planner + WAT SIMD128 CV End-to-End Guarantees', () => {
  it('never tunnels through a thin 2mm horizontal or diagonal drawn barrier', async () => {
    const engine = await createEngine();
    const frame = makeWhiteFrame();
    // Draw a full-width 2mm blue barrier across y = 45 mm
    drawThickSegment(frame, 0, 45, 60, 45, 2.0, [29, 78, 216]);

    const z = new Uint8Array(W * H);
    const cv = engine.process(frame, W, H, H_ID, z, z, z, {
      workload: 0, sepMode: 0, satThresh: 68, valThresh: 175, persistFrames: 1, useArmMask: false, denoise: true,
    });

    // Launch downward directly toward the barrier from multiple angles (including grazing)
    for (const [vx, vy] of [[0.0, 1.0], [0.7, 0.7], [0.95, 0.31], [-0.4, 0.91]]) {
      const state = createPlannerState(30, 35, vx, vy);
      for (let step = 0; step < 80; step++) {
        planNextSegment(state, cv, DEFAULT_CFG);
        // Must NEVER cross below y = 45 mm!
        expect(state.y).toBeLessThan(44.2);
      }
      expect(state.bounces).toBeGreaterThanOrEqual(1);
    }
  });

  it('computes valid Sobel normals all the way to the right-edge tail columns (x = 233..238)', async () => {
    const engine = await createEngine();
    const frame = makeWhiteFrame();
    // Vertical barrier at x = 57 mm (px = 228) so right-edge tail x = 233..238 has positive +X normal
    drawThickSegment(frame, 57, 10, 57, 80, 2.0, [29, 78, 216]);
    const z = new Uint8Array(W * H);
    const cv = engine.process(frame, W, H, H_ID, z, z, z, {
      workload: 0, sepMode: 0, satThresh: 68, valThresh: 175, persistFrames: 1, useArmMask: false, denoise: true,
    });

    const row = 180 * W;
    for (let x = 233; x <= 238; x++) {
      expect(cv.normX[row + x]).toBeGreaterThan(0.8);
      expect(Math.abs(cv.normY[row + x])).toBeLessThan(0.2);
    }
  });

  it('cleanly lifts pen and escapes when buried inside a solid drawn obstacle', async () => {
    const engine = await createEngine();
    const frame = makeWhiteFrame();
    // Large 12mm solid blue blob centered at (30, 45)
    drawDisk(frame, 30, 45, 6.0, [29, 78, 216]);
    const z = new Uint8Array(W * H);
    const cv = engine.process(frame, W, H, H_ID, z, z, z, {
      workload: 0, sepMode: 0, satThresh: 68, valThresh: 175, persistFrames: 1, useArmMask: false, denoise: true,
    });

    // Simulate a pen that was already down when human drew a solid blob over it
    const state = createPlannerState(30, 45, 0.7, 0.7);
    state.penDown = true;
    const step = planNextSegment(state, cv, DEFAULT_CFG);

    expect(step.escaped).toBe(true);
    // Must lift pen (Z1000) before moving over the blob and drop (Z0) at safe free space
    expect(step.commands.length).toBe(3);
    expect(step.commands[0]).toContain('Z1000');
    expect(step.commands[1]).toContain('Z1000');
    expect(step.commands[2]).toContain('Z0');
    expect(sampleDistMm(cv, state.x, state.y)).toBeGreaterThan(0.5);
  });

  it('escapes cleanly from a sealed 6x6mm closed pocket without getting stuck oscillating', async () => {
    const engine = await createEngine();
    const frame = makeWhiteFrame();
    // Sealed 6x6mm red prison centered at (30, 45)
    drawThickSegment(frame, 27, 42, 33, 42, 2.0, [220, 38, 38]);
    drawThickSegment(frame, 33, 42, 33, 48, 2.0, [220, 38, 38]);
    drawThickSegment(frame, 33, 48, 27, 48, 2.0, [220, 38, 38]);
    drawThickSegment(frame, 27, 48, 27, 42, 2.0, [220, 38, 38]);

    const z = new Uint8Array(W * H);
    const cv = engine.process(frame, W, H, H_ID, z, z, z, {
      workload: 0, sepMode: 0, satThresh: 68, valThresh: 175, persistFrames: 1, useArmMask: false, denoise: true,
    });

    const state = createPlannerState(30, 45, 0.8, 0.6);
    state.penDown = true;

    let sawPenLiftEscape = false;
    for (let i = 0; i < 30; i++) {
      const res = planNextSegment(state, cv, DEFAULT_CFG);
      if (res.escaped && res.commands.some((c) => c.includes('Z1000'))) {
        sawPenLiftEscape = true;
      }
    }

    expect(sawPenLiftEscape).toBe(true);
    expect(state.escapes).toBe(1);
    // Must now be outside the 6x6mm prison and heading along a non-axis-aligned path
    expect(Math.hypot(state.x - 30, state.y - 45)).toBeGreaterThan(6.0);
    expect(Math.abs(state.vx)).toBeGreaterThan(0.05);
    expect(Math.abs(state.vy)).toBeGreaterThan(0.05);
  });

  it('preserves Workload 2 gravity wells when a black plotter line slices directly across the blob', async () => {
    const engine = await createEngine();
    const frame = makeWhiteFrame();
    // Purple gravity well centered at (30, 45), radius 5mm
    drawDisk(frame, 30, 45, 5.0, [124, 58, 237]);
    // Thin 0.4mm black plotter orbit slicing right through its center
    drawThickSegment(frame, 18, 35, 42, 55, 0.4, [15, 15, 15]);

    const traj = new Uint8Array(W * H);
    // Trajectory mask covers the black plotter line
    for (let s = 0; s <= 120; s++) {
      const t = s / 120;
      const cx = Math.round((18 + 24 * t) * PX_PER_MM);
      const cy = Math.round((35 + 20 * t) * PX_PER_MM);
      for (let dy = -6; dy <= 6; dy++) {
        for (let dx = -6; dx <= 6; dx++) {
          const x = cx + dx;
          const y = cy + dy;
          if (x >= 0 && x < W && y >= 0 && y < H) traj[y * W + x] = 255;
        }
      }
    }
    const z = new Uint8Array(W * H);
    const cv = engine.process(frame, W, H, H_ID, traj, z, z, {
      workload: 2, sepMode: 0, satThresh: 68, valThresh: 175, persistFrames: 1, useArmMask: false, denoise: true,
    });

    expect(cv.wells.length).toBe(1);
    expect(Math.abs(cv.wells[0].x - 30)).toBeLessThan(1.5);
    expect(Math.abs(cv.wells[0].y - 45)).toBeLessThan(1.5);
  });
});
