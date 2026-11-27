import { describe, expect, it } from 'vitest';
import { readFileSync } from 'node:fs';
import { resolve } from 'node:path';
import { WatSimdCVEngine, solveHomography, type QuadPoints } from '../src/cv/index.ts';
import {
  machineToPaper,
  parseGCode,
  unitsToMm,
  validateMoveSafety,
} from '../src/robotics/index.ts';
import {
  GROWTH_ALGORITHMS,
  ProceduralGrowthEngine,
  type GrowthAlgorithmId,
} from '../src/prototypes/procedural-growth.ts';

const WASM_PATH = resolve(process.cwd(), 'public/cv_hand_simd.wasm');
const W = 240;
const H = 360;
const PX_PER_MM = W / 60;
const ID_QUAD: QuadPoints = [[0, 0], [W, 0], [W, H], [0, H]];
const H_ID = solveHomography(ID_QUAD, ID_QUAD);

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
  rgb: [number, number, number] = [30, 58, 138],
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

function drawArc(
  rgba: Uint8ClampedArray,
  cxMm: number,
  cyMm: number,
  rMm: number,
  a0: number,
  a1: number,
  thicknessMm = 2.4,
): void {
  const steps = 60;
  for (let s = 0; s <= steps; s++) {
    const a = a0 + ((a1 - a0) * s) / steps;
    drawDisk(rgba, cxMm + Math.cos(a) * rMm, cyMm + Math.sin(a) * rMm, thicknessMm * 0.5);
  }
}

async function runCV(frame: Uint8ClampedArray) {
  const bytes = new Uint8Array(readFileSync(WASM_PATH));
  const engine = new WatSimdCVEngine();
  await engine.initFromBytes(bytes);
  engine.configure(W, H);
  const z = new Uint8Array(W * H);
  return engine.process(frame, W, H, H_ID, z, z, z, {
    workload: 0,
    sepMode: 0,
    satThresh: 68,
    valThresh: 175,
    persistFrames: 1,
    useArmMask: false,
    denoise: true,
  });
}

describe('ProceduralGrowthEngine (4 Organic Evolution Algorithms + WAT SIMD128)', () => {
  it('grows incrementally across sequential seed arrivals and emits hardware-safe G01 moves for all 4 algorithms', async () => {
    const f1 = makeWhiteFrame();
    drawDisk(f1, 18, 25, 3.8);
    const cv1 = await runCV(f1);

    const f2 = new Uint8ClampedArray(f1);
    drawArc(f2, 40, 38, 8.5, -1.1, 1.3);
    const cv2 = await runCV(f2);

    expect(GROWTH_ALGORITHMS.length).toBe(4);

    for (const algo of ['silk', 'lichen', 'contours', 'voronoi'] as GrowthAlgorithmId[]) {
      const growth = new ProceduralGrowthEngine(algo);
      const added1 = growth.triggerGrowthWave(cv1);
      expect(added1).toBeGreaterThan(0);
      expect(growth.getStats().seedsCommitted).toBe(1);

      const added2 = growth.triggerGrowthWave(cv2);
      expect(added2).toBeGreaterThan(0);
      expect(growth.getStats().seedsCommitted).toBe(2);

      let penDownMoves = 0;
      for (let i = 0; i < 600; i++) {
        const cmds = growth.popNextCommands(cv2, 1.8);
        if (cmds.length === 0) break;
        for (const cmd of cmds) {
          const parsed = parseGCode(cmd);
          expect(parsed.code).toBe('G01');
          expect(parsed.x).toBeDefined();
          expect(parsed.y).toBeDefined();
          const safety = validateMoveSafety(parsed.x!, parsed.y!);
          expect(safety.safe).toBe(true);
          if (parsed.z === 0) penDownMoves++;
        }
      }
      expect(penDownMoves).toBeGreaterThan(15);
    }
  });

  it('Geodesic Organic Voronoi never places pen-down moves inside a concave crescent crystal seed', async () => {
    const frame = makeWhiteFrame();
    drawArc(frame, 30, 45, 11, -1.2, 1.4, 2.6);
    const cv = await runCV(frame);

    const growth = new ProceduralGrowthEngine('voronoi');
    const added = growth.triggerGrowthWave(cv);
    expect(added).toBeGreaterThan(5);

    let penDownChecked = 0;
    for (let i = 0; i < 2000; i++) {
      const cmds = growth.popNextCommands(cv, 1.5);
      if (cmds.length === 0) break;
      for (const cmd of cmds) {
        const parsed = parseGCode(cmd);
        if (parsed.z === 0 && parsed.x !== undefined && parsed.y !== undefined) {
          const paper = machineToPaper(unitsToMm(parsed.x), unitsToMm(parsed.y));
          const gx = Math.max(0, Math.min(W - 1, Math.round(paper.x * PX_PER_MM)));
          const gy = Math.max(0, Math.min(H - 1, Math.round(paper.y * PX_PER_MM)));
          // Must NEVER land on a solid human crystal pixel!
          expect(cv.grid[gy * W + gx]).toBe(0);
          penDownChecked++;
        }
      }
    }
    expect(penDownChecked).toBeGreaterThan(40);
  });

  it('preserves open white space far from existing crystal seeds to invite new human marks', async () => {
    const frame = makeWhiteFrame();
    // Single seed in upper-left corner (16, 20)
    drawDisk(frame, 16, 20, 3.5);
    const cv = await runCV(frame);

    for (const algo of ['silk', 'lichen', 'contours', 'voronoi'] as GrowthAlgorithmId[]) {
      const growth = new ProceduralGrowthEngine(algo);
      growth.triggerGrowthWave(cv);

      for (let i = 0; i < 2000; i++) {
        const cmds = growth.popNextCommands(cv, 1.8);
        if (cmds.length === 0) break;
        for (const cmd of cmds) {
          const parsed = parseGCode(cmd);
          if (parsed.z === 0 && parsed.x !== undefined && parsed.y !== undefined) {
            const p = machineToPaper(unitsToMm(parsed.x), unitsToMm(parsed.y));
            // Lower-right distant quadrant (x > 40, y > 60) must remain completely open white space!
            expect(p.x > 40 && p.y > 60).toBe(false);
          }
        }
      }
    }
  });
});
