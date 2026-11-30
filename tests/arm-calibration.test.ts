import { afterEach, describe, expect, it } from 'vitest';
import {
  CALIBRATION_REGION,
  NOMINAL_ARM_AFFINE,
  PAPER_H_MM,
  PAPER_W_MM,
  calibrationTargets,
  dotStroke,
  findNewInkBlobs,
  fitAffine,
  machineToPaper,
  matchBlobsToTargets,
  paperToMachine,
  setArmCalibration,
  verificationTargets,
  type ArmAffine,
  type Point2D,
} from '../src/robotics/index.ts';

const W = 240;
const H = 360;
const PX = W / 60;

/** Physical truth used by the simulation: paper placed 3.2 mm right, 1.8 mm down, rotated 2.5 deg, servo scale +3%. */
const ROT = (2.5 * Math.PI) / 180;
const TRUE_PAPER_TO_MACHINE: ArmAffine = [
  1.03 * Math.cos(ROT), 1.03 * Math.sin(ROT), 35 + 3.2,
  1.03 * Math.sin(ROT), -1.03 * Math.cos(ROT), 45 - 1.8,
];
const apply = ([a, b, c, d, e, f]: ArmAffine, p: Point2D): Point2D => ({ x: a * p.x + b * p.y + c, y: d * p.x + e * p.y + f });
const invert = (m: ArmAffine): ArmAffine => {
  const [a, b, c, d, e, f] = m;
  const det = a * e - b * d;
  const ia = e / det, ib = -b / det, id = -d / det, ie = a / det;
  return [ia, ib, -(ia * c + ib * f), id, ie, -(id * c + ie * f)];
};

/** Simulate: command each target through the current calibration, physical dot lands at truth^-1(machine). */
function simulateDots(targets: Point2D[]): { mask: Uint8Array; commanded: Point2D[] } {
  const mask = new Uint8Array(W * H);
  const commanded: Point2D[] = [];
  for (const t of targets) {
    const m = paperToMachine(t.x, t.y);
    commanded.push(m);
    const p = apply(invert(TRUE_PAPER_TO_MACHINE), m);
    for (const q of dotStroke(p)) {
      const x = Math.round(q.x * PX), y = Math.round(q.y * PX);
      for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
        if (x + dx >= 0 && x + dx < W && y + dy >= 0 && y + dy < H) mask[(y + dy) * W + x + dx] = 255;
      }
    }
  }
  return { mask, commanded };
}

afterEach(() => setArmCalibration(null));

describe('Arm calibration (camera closed loop)', () => {
  it('keeps every calibration and verification point inside the 20% padding', () => {
    expect(CALIBRATION_REGION).toEqual({ x0: 12, y0: 18, x1: 48, y1: 72 });
    for (const p of [...calibrationTargets(), ...verificationTargets()]) {
      expect(p.x).toBeGreaterThanOrEqual(0.2 * PAPER_W_MM);
      expect(p.x).toBeLessThanOrEqual(0.8 * PAPER_W_MM);
      expect(p.y).toBeGreaterThanOrEqual(0.2 * PAPER_H_MM);
      expect(p.y).toBeLessThanOrEqual(0.8 * PAPER_H_MM);
    }
    expect(calibrationTargets()).toHaveLength(9);
  });

  it('installs a calibration that paperToMachine / machineToPaper both honour', () => {
    expect(paperToMachine(0, 0)).toEqual({ x: 35, y: 45 });
    setArmCalibration(TRUE_PAPER_TO_MACHINE);
    const m = paperToMachine(20, 30);
    const back = machineToPaper(m.x, m.y);
    expect(back.x).toBeCloseTo(20, 9);
    expect(back.y).toBeCloseTo(30, 9);
    setArmCalibration(null);
    expect(paperToMachine(0, 0)).toEqual({ x: 35, y: 45 });
  });

  it('recovers a misplaced, rotated, scaled paper from camera-detected dots to < 0.3 mm', () => {
    setArmCalibration(NOMINAL_ARM_AFFINE);
    const targets = calibrationTargets();
    const baseline = new Uint8Array(W * H);
    baseline[10 * W + 10] = 255; // pre-existing ink must be ignored
    const { mask, commanded } = simulateDots(targets);
    mask[10 * W + 10] = 255;

    const blobs = findNewInkBlobs(mask, baseline, W, H, PX);
    expect(blobs).toHaveLength(9);
    const measured = matchBlobsToTargets(blobs, targets);
    expect(measured.every(Boolean)).toBe(true);

    const fit = fitAffine(measured as Point2D[], commanded);
    expect(fit.rmsMm).toBeLessThan(0.3);
    setArmCalibration(fit.affine);

    // Verification: dots commanded through the new calibration land where the camera expects them
    const vt = verificationTargets();
    const v = simulateDots(vt);
    const vm = matchBlobsToTargets(findNewInkBlobs(v.mask, baseline, W, H, PX), vt);
    for (let i = 0; i < vt.length; i++) {
      expect(Math.hypot(vm[i]!.x - vt[i].x, vm[i]!.y - vt[i].y)).toBeLessThan(0.35);
    }
  });

  it('tolerates a missing dot and rejects degenerate input', () => {
    const targets = calibrationTargets();
    const blobs = targets.slice(1).map((t) => ({ x: t.x + 4, y: t.y - 3, areaPx: 20 }));
    const m = matchBlobsToTargets(blobs, targets);
    expect(m[0]).toBeNull();
    expect(m[4]).toEqual({ x: targets[4].x + 4, y: targets[4].y - 3 });
    expect(() => fitAffine([{ x: 0, y: 0 }, { x: 1, y: 1 }, { x: 2, y: 2 }], [{ x: 0, y: 0 }, { x: 1, y: 1 }, { x: 2, y: 2 }])).toThrow();
  });
});
