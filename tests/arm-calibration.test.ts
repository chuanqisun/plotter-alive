import { afterEach, describe, expect, it } from 'vitest';
import {
  CALIBRATION_REGION,
  NOMINAL_ARM_AFFINE,
  PAPER_H_MM,
  PAPER_W_MM,
  calibrationTargets,
  fitAffine,
  machineToPaper,
  paperToMachine,
  setArmCalibration,
  verificationTargets,
  type ArmAffine,
  type Point2D,
} from '../src/robotics/index.ts';

/** Physical truth: paper placed 3.2 mm right, 1.8 mm down, rotated 2.5 deg, servo scale +3%. */
const ROT = (2.5 * Math.PI) / 180;
const TRUE_PAPER_TO_MACHINE: ArmAffine = [
  1.03 * Math.cos(ROT), 1.03 * Math.sin(ROT), 35 + 3.2,
  1.03 * Math.sin(ROT), -1.03 * Math.cos(ROT), 45 - 1.8,
];
const apply = ([a, b, c, d, e, f]: ArmAffine, p: Point2D): Point2D => ({ x: a * p.x + b * p.y + c, y: d * p.x + e * p.y + f });
const invert = ([a, b, c, d, e, f]: ArmAffine): ArmAffine => {
  const det = a * e - b * d;
  const ia = e / det, ib = -b / det, id = -d / det, ie = a / det;
  return [ia, ib, -(ia * c + ib * f), id, ie, -(id * c + ie * f)];
};

/** Manual run: arm sent to each target through the current mapping; user clicks the real touchdown (± click error). */
function manualRun(targets: Point2D[], clickErrMm: number, seed = 1) {
  let s = seed;
  const rnd = () => ((s = (s * 1664525 + 1013904223) >>> 0) / 2 ** 32 - 0.5) * 2 * clickErrMm;
  const commanded = targets.map((t) => paperToMachine(t.x, t.y));
  const clicked = commanded.map((m) => { const p = apply(invert(TRUE_PAPER_TO_MACHINE), m); return { x: p.x + rnd(), y: p.y + rnd() }; });
  return { commanded, clicked };
}

afterEach(() => setArmCalibration(null));

describe('Arm calibration (manual touchdown clicks)', () => {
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

  it('recovers a misplaced, rotated, scaled paper from 9 hand clicks (±0.3 mm each) to < 0.3 mm', () => {
    setArmCalibration(NOMINAL_ARM_AFFINE);
    const { commanded, clicked } = manualRun(calibrationTargets(), 0.3);
    const fit = fitAffine(clicked, commanded);
    expect(fit.rmsMm).toBeLessThan(0.5);
    setArmCalibration(fit.affine);

    // Verification at 4 other points: touchdowns now land where intended
    const vt = verificationTargets();
    const v = manualRun(vt, 0, 2);
    for (let i = 0; i < vt.length; i++) {
      expect(Math.hypot(v.clicked[i].x - vt[i].x, v.clicked[i].y - vt[i].y)).toBeLessThan(0.3);
    }
  });

  it('rejects degenerate input', () => {
    expect(() => fitAffine([{ x: 0, y: 0 }, { x: 1, y: 1 }, { x: 2, y: 2 }], [{ x: 0, y: 0 }, { x: 1, y: 1 }, { x: 2, y: 2 }])).toThrow();
    expect(() => fitAffine([{ x: 0, y: 0 }, { x: 1, y: 0 }], [{ x: 0, y: 0 }, { x: 1, y: 0 }])).toThrow();
  });
});
