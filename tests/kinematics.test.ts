import { describe, expect, it } from 'vitest';
import {
  HOME_MM,
  MAX_REACH_MM,
  PAPER_H_MM,
  PAPER_W_MM,
  forwardKinematics,
  isInsidePaper,
  isReachable,
  machineToPaper,
  mmToUnits,
  paperToMachine,
  solveIK,
  unitsToMm,
} from '../src/core/kinematics.ts';

describe('Line-us Kinematics & Coordinate Transforms', () => {
  it('converts paper <-> machine coordinates cleanly across all 4 corners', () => {
    const corners = [
      [0, 0],
      [PAPER_W_MM, 0],
      [PAPER_W_MM, PAPER_H_MM],
      [0, PAPER_H_MM],
    ];
    for (const [px, py] of corners) {
      const m = paperToMachine(px, py);
      expect(isInsidePaper(m.x, m.y)).toBe(true);
      expect(isReachable(m.x, m.y)).toBe(true);
      const back = machineToPaper(m.x, m.y);
      expect(back.x).toBeCloseTo(px, 6);
      expect(back.y).toBeCloseTo(py, 6);
    }
  });

  it('converts mm <-> Line-us drawing units (100 units = 5 mm)', () => {
    expect(mmToUnits(5)).toBe(100);
    expect(mmToUnits(HOME_MM.x)).toBe(1000);
    expect(unitsToMm(1000)).toBe(50);
  });

  it('round-trips IK -> FK with sub-micrometer precision across entire 60x90 mm paper', () => {
    for (let px = 0; px <= PAPER_W_MM; px += 10) {
      for (let py = 0; py <= PAPER_H_MM; py += 15) {
        const m = paperToMachine(px, py);
        const ik = solveIK(m.x, m.y);
        expect(ik.clamped).toBe(false);
        const fk = forwardKinematics(ik.t1, ik.t2);
        expect(fk.x).toBeCloseTo(m.x, 4);
        expect(fk.y).toBeCloseTo(m.y, 4);
      }
    }
  });

  it('clamps out-of-reach targets to MAX_REACH_MM without NaN', () => {
    const ik = solveIK(250, 0);
    expect(ik.clamped).toBe(true);
    const fk = forwardKinematics(ik.t1, ik.t2);
    expect(Math.hypot(fk.x, fk.y)).toBeCloseTo(MAX_REACH_MM, 3);
    expect(Number.isNaN(fk.x)).toBe(false);
  });
});
