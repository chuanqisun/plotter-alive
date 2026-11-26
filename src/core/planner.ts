// Consolidated 3-Workload Kinetic Planner:
// Computes short lookahead G01 segments (1.5-2.5 mm) against the live rectified CV obstacle
// grid, SDF surface normal field, and gravity wells.

import { PAPER_H_MM, PAPER_W_MM, paperToMachine } from './kinematics.ts';
import { formatG01Mm } from './protocol.ts';
import type { CVResult, WorkloadId } from './wasm-cv.ts';

export interface PlannerState {
  x: number; // paper mm
  y: number; // paper mm
  vx: number; // unit heading X
  vy: number; // unit heading Y
  penDown: boolean;
  bounces: number;
}

export interface PlannerConfig {
  workload: WorkloadId;
  segmentMm: number;
  speedMmS: number;
  gravityG: number;
}

export interface PlannedStep {
  commands: string[];
  bounced: boolean;
}

export function createPlannerState(x = 32, y = 42, vx = 0.66, vy = -0.75): PlannerState {
  const l = Math.hypot(vx, vy) || 1;
  return { x, y, vx: vx / l, vy: vy / l, penDown: false, bounces: 0 };
}

/**
 * Advances the kinetic particle by up to `cfg.segmentMm` (terminating early on an exact bounce vertex)
 * and emits ready-to-send Line-us G01 command string(s).
 */
export function planNextSegment(
  state: PlannerState,
  cv: CVResult,
  cfg: PlannerConfig,
): PlannedStep {
  if (!state.penDown) {
    const mp = paperToMachine(state.x, state.y);
    state.penDown = true;
    return {
      commands: [formatG01Mm(mp.x, mp.y, 1000), formatG01Mm(mp.x, mp.y, 0)],
      bounced: false,
    };
  }

  const pxPerMm = cv.width / PAPER_W_MM;
  const subSteps = Math.max(2, Math.ceil(cfg.segmentMm / 0.25));
  const sd = cfg.segmentMm / subSteps;
  const subDt = sd / Math.max(5, cfg.speedMmS);
  const margin = 1.4;
  let bounced = false;

  for (let k = 0; k < subSteps; k++) {
    // Workload 2: Gravitational lensing toward thick ink masses
    if (cfg.workload === 2 && cv.wells.length > 0) {
      for (const w of cv.wells) {
        const dx = w.x - state.x;
        const dy = w.y - state.y;
        const r2 = dx * dx + dy * dy + 24;
        const r = Math.sqrt(r2);
        const a = (w.mass * cfg.gravityG) / r2;
        state.vx += (dx / r) * a * subDt;
        state.vy += (dy / r) * a * subDt;
      }
      const vl = Math.hypot(state.vx, state.vy) || 1;
      state.vx /= vl;
      state.vy /= vl;
    }

    let nx = state.x + state.vx * sd;
    let ny = state.y + state.vy * sd;
    let hit = false;

    if (nx <= margin) {
      nx = margin;
      state.vx = Math.abs(state.vx);
      hit = true;
    } else if (nx >= PAPER_W_MM - margin) {
      nx = PAPER_W_MM - margin;
      state.vx = -Math.abs(state.vx);
      hit = true;
    }
    if (ny <= margin) {
      ny = margin;
      state.vy = Math.abs(state.vy);
      hit = true;
    } else if (ny >= PAPER_H_MM - margin) {
      ny = PAPER_H_MM - margin;
      state.vy = -Math.abs(state.vy);
      hit = true;
    }

    if (!hit) {
      const gx = Math.max(0, Math.min(cv.width - 1, Math.round(nx * pxPerMm)));
      const gy = Math.max(0, Math.min(cv.height - 1, Math.round(ny * pxPerMm)));
      const cell = cv.grid[gy * cv.width + gx];
      if (cell === 1 || cell === 2) {
        // Sample precomputed Chamfer SDF surface normal from the free-space approach cell
        const bx = Math.max(1, Math.min(cv.width - 2, Math.round(state.x * pxPerMm)));
        const by = Math.max(1, Math.min(cv.height - 2, Math.round(state.y * pxPerMm)));
        let snx = cv.normX[by * cv.width + bx];
        let sny = cv.normY[by * cv.width + bx];
        const sl = Math.hypot(snx, sny);
        if (sl > 0.1) {
          snx /= sl;
          sny /= sl;
          const dot = state.vx * snx + state.vy * sny;
          if (dot < 0) {
            state.vx -= 2 * dot * snx;
            state.vy -= 2 * dot * sny;
            const vl = Math.hypot(state.vx, state.vy) || 1;
            state.vx /= vl;
            state.vy /= vl;
            hit = true;
          }
          nx = state.x + snx * 0.55;
          ny = state.y + sny * 0.55;
        } else {
          state.vx = -state.vx;
          state.vy = -state.vy;
          nx = state.x + state.vx * 0.5;
          ny = state.y + state.vy * 0.5;
          hit = true;
        }
      }
    }

    state.x = Math.max(margin, Math.min(PAPER_W_MM - margin, nx));
    state.y = Math.max(margin, Math.min(PAPER_H_MM - margin, ny));
    if (hit) {
      state.bounces++;
      bounced = true;
      break;
    }
  }

  const mp = paperToMachine(state.x, state.y);
  return { commands: [formatG01Mm(mp.x, mp.y, 0)], bounced };
}
