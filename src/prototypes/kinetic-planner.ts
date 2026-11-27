// Consolidated 3-Workload Kinetic Planner:
// Computes short lookahead G01 segments (1.5-2.5 mm) against the live rectified CV obstacle
// grid, continuous 3-4 Chamfer SDF distance field, 3x3 Sobel surface normals, and gravity wells.
//
// Guarantees:
// - Circle-vs-SDF collision (pen clearance radius) prevents diagonal tunneling through thin strokes.
// - Non-tunneling reflection deflects grazing/concave contacts even when dot(v, n) >= 0.
// - Safe separation never pushes the particle into an opposite V-corner wall.
// - Trapped-inside-ink & acute V-corner / closed-pocket escape prevents single-point oscillation.

import { PAPER_H_MM, PAPER_W_MM, paperToMachine, formatG01Mm } from '../robotics/index.ts';
import type { CVResult, WorkloadId } from '../cv/index.ts';

export interface PlannerState {
  x: number; // paper mm
  y: number; // paper mm
  vx: number; // unit heading X
  vy: number; // unit heading Y
  penDown: boolean;
  bounces: number;
  escapes: number;
  recentBounces: Array<{ x: number; y: number }>;
  lastEscapePt: { x: number; y: number } | null;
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
  escaped?: boolean;
}

const MARGIN_MM = 1.4;
const CLEARANCE_MM = 0.5;
const SUBSTEP_MM = 0.2;

export function createPlannerState(x = 32, y = 42, vx = 0.66, vy = -0.75): PlannerState {
  const l = Math.hypot(vx, vy) || 1;
  return {
    x,
    y,
    vx: vx / l,
    vy: vy / l,
    penDown: false,
    bounces: 0,
    escapes: 0,
    recentBounces: [],
    lastEscapePt: null,
  };
}

function clampPaper(v: number, max: number): number {
  return Math.max(MARGIN_MM, Math.min(max - MARGIN_MM, v));
}

function isSolidCell(cv: CVResult, gx: number, gy: number): boolean {
  const cx = Math.max(0, Math.min(cv.width - 1, gx));
  const cy = Math.max(0, Math.min(cv.height - 1, gy));
  const c = cv.grid[cy * cv.width + cx];
  return c === 1 || c === 2;
}

/**
 * Continuous bilinear Chamfer SDF distance to the nearest solid obstacle in paper millimeters.
 * Falls back cleanly to binary grid checks if `distU16` is absent (e.g., synthetic mock CVResults).
 */
export function sampleDistMm(cv: CVResult, xMm: number, yMm: number): number {
  const pxPerMm = cv.width / PAPER_W_MM;
  const fx = xMm * pxPerMm;
  const fy = yMm * pxPerMm;
  const rx = Math.max(0, Math.min(cv.width - 1, Math.round(fx)));
  const ry = Math.max(0, Math.min(cv.height - 1, Math.round(fy)));

  if (isSolidCell(cv, rx, ry)) return 0;

  if (!cv.distU16 || cv.distU16.length < cv.width * cv.height) {
    // Fallback when a unit test supplies a mock CVResult without distU16
    for (let dy = -1; dy <= 1; dy++) {
      for (let dx = -1; dx <= 1; dx++) {
        if (isSolidCell(cv, rx + dx, ry + dy)) return 0.5 / pxPerMm;
      }
    }
    return 10;
  }

  const x0 = Math.max(0, Math.min(cv.width - 2, Math.floor(fx)));
  const y0 = Math.max(0, Math.min(cv.height - 2, Math.floor(fy)));
  const tx = Math.max(0, Math.min(1, fx - x0));
  const ty = Math.max(0, Math.min(1, fy - y0));

  const i00 = y0 * cv.width + x0;
  const i10 = i00 + 1;
  const i01 = i00 + cv.width;
  const i11 = i01 + 1;

  const d00 = cv.distU16[i00];
  const d10 = cv.distU16[i10];
  const d01 = cv.distU16[i01];
  const d11 = cv.distU16[i11];
  if (d00 >= 29999 && d10 >= 29999 && d01 >= 29999 && d11 >= 29999) return 999;

  const top = d00 + (d10 - d00) * tx;
  const bot = d01 + (d11 - d01) * tx;
  const dChamfer = top + (bot - top) * ty;
  return dChamfer / (3.0 * pxPerMm);
}

/**
 * Samples the outward unit surface normal at `(xMm, yMm)` using bilinear interpolation of
 * WASM's 3x3 Sobel normal field, with an SDF finite-difference fallback for robustness.
 */
export function sampleSurfaceNormal(
  cv: CVResult,
  xMm: number,
  yMm: number,
): [number, number] {
  const pxPerMm = cv.width / PAPER_W_MM;
  const fx = Math.max(1, Math.min(cv.width - 2.001, xMm * pxPerMm));
  const fy = Math.max(1, Math.min(cv.height - 2.001, yMm * pxPerMm));
  const x0 = Math.floor(fx);
  const y0 = Math.floor(fy);
  const tx = fx - x0;
  const ty = fy - y0;

  const i00 = y0 * cv.width + x0;
  const i10 = i00 + 1;
  const i01 = i00 + cv.width;
  const i11 = i01 + 1;

  const nxTop = cv.normX[i00] + (cv.normX[i10] - cv.normX[i00]) * tx;
  const nxBot = cv.normX[i01] + (cv.normX[i11] - cv.normX[i01]) * tx;
  let snx = nxTop + (nxBot - nxTop) * ty;

  const nyTop = cv.normY[i00] + (cv.normY[i10] - cv.normY[i00]) * tx;
  const nyBot = cv.normY[i01] + (cv.normY[i11] - cv.normY[i01]) * tx;
  let sny = nyTop + (nyBot - nyTop) * ty;

  let sl = Math.hypot(snx, sny);
  if (sl > 0.2) {
    return [snx / sl, sny / sl];
  }

  // Fallback 1: central difference on continuous SDF distance field
  const h = 0.65;
  snx = sampleDistMm(cv, xMm + h, yMm) - sampleDistMm(cv, xMm - h, yMm);
  sny = sampleDistMm(cv, xMm, yMm + h) - sampleDistMm(cv, xMm, yMm - h);
  sl = Math.hypot(snx, sny);
  if (sl > 1e-4) {
    return [snx / sl, sny / sl];
  }

  // Fallback 2: radial max-clearance direction
  let bestD = -1;
  let bx = 0;
  let by = 0;
  for (let k = 0; k < 16; k++) {
    const a = (k / 16) * Math.PI * 2;
    const cx = Math.cos(a);
    const cy = Math.sin(a);
    const px = xMm + cx * 1.4;
    const py = yMm + cy * 1.4;
    if (px < MARGIN_MM || px > PAPER_W_MM - MARGIN_MM || py < MARGIN_MM || py > PAPER_H_MM - MARGIN_MM) {
      continue;
    }
    const d = sampleDistMm(cv, px, py);
    if (d > bestD) {
      bestD = d;
      bx = cx;
      by = cy;
    }
  }
  if (bestD > 0.1) return [bx, by];
  return [0, 0];
}

/** Finds the nearest safe free-space point on paper when the particle is buried inside an obstacle. */
function findNearestSafePoint(
  cv: CVResult,
  x0: number,
  y0: number,
  minClearanceMm: number,
): { x: number; y: number; dist: number } | null {
  for (let r = 0.6; r <= 28.0; r += 0.6) {
    const samples = r < 4 ? 16 : 24;
    let best: { x: number; y: number; clear: number } | null = null;
    for (let k = 0; k < samples; k++) {
      const a = (k / samples) * Math.PI * 2;
      const px = x0 + Math.cos(a) * r;
      const py = y0 + Math.sin(a) * r;
      if (px < MARGIN_MM + 0.5 || px > PAPER_W_MM - MARGIN_MM - 0.5) continue;
      if (py < MARGIN_MM + 0.5 || py > PAPER_H_MM - MARGIN_MM - 0.5) continue;
      const clear = sampleDistMm(cv, px, py);
      if (clear >= minClearanceMm && (!best || clear > best.clear)) {
        best = { x: px, y: py, clear };
      }
    }
    if (best) return { x: best.x, y: best.y, dist: r };
  }
  return findGlobalOpenPoint(cv);
}

/** Coarse global search for a generous open safe point on the 60x90 mm sheet. */
function findGlobalOpenPoint(cv: CVResult): { x: number; y: number; dist: number } | null {
  let best: { x: number; y: number; clear: number; score: number } | null = null;
  for (let py = 8; py <= PAPER_H_MM - 8; py += 4) {
    for (let px = 8; px <= PAPER_W_MM - 8; px += 4) {
      const clear = sampleDistMm(cv, px, py);
      if (clear < CLEARANCE_MM + 0.6) continue;
      // Prefer generous clearance while gently favoring the middle of the sheet over extreme corners
      const score = Math.min(12, clear) - 0.04 * Math.hypot(px - PAPER_W_MM * 0.5, py - PAPER_H_MM * 0.5);
      if (!best || score > best.score) {
        best = { x: px, y: py, clear, score };
      }
    }
  }
  return best ? { x: best.x, y: best.y, dist: 99 } : null;
}

/** Probes 24 non-axis-aligned headings to find the most open corridor out of a tight V-corner or crevice. */
function findBestOpenCorridor(
  cv: CVResult,
  x0: number,
  y0: number,
): { vx: number; vy: number; freeLen: number } {
  let bestScore = -1;
  let bestVx = 0.78;
  let bestVy = 0.62;
  let bestFreeLen = 0;

  for (let k = 0; k < 24; k++) {
    // Non-axis-aligned offset prevents locking into purely horizontal (vy=0) or vertical (vx=0) wall ping-pong
    const a = ((k + 0.37) / 24) * Math.PI * 2;
    const dx = Math.cos(a);
    const dy = Math.sin(a);
    let freeLen = 0;
    let endClear = 0;
    for (let d = 0.4; d <= 12.0; d += 0.4) {
      const px = x0 + dx * d;
      const py = y0 + dy * d;
      if (px <= MARGIN_MM || px >= PAPER_W_MM - MARGIN_MM || py <= MARGIN_MM || py >= PAPER_H_MM - MARGIN_MM) {
        break;
      }
      const c = sampleDistMm(cv, px, py);
      if (c <= CLEARANCE_MM) break;
      freeLen = d;
      endClear = c;
    }
    const score = freeLen + Math.min(4.0, endClear) * 0.5;
    if (score > bestScore) {
      bestScore = score;
      bestVx = dx;
      bestVy = dy;
      bestFreeLen = freeLen;
    }
  }
  return { vx: bestVx, vy: bestVy, freeLen: bestFreeLen };
}

function isMicroTrapped(recent: Array<{ x: number; y: number }>): boolean {
  if (recent.length < 5) return false;
  const slice = recent.slice(-5);
  let cx = 0;
  let cy = 0;
  for (const p of slice) {
    cx += p.x;
    cy += p.y;
  }
  cx /= slice.length;
  cy /= slice.length;
  let maxR = 0;
  for (const p of slice) {
    const r = Math.hypot(p.x - cx, p.y - cy);
    if (r > maxR) maxR = r;
  }
  return maxR < 2.8;
}

function recordBounce(state: PlannerState): void {
  state.bounces++;
  state.recentBounces.push({ x: state.x, y: state.y });
  if (state.recentBounces.length > 8) state.recentBounces.shift();
}

/**
 * Advances the kinetic particle by up to `cfg.segmentMm` (terminating cleanly on an exact bounce
 * vertex) and emits ready-to-send Line-us G01 command string(s).
 */
export function planNextSegment(
  state: PlannerState,
  cv: CVResult,
  cfg: PlannerConfig,
): PlannedStep {
  if (!state.penDown) {
    const safeStart = sampleDistMm(cv, state.x, state.y) <= CLEARANCE_MM
      ? findNearestSafePoint(cv, state.x, state.y, CLEARANCE_MM + 0.5)
      : null;
    if (safeStart) {
      state.x = safeStart.x;
      state.y = safeStart.y;
    }
    const mp = paperToMachine(state.x, state.y);
    state.penDown = true;
    return {
      commands: [formatG01Mm(mp.x, mp.y, 1000), formatG01Mm(mp.x, mp.y, 0)],
      bounced: false,
    };
  }

  // 1. Escape if the particle is currently buried inside an obstacle (e.g., human drew directly
  //    over the moving pen, or Workload 1 hardened ink directly beneath the nib).
  const startClear = sampleDistMm(cv, state.x, state.y);
  if (startClear < 0.15) {
    const safe = findNearestSafePoint(cv, state.x, state.y, CLEARANCE_MM + 0.45);
    if (safe) {
      const dx = safe.x - state.x;
      const dy = safe.y - state.y;
      const dl = Math.hypot(dx, dy);
      const curMp = paperToMachine(state.x, state.y);
      state.x = safe.x;
      state.y = safe.y;
      const corridor = findBestOpenCorridor(cv, state.x, state.y);
      if (corridor.freeLen >= 1.6) {
        state.vx = corridor.vx;
        state.vy = corridor.vy;
      } else if (dl > 1e-3) {
        state.vx = dx / dl;
        state.vy = dy / dl;
      }
      state.recentBounces = [];
      state.escapes++;
      const dstMp = paperToMachine(state.x, state.y);
      if (dl > 1.5) {
        // Lift pen over the drawn shape so we never drag black ink through the obstacle
        return {
          commands: [
            formatG01Mm(curMp.x, curMp.y, 1000),
            formatG01Mm(dstMp.x, dstMp.y, 1000),
            formatG01Mm(dstMp.x, dstMp.y, 0),
          ],
          bounced: true,
          escaped: true,
        };
      }
      return {
        commands: [formatG01Mm(dstMp.x, dstMp.y, 0)],
        bounced: true,
        escaped: true,
      };
    }
  }

  // 2. Escape if caught oscillating inside an acute V-corner or tiny enclosed pocket.
  if (isMicroTrapped(state.recentBounces)) {
    const corridor = findBestOpenCorridor(cv, state.x, state.y);
    const repeatedSameSpot = state.lastEscapePt !== null
      && Math.hypot(state.x - state.lastEscapePt.x, state.y - state.lastEscapePt.y) < 6.0;
    state.recentBounces = [];
    state.escapes++;
    if (corridor.freeLen >= 6.0 && !repeatedSameSpot) {
      state.lastEscapePt = { x: state.x, y: state.y };
      state.vx = corridor.vx;
      state.vy = corridor.vy;
      const stepOut = Math.min(cfg.segmentMm, corridor.freeLen * 0.5);
      state.x = clampPaper(state.x + state.vx * stepOut, PAPER_W_MM);
      state.y = clampPaper(state.y + state.vy * stepOut, PAPER_H_MM);
      const mp = paperToMachine(state.x, state.y);
      return { commands: [formatG01Mm(mp.x, mp.y, 0)], bounced: true, escaped: true };
    }
    const openPt = findGlobalOpenPoint(cv);
    if (openPt) {
      const curMp = paperToMachine(state.x, state.y);
      state.x = openPt.x;
      state.y = openPt.y;
      state.lastEscapePt = null;
      const c2 = findBestOpenCorridor(cv, state.x, state.y);
      state.vx = c2.vx;
      state.vy = c2.vy;
      const dstMp = paperToMachine(state.x, state.y);
      return {
        commands: [
          formatG01Mm(curMp.x, curMp.y, 1000),
          formatG01Mm(dstMp.x, dstMp.y, 1000),
          formatG01Mm(dstMp.x, dstMp.y, 0),
        ],
        bounced: true,
        escaped: true,
      };
    }
  }

  // 3. Sub-stepped raymarch with continuous circle-vs-SDF collision detection.
  const subSteps = Math.max(4, Math.ceil(cfg.segmentMm / SUBSTEP_MM));
  const sd = cfg.segmentMm / subSteps;
  const subDt = sd / Math.max(5, cfg.speedMmS);

  const startX = state.x;
  const startY = state.y;
  let bounced = false;
  let bouncesThisStep = 0;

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

    // Paper border reflection
    if (nx <= MARGIN_MM) {
      nx = MARGIN_MM;
      state.vx = Math.abs(state.vx);
      hit = true;
    } else if (nx >= PAPER_W_MM - MARGIN_MM) {
      nx = PAPER_W_MM - MARGIN_MM;
      state.vx = -Math.abs(state.vx);
      hit = true;
    }
    if (ny <= MARGIN_MM) {
      ny = MARGIN_MM;
      state.vy = Math.abs(state.vy);
      hit = true;
    } else if (ny >= PAPER_H_MM - MARGIN_MM) {
      ny = PAPER_H_MM - MARGIN_MM;
      state.vy = -Math.abs(state.vy);
      hit = true;
    }

    // SDF obstacle reflection (never enters solid pixel, never tunnels on dot >= 0)
    if (!hit) {
      const nextClear = sampleDistMm(cv, nx, ny);
      if (nextClear <= CLEARANCE_MM) {
        const [snx, sny] = sampleSurfaceNormal(cv, state.x, state.y);
        if (Math.hypot(snx, sny) > 0.1) {
          const dot = state.vx * snx + state.vy * sny;
          if (dot < -0.05) {
            // Exact specular reflection
            state.vx -= 2 * dot * snx;
            state.vy -= 2 * dot * sny;
          } else {
            // Grazing / concave normal artifact: force clean outward deflection so we never tunnel!
            state.vx += (0.65 - dot) * snx;
            state.vy += (0.65 - dot) * sny;
          }
          const vl = Math.hypot(state.vx, state.vy) || 1;
          state.vx /= vl;
          state.vy /= vl;

          // Safe separation: stay at bounce vertex, or take a small step along normal ONLY if strictly safer
          const curClear = sampleDistMm(cv, state.x, state.y);
          nx = state.x;
          ny = state.y;
          if (curClear < CLEARANCE_MM + 0.1) {
            const tryX = clampPaper(state.x + snx * 0.25, PAPER_W_MM);
            const tryY = clampPaper(state.y + sny * 0.25, PAPER_H_MM);
            if (sampleDistMm(cv, tryX, tryY) > curClear) {
              nx = tryX;
              ny = tryY;
            }
          }
        } else {
          // Completely degenerate local field: steer toward open corridor or reverse
          const corridor = findBestOpenCorridor(cv, state.x, state.y);
          if (corridor.freeLen >= 1.0) {
            state.vx = corridor.vx;
            state.vy = corridor.vy;
          } else {
            state.vx = -state.vx;
            state.vy = -state.vy;
          }
          nx = state.x;
          ny = state.y;
        }
        hit = true;
      }
    }

    state.x = clampPaper(nx, PAPER_W_MM);
    state.y = clampPaper(ny, PAPER_H_MM);

    if (hit) {
      recordBounce(state);
      bounced = true;
      bouncesThisStep++;
      // If we already traveled >= 0.25 mm before bouncing, stop cleanly right at the crisp bounce vertex.
      // If we bounced immediately at k=0 (< 0.25 mm), continue stepping along the reflected ray so we
      // never emit zero-length stall commands.
      const moved = Math.hypot(state.x - startX, state.y - startY);
      if (moved >= 0.25 || bouncesThisStep >= 2) {
        break;
      }
    }
  }

  const mp = paperToMachine(state.x, state.y);
  return { commands: [formatG01Mm(mp.x, mp.y, 0)], bounced };
}
