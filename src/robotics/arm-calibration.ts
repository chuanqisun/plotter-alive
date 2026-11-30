// Camera-closed-loop arm calibration.
//
// The plotter draws small dots at known machine positions; the camera (already rectified to paper mm
// by the homography + optional intrinsics) finds them; a least-squares affine fit then maps camera
// paper mm -> machine mm, so camera space and arm motion space overlap. All calibration points stay
// inside a 20% padding because drawing near the paper edges is intrinsically inaccurate.

import { PAPER_H_MM, PAPER_W_MM, type ArmAffine, type Point2D } from './kinematics.ts';

/** Fraction of the paper width/height kept clear on every side during calibration. */
export const CALIBRATION_PADDING = 0.2;

/** The padded calibration region in paper mm. */
export const CALIBRATION_REGION = {
  x0: PAPER_W_MM * CALIBRATION_PADDING,
  y0: PAPER_H_MM * CALIBRATION_PADDING,
  x1: PAPER_W_MM * (1 - CALIBRATION_PADDING),
  y1: PAPER_H_MM * (1 - CALIBRATION_PADDING),
} as const;

function grid(fractions: number[]): Point2D[] {
  const { x0, y0, x1, y1 } = CALIBRATION_REGION;
  const pts: Point2D[] = [];
  for (const fy of fractions) for (const fx of fractions) pts.push({ x: x0 + (x1 - x0) * fx, y: y0 + (y1 - y0) * fy });
  return pts;
}

/** 3x3 fit targets spanning the padded region (corners, edge midpoints, center). */
export function calibrationTargets(): Point2D[] {
  return grid([0, 0.5, 1]);
}

/** 2x2 verification targets, deliberately different from the fit targets. */
export function verificationTargets(): Point2D[] {
  return grid([0.25, 0.75]);
}

/** Paper-mm polyline (pen down) that draws a small filled-ish dot: two concentric circles. */
export function dotStroke(center: Point2D, radiusMm = 1.0): Point2D[] {
  const pts: Point2D[] = [];
  for (const r of [radiusMm, radiusMm * 0.5]) {
    for (let i = 0; i <= 10; i++) {
      const a = (i / 10) * Math.PI * 2;
      pts.push({ x: center.x + Math.cos(a) * r, y: center.y + Math.sin(a) * r });
    }
  }
  pts.push({ ...center });
  return pts;
}

export interface Blob {
  x: number; // paper mm
  y: number; // paper mm
  areaPx: number;
}

/**
 * Connected blobs (4-connected) of NEW ink: pixels set in `mask` but not in `baseline`.
 * Returns centroids in paper mm. `pxPerMm` = raster width / 60.
 */
export function findNewInkBlobs(
  mask: ArrayLike<number>,
  baseline: ArrayLike<number>,
  w: number,
  h: number,
  pxPerMm: number,
  minAreaPx = 4,
): Blob[] {
  const n = w * h;
  const seen = new Uint8Array(n);
  const stack: number[] = [];
  const blobs: Blob[] = [];
  for (let i = 0; i < n; i++) {
    if (seen[i] || !mask[i] || baseline[i]) continue;
    let sx = 0, sy = 0, cnt = 0;
    seen[i] = 1;
    stack.push(i);
    while (stack.length) {
      const k = stack.pop()!;
      const x = k % w, y = (k - x) / w;
      sx += x; sy += y; cnt++;
      const nb = [x > 0 ? k - 1 : -1, x < w - 1 ? k + 1 : -1, y > 0 ? k - w : -1, y < h - 1 ? k + w : -1];
      for (const j of nb) {
        if (j >= 0 && !seen[j] && mask[j] && !baseline[j]) { seen[j] = 1; stack.push(j); }
      }
    }
    if (cnt >= minAreaPx) blobs.push({ x: (sx / cnt + 0.5) / pxPerMm, y: (sy / cnt + 0.5) / pxPerMm, areaPx: cnt });
  }
  return blobs;
}

/**
 * Assigns detected blobs to expected target positions. A common offset (the arm may be several mm
 * off before calibration) is estimated from all blobs first, then each target takes the nearest
 * unused blob within `maxDistMm` of its shifted position. Returns null for targets with no match.
 */
export function matchBlobsToTargets(blobs: Blob[], targets: Point2D[], maxDistMm = 8): Array<Point2D | null> {
  if (blobs.length === 0) return targets.map(() => null);
  // Offset estimate: median of each target's nearest-blob displacement (robust to missing dots)
  const dxs: number[] = [];
  const dys: number[] = [];
  for (const t of targets) {
    let best: Blob | null = null;
    let bd = Infinity;
    for (const b of blobs) {
      const d = Math.hypot(b.x - t.x, b.y - t.y);
      if (d < bd) { bd = d; best = b; }
    }
    if (best && bd < maxDistMm * 2) { dxs.push(best.x - t.x); dys.push(best.y - t.y); }
  }
  const med = (v: number[]) => (v.length ? [...v].sort((a, b) => a - b)[v.length >> 1] : 0);
  const ox = med(dxs), oy = med(dys);

  const used = new Set<Blob>();
  return targets.map((t) => {
    let best: Blob | null = null;
    let bd = maxDistMm;
    for (const b of blobs) {
      if (used.has(b)) continue;
      const d = Math.hypot(b.x - (t.x + ox), b.y - (t.y + oy));
      if (d < bd) { bd = d; best = b; }
    }
    if (!best) return null;
    used.add(best);
    return { x: best.x, y: best.y };
  });
}

export interface AffineFit {
  affine: ArmAffine;
  /** Per-point residual in machine mm (|fit(paper_i) - machine_i|). */
  residualsMm: number[];
  rmsMm: number;
  maxMm: number;
}

/** Least-squares affine fit dst = A * src + t (needs >= 3 non-collinear points). */
export function fitAffine(src: Point2D[], dst: Point2D[]): AffineFit {
  if (src.length !== dst.length || src.length < 3) throw new Error('Need at least 3 matched points');
  // Normal equations: [Σxx Σxy Σx; Σxy Σyy Σy; Σx Σy n] * [a b c]^T = [Σx·u Σy·u Σu]^T
  let sxx = 0, sxy = 0, syy = 0, sx = 0, sy = 0;
  let sxu = 0, syu = 0, su = 0, sxv = 0, syv = 0, sv = 0;
  for (let i = 0; i < src.length; i++) {
    const { x, y } = src[i];
    const { x: u, y: v } = dst[i];
    sxx += x * x; sxy += x * y; syy += y * y; sx += x; sy += y;
    sxu += x * u; syu += y * u; su += u;
    sxv += x * v; syv += y * v; sv += v;
  }
  const n = src.length;
  const M = [[sxx, sxy, sx], [sxy, syy, sy], [sx, sy, n]];
  const solve3 = (r: number[]): number[] => {
    const det = (m: number[][]) =>
      m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
      m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
      m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    const d = det(M);
    if (Math.abs(d) < 1e-9) throw new Error('Calibration points are collinear');
    return [0, 1, 2].map((col) => det(M.map((row, i) => row.map((v, j) => (j === col ? r[i] : v)))) / d);
  };
  const [a, b, c] = solve3([sxu, syu, su]);
  const [d, e, f] = solve3([sxv, syv, sv]);
  const affine: ArmAffine = [a, b, c, d, e, f];
  const residualsMm = src.map((p, i) =>
    Math.hypot(a * p.x + b * p.y + c - dst[i].x, d * p.x + e * p.y + f - dst[i].y));
  const rmsMm = Math.sqrt(residualsMm.reduce((s, r) => s + r * r, 0) / n);
  return { affine, residualsMm, rmsMm, maxMm: Math.max(...residualsMm) };
}
