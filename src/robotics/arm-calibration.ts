// Manual-touchdown arm calibration.
//
// The arm is sent (pen up) to each target; the user lowers/raises the pen, looks where it touched and
// clicks that spot on the camera's rectified paper view (paper mm, after homography + optional
// intrinsics). No automatic CV detection. A least-squares affine fit then maps those paper mm -> the
// machine mm the arm was sent to, so camera space and arm motion space overlap. All points stay inside
// a 20% padding because drawing near the paper edges is intrinsically inaccurate.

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

/** 3x3 fit targets spanning the padded region (printed as crosshairs on the registration sheet). */
export function calibrationTargets(): Point2D[] {
  return grid([0, 0.5, 1]);
}

/** 2x2 verification targets, deliberately different from the fit targets. */
export function verificationTargets(): Point2D[] {
  return grid([0.25, 0.75]);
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
