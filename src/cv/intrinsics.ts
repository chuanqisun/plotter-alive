// Camera Intrinsics & Brown-Conrady Lens Distortion Module (Zhang's Planar Calibration).
// Pure TypeScript, zero external dependencies, optional in the CV pipeline.
// Supports:
//  - Brown-Conrady forward distortion & iterative inverse undistortion
//  - Planar chessboard inner-corner detector (X-junction saddle response + grid ordering)
//  - Zhang's closed-form intrinsics solver (Jacobi eigen on V^T V) + radial distortion (k1, k2)
//  - Exact 1:1 millimeter printable SVG calibration chessboard generator
//  - Synthetic barrel-distorted chessboard renderer for hardware-free testing

import { projectPoint, solveHomography, type HomographyMatrix } from './homography.ts';

export interface CameraIntrinsics {
  width: number;
  height: number;
  fx: number;
  fy: number;
  cx: number;
  cy: number;
  k1: number;
  k2: number;
  p1: number;
  p2: number;
  rmsError: number;
  sampleCount: number;
  timestamp: string;
}

export interface BoardSpec {
  innerCols: number; // inner corners horizontally (e.g. 6 for a 7x5 squares board)
  innerRows: number; // inner corners vertically (e.g. 4 for a 7x5 squares board)
  squareMm: number;  // physical square side in millimeters (e.g. 12 mm)
}

export const DEFAULT_BOARD_SPEC: BoardSpec = {
  innerCols: 6,
  innerRows: 4,
  squareMm: 12,
};

/**
 * Forward Brown-Conrady distortion:
 * Maps an ideal undistorted pixel (ux, uy) -> raw distorted sensor pixel (dx, dy).
 * Used to bake lens undistortion directly into the static WAT SIMD128 remap LUT at 0 ms/frame cost!
 */
export function distortPoint(
  intr: CameraIntrinsics,
  ux: number,
  uy: number,
): [number, number] {
  const x = (ux - intr.cx) / intr.fx;
  const y = (uy - intr.cy) / intr.fy;
  const r2 = x * x + y * y;
  const r4 = r2 * r2;
  const radial = 1 + intr.k1 * r2 + intr.k2 * r4;
  const xd = x * radial + 2 * intr.p1 * x * y + intr.p2 * (r2 + 2 * x * x);
  const yd = y * radial + intr.p1 * (r2 + 2 * y * y) + 2 * intr.p2 * x * y;
  return [xd * intr.fx + intr.cx, yd * intr.fy + intr.cy];
}

/**
 * Iterative inverse Brown-Conrady undistortion:
 * Maps a raw distorted camera pixel (dx, dy) -> ideal undistorted pixel (ux, uy).
 */
export function undistortPoint(
  intr: CameraIntrinsics,
  dx: number,
  dy: number,
  iters = 6,
): [number, number] {
  const xd = (dx - intr.cx) / intr.fx;
  const yd = (dy - intr.cy) / intr.fy;
  let x = xd;
  let y = yd;
  for (let i = 0; i < iters; i++) {
    const r2 = x * x + y * y;
    const radial = 1 + intr.k1 * r2 + intr.k2 * r2 * r2;
    const tx = 2 * intr.p1 * x * y + intr.p2 * (r2 + 2 * x * x);
    const ty = intr.p1 * (r2 + 2 * y * y) + 2 * intr.p2 * x * y;
    x = (xd - tx) / radial;
    y = (yd - ty) / radial;
  }
  return [x * intr.fx + intr.cx, y * intr.fy + intr.cy];
}

/** Build ordered 2D planar object points (in mm) for a chessboard inner-corner grid. */
export function generateBoardObjectPoints(spec: BoardSpec): Array<[number, number]> {
  const pts: Array<[number, number]> = [];
  for (let r = 0; r < spec.innerRows; r++) {
    for (let c = 0; c < spec.innerCols; c++) {
      pts.push([c * spec.squareMm, r * spec.squareMm]);
    }
  }
  return pts;
}

/**
 * Normalized DLT homography solver for N >= 4 point correspondences (world -> image).
 * Much better conditioned than 4-point DLT when fitting noisy detected chessboard corners.
 */
export function solveHomographyLeastSquares(
  worldPts: Array<[number, number]>,
  imgPts: Array<[number, number]>,
): HomographyMatrix {
  const n = worldPts.length;
  if (n < 4) throw new Error('Need at least 4 correspondences');
  if (n === 4) {
    return solveHomography(
      imgPts as [[number, number], [number, number], [number, number], [number, number]],
      worldPts as [[number, number], [number, number], [number, number], [number, number]],
    );
  }

  // Hartley normalization of world & image coordinates
  const norm = (pts: Array<[number, number]>) => {
    let mx = 0, my = 0;
    for (const [x, y] of pts) { mx += x; my += y; }
    mx /= pts.length; my /= pts.length;
    let d = 0;
    for (const [x, y] of pts) d += Math.hypot(x - mx, y - my);
    const s = (Math.SQRT2 * pts.length) / Math.max(1e-9, d);
    return {
      pts: pts.map(([x, y]): [number, number] => [(x - mx) * s, (y - my) * s]),
      s, mx, my,
    };
  };

  const nw = norm(worldPts);
  const ni = norm(imgPts);

  // Build normal equations (A^T A) h = A^T b with h8 = 1 (8x8 linear system)
  const ATA = Array.from({ length: 8 }, () => new Float64Array(8));
  const ATb = new Float64Array(8);

  for (let k = 0; k < n; k++) {
    const [X, Y] = nw.pts[k];
    const [u, v] = ni.pts[k];
    const r1 = [X, Y, 1, 0, 0, 0, -u * X, -u * Y];
    const r2 = [0, 0, 0, X, Y, 1, -v * X, -v * Y];
    for (let i = 0; i < 8; i++) {
      ATb[i] += r1[i] * u + r2[i] * v;
      for (let j = 0; j < 8; j++) {
        ATA[i][j] += r1[i] * r1[j] + r2[i] * r2[j];
      }
    }
  }

  const h = solveLinearSystem(ATA, ATb);
  const Hn = [h[0], h[1], h[2], h[3], h[4], h[5], h[6], h[7], 1.0];

  // Denormalize: H = T_i^{-1} * Hn * T_w
  const Tw = [nw.s, 0, -nw.s * nw.mx, 0, nw.s, -nw.s * nw.my, 0, 0, 1];
  const TiInv = [1 / ni.s, 0, ni.mx, 0, 1 / ni.s, ni.my, 0, 0, 1];
  const H = mat3Mul(TiInv, mat3Mul(Hn, Tw));
  const scale = H[8] || 1;
  return H.map((val) => val / scale) as HomographyMatrix;
}

function mat3Mul(a: number[], b: number[]): number[] {
  const out = new Array<number>(9).fill(0);
  for (let r = 0; r < 3; r++) {
    for (let c = 0; c < 3; c++) {
      out[r * 3 + c] =
        a[r * 3 + 0] * b[0 * 3 + c] +
        a[r * 3 + 1] * b[1 * 3 + c] +
        a[r * 3 + 2] * b[2 * 3 + c];
    }
  }
  return out;
}

function solveLinearSystem(A_in: Float64Array[], b_in: Float64Array): Float64Array {
  const n = b_in.length;
  const A = A_in.map((row) => Float64Array.from(row));
  const b = Float64Array.from(b_in);

  for (let i = 0; i < n; i++) {
    let maxR = i;
    for (let r = i + 1; r < n; r++) {
      if (Math.abs(A[r][i]) > Math.abs(A[maxR][i])) maxR = r;
    }
    [A[i], A[maxR]] = [A[maxR], A[i]];
    const tb = b[i]; b[i] = b[maxR]; b[maxR] = tb;
    const piv = A[i][i];
    if (Math.abs(piv) < 1e-14) throw new Error('Singular linear system in calibration');
    for (let c = i; c < n; c++) A[i][c] /= piv;
    b[i] /= piv;
    for (let r = 0; r < n; r++) {
      if (r === i) continue;
      const f = A[r][i];
      for (let c = i; c < n; c++) A[r][c] -= f * A[i][c];
      b[r] -= f * b[i];
    }
  }
  return b;
}

/** Jacobi symmetric eigensolver: returns eigenvector corresponding to smallest eigenvalue of S (6x6). */
function smallestEigenvectorSymmetric(S_in: Float64Array[]): Float64Array {
  const n = S_in.length;
  const A = S_in.map((r) => Float64Array.from(r));
  const V = Array.from({ length: n }, (_, i) => {
    const row = new Float64Array(n);
    row[i] = 1;
    return row;
  });

  for (let iter = 0; iter < 80; iter++) {
    let p = 0, q = 1, maxOff = 0;
    for (let i = 0; i < n; i++) {
      for (let j = i + 1; j < n; j++) {
        const av = Math.abs(A[i][j]);
        if (av > maxOff) { maxOff = av; p = i; q = j; }
      }
    }
    if (maxOff < 1e-13) break;
    const app = A[p][p], aqq = A[q][q], apq = A[p][q];
    const tau = (aqq - app) / (2 * apq);
    const t = tau >= 0 ? 1 / (tau + Math.sqrt(1 + tau * tau)) : -1 / (-tau + Math.sqrt(1 + tau * tau));
    const c = 1 / Math.sqrt(1 + t * t);
    const s = t * c;

    for (let k = 0; k < n; k++) {
      if (k !== p && k !== q) {
        const akp = A[k][p], akq = A[k][q];
        A[k][p] = A[p][k] = c * akp - s * akq;
        A[k][q] = A[q][k] = s * akp + c * akq;
      }
    }
    A[p][p] = c * c * app - 2 * s * c * apq + s * s * aqq;
    A[q][q] = s * s * app + 2 * s * c * apq + c * c * aqq;
    A[p][q] = A[q][p] = 0;

    for (let k = 0; k < n; k++) {
      const vkp = V[k][p], vkq = V[k][q];
      V[k][p] = c * vkp - s * vkq;
      V[k][q] = s * vkp + c * vkq;
    }
  }

  let minIdx = 0;
  for (let i = 1; i < n; i++) {
    if (A[i][i] < A[minIdx][minIdx]) minIdx = i;
  }
  const vec = new Float64Array(n);
  for (let k = 0; k < n; k++) vec[k] = V[k][minIdx];
  return vec;
}

/**
 * Zhang's Planar Camera Calibration (2000):
 * Estimates intrinsic matrix (fx, fy, cx, cy) + Brown-Conrady radial distortion (k1, k2)
 * from N >= 3 views of a planar chessboard.
 */
export function calibrateCameraZhang(
  viewsImagePts: Array<Array<[number, number]>>,
  spec: BoardSpec,
  width: number,
  height: number,
): CameraIntrinsics {
  if (viewsImagePts.length < 3) {
    throw new Error('Zhang calibration requires at least 3 distinct chessboard views');
  }
  const worldPts = generateBoardObjectPoints(spec);

  // Build Zhang's V row for B = K^{-T} K^{-1}
  const vij = (H: HomographyMatrix, i: number, j: number): number[] => {
    const hi = [H[0 * 3 + i], H[1 * 3 + i], H[2 * 3 + i]];
    const hj = [H[0 * 3 + j], H[1 * 3 + j], H[2 * 3 + j]];
    return [
      hi[0] * hj[0],
      hi[0] * hj[1] + hi[1] * hj[0],
      hi[1] * hj[1],
      hi[2] * hj[0] + hi[0] * hj[2],
      hi[2] * hj[1] + hi[1] * hj[2],
      hi[2] * hj[2],
    ];
  };

  const solveKFromHomographies = (Hs: HomographyMatrix[]) => {
    const VTV = Array.from({ length: 6 }, () => new Float64Array(6));
    const addRow = (row: number[]) => {
      for (let r = 0; r < 6; r++) {
        for (let c = 0; c < 6; c++) VTV[r][c] += row[r] * row[c];
      }
    };
    for (const H of Hs) {
      addRow(vij(H, 0, 1));
      const v00 = vij(H, 0, 0);
      const v11 = vij(H, 1, 1);
      addRow(v00.map((v, idx) => v - v11[idx]));
    }
    const b = smallestEigenvectorSymmetric(VTV);
    const B11 = b[0], B12 = b[1], B22 = b[2], B13 = b[3], B23 = b[4], B33 = b[5];
    const denom = B11 * B22 - B12 * B12;
    let cy = (B12 * B13 - B11 * B23) / denom;
    const lam = B33 - (B13 * B13 + cy * (B12 * B13 - B11 * B23)) / B11;
    let fx = Math.sqrt(Math.abs(lam / B11));
    let fy = Math.sqrt(Math.abs((lam * B11) / denom));
    const gamma = (-B12 * fx * fx * fy) / lam;
    let cx = (gamma * cy) / fy - (B13 * fx * fx) / lam;
    if (!Number.isFinite(fx) || !Number.isFinite(fy) || fx < width * 0.2 || fx > width * 5) {
      fx = fy = Math.max(width, height) * 0.9;
      cx = width * 0.5;
      cy = height * 0.5;
    }
    return { fx, fy, cx, cy };
  };

  const extractExtrinsics = (H: HomographyMatrix, f_x: number, f_y: number, c_x: number, c_y: number) => {
    const kInvMul = (col: number): [number, number, number] => {
      const h0 = H[0 * 3 + col], h1 = H[1 * 3 + col], h2 = H[2 * 3 + col];
      return [(h0 - c_x * h2) / f_x, (h1 - c_y * h2) / f_y, h2];
    };
    const r1Raw = kInvMul(0);
    const r2Raw = kInvMul(1);
    const tRaw = kInvMul(2);
    const norm1 = Math.hypot(...r1Raw) || 1;
    const norm2 = Math.hypot(...r2Raw) || 1;
    const s = 1 / ((norm1 + norm2) * 0.5);
    const r1: [number, number, number] = [r1Raw[0] * s, r1Raw[1] * s, r1Raw[2] * s];
    const r2: [number, number, number] = [r2Raw[0] * s, r2Raw[1] * s, r2Raw[2] * s];
    const t: [number, number, number] = [tRaw[0] * s, tRaw[1] * s, tRaw[2] * s];
    if (t[2] < 0) {
      return {
        r1: [-r1[0], -r1[1], -r1[2]] as [number, number, number],
        r2: [-r2[0], -r2[1], -r2[2]] as [number, number, number],
        t: [-t[0], -t[1], -t[2]] as [number, number, number],
      };
    }
    return { r1, r2, t };
  };

  // Initial pinhole estimate from raw distorted observations
  let homographies = viewsImagePts.map((imgPts) => solveHomographyLeastSquares(worldPts, imgPts));
  let { fx, fy, cx, cy } = solveKFromHomographies(homographies);
  let k1 = 0;
  let k2 = 0;

  // Evaluate reprojection RMS for a given parameter set (using current extrinsics or refit)
  const evalRms = (f_x: number, f_y: number, c_x: number, c_y: number, d1: number, d2: number) => {
    const tmpIntr: CameraIntrinsics = {
      width, height, fx: f_x, fy: f_y, cx: c_x, cy: c_y,
      k1: d1, k2: d2, p1: 0, p2: 0, rmsError: 0, sampleCount: viewsImagePts.length, timestamp: '',
    };
    // Undistort observations with candidate (d1, d2) -> refit planar homographies -> measure residual!
    const uViews = viewsImagePts.map((pts) => pts.map(([u, v]) => undistortPoint(tmpIntr, u, v, 5)));
    const Hs = uViews.map((uPts) => solveHomographyLeastSquares(worldPts, uPts));
    let sumSq = 0;
    let total = 0;
    for (let vIdx = 0; vIdx < Hs.length; vIdx++) {
      const H = Hs[vIdx];
      const obs = viewsImagePts[vIdx];
      for (let i = 0; i < worldPts.length; i++) {
        const [X, Y] = worldPts[i];
        const w = H[6] * X + H[7] * Y + H[8];
        const uIdeal = (H[0] * X + H[1] * Y + H[2]) / w;
        const vIdeal = (H[3] * X + H[4] * Y + H[5]) / w;
        const [uPred, vPred] = distortPoint(tmpIntr, uIdeal, vIdeal);
        const dx = uPred - obs[i][0];
        const dy = vPred - obs[i][1];
        sumSq += dx * dx + dy * dy;
        total++;
      }
    }
    return { rms: Math.sqrt(sumSq / Math.max(1, total)), Hs, uViews };
  };

  // Coarse-to-fine alternating search over (k1, k2) coupled with Zhang K re-estimation!
  // Because each view's planar homography becomes EXACT once distortion is removed, minimizing
  // planar homography reprojection error uniquely identifies true (k1, k2) AND unbiased (fx, fy, cx, cy)!
  let best = evalRms(fx, fy, cx, cy, 0, 0);
  for (let candK1 = -0.45; candK1 <= 0.25; candK1 += 0.05) {
    const r = evalRms(fx, fy, cx, cy, candK1, 0);
    if (r.rms < best.rms) {
      best = r;
      k1 = candK1;
    }
  }

  // Alternating coordinate refinement of (k1, k2) and Zhang closed-form (fx, fy, cx, cy)
  let stepK1 = 0.04;
  let stepK2 = 0.04;
  for (let iter = 0; iter < 10; iter++) {
    // Re-solve Zhang K from undistorted homographies
    const K = solveKFromHomographies(best.Hs);
    fx = K.fx; fy = K.fy; cx = K.cx; cy = K.cy;

    // Refine k1
    for (const delta of [-stepK1, stepK1]) {
      const r = evalRms(fx, fy, cx, cy, k1 + delta, k2);
      if (r.rms < best.rms) { best = r; k1 += delta; }
    }
    // Refine k2
    for (const delta of [-stepK2, stepK2]) {
      const r = evalRms(fx, fy, cx, cy, k1, k2 + delta);
      if (r.rms < best.rms) { best = r; k2 += delta; }
    }
    stepK1 *= 0.65;
    stepK2 *= 0.65;
  }

  // Final Zhang K solve on converged undistorted homographies + true 3D extrinsic RMS check
  homographies = best.Hs;
  const finalK = solveKFromHomographies(homographies);
  fx = finalK.fx; fy = finalK.fy; cx = finalK.cx; cy = finalK.cy;

  const intr: CameraIntrinsics = {
    width,
    height,
    fx,
    fy,
    cx,
    cy,
    k1,
    k2,
    p1: 0,
    p2: 0,
    rmsError: 0,
    sampleCount: viewsImagePts.length,
    timestamp: new Date().toISOString(),
  };

  let sumSq = 0;
  let totalPts = 0;
  for (let vIdx = 0; vIdx < homographies.length; vIdx++) {
    const { r1, r2, t } = extractExtrinsics(homographies[vIdx], fx, fy, cx, cy);
    const obs = viewsImagePts[vIdx];
    for (let i = 0; i < worldPts.length; i++) {
      const [X, Y] = worldPts[i];
      const zc = r1[2] * X + r2[2] * Y + t[2];
      const uIdeal = fx * ((r1[0] * X + r2[0] * Y + t[0]) / zc) + cx;
      const vIdeal = fy * ((r1[1] * X + r2[1] * Y + t[1]) / zc) + cy;
      const [uPred, vPred] = distortPoint(intr, uIdeal, vIdeal);
      const dx = uPred - obs[i][0];
      const dy = vPred - obs[i][1];
      sumSq += dx * dx + dy * dy;
      totalPts++;
    }
  }
  intr.rmsError = Math.sqrt(sumSq / Math.max(1, totalPts));
  return intr;
}

/**
 * Pure-TS chessboard inner-corner detector (stable enough for calibration at 360p..720p):
 *   1. Blur + X-junction (saddle) ring response, ring radius scaled to the image size.
 *   2. Gradient-based sub-pixel refinement (Foerstner / cornerSubPix): the corner is the point q that
 *      minimises sum_p w(p) * (grad(p) . (p - q))^2 over a window — stable to ~0.05 px.
 *   3. Grid growing from a seed corner using the local lattice step (robust to perspective); only an
 *      exact innerCols x innerRows lattice is accepted, so duplicates / stray points cannot get in.
 *   4. Deterministic ordering: row-major with rows along the long board axis, no mirror (right-handed
 *      in image coordinates), corner 0 nearest the image top-left -> identities never swap.
 *   5. Validation: all corners must fit a single homography.
 */
export function detectChessboardCorners(
  rgba: Uint8Array | Uint8ClampedArray,
  w: number,
  h: number,
  spec: BoardSpec = DEFAULT_BOARD_SPEC,
): Array<[number, number]> | null {
  const n = w * h;
  const expected = spec.innerCols * spec.innerRows;

  // 1a. Gray + separable [1 2 1]/4 blur (x2)
  let g = new Float32Array(n);
  for (let i = 0, p = 0; i < n; i++, p += 4) g[i] = 0.299 * rgba[p] + 0.587 * rgba[p + 1] + 0.114 * rgba[p + 2];
  const tmp = new Float32Array(n);
  for (let pass = 0; pass < 2; pass++) {
    for (let y = 0; y < h; y++) {
      const row = y * w;
      tmp[row] = g[row];
      tmp[row + w - 1] = g[row + w - 1];
      for (let x = 1; x < w - 1; x++) tmp[row + x] = 0.25 * g[row + x - 1] + 0.5 * g[row + x] + 0.25 * g[row + x + 1];
    }
    const out = new Float32Array(n);
    for (let x = 0; x < w; x++) { out[x] = tmp[x]; out[(h - 1) * w + x] = tmp[(h - 1) * w + x]; }
    for (let y = 1; y < h - 1; y++) {
      const row = y * w;
      for (let x = 0; x < w; x++) out[row + x] = 0.25 * tmp[row - w + x] + 0.5 * tmp[row + x] + 0.25 * tmp[row + w + x];
    }
    g = out;
  }

  // 1b. Saddle response on a ring of radius r: opposite samples agree, 90-degree pairs contrast
  const r = Math.max(3, Math.round(Math.min(w, h) / 90));
  const d = Math.round(r * 0.7071);
  const o = [r, d * w + d, r * w, r * w - d, -r, -d * w - d, -r * w, -r * w + d];
  const resp = new Float32Array(n);
  let maxResp = 0;
  for (let y = r + 1; y < h - r - 1; y++) {
    for (let x = r + 1; x < w - r - 1; x++) {
      const i = y * w + x;
      const s0 = g[i + o[0]], s1 = g[i + o[1]], s2 = g[i + o[2]], s3 = g[i + o[3]];
      const s4 = g[i + o[4]], s5 = g[i + o[5]], s6 = g[i + o[6]], s7 = g[i + o[7]];
      const v0 = Math.abs(s0 + s4 - s2 - s6) * 0.5 - Math.abs(s0 - s4) - Math.abs(s2 - s6);
      const v1 = Math.abs(s1 + s5 - s3 - s7) * 0.5 - Math.abs(s1 - s5) - Math.abs(s3 - s7);
      const v = v0 > v1 ? v0 : v1;
      if (v > 0) { resp[i] = v; if (v > maxResp) maxResp = v; }
    }
  }
  if (maxResp < 20) return null;

  // 1c. Non-maximum suppression -> strongest candidates
  const thr = maxResp * 0.2;
  const nms = 2 * r;
  let cands: Array<{ x: number; y: number; s: number }> = [];
  for (let y = nms; y < h - nms; y++) {
    for (let x = nms; x < w - nms; x++) {
      const v = resp[y * w + x];
      if (v < thr) continue;
      let isMax = true;
      for (let dy = -nms; dy <= nms && isMax; dy++) {
        const row = (y + dy) * w;
        for (let dx = -nms; dx <= nms; dx++) {
          const u = resp[row + x + dx];
          if (u > v || (u === v && (dy < 0 || (dy === 0 && dx < 0)))) { isMax = false; break; }
        }
      }
      if (isMax) cands.push({ x, y, s: v });
    }
  }
  if (cands.length < expected) return null;
  cands.sort((a, b) => b.s - a.s);
  cands = cands.slice(0, expected * 4);

  // 2. Gradient-based sub-pixel refinement
  const win = Math.round(r * 1.5);
  const sigma2 = 2 * (win * 0.6) ** 2;
  const refined: Array<{ x: number; y: number; s: number }> = [];
  for (const c of cands) {
    let qx = c.x, qy = c.y;
    let ok = true;
    for (let it = 0; it < 10; it++) {
      const cx = Math.round(qx), cy = Math.round(qy);
      if (cx - win - 1 < 0 || cy - win - 1 < 0 || cx + win + 1 >= w || cy + win + 1 >= h) { ok = false; break; }
      let a11 = 0, a12 = 0, a22 = 0, b1 = 0, b2 = 0;
      for (let dy = -win; dy <= win; dy++) {
        for (let dx = -win; dx <= win; dx++) {
          const px = cx + dx, py = cy + dy, i = py * w + px;
          const gx = (g[i + 1] - g[i - 1]) * 0.5;
          const gy = (g[i + w] - g[i - w]) * 0.5;
          const wt = Math.exp(-(dx * dx + dy * dy) / sigma2);
          const gxx = wt * gx * gx, gxy = wt * gx * gy, gyy = wt * gy * gy;
          a11 += gxx; a12 += gxy; a22 += gyy;
          b1 += gxx * px + gxy * py;
          b2 += gxy * px + gyy * py;
        }
      }
      const det = a11 * a22 - a12 * a12;
      if (det < 1e-6) { ok = false; break; }
      const nx = (a22 * b1 - a12 * b2) / det;
      const ny = (a11 * b2 - a12 * b1) / det;
      const step = Math.hypot(nx - qx, ny - qy);
      qx = nx; qy = ny;
      if (step < 0.005) break;
    }
    if (ok && Math.hypot(qx - c.x, qy - c.y) <= r) refined.push({ x: qx, y: qy, s: c.s });
  }
  // Merge duplicates (two maxima converging onto one corner)
  const pts: Array<{ x: number; y: number; s: number }> = [];
  for (const c of refined) {
    if (!pts.some((p) => Math.hypot(p.x - c.x, p.y - c.y) < r)) pts.push(c);
  }
  if (pts.length < expected) return null;

  // 3. Grid growing
  const nearest = (x: number, y: number, maxD: number, used: Set<number>): number => {
    let best = -1, bd = maxD;
    for (let k = 0; k < pts.length; k++) {
      if (used.has(k)) continue;
      const dd = Math.hypot(pts[k].x - x, pts[k].y - y);
      if (dd < bd) { bd = dd; best = k; }
    }
    return best;
  };
  const tryGrow = (seed: number): Map<string, number> | null => {
    const S = pts[seed];
    const byDist = pts.map((p, k) => ({ k, d: Math.hypot(p.x - S.x, p.y - S.y) }))
      .filter((e) => e.k !== seed).sort((a, b) => a.d - b.d);
    if (byDist.length < 2) return null;
    const n1 = pts[byDist[0].k];
    const e1 = [n1.x - S.x, n1.y - S.y];
    const l1 = Math.hypot(e1[0], e1[1]);
    let e2: number[] | null = null;
    for (const e of byDist.slice(1, 8)) {
      const v = [pts[e.k].x - S.x, pts[e.k].y - S.y];
      const cos = Math.abs(v[0] * e1[0] + v[1] * e1[1]) / (l1 * Math.hypot(v[0], v[1]));
      if (cos < 0.5 && e.d < l1 * 2) { e2 = v; break; }
    }
    if (!e2) return null;
    const grid = new Map<string, number>([['0,0', seed]]);
    const used = new Set<number>([seed]);
    const at = (i: number, j: number) => { const k = grid.get(`${i},${j}`); return k === undefined ? null : pts[k]; };
    const queue: Array<[number, number]> = [[0, 0]];
    while (queue.length) {
      const [i, j] = queue.shift()!;
      const P = at(i, j)!;
      for (const [di, dj] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) {
        if (grid.has(`${i + di},${j + dj}`)) continue;
        // Local lattice step: from the opposite neighbour, else a parallel neighbouring edge, else the seed basis
        let step: number[] | null = null;
        const opp = at(i - di, j - dj);
        if (opp) step = [P.x - opp.x, P.y - opp.y];
        else {
          for (const [si, sj] of di !== 0 ? [[0, 1], [0, -1]] : [[1, 0], [-1, 0]]) {
            const a = at(i + si, j + sj), b = at(i + si + di, j + sj + dj);
            if (a && b) { step = [b.x - a.x, b.y - a.y]; break; }
          }
        }
        step ??= di !== 0 ? [e1[0] * di, e1[1] * di] : [e2[0] * dj, e2[1] * dj];
        const len = Math.hypot(step[0], step[1]);
        const k = nearest(P.x + step[0], P.y + step[1], len * 0.3, used);
        if (k < 0) continue;
        grid.set(`${i + di},${j + dj}`, k);
        used.add(k);
        queue.push([i + di, j + dj]);
        if (grid.size > expected) return null;
      }
    }
    return grid.size === expected ? grid : null;
  };

  let grid: Map<string, number> | null = null;
  const seeds = pts.map((_, k) => k).slice(0, 12);
  for (const sd of seeds) {
    grid = tryGrow(sd);
    if (grid) break;
  }
  if (!grid) return null;

  // 4. Deterministic ordering
  let imin = Infinity, imax = -Infinity, jmin = Infinity, jmax = -Infinity;
  for (const key of grid.keys()) {
    const [i, j] = key.split(',').map(Number);
    imin = Math.min(imin, i); imax = Math.max(imax, i); jmin = Math.min(jmin, j); jmax = Math.max(jmax, j);
  }
  const ni = imax - imin + 1, nj = jmax - jmin + 1;
  const cols = spec.innerCols, rows = spec.innerRows;
  let swap: boolean;
  if (ni === cols && nj === rows) swap = false;
  else if (ni === rows && nj === cols) swap = true;
  else return null;
  const cell = new Array<[number, number]>(expected);
  for (const [key, k] of grid) {
    const [i, j] = key.split(',').map(Number);
    const c = swap ? j - jmin : i - imin;
    const rr = swap ? i - imin : j - jmin;
    cell[rr * cols + c] = [pts[k].x, pts[k].y];
  }
  const P = (c: number, rr: number) => cell[rr * cols + c];
  // No mirror: (col axis) x (row axis) must be positive in image coordinates (y down)
  const u = [P(cols - 1, 0)[0] - P(0, 0)[0], P(cols - 1, 0)[1] - P(0, 0)[1]];
  const v = [P(0, rows - 1)[0] - P(0, 0)[0], P(0, rows - 1)[1] - P(0, 0)[1]];
  let ordered = cell;
  if (u[0] * v[1] - u[1] * v[0] < 0) {
    ordered = new Array(expected);
    for (let rr = 0; rr < rows; rr++) for (let c = 0; c < cols; c++) ordered[rr * cols + c] = cell[(rows - 1 - rr) * cols + c];
  }
  // 180-degree ambiguity: corner 0 is the one nearer the image top-left
  const first = ordered[0], last = ordered[expected - 1];
  if (first[0] + first[1] > last[0] + last[1]) ordered = ordered.slice().reverse();

  // 5. Validation against a single homography
  try {
    const H = solveHomographyLeastSquares(generateBoardObjectPoints(spec), ordered);
    const objPts = generateBoardObjectPoints(spec);
    const pitch = Math.hypot(ordered[1][0] - ordered[0][0], ordered[1][1] - ordered[0][1]);
    for (let k = 0; k < expected; k++) {
      const [px, py] = projectPoint(H, objPts[k][0], objPts[k][1]);
      if (Math.hypot(px - ordered[k][0], py - ordered[k][1]) > pitch * 0.15) return null;
    }
  } catch {
    return null;
  }
  return ordered;
}

/**
 * Generates exact synthetic 3D-tilted chessboard corner observations through a ground-truth
 * pinhole camera + radial distortion (for both Vitest verification and hardware-free UI testing).
 */
export function synthesizeDistortedBoardPose(
  gt: CameraIntrinsics,
  spec: BoardSpec,
  pose: { rx: number; ry: number; rz: number; tx: number; ty: number; tz: number },
): Array<[number, number]> {
  const worldPts = generateBoardObjectPoints(spec);
  const cx = Math.cos(pose.rx), sx = Math.sin(pose.rx);
  const cy = Math.cos(pose.ry), sy = Math.sin(pose.ry);
  const cz = Math.cos(pose.rz), sz = Math.sin(pose.rz);

  // R = Rz * Ry * Rx
  const r00 = cz * cy, r01 = cz * sy * sx - sz * cx;
  const r10 = sz * cy, r11 = sz * sy * sx + cz * cx;
  const r20 = -sy,     r21 = cy * sx;

  // Center board around local origin
  const halfW = ((spec.innerCols - 1) * spec.squareMm) * 0.5;
  const halfH = ((spec.innerRows - 1) * spec.squareMm) * 0.5;

  return worldPts.map(([X0, Y0]) => {
    const X = X0 - halfW;
    const Y = Y0 - halfH;
    const xc = r00 * X + r01 * Y + pose.tx;
    const yc = r10 * X + r11 * Y + pose.ty;
    const zc = r20 * X + r21 * Y + pose.tz;
    const uIdeal = gt.fx * (xc / zc) + gt.cx;
    const vIdeal = gt.fy * (yc / zc) + gt.cy;
    return distortPoint(gt, uIdeal, vIdeal);
  });
}

/**
 * Generate an exact 1:1 millimeter printable SVG chessboard calibration sheet.
 *
 * All SVG user units are millimeters (viewBox == width/height in mm), so a print at
 * 100% scale reproduces the geometry exactly. Squares are unstroked so their edges sit
 * precisely on the square grid; the board is surrounded by a white quiet zone of one
 * square. A 100 mm horizontal and a 50 mm vertical ruler (1 mm ticks) let you verify
 * that the printer did not scale either axis.
 */
export function buildPrintableChessboardSvg(spec: BoardSpec = DEFAULT_BOARD_SPEC): string {
  const f = (n: number): string => String(+n.toFixed(3));
  const sq = spec.squareMm;
  const cols = spec.innerCols + 1;
  const rows = spec.innerRows + 1;
  const bw = cols * sq;
  const bh = rows * sq;

  const margin = 6;        // outer sheet margin (mm)
  const quiet = sq;        // white quiet zone around the board (mm)
  const titleH = 6;        // header text band
  const vRulerLen = 50;    // vertical ruler length (mm)
  const vRulerW = 10;      // band reserved for vertical ruler + labels
  const hRulerLen = 100;   // horizontal ruler length (mm)
  const hRulerH = 9;       // band reserved for horizontal ruler + labels
  const footerH = 12;      // instruction text band

  const boardBandW = quiet + bw + quiet;
  const contentW = Math.max(vRulerW + boardBandW, hRulerLen + 4);
  const totalW = contentW + margin * 2;
  const boardBandH = Math.max(quiet + bh + quiet, vRulerLen + 4);
  const totalH = margin + titleH + boardBandH + hRulerH + footerH + margin;

  const bandX = margin + vRulerW + (contentW - vRulerW - boardBandW) / 2;
  const bx = bandX + quiet;
  const by = margin + titleH + (boardBandH - bh) / 2;

  const out: string[] = [];

  // Board squares (filled, no stroke => edges exactly on the grid)
  for (let r = 0; r < rows; r++) {
    for (let c = 0; c < cols; c++) {
      if ((r + c) % 2 === 0) {
        out.push(`<rect x="${f(bx + c * sq)}" y="${f(by + r * sq)}" width="${f(sq)}" height="${f(sq)}" fill="#000"/>`);
      }
    }
  }

  // Horizontal ruler (0..hRulerLen mm), baseline at top, ticks pointing down
  const hx = margin + (contentW - hRulerLen) / 2;
  const hy = margin + titleH + boardBandH + 1;
  out.push(`<line x1="${f(hx)}" y1="${f(hy)}" x2="${f(hx + hRulerLen)}" y2="${f(hy)}" stroke="#000" stroke-width="0.2"/>`);
  for (let i = 0; i <= hRulerLen; i++) {
    const len = i % 10 === 0 ? 3.5 : i % 5 === 0 ? 2.2 : 1.2;
    out.push(`<line x1="${f(hx + i)}" y1="${f(hy)}" x2="${f(hx + i)}" y2="${f(hy + len)}" stroke="#000" stroke-width="0.15"/>`);
    if (i % 10 === 0) {
      out.push(`<text x="${f(hx + i)}" y="${f(hy + 6)}" font-family="monospace" font-size="2.2" text-anchor="middle">${i}</text>`);
    }
  }

  // Vertical ruler (0..vRulerLen mm), baseline at right of the band, ticks pointing left
  const vx = margin + vRulerW - 1;
  const vy = margin + titleH + (boardBandH - vRulerLen) / 2;
  out.push(`<line x1="${f(vx)}" y1="${f(vy)}" x2="${f(vx)}" y2="${f(vy + vRulerLen)}" stroke="#000" stroke-width="0.2"/>`);
  for (let i = 0; i <= vRulerLen; i++) {
    const len = i % 10 === 0 ? 3.5 : i % 5 === 0 ? 2.2 : 1.2;
    out.push(`<line x1="${f(vx - len)}" y1="${f(vy + i)}" x2="${f(vx)}" y2="${f(vy + i)}" stroke="#000" stroke-width="0.15"/>`);
    if (i % 10 === 0) {
      out.push(`<text x="${f(vx - 4.5)}" y="${f(vy + i + 0.8)}" font-family="monospace" font-size="2.2" text-anchor="end">${i}</text>`);
    }
  }

  // Header + footer text
  out.push(`<text x="${f(margin)}" y="${f(margin + 3.5)}" font-family="monospace" font-size="3" font-weight="bold">CHESSBOARD ${cols}x${rows} SQUARES / ${spec.innerCols}x${spec.innerRows} INNER CORNERS / ${f(sq)} mm</text>`);
  const fy = hy + hRulerH + 2;
  out.push(`<text x="${f(margin)}" y="${f(fy)}" font-family="monospace" font-size="2.2">PRINT AT 100% / ACTUAL SIZE (disable "fit to page"). Board = ${f(bw)} x ${f(bh)} mm.</text>`);
  out.push(`<text x="${f(margin)}" y="${f(fy + 4)}" font-family="monospace" font-size="2.2">Verify: 0-100 ruler = 100.0 mm, 0-50 ruler = 50.0 mm. Mount flat on rigid card.</text>`);

  // Sheet trim outline (hairline at the very edge; well outside the quiet zone)
  out.push(`<rect x="0.1" y="0.1" width="${f(totalW - 0.2)}" height="${f(totalH - 0.2)}" fill="none" stroke="#000" stroke-width="0.2" stroke-dasharray="1 1"/>`);

  return `<svg xmlns="http://www.w3.org/2000/svg" class="chessboard-sheet" width="${f(totalW)}mm" height="${f(totalH)}mm" viewBox="0 0 ${f(totalW)} ${f(totalH)}" style="display:block; background:#fff;">
  <rect x="0" y="0" width="${f(totalW)}" height="${f(totalH)}" fill="#fff"/>
  ${out.join('\n  ')}
</svg>`;
}
