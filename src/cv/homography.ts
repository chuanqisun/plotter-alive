// 3x3 Projective Homography solver (Direct Linear Transform via partial-pivoting Gaussian elimination).
// Used to map rectified 60x90 mm paper pixels <-> tilted overhead camera quad coordinates.

export type QuadPoints = [[number, number], [number, number], [number, number], [number, number]];
export type HomographyMatrix = [
  number, number, number,
  number, number, number,
  number, number, number,
];

/**
 * Solves 3x3 homography H mapping each dstPts[i] -> srcPts[i].
 * Returns row-major 9-element tuple with h8 = 1.0.
 */
export function solveHomography(srcPts: QuadPoints, dstPts: QuadPoints): HomographyMatrix {
  const A: number[][] = [];
  const b: number[] = [];

  for (let i = 0; i < 4; i++) {
    const [x, y] = dstPts[i];
    const [u, v] = srcPts[i];
    A.push([x, y, 1, 0, 0, 0, -u * x, -u * y]);
    b.push(u);
    A.push([0, 0, 0, x, y, 1, -v * x, -v * y]);
    b.push(v);
  }

  const n = 8;
  for (let i = 0; i < n; i++) {
    let maxRow = i;
    for (let r = i + 1; r < n; r++) {
      if (Math.abs(A[r][i]) > Math.abs(A[maxRow][i])) maxRow = r;
    }
    if (Math.abs(A[maxRow][i]) < 1e-12) {
      throw new Error('Degenerate quad: cannot solve perspective homography');
    }
    [A[i], A[maxRow]] = [A[maxRow], A[i]];
    [b[i], b[maxRow]] = [b[maxRow], b[i]];

    const piv = A[i][i];
    for (let c = i; c < n; c++) A[i][c] /= piv;
    b[i] /= piv;

    for (let r = 0; r < n; r++) {
      if (r === i) continue;
      const factor = A[r][i];
      for (let c = i; c < n; c++) A[r][c] -= factor * A[i][c];
      b[r] -= factor * b[i];
    }
  }

  return [b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7], 1.0];
}

/** Projects a 2D point (x, y) through a 3x3 homography matrix. */
export function projectPoint(H: HomographyMatrix, x: number, y: number): [number, number] {
  const w = H[6] * x + H[7] * y + H[8];
  return [
    (H[0] * x + H[1] * y + H[2]) / w,
    (H[3] * x + H[4] * y + H[5]) / w,
  ];
}

/** Computes RMS reprojection error (in pixels) for verification in the calibration utility. */
export function computeReprojectionError(
  H: HomographyMatrix,
  srcPts: QuadPoints,
  dstPts: QuadPoints,
): number {
  let sumSq = 0;
  for (let i = 0; i < 4; i++) {
    const [px, py] = projectPoint(H, dstPts[i][0], dstPts[i][1]);
    const dx = px - srcPts[i][0];
    const dy = py - srcPts[i][1];
    sumSq += dx * dx + dy * dy;
  }
  return Math.sqrt(sumSq / 4);
}
