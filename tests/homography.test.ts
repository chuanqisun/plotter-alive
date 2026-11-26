import { describe, expect, it } from 'vitest';
import {
  computeReprojectionError,
  projectPoint,
  solveHomography,
  type QuadPoints,
} from '../src/core/homography.ts';

describe('Projective Homography Solver', () => {
  it('recovers exact identity mapping', () => {
    const q: QuadPoints = [[0, 0], [240, 0], [240, 360], [0, 360]];
    const H = solveHomography(q, q);
    expect(computeReprojectionError(H, q, q)).toBeLessThan(1e-6);
    const [x, y] = projectPoint(H, 123, 217);
    expect(x).toBeCloseTo(123, 5);
    expect(y).toBeCloseTo(217, 5);
  });

  it('solves tilted keystone quad with < 1e-4 px reprojection error', () => {
    const srcQuad: QuadPoints = [[112, 22], [352, 30], [386, 336], [84, 326]];
    const dstQuad: QuadPoints = [[0, 0], [240, 0], [240, 360], [0, 360]];
    const H = solveHomography(srcQuad, dstQuad);
    expect(computeReprojectionError(H, srcQuad, dstQuad)).toBeLessThan(1e-4);

    // Paper center should project near quad interior
    const [cx, cy] = projectPoint(H, 120, 180);
    expect(cx).toBeGreaterThan(200);
    expect(cx).toBeLessThan(270);
    expect(cy).toBeGreaterThan(150);
    expect(cy).toBeLessThan(210);
  });

  it('throws on degenerate collinear quad', () => {
    const bad: QuadPoints = [[0, 0], [10, 0], [20, 0], [30, 0]];
    const dst: QuadPoints = [[0, 0], [10, 0], [10, 10], [0, 10]];
    expect(() => solveHomography(bad, dst)).toThrow();
  });
});
