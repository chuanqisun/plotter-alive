// Robust ink color sampling from a user-drawn circle on an RGBA image (e.g. the rectified paper view).

import type { RGB } from './wasm-cv.ts';

/** Pixels whose L1 distance from the local paper estimate is below this are treated as paper. */
const MIN_INK_CONTRAST = 36;

function median(values: number[]): number {
  const s = [...values].sort((a, b) => a - b);
  return s[s.length >> 1];
}

/**
 * Samples the ink color inside a circle, robust to the circle also covering paper
 * (e.g. when circling a thin pen stroke):
 *   1. Estimate the paper color as the median of the brightest 10% of pixels in the circle.
 *   2. Keep the pixels clearly different from the paper (L1 distance >= max(MIN_INK_CONTRAST, 50% of the max)).
 *   3. Return the per-channel median of those ink pixels.
 * If the circle is uniform (no pixel differs from the paper estimate), the circle is assumed
 * to lie entirely inside an ink area and the median of all pixels is returned.
 * Returns null if the circle contains no pixels.
 */
export function sampleInkColor(
  rgba: ArrayLike<number>,
  w: number,
  h: number,
  cx: number,
  cy: number,
  radius: number,
): RGB | null {
  const r = Math.max(0.5, radius);
  const px: RGB[] = [];
  for (let y = Math.max(0, Math.floor(cy - r)); y <= Math.min(h - 1, Math.ceil(cy + r)); y++) {
    for (let x = Math.max(0, Math.floor(cx - r)); x <= Math.min(w - 1, Math.ceil(cx + r)); x++) {
      if ((x - cx) ** 2 + (y - cy) ** 2 > r * r) continue;
      const i = (y * w + x) * 4;
      px.push([rgba[i], rgba[i + 1], rgba[i + 2]]);
    }
  }
  if (px.length === 0) return null;

  const byBrightness = [...px].sort((a, b) => b[0] + b[1] + b[2] - (a[0] + a[1] + a[2]));
  const top = byBrightness.slice(0, Math.max(1, Math.ceil(px.length * 0.1)));
  const paper: RGB = [0, 1, 2].map((c) => median(top.map((p) => p[c]))) as RGB;

  const dist = px.map((p) => Math.abs(p[0] - paper[0]) + Math.abs(p[1] - paper[1]) + Math.abs(p[2] - paper[2]));
  const maxDist = Math.max(...dist);
  let ink = px;
  if (maxDist >= MIN_INK_CONTRAST) {
    const thr = Math.max(MIN_INK_CONTRAST, maxDist * 0.5);
    ink = px.filter((_, i) => dist[i] >= thr);
  }
  return [0, 1, 2].map((c) => median(ink.map((p) => p[c]))) as RGB;
}

export function rgbToHex([r, g, b]: RGB): string {
  return `#${[r, g, b].map((v) => Math.round(v).toString(16).padStart(2, '0')).join('')}`;
}
