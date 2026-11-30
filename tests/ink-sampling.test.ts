import { describe, expect, it } from 'vitest';
import { rgbToHex, sampleInkColor } from '../src/cv/index.ts';

const W = 60;
const H = 60;

function frame(fill: [number, number, number]): Uint8ClampedArray {
  const buf = new Uint8ClampedArray(W * H * 4);
  for (let i = 0; i < W * H; i++) buf.set([...fill, 255], i * 4);
  return buf;
}

function vline(buf: Uint8ClampedArray, x0: number, x1: number, rgb: [number, number, number]): void {
  for (let y = 0; y < H; y++) for (let x = x0; x < x1; x++) buf.set([...rgb, 255], (y * W + x) * 4);
}

describe('sampleInkColor', () => {
  it('returns the ink color when the circle mostly covers paper around a thin stroke', () => {
    const buf = frame([245, 243, 238]);
    vline(buf, 29, 31, [30, 70, 210]); // 2 px blue stroke
    const rgb = sampleInkColor(buf, W, H, 30, 30, 10);
    expect(rgb).toEqual([30, 70, 210]);
  });

  it('returns the area color when the circle lies entirely inside an ink blob', () => {
    const buf = frame([200, 40, 60]);
    expect(sampleInkColor(buf, W, H, 30, 30, 8)).toEqual([200, 40, 60]);
  });

  it('is robust to sensor noise and clips circles at the image edge', () => {
    const buf = frame([240, 240, 240]);
    vline(buf, 0, 4, [20, 20, 20]);
    for (let i = 0; i < buf.length; i += 4) for (let c = 0; c < 3; c++) buf[i + c] += ((i / 4) % 7) - 3;
    const rgb = sampleInkColor(buf, W, H, 0, 30, 9)!;
    for (const v of rgb) expect(Math.abs(v - 20)).toBeLessThanOrEqual(3);
    expect(sampleInkColor(buf, W, H, -50, -50, 5)).toBeNull();
  });

  it('formats hex', () => {
    expect(rgbToHex([30, 70, 210])).toBe('#1e46d2');
  });
});
