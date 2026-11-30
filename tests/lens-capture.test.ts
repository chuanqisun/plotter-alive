import { describe, expect, it } from 'vitest';
import { PoseStabilizer, poseDistancePx, type Corners } from '../src/cv/index.ts';

const base: Corners = Array.from({ length: 24 }, (_, k) => [100 + (k % 6) * 30, 80 + Math.floor(k / 6) * 30]);
const jitter = (c: Corners, a: number, seed: number): Corners =>
  c.map(([x, y], k) => [x + a * Math.sin(seed * 7.1 + k), y + a * Math.cos(seed * 3.3 + k)]);

describe('PoseStabilizer', () => {
  it('returns the averaged pose only after N consecutive still detections', () => {
    const s = new PoseStabilizer(5, 0.3);
    for (let i = 0; i < 4; i++) expect(s.push(jitter(base, 0.1, i))).toBeNull();
    const avg = s.push(jitter(base, 0.1, 4))!;
    expect(avg).not.toBeNull();
    expect(poseDistancePx(avg, base)).toBeLessThan(0.1);
  });

  it('rejects a moving board and restarts after a missed detection', () => {
    const s = new PoseStabilizer(5, 0.3);
    for (let i = 0; i < 6; i++) expect(s.push(base.map(([x, y]) => [x + i * 0.5, y]))).toBeNull();
    s.reset();
    for (let i = 0; i < 4; i++) s.push(base);
    expect(s.push(null)).toBeNull();
    for (let i = 0; i < 4; i++) expect(s.push(base)).toBeNull();
    expect(s.push(base)).not.toBeNull();
  });
});
