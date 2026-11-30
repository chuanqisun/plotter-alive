// Stable chessboard pose capture for lens calibration: only accept a pose once the board has been still
// for several consecutive detections, and average them (removes sensor noise, camera auto-exposure
// settling and hand-held motion blur from the calibration input).

export type Corners = Array<[number, number]>;

export class PoseStabilizer {
  private history: Corners[] = [];

  /**
   * @param frames      consecutive detections required
   * @param maxSpreadPx every corner must stay within this distance of its mean across those detections
   */
  constructor(private readonly frames = 5, private readonly maxSpreadPx = 0.3) {}

  reset(): void {
    this.history = [];
  }

  /** Feed one detection (null = board not found). Returns the averaged corners once stable, else null. */
  push(corners: Corners | null): Corners | null {
    if (!corners) { this.history = []; return null; }
    if (this.history.length && this.history[0].length !== corners.length) this.history = [];
    this.history.push(corners);
    if (this.history.length > this.frames) this.history.shift();
    if (this.history.length < this.frames) return null;
    const mean: Corners = corners.map((_, k) => [
      this.history.reduce((s, c) => s + c[k][0], 0) / this.frames,
      this.history.reduce((s, c) => s + c[k][1], 0) / this.frames,
    ]);
    for (const c of this.history) {
      for (let k = 0; k < c.length; k++) {
        if (Math.hypot(c[k][0] - mean[k][0], c[k][1] - mean[k][1]) > this.maxSpreadPx) return null;
      }
    }
    return mean;
  }

  /** Progress towards a stable pose, 0..1 (for UI feedback). */
  get progress(): number {
    return this.history.length / this.frames;
  }
}

/** Mean corner displacement between two poses (px). Used to reject near-duplicate poses. */
export function poseDistancePx(a: Corners, b: Corners): number {
  let s = 0;
  for (let k = 0; k < a.length; k++) s += Math.hypot(a[k][0] - b[k][0], a[k][1] - b[k][1]);
  return s / a.length;
}
