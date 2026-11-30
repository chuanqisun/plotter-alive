// Headless Line-us Drawing & Motion Engine (zero DOM dependencies).
// Decouples user trace sampling (unbounded queue, zero dropped points) from hardware execution
// (strict 1-in-flight worker loop so the ESP8266 lwIP TCP stack never congests on long traces).

import { PAPER_H_MM, PAPER_W_MM, machineToPaper, paperToMachine, unitsToMm } from './kinematics.ts';
import {
  formatG01Mm,
  formatG28,
  formatG31,
  formatG31Clear,
  formatG94,
  formatM114,
  formatM291,
  parseGCode,
  parsePositionReply,
} from './protocol.ts';
import type { WebSocketLineUsTransport } from './transport.ts';

export interface PaperPoint {
  x: number;
  y: number;
}

export interface TraceStep {
  x: number;
  y: number;
  down: boolean;
}

export interface PlottedSegment {
  x1: number;
  y1: number;
  x2: number;
  y2: number;
  down: boolean;
}

export type LevelCorner = 'TL' | 'TR' | 'BR' | 'BL';

const LEVEL_CORNERS: Record<LevelCorner, PaperPoint> = {
  TL: { x: 2, y: 2 },
  TR: { x: PAPER_W_MM - 2, y: 2 },
  BR: { x: PAPER_W_MM - 2, y: PAPER_H_MM - 2 },
  BL: { x: 2, y: PAPER_H_MM - 2 },
};

export class LineUsDrawingEngine {
  public transport: WebSocketLineUsTransport | null = null;
  public armPos: PaperPoint | null = null;
  public penDown = false;
  public paused = false;
  public running = false;
  public plottedCount = 0;

  public readonly queue: TraceStep[] = [];
  public readonly trail: PlottedSegment[] = [];

  private listeners = new Set<() => void>();

  onChange(cb: () => void): () => void {
    this.listeners.add(cb);
    return () => this.listeners.delete(cb);
  }

  private emit(): void {
    for (const cb of this.listeners) cb();
  }

  attach(transport: WebSocketLineUsTransport | null): void {
    this.transport = transport;
    this.emit();
    if (transport && !this.paused && this.queue.length > 0) {
      void this.drain();
    }
  }

  /** Travel pen-UP to stroke start, then lower pen-DOWN. */
  startStroke(pt: PaperPoint): void {
    this.queue.push({ x: pt.x, y: pt.y, down: false });
    this.queue.push({ x: pt.x, y: pt.y, down: true });
    this.emit();
    void this.drain();
  }

  /** Append a pen-DOWN vertex if at least `minStepMm` away from the last queued/current point. */
  extendStroke(pt: PaperPoint, minStepMm: number): void {
    const ref = this.queue.length > 0 ? this.queue[this.queue.length - 1] : this.armPos;
    if (ref && Math.hypot(pt.x - ref.x, pt.y - ref.y) < minStepMm) return;
    this.queue.push({ x: pt.x, y: pt.y, down: true });
    this.emit();
    void this.drain();
  }

  /** Finish stroke at `pt` (if provided) and lift pen-UP. */
  endStroke(pt: PaperPoint | null): void {
    const last = pt ?? (this.queue.length > 0 ? this.queue[this.queue.length - 1] : this.armPos);
    if (pt) this.queue.push({ x: pt.x, y: pt.y, down: true });
    if (last) this.queue.push({ x: last.x, y: last.y, down: false });
    this.emit();
    void this.drain();
  }

  /** Move to a paper point keeping the current pen state (pen-up unless `down`). */
  moveTo(pt: PaperPoint, down = false): void {
    this.queue.push({ x: pt.x, y: pt.y, down });
    this.emit();
    void this.drain();
  }

  /** Enqueue a list of G01/G28 commands (e.g. boundary trace) into the same decoupled queue. */
  enqueueGCode(commands: string[]): void {
    let cx = this.armPos ? paperToMachine(this.armPos.x, this.armPos.y).x : 50;
    let cy = this.armPos ? paperToMachine(this.armPos.x, this.armPos.y).y : 50;
    let cz = this.penDown ? 0 : 1000;

    for (const raw of commands) {
      const cmd = parseGCode(raw);
      if (cmd.code !== 'G01' && cmd.code !== 'G28') continue;
      cx = cmd.x !== undefined ? unitsToMm(cmd.x) : cx;
      cy = cmd.y !== undefined ? unitsToMm(cmd.y) : cy;
      cz = cmd.z !== undefined ? cmd.z : cz;
      const p = machineToPaper(cx, cy);
      this.queue.push({ x: p.x, y: p.y, down: cz < 500 });
    }
    this.emit();
    void this.drain();
  }

  setPaused(paused: boolean): void {
    this.paused = paused;
    this.emit();
    if (!paused) void this.drain();
  }

  clearQueue(): void {
    this.queue.length = 0;
    if (this.transport?.state === 'CONNECTED' && this.penDown && this.armPos) {
      this.queue.push({ x: this.armPos.x, y: this.armPos.y, down: false });
      if (!this.paused) void this.drain();
    }
    this.emit();
  }

  clearTrail(): void {
    this.trail.length = 0;
    this.plottedCount = 0;
    this.emit();
  }

  async home(): Promise<void> {
    if (!this.transport || this.transport.state !== 'CONNECTED') return;
    this.queue.length = 0;
    await this.transport.send(formatG28()).catch(() => {});
    this.armPos = machineToPaper(50, 50);
    this.penDown = false;
    this.emit();
  }

  /** Manually toggle pen height in-place using single-axis G01 Z0 / G01 Z1000. */
  async setPen(down: boolean): Promise<void> {
    if (!this.transport || this.transport.state !== 'CONNECTED') return;
    await this.transport.send(down ? 'G01 Z0' : 'G01 Z1000').catch(() => {});
    this.penDown = down;
    this.emit();
  }

  async applyMotionSettings(drawStep: number, disableGestures: boolean): Promise<void> {
    if (!this.transport || this.transport.state !== 'CONNECTED') return;
    const travelStep = drawStep >= 18 ? 30 : drawStep >= 6 ? 25 : 20;
    await this.transport.send(formatM291(!disableGestures)).catch(() => {});
    await this.transport.send(formatG94(drawStep, travelStep)).catch(() => {});
  }

  async syncPosition(): Promise<void> {
    if (!this.transport || this.transport.state !== 'CONNECTED') return;
    const rep = await this.transport.send(formatM114()).catch(() => null);
    if (!rep?.ok) return;
    const pos = parsePositionReply(rep.reply);
    if (!pos) return;
    this.armPos = machineToPaper(unitsToMm(pos.xUnits), unitsToMm(pos.yUnits));
    this.penDown = pos.z < 500;
    this.emit();
  }

  /** Move pen-UP to a paper corner, then lower to `zUnits` so user can check Z-level touch. */
  async moveToLevelCorner(corner: LevelCorner, zUnits: number): Promise<void> {
    if (!this.transport || this.transport.state !== 'CONNECTED') return;
    const pt = LEVEL_CORNERS[corner];
    const m = paperToMachine(pt.x, pt.y);
    const z = Math.max(0, Math.min(1000, Math.round(zUnits)));
    await this.transport.send(formatG01Mm(m.x, m.y, 1000)).catch(() => {});
    await this.transport.send(formatG01Mm(m.x, m.y, z)).catch(() => {});
    this.armPos = { ...pt };
    this.penDown = z < 500;
    this.emit();
  }

  /** Apply G31 Z-plane calibration (auto-normalizes so minimum corner is 0 to preserve Z travel). */
  async applyZLevel(tl: number, tr: number, br: number, bl: number): Promise<{ tl: number; tr: number; br: number; bl: number }> {
    const min = Math.min(tl, tr, br, bl);
    const norm = {
      tl: Math.round(tl - min),
      tr: Math.round(tr - min),
      br: Math.round(br - min),
      bl: Math.round(bl - min),
    };
    if (this.transport?.state === 'CONNECTED') {
      await this.transport.send(formatG31(norm.tl, norm.tr, norm.br, norm.bl)).catch(() => {});
    }
    return norm;
  }

  async clearZLevel(): Promise<void> {
    if (!this.transport || this.transport.state !== 'CONNECTED') return;
    await this.transport.send(formatG31Clear()).catch(() => {});
  }

  /** Strict 1-in-flight worker: waits for `ok` on every move so ESP8266 never congests. */
  async drain(): Promise<void> {
    if (this.running || this.paused) return;
    if (!this.transport || this.transport.state !== 'CONNECTED') return;
    this.running = true;
    this.emit();
    try {
      while (!this.paused && this.queue.length > 0 && this.transport && this.transport.state === 'CONNECTED') {
        const step = this.queue.shift()!;
        const prev = this.armPos;
        const prevDown = this.penDown;
        const m = paperToMachine(step.x, step.y);
        const z = step.down ? 0 : 1000;
        this.emit();

        await this.transport.send(formatG01Mm(m.x, m.y, z)).catch(() => {});

        this.armPos = { x: step.x, y: step.y };
        this.penDown = step.down;
        if (prev && Math.hypot(step.x - prev.x, step.y - prev.y) > 0.01) {
          this.trail.push({ x1: prev.x, y1: prev.y, x2: step.x, y2: step.y, down: step.down && prevDown });
        }
        this.plottedCount++;
        this.emit();
      }
    } finally {
      this.running = false;
      this.emit();
    }
  }
}
