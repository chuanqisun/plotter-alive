// Procedural Growth Engine (4 Evolution-Aware Organic Plotter Algorithms):
//   1. 'silk'     — Organic Silk Suture (Draped Catenary Gossamer & Living Bridges)
//   2. 'lichen'   — Differential Growth Lichen (Incremental Mitotic Coral Colonies)
//   3. 'contours' — Evolving Organic Contours (Localized Banded Agate & Geological Strata)
//   4. 'voronoi'  — Geodesic Organic Voronoi (Obstacle-Safe Cellular Region Growing)
//
// Designed for real-time interactive dialogue with Line-us + WAT SIMD128 CV:
// - Observes live CV obstacle grids (cv.grid / cv.distU16), waits for human strokes to settle,
//   and incrementally synthesizes organic growth strokes around newly arrived "crystal seeds".
// - Preserves permanent physical ink memory (earlier strokes are never erased or overdrawn).
// - Leaves generous white space distant from existing seeds to invite future human strokes.
// - Streams hardware-safe <= 2mm G01 chords with live SDF pen-lift protection.

import { PAPER_H_MM, PAPER_W_MM, formatG01Mm, paperToMachine } from '../robotics/index.ts';
import type { CVResult } from '../cv/index.ts';
import { sampleDistMm } from './kinetic-planner.ts';

export type GrowthAlgorithmId = 'silk' | 'lichen' | 'contours' | 'voronoi';

export interface GrowthAlgorithmMeta {
  id: GrowthAlgorithmId;
  label: string;
  shortDesc: string;
}

export const GROWTH_ALGORITHMS: GrowthAlgorithmMeta[] = [
  { id: 'silk', label: '1. ORGANIC SILK SUTURE', shortDesc: 'Draped catenary gossamer & living bridges' },
  { id: 'lichen', label: '2. DIFFERENTIAL LICHEN', shortDesc: 'Incremental mitotic coral colonies' },
  { id: 'contours', label: '3. EVOLVING CONTOURS', shortDesc: 'Localized banded agate & strata' },
  { id: 'voronoi', label: '4. GEODESIC VORONOI', shortDesc: 'Obstacle-safe organic cellular tiling' },
];

export interface GrowthStroke {
  pts: Array<[number, number]>; // paper mm
  algorithm: GrowthAlgorithmId;
}

export interface GrowthStats {
  algorithm: GrowthAlgorithmId;
  seedsCommitted: number;
  strokesQueued: number;
  strokesCompleted: number;
  penLifts: number;
  status: 'WAITING_FOR_SEEDS' | 'SETTLING_STROKE' | 'GROWING' | 'POISED';
}

interface SeedRegion {
  id: number;
  cx: number;
  cy: number;
  areaMm2: number;
  boundary: Array<{ x: number; y: number }>;
}

interface GrowthField {
  w: number;
  h: number;
  ppm: number;
  solid: Uint8Array;
  distMm: Float32Array;
  nx: Float32Array;
  ny: Float32Array;
  seeds: SeedRegion[];
  sampleDist: (xMm: number, yMm: number) => number;
  sampleNormal: (xMm: number, yMm: number) => [number, number];
}

interface LichenColony {
  pts: Array<[number, number]>;
  cx: number;
  cy: number;
  age: number;
  maxAge: number;
}

// Internal analysis resolution: 3 px/mm (180x270) — exact Euclidean SDF + smooth Marching Squares in ~10ms
const GW = 180;
const GH = 270;
const PPM = GW / PAPER_W_MM; // 3 px/mm

function mulberry32(seed: number): () => number {
  let a = seed >>> 0;
  return () => {
    a |= 0;
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

function organicNoise(x: number, y: number, seed = 0): number {
  return (
    0.52 * Math.sin(x * 0.13 + y * 0.08 + seed * 1.3) * Math.cos(y * 0.11 - x * 0.06 + seed) +
    0.31 * Math.sin(x * 0.24 - y * 0.19 + seed * 2.7) +
    0.17 * Math.cos(x * 0.37 + y * 0.31 - seed * 0.9)
  );
}

/** Exact O(n) Felzenszwalb-Huttenlocher 1D squared Euclidean distance transform. */
function edt1d(
  f: Float64Array,
  n: number,
  dOut: Float64Array,
  v: Int32Array,
  z: Float64Array,
): void {
  let k = 0;
  v[0] = 0;
  z[0] = -1e18;
  z[1] = 1e18;
  for (let q = 1; q < n; q++) {
    let s = 0;
    while (true) {
      const r = v[k];
      s = (f[q] + q * q - (f[r] + r * r)) / (2 * (q - r));
      if (s <= z[k]) k--;
      else break;
    }
    k++;
    v[k] = q;
    z[k] = s;
    z[k + 1] = 1e18;
  }
  k = 0;
  for (let q = 0; q < n; q++) {
    while (z[k + 1] < q) k++;
    const dx = q - v[k];
    dOut[q] = dx * dx + f[v[k]];
  }
}

function computeExactEdtMm(solid: Uint8Array): Float32Array {
  const n = GW * GH;
  const tmpD = new Float64Array(n);
  for (let i = 0; i < n; i++) tmpD[i] = solid[i] ? 0 : 1e12;

  const maxDim = Math.max(GW, GH);
  const fBuf = new Float64Array(maxDim);
  const dBuf = new Float64Array(maxDim);
  const vBuf = new Int32Array(maxDim);
  const zBuf = new Float64Array(maxDim + 1);

  for (let x = 0; x < GW; x++) {
    for (let y = 0; y < GH; y++) fBuf[y] = tmpD[y * GW + x];
    edt1d(fBuf, GH, dBuf, vBuf, zBuf);
    for (let y = 0; y < GH; y++) tmpD[y * GW + x] = dBuf[y];
  }
  const distMm = new Float32Array(n);
  for (let y = 0; y < GH; y++) {
    const row = y * GW;
    for (let x = 0; x < GW; x++) fBuf[x] = tmpD[row + x];
    edt1d(fBuf, GW, dBuf, vBuf, zBuf);
    for (let x = 0; x < GW; x++) {
      distMm[row + x] = dBuf[x] > 1e10 ? 99 : Math.sqrt(dBuf[x]) / PPM;
    }
  }
  return distMm;
}

/** Resamples live WASM CV obstacle grid (`cell === 1`) onto our 180x270 exact-Euclidean field. */
function buildGrowthFieldFromCV(cv: CVResult): GrowthField {
  const n = GW * GH;
  const solid = new Uint8Array(n);
  const sx = cv.width / GW;
  const sy = cv.height / GH;
  for (let y = 0; y < GH; y++) {
    const cy = Math.min(cv.height - 1, Math.floor((y + 0.5) * sy));
    const cRow = cy * cv.width;
    const gRow = y * GW;
    for (let x = 0; x < GW; x++) {
      const cx = Math.min(cv.width - 1, Math.floor((x + 0.5) * sx));
      if (cv.grid[cRow + cx] === 1) solid[gRow + x] = 1;
    }
  }

  const distMm = computeExactEdtMm(solid);
  const nx = new Float32Array(n);
  const ny = new Float32Array(n);
  for (let y = 1; y < GH - 1; y++) {
    for (let x = 1; x < GW - 1; x++) {
      const i = y * GW + x;
      const gx =
        distMm[i - GW + 1] - distMm[i - GW - 1] +
        2 * (distMm[i + 1] - distMm[i - 1]) +
        (distMm[i + GW + 1] - distMm[i + GW - 1]);
      const gy =
        distMm[i + GW - 1] - distMm[i - GW - 1] +
        2 * (distMm[i + GW] - distMm[i - GW]) +
        (distMm[i + GW + 1] - distMm[i - GW + 1]);
      const l = Math.hypot(gx, gy) || 1;
      nx[i] = gx / l;
      ny[i] = gy / l;
    }
  }

  // Extract connected crystal seed components (ignore tiny speckle < 2.2 mm^2)
  const label = new Int32Array(n);
  const seeds: SeedRegion[] = [];
  let nextId = 1;
  const stack: number[] = [];
  for (let i = 0; i < n; i++) {
    if (solid[i] && label[i] === 0) {
      const id = nextId++;
      label[i] = id;
      stack.push(i);
      let sumX = 0;
      let sumY = 0;
      let cnt = 0;
      const boundary: Array<{ x: number; y: number }> = [];
      while (stack.length > 0) {
        const cur = stack.pop()!;
        const cx = cur % GW;
        const cy = (cur / GW) | 0;
        sumX += cx;
        sumY += cy;
        cnt++;
        let isEdge = false;
        for (const nb of [cur - 1, cur + 1, cur - GW, cur + GW]) {
          if (nb < 0 || nb >= n || Math.abs((nb % GW) - cx) > 1) {
            isEdge = true;
            continue;
          }
          if (!solid[nb]) isEdge = true;
          else if (label[nb] === 0) {
            label[nb] = id;
            stack.push(nb);
          }
        }
        if (isEdge) boundary.push({ x: cx / PPM, y: cy / PPM });
      }
      const areaMm2 = cnt / (PPM * PPM);
      if (areaMm2 >= 2.2) {
        seeds.push({
          id,
          cx: sumX / cnt / PPM,
          cy: sumY / cnt / PPM,
          areaMm2,
          boundary,
        });
      }
    }
  }

  const sampleDist = (xMm: number, yMm: number): number => {
    const fx = Math.max(0, Math.min(GW - 1.001, xMm * PPM));
    const fy = Math.max(0, Math.min(GH - 1.001, yMm * PPM));
    const x0 = fx | 0;
    const y0 = fy | 0;
    const tx = fx - x0;
    const ty = fy - y0;
    const i = y0 * GW + x0;
    return (
      (distMm[i] + (distMm[i + 1] - distMm[i]) * tx) * (1 - ty) +
      (distMm[i + GW] + (distMm[i + GW + 1] - distMm[i + GW]) * tx) * ty
    );
  };

  const sampleNormal = (xMm: number, yMm: number): [number, number] => {
    const fx = Math.max(1, Math.min(GW - 2.001, xMm * PPM));
    const fy = Math.max(1, Math.min(GH - 2.001, yMm * PPM));
    const x0 = fx | 0;
    const y0 = fy | 0;
    const tx = fx - x0;
    const ty = fy - y0;
    const i = y0 * GW + x0;
    const vx =
      (nx[i] + (nx[i + 1] - nx[i]) * tx) * (1 - ty) +
      (nx[i + GW] + (nx[i + GW + 1] - nx[i + GW]) * tx) * ty;
    const vy =
      (ny[i] + (ny[i + 1] - ny[i]) * tx) * (1 - ty) +
      (ny[i + GW] + (ny[i + GW + 1] - ny[i + GW]) * tx) * ty;
    const l = Math.hypot(vx, vy) || 1;
    return [vx / l, vy / l];
  };

  return { w: GW, h: GH, ppm: PPM, solid, distMm, nx, ny, seeds, sampleDist, sampleNormal };
}

function extractScalarContours(
  scalar: Float32Array,
  isoVal: number,
  padPx = 6,
  closedOnly = false,
): Array<{ pts: Array<[number, number]>; closed: boolean }> {
  const segs: Array<[[number, number], [number, number]]> = [];
  const interp = (v1: number, v2: number) => {
    const d = v2 - v1;
    return Math.abs(d) < 1e-6 ? 0.5 : Math.max(0, Math.min(1, (isoVal - v1) / d));
  };
  const xMin = padPx;
  const xMax = GW - 1 - padPx;
  const yMin = padPx;
  const yMax = GH - 1 - padPx;

  for (let y = yMin; y < yMax; y++) {
    for (let x = xMin; x < xMax; x++) {
      const v0 = scalar[y * GW + x];
      const v1 = scalar[y * GW + x + 1];
      const v2 = scalar[(y + 1) * GW + x + 1];
      const v3 = scalar[(y + 1) * GW + x];
      const idx =
        (v0 >= isoVal ? 1 : 0) |
        (v1 >= isoVal ? 2 : 0) |
        (v2 >= isoVal ? 4 : 0) |
        (v3 >= isoVal ? 8 : 0);
      if (idx === 0 || idx === 15) continue;
      const pts: Array<[number, number]> = [];
      if ((v0 >= isoVal) !== (v1 >= isoVal)) pts.push([(x + interp(v0, v1)) / PPM, y / PPM]);
      if ((v1 >= isoVal) !== (v2 >= isoVal)) pts.push([(x + 1) / PPM, (y + interp(v1, v2)) / PPM]);
      if ((v2 >= isoVal) !== (v3 >= isoVal)) pts.push([(x + 1 - interp(v2, v3)) / PPM, (y + 1) / PPM]);
      if ((v3 >= isoVal) !== (v0 >= isoVal)) pts.push([x / PPM, (y + 1 - interp(v3, v0)) / PPM]);
      if (pts.length >= 2) segs.push([pts[0], pts[1]]);
      if (pts.length === 4) segs.push([pts[2], pts[3]]);
    }
  }

  const buckets = new Map<string, number[]>();
  const put = (x: number, y: number, idx: number) => {
    const k = `${Math.floor(x * 4)},${Math.floor(y * 4)}`;
    let arr = buckets.get(k);
    if (!arr) {
      arr = [];
      buckets.set(k, arr);
    }
    arr.push(idx);
  };
  segs.forEach((s, idx) => {
    put(s[0][0], s[0][1], idx);
    put(s[1][0], s[1][1], idx);
  });

  const findNext = (pt: [number, number], used: Uint8Array) => {
    const bx = Math.floor(pt[0] * 4);
    const by = Math.floor(pt[1] * 4);
    let bestIdx = -1;
    let bestEnd = -1;
    let bestD = 0.06;
    for (let dy = -1; dy <= 1; dy++) {
      for (let dx = -1; dx <= 1; dx++) {
        const arr = buckets.get(`${bx + dx},${by + dy}`);
        if (!arr) continue;
        for (let k = 0; k < arr.length; k++) {
          const idx = arr[k];
          if (used[idx]) continue;
          const [a, b] = segs[idx];
          const da = Math.hypot(a[0] - pt[0], a[1] - pt[1]);
          if (da < bestD) {
            bestD = da;
            bestIdx = idx;
            bestEnd = 1;
          }
          const db = Math.hypot(b[0] - pt[0], b[1] - pt[1]);
          if (db < bestD) {
            bestD = db;
            bestIdx = idx;
            bestEnd = 0;
          }
        }
      }
    }
    return { idx: bestIdx, nextEnd: bestEnd };
  };

  const used = new Uint8Array(segs.length);
  const chains: Array<{ pts: Array<[number, number]>; closed: boolean }> = [];
  for (let i = 0; i < segs.length; i++) {
    if (used[i]) continue;
    used[i] = 1;
    const chain: Array<[number, number]> = [segs[i][0], segs[i][1]];
    while (true) {
      const res = findNext(chain[chain.length - 1], used);
      if (res.idx < 0) break;
      used[res.idx] = 1;
      chain.push(segs[res.idx][res.nextEnd]);
    }
    const headExt: Array<[number, number]> = [];
    let headPt = chain[0];
    while (true) {
      const res = findNext(headPt, used);
      if (res.idx < 0) break;
      used[res.idx] = 1;
      headPt = segs[res.idx][res.nextEnd];
      headExt.push(headPt);
    }
    const full = headExt.length ? [...headExt.reverse(), ...chain] : chain;
    if (full.length < 8) continue;

    const isClosed = Math.hypot(full[0][0] - full[full.length - 1][0], full[0][1] - full[full.length - 1][1]) < 0.45;
    if (closedOnly && !isClosed) continue;
    if (isClosed) {
      full.pop();
      let area2 = 0;
      for (let k = 0; k < full.length; k++) {
        const p = full[k];
        const q = full[(k + 1) % full.length];
        area2 += p[0] * q[1] - q[0] * p[1];
      }
      if (area2 < 0) full.reverse();
    }
    chains.push({ pts: full, closed: isClosed });
  }
  return chains;
}

function resamplePolyline(
  pts: Array<[number, number]>,
  spacingMm: number,
  closed = false,
): Array<[number, number]> {
  const out: Array<[number, number]> = [[pts[0][0], pts[0][1]]];
  let acc = 0;
  const len = closed ? pts.length : pts.length - 1;
  for (let i = 0; i < len; i++) {
    const a = pts[i];
    const b = pts[(i + 1) % pts.length];
    const d = Math.hypot(b[0] - a[0], b[1] - a[1]);
    if (acc + d >= spacingMm) {
      const t = (spacingMm - acc) / (d || 1);
      out.push([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]);
      acc = 0;
    } else {
      acc += d;
    }
  }
  if (!closed && pts.length > 1) out.push([pts[pts.length - 1][0], pts[pts.length - 1][1]]);
  return out;
}

function smoothPolyline(
  pts: Array<[number, number]>,
  closed = false,
  passes = 2,
): Array<[number, number]> {
  let cur = pts;
  for (let p = 0; p < passes; p++) {
    const n = cur.length;
    if (n < 4) return cur;
    const next: Array<[number, number]> = new Array(n);
    for (let i = 0; i < n; i++) {
      if (!closed && (i === 0 || i === n - 1)) {
        next[i] = cur[i];
        continue;
      }
      const a = cur[(i - 1 + n) % n];
      const b = cur[i];
      const c = cur[(i + 1) % n];
      next[i] = [a[0] * 0.25 + b[0] * 0.5 + c[0] * 0.25, a[1] * 0.25 + b[1] * 0.5 + c[1] * 0.25];
    }
    cur = next;
  }
  return cur;
}

function rasterizeStrokeToMask(mask: Uint8Array, pts: Array<[number, number]>, radiusPx = 2): void {
  for (let i = 1; i < pts.length; i++) {
    const a = pts[i - 1];
    const b = pts[i];
    const steps = Math.max(1, Math.ceil(Math.hypot(b[0] - a[0], b[1] - a[1]) * PPM * 1.4));
    for (let s = 0; s <= steps; s++) {
      const t = s / steps;
      const cx = Math.round((a[0] + (b[0] - a[0]) * t) * PPM);
      const cy = Math.round((a[1] + (b[1] - a[1]) * t) * PPM);
      for (let dy = -radiusPx; dy <= radiusPx; dy++) {
        for (let dx = -radiusPx; dx <= radiusPx; dx++) {
          const x = cx + dx;
          const y = cy + dy;
          if (x >= 0 && x < GW && y >= 0 && y < GH) mask[y * GW + x] = 1;
        }
      }
    }
  }
}

interface HeapNode {
  cost: number;
  idx: number;
  id: number;
  budget: number;
}

class MinHeap {
  private items: HeapNode[] = [];
  get length(): number {
    return this.items.length;
  }
  push(cost: number, idx: number, id: number, budget: number): void {
    const a = this.items;
    a.push({ cost, idx, id, budget });
    let i = a.length - 1;
    while (i > 0) {
      const p = (i - 1) >> 1;
      if (a[p].cost <= a[i].cost) break;
      [a[p], a[i]] = [a[i], a[p]];
      i = p;
    }
  }
  pop(): HeapNode | null {
    const a = this.items;
    if (!a.length) return null;
    const top = a[0];
    const last = a.pop()!;
    if (a.length) {
      a[0] = last;
      let i = 0;
      const len = a.length;
      while (true) {
        const l = i * 2 + 1;
        const r = l + 1;
        let smallest = i;
        if (l < len && a[l].cost < a[smallest].cost) smallest = l;
        if (r < len && a[r].cost < a[smallest].cost) smallest = r;
        if (smallest === i) break;
        [a[i], a[smallest]] = [a[smallest], a[i]];
        i = smallest;
      }
    }
    return top;
  }
}

const VORONOI_DIRS: ReadonlyArray<[number, number, number]> = [
  [-1, 0, 1.0], [1, 0, 1.0], [0, -1, 1.0], [0, 1, 1.0],
  [-1, -1, 1.414], [1, -1, 1.414], [-1, 1, 1.414], [1, 1, 1.414],
];

/**
 * Stateful, real-time incremental Procedural Growth engine supporting all 4 curated organic
 * drawing algorithms under a single unified CV -> Line-us G01 streaming pipeline.
 */
export class ProceduralGrowthEngine {
  public algorithm: GrowthAlgorithmId;
  private rng = mulberry32(2026);
  private stageCounter = 0;

  // Permanent physical memory across sequential crystal-seed arrivals
  private knownSeeds: Array<{ cx: number; cy: number }> = [];
  private lichenColonies: LichenColony[] = [];
  private contourInkMask = new Uint8Array(GW * GH);
  private voronoiOwner = new Int32Array(GW * GH);
  private voronoiSites: Array<{ x: number; y: number; r: number }> = [];
  private nextVoronoiCellId = 1;

  // Seed arrival settle debounce (waits until user finishes drawing a stroke)
  private lastPixelCount = 0;
  private lastCountChangeMs = -1e9;
  private pendingSettle = false;

  // Streaming stroke -> G01 command queue
  private strokeQueue: GrowthStroke[] = [];
  private activeStroke: Array<[number, number]> | null = null;
  private activeStrokeIdx = 0;
  private penDown = false;
  private penX = 30;
  private penY = 45;
  private strokesCompleted = 0;
  private penLifts = 0;

  constructor(algorithm: GrowthAlgorithmId = 'silk') {
    this.algorithm = algorithm;
  }

  setAlgorithm(algorithm: GrowthAlgorithmId): void {
    this.algorithm = algorithm;
  }

  reset(algorithm?: GrowthAlgorithmId): void {
    if (algorithm) this.algorithm = algorithm;
    this.rng = mulberry32(2026);
    this.stageCounter = 0;
    this.knownSeeds = [];
    this.lichenColonies = [];
    this.contourInkMask.fill(0);
    this.voronoiOwner.fill(0);
    this.voronoiSites = [];
    this.nextVoronoiCellId = 1;
    this.lastPixelCount = 0;
    this.lastCountChangeMs = -1e9;
    this.pendingSettle = false;
    this.strokeQueue = [];
    this.activeStroke = null;
    this.activeStrokeIdx = 0;
    this.penDown = false;
    this.strokesCompleted = 0;
    this.penLifts = 0;
  }

  /** Clears only plotter growth state while allowing existing hand-drawn crystal seeds to re-grow cleanly. */
  clearGrowthOnly(): void {
    this.reset(this.algorithm);
  }

  getStats(): GrowthStats {
    const queued = this.strokeQueue.length + (this.activeStroke ? 1 : 0);
    let status: GrowthStats['status'] = 'WAITING_FOR_SEEDS';
    if (this.pendingSettle) status = 'SETTLING_STROKE';
    else if (queued > 0) status = 'GROWING';
    else if (this.knownSeeds.length > 0) status = 'POISED';

    return {
      algorithm: this.algorithm,
      seedsCommitted: this.knownSeeds.length,
      strokesQueued: queued,
      strokesCompleted: this.strokesCompleted,
      penLifts: this.penLifts,
      status,
    };
  }

  /**
   * Observes the live WASM CV result, debounces active human drawing, and incrementally
   * triggers organic growth whenever a new crystal seed settles on the paper.
   */
  observeCV(cv: CVResult, nowMs: number, settleMs = 380): boolean {
    let pxCount = 0;
    for (let i = 0; i < cv.grid.length; i++) {
      if (cv.grid[i] === 1) pxCount++;
    }

    if (pxCount < 20) {
      this.lastPixelCount = pxCount;
      this.pendingSettle = false;
      return false;
    }

    if (Math.abs(pxCount - this.lastPixelCount) > 18) {
      this.lastPixelCount = pxCount;
      this.lastCountChangeMs = nowMs;
      this.pendingSettle = true;
      return false;
    }

    if (this.pendingSettle && nowMs - this.lastCountChangeMs < settleMs) {
      return false;
    }

    // Check whether a new crystal seed has appeared (or first seed on sheet)
    const field = buildGrowthFieldFromCV(cv);
    const newSeeds = field.seeds.filter(
      (s) => !this.knownSeeds.some((ks) => Math.hypot(ks.cx - s.cx, ks.cy - s.cy) < 4.5),
    );

    this.pendingSettle = false;
    if (newSeeds.length === 0) return false;

    this.growForNewSeeds(field, newSeeds);
    return true;
  }

  /** Forces an immediate growth wave on the current CV state (useful for tests or manual pulse button). */
  triggerGrowthWave(cv: CVResult): number {
    const field = buildGrowthFieldFromCV(cv);
    if (field.seeds.length === 0) return 0;

    const newSeeds = field.seeds.filter(
      (s) => !this.knownSeeds.some((ks) => Math.hypot(ks.cx - s.cx, ks.cy - s.cy) < 4.5),
    );
    const before = this.strokeQueue.length;
    if (newSeeds.length > 0) {
      this.growForNewSeeds(field, newSeeds);
    } else {
      // Pulse one additional organic wave around existing seeds
      this.pulseExistingGrowth(field);
    }
    return this.strokeQueue.length - before;
  }

  /**
   * Emits the next hardware-safe Line-us G01 command(s) for the queued organic growth strokes,
   * subdividing to <= 2.0 mm chords and lifting the pen cleanly if a new obstacle blocks the path.
   */
  popNextCommands(cv: CVResult, maxChordMm = 2.0): string[] {
    if (!this.activeStroke) {
      if (this.strokeQueue.length === 0) {
        if (this.penDown) {
          this.penDown = false;
          this.penLifts++;
          const mp = paperToMachine(this.penX, this.penY);
          return [formatG01Mm(mp.x, mp.y, 1000)];
        }
        return [];
      }

      // Greedy nearest-neighbor stroke selection (within next 32 queued strokes) to minimize air travel
      const searchLimit = Math.min(this.strokeQueue.length, 32);
      let bestIdx = 0;
      let bestDist2 = Infinity;
      let reverseBest = false;
      for (let i = 0; i < searchLimit; i++) {
        const pts = this.strokeQueue[i].pts;
        const p0 = pts[0];
        const p1 = pts[pts.length - 1];
        const d0 = (p0[0] - this.penX) ** 2 + (p0[1] - this.penY) ** 2;
        if (d0 < bestDist2) {
          bestDist2 = d0;
          bestIdx = i;
          reverseBest = false;
        }
        const d1 = (p1[0] - this.penX) ** 2 + (p1[1] - this.penY) ** 2;
        if (d1 < bestDist2) {
          bestDist2 = d1;
          bestIdx = i;
          reverseBest = true;
        }
      }
      const next = this.strokeQueue.splice(bestIdx, 1)[0];
      const orderedPts = reverseBest ? [...next.pts].reverse() : next.pts;

      this.activeStroke = this.subdivideStroke(orderedPts, maxChordMm);
      this.activeStrokeIdx = 0;

      // Lift pen -> travel to start of new organic stroke -> drop pen
      const [sx, sy] = this.activeStroke[0];
      const cmds: string[] = [];
      if (this.penDown) {
        const curMp = paperToMachine(this.penX, this.penY);
        cmds.push(formatG01Mm(curMp.x, curMp.y, 1000));
        this.penDown = false;
        this.penLifts++;
      }
      const dstMp = paperToMachine(sx, sy);
      cmds.push(formatG01Mm(dstMp.x, dstMp.y, 1000));
      this.penX = sx;
      this.penY = sy;
      if (sampleDistMm(cv, sx, sy) >= 0.4) {
        cmds.push(formatG01Mm(dstMp.x, dstMp.y, 0));
        this.penDown = true;
      }
      this.activeStrokeIdx = 1;
      return cmds;
    }

    if (this.activeStrokeIdx >= this.activeStroke.length) {
      this.activeStroke = null;
      this.strokesCompleted++;
      return this.popNextCommands(cv, maxChordMm);
    }

    const [nx, ny] = this.activeStroke[this.activeStrokeIdx++];
    const clearNext = sampleDistMm(cv, nx, ny);
    const mp = paperToMachine(nx, ny);

    // Live safety guard: if a newly drawn human crystal seed intersects the upcoming chord, lift pen over it!
    if (clearNext < 0.4) {
      const cmds: string[] = [];
      if (this.penDown) {
        const curMp = paperToMachine(this.penX, this.penY);
        cmds.push(formatG01Mm(curMp.x, curMp.y, 1000));
        this.penDown = false;
        this.penLifts++;
      }
      cmds.push(formatG01Mm(mp.x, mp.y, 1000));
      this.penX = nx;
      this.penY = ny;
      return cmds;
    }

    const cmds: string[] = [];
    if (!this.penDown) {
      const curMp = paperToMachine(this.penX, this.penY);
      cmds.push(formatG01Mm(curMp.x, curMp.y, 0));
      this.penDown = true;
    }
    cmds.push(formatG01Mm(mp.x, mp.y, 0));
    this.penX = nx;
    this.penY = ny;
    return cmds;
  }

  private subdivideStroke(pts: Array<[number, number]>, maxChordMm: number): Array<[number, number]> {
    const out: Array<[number, number]> = [pts[0]];
    let last = pts[0];
    for (let i = 1; i < pts.length; i++) {
      const b = pts[i];
      const d = Math.hypot(b[0] - last[0], b[1] - last[1]);
      const isLast = i === pts.length - 1;
      if (!isLast && d < 0.35) continue;
      if (d < 0.08) continue;
      const segs = Math.max(1, Math.ceil(d / maxChordMm));
      for (let s = 1; s <= segs; s++) {
        const t = s / segs;
        out.push([
          Math.max(1.6, Math.min(PAPER_W_MM - 1.6, last[0] + (b[0] - last[0]) * t)),
          Math.max(1.6, Math.min(PAPER_H_MM - 1.6, last[1] + (b[1] - last[1]) * t)),
        ]);
      }
      last = b;
    }
    return out;
  }

  private enqueueStroke(pts: Array<[number, number]>): void {
    if (pts.length < 2) return;
    this.strokeQueue.push({ pts, algorithm: this.algorithm });
    rasterizeStrokeToMask(this.contourInkMask, pts, 2);
  }

  private growForNewSeeds(field: GrowthField, newSeeds: SeedRegion[]): void {
    const st = this.stageCounter++;
    if (this.algorithm === 'silk') {
      this.growSilkSuture(field, newSeeds, st);
    } else if (this.algorithm === 'lichen') {
      this.growLichen(field, newSeeds, 16);
    } else if (this.algorithm === 'contours') {
      this.growOrganicContours(field, newSeeds, st, false);
    } else {
      this.growGeodesicVoronoi(field, newSeeds);
    }
    for (const ns of newSeeds) {
      if (!this.knownSeeds.some((ks) => Math.hypot(ks.cx - ns.cx, ks.cy - ns.cy) < 4.5)) {
        this.knownSeeds.push({ cx: ns.cx, cy: ns.cy });
      }
    }
  }

  private pulseExistingGrowth(field: GrowthField): void {
    const st = this.stageCounter++;
    if (this.algorithm === 'lichen') {
      this.growLichen(field, [], 12);
    } else if (this.algorithm === 'contours') {
      this.growOrganicContours(field, [], st, true);
    } else if (this.algorithm === 'voronoi') {
      this.growGeodesicVoronoi(field, field.seeds, true);
    } else if (this.algorithm === 'silk' && field.seeds.length >= 2) {
      // Weave a delicate secondary gossamer bridge between two seeds
      const s = field.seeds[st % field.seeds.length];
      this.growSilkSuture(field, [s], st);
    }
  }

  // =========================================================================
  // ALGORITHM 1: ORGANIC SILK SUTURE (Draped Catenary Gossamer & Bridges)
  // =========================================================================
  private growSilkSuture(field: GrowthField, newSeeds: SeedRegion[], st: number): void {
    const cubicPt = (
      p0: [number, number],
      p1: [number, number],
      p2: [number, number],
      p3: [number, number],
      t: number,
    ): [number, number] => {
      const mt = 1 - t;
      const mt2 = mt * mt;
      const t2 = t * t;
      return [
        mt2 * mt * p0[0] + 3 * mt2 * t * p1[0] + 3 * mt * t2 * p2[0] + t2 * t * p3[0],
        mt2 * mt * p0[1] + 3 * mt2 * t * p1[1] + 3 * mt * t2 * p2[1] + t2 * t * p3[1],
      ];
    };
    const sampleCubic = (
      p0: [number, number],
      p1: [number, number],
      p2: [number, number],
      p3: [number, number],
      n = 18,
    ): Array<[number, number]> => {
      const pts: Array<[number, number]> = [];
      for (let k = 0; k <= n; k++) pts.push(cubicPt(p0, p1, p2, p3, k / n));
      return pts;
    };

    const getSeedAnchors = (seedObj: SeedRegion, count = 16) => {
      const b = seedObj.boundary;
      if (!b.length) return [];
      const ordered = [...b].sort(
        (u, v) => Math.atan2(u.y - seedObj.cy, u.x - seedObj.cx) - Math.atan2(v.y - seedObj.cy, v.x - seedObj.cx),
      );
      const out: Array<{ x: number; y: number; nx: number; ny: number }> = [];
      for (let k = 0; k < count; k++) {
        const bp = ordered[Math.floor((k / count) * ordered.length)];
        const [unx, uny] = field.sampleNormal(bp.x, bp.y);
        out.push({ x: bp.x + unx * 0.6, y: bp.y + uny * 0.6, nx: unx, ny: uny });
      }
      return out;
    };

    const interiorClear = (pts: Array<[number, number]>, minClear = 0.3): boolean => {
      for (let k = 2; k < pts.length - 2; k++) {
        if (field.sampleDist(pts[k][0], pts[k][1]) < minClear) return false;
      }
      return true;
    };

    const nudgeClear = (pt: [number, number]): [number, number] => {
      let x = pt[0];
      let y = pt[1];
      for (let it = 0; it < 6; it++) {
        if (field.sampleDist(x, y) >= 1.5) break;
        const [snx, sny] = field.sampleNormal(x, y);
        x += snx * 1.1;
        y += sny * 1.1;
      }
      return [Math.max(2.5, Math.min(PAPER_W_MM - 2.5, x)), Math.max(2.5, Math.min(PAPER_H_MM - 2.5, y))];
    };

    const existingPool = [...this.knownSeeds];

    for (const ns of newSeeds) {
      const myAnchors = getSeedAnchors(ns, 16);

      // 1. Delicate organic silk cuffs budding off the new crystal seed
      for (let k = 0; k < 4; k++) {
        const a = myAnchors[(k * 4) % myAnchors.length];
        const b = myAnchors[(k * 4 + 3) % myAnchors.length];
        if (!a || !b || Math.hypot(b.x - a.x, b.y - a.y) < 1.5) continue;
        const arch = 2.6 + this.rng() * 2.4;
        const c1: [number, number] = [a.x + a.nx * arch - a.ny * 1.1, a.y + a.ny * arch + a.nx * 1.1];
        const c2: [number, number] = [b.x + b.nx * arch + b.ny * 1.1, b.y + b.ny * arch - b.nx * 1.1];
        const pts = sampleCubic([a.x, a.y], c1, c2, [b.x, b.y], 14);
        if (interiorClear(pts, 0.35)) this.enqueueStroke(pts);
      }

      // 2. Draped catenary hammocks to up to 3 nearest existing crystal seeds
      const targets = existingPool
        .map((ks) => ({ ks, d: Math.hypot(ks.cx - ns.cx, ks.cy - ns.cy) }))
        .filter((t) => t.d > 3.5 && t.d < 46)
        .sort((u, v) => u.d - v.d)
        .slice(0, 3);

      for (const { ks, d } of targets) {
        const targetObj = field.seeds.find((s) => Math.hypot(s.cx - ks.cx, s.cy - ks.cy) < 5.0);
        if (!targetObj) continue;
        const tAnchors = getSeedAnchors(targetObj, 16);
        const ux = (ks.cx - ns.cx) / (d || 1);
        const uy = (ks.cy - ns.cy) / (d || 1);
        const px = -uy;
        const py = ux;

        const topFlanks = (arr: typeof myAnchors, dirX: number, dirY: number, flankSign: number) =>
          [...arr]
            .sort(
              (a, b) =>
                (b.nx * dirX + b.ny * dirY) * 0.65 + (b.nx * px + b.ny * py) * flankSign * 0.85 -
                ((a.nx * dirX + a.ny * dirY) * 0.65 + (a.nx * px + a.ny * py) * flankSign * 0.85),
            )
            .slice(0, 4);

        const waistPull = Math.min(5.2, d * 0.17);
        const makeDrapedEdge = (
          pStart: { x: number; y: number; nx: number; ny: number },
          pEnd: { x: number; y: number; nx: number; ny: number },
          sign: number,
        ) => {
          const p0: [number, number] = [pStart.x + pStart.nx * 0.35, pStart.y + pStart.ny * 0.35];
          const p3: [number, number] = [pEnd.x + pEnd.nx * 0.35, pEnd.y + pEnd.ny * 0.35];
          const drift = organicNoise((p0[0] + p3[0]) * 0.5, (p0[1] + p3[1]) * 0.5, st + sign) * 1.25;
          const c1 = nudgeClear([
            p0[0] * 0.68 + p3[0] * 0.32 - px * sign * waistPull + px * drift,
            p0[1] * 0.68 + p3[1] * 0.32 - py * sign * waistPull + py * drift,
          ]);
          const c2 = nudgeClear([
            p0[0] * 0.32 + p3[0] * 0.68 - px * sign * waistPull - px * drift * 0.5,
            p0[1] * 0.32 + p3[1] * 0.68 - py * sign * waistPull - py * drift * 0.5,
          ]);
          return { p0, p1: c1, p2: c2, p3 };
        };

        const findBestClearEdge = (sign: number) => {
          const cA = topFlanks(myAnchors, ux, uy, sign);
          const cB = topFlanks(tAnchors, -ux, -uy, sign);
          for (const a of cA) {
            for (const b of cB) {
              const edge = makeDrapedEdge(a, b, sign);
              const pts = sampleCubic(edge.p0, edge.p1, edge.p2, edge.p3, 18);
              if (interiorClear(pts, 0.3)) return { edge, pts };
            }
          }
          return null;
        };

        const resTop = findBestClearEdge(1);
        const resBot = findBestClearEdge(-1);
        if (resTop) this.enqueueStroke(resTop.pts);
        if (resBot) this.enqueueStroke(resBot.pts);

        if (resTop && resBot) {
          const eT = resTop.edge;
          const eB = resBot.edge;
          const ribs = Math.max(6, Math.min(11, Math.round(d / 2.5)));
          for (const frac of [0.26, 0.5, 0.74]) {
            const spine: Array<[number, number]> = [];
            for (let s = 0; s <= 16; s++) {
              const t = s / 16;
              const qT = cubicPt(eT.p0, eT.p1, eT.p2, eT.p3, t);
              const qB = cubicPt(eB.p0, eB.p1, eB.p2, eB.p3, t);
              const wave = Math.sin(t * Math.PI) * organicNoise(qT[0], qB[1], frac * 10) * 0.55;
              spine.push([
                qT[0] * (1 - frac) + qB[0] * frac + px * wave,
                qT[1] * (1 - frac) + qB[1] * frac + py * wave,
              ]);
            }
            if (interiorClear(spine, 0.35)) this.enqueueStroke(spine);
          }
          for (let r = 1; r <= ribs; r++) {
            const t = (r / (ribs + 1)) * 0.86 + 0.07;
            const qT = cubicPt(eT.p0, eT.p1, eT.p2, eT.p3, t);
            const qB = cubicPt(eB.p0, eB.p1, eB.p2, eB.p3, t);
            const span = Math.hypot(qB[0] - qT[0], qB[1] - qT[1]);
            if (span < 1.2) continue;
            const bowAmt = Math.min(2.5, span * 0.28) * (t < 0.5 ? -1 : 1);
            const mx = (qT[0] + qB[0]) * 0.5 + ux * bowAmt;
            const my = (qT[1] + qB[1]) * 0.5 + uy * bowAmt;
            const rung: Array<[number, number]> = [];
            for (let k = 0; k <= 10; k++) {
              const u = k / 10;
              const mu = 1 - u;
              rung.push([
                mu * mu * qT[0] + 2 * mu * u * mx + u * u * qB[0],
                mu * mu * qT[1] + 2 * mu * u * my + u * u * qB[1],
              ]);
            }
            if (interiorClear(rung, 0.35)) this.enqueueStroke(rung);
          }
        }
      }

      existingPool.push({ cx: ns.cx, cy: ns.cy });
    }
  }

  // =========================================================================
  // ALGORITHM 2: INCREMENTAL DIFFERENTIAL GROWTH LICHEN (Mitotic Coral)
  // =========================================================================
  private growLichen(field: GrowthField, newSeeds: SeedRegion[], stepsToRun: number): void {
    if (newSeeds.length > 0) {
      const loops = extractScalarContours(field.distMm, 1.15, 6, true);
      for (const l of loops) {
        let cx = 0;
        let cy = 0;
        for (const p of l.pts) {
          cx += p[0];
          cy += p[1];
        }
        cx /= l.pts.length;
        cy /= l.pts.length;
        const already = this.lichenColonies.some((c) => Math.hypot(c.cx - cx, c.cy - cy) < 5.0);
        if (!already) {
          const res = resamplePolyline(l.pts, 1.15, true);
          if (res.length >= 8) {
            this.lichenColonies.push({ pts: res, cx, cy, age: 0, maxAge: 28 });
            this.enqueueStroke([...res, res[0]]);
          }
        }
      }
    }

    for (let s = 0; s < stepsToRun; s++) {
      const allNodes: Array<{ ci: number; ni: number; x: number; y: number }> = [];
      for (let ci = 0; ci < this.lichenColonies.length; ci++) {
        for (let ni = 0; ni < this.lichenColonies[ci].pts.length; ni++) {
          const pt = this.lichenColonies[ci].pts[ni];
          allNodes.push({ ci, ni, x: pt[0], y: pt[1] });
        }
      }

      for (let ci = 0; ci < this.lichenColonies.length; ci++) {
        const col = this.lichenColonies[ci];
        if (col.age >= col.maxAge) continue;
        col.age++;
        const pts = col.pts;
        const m = pts.length;
        const next: Array<[number, number]> = new Array(m);

        for (let i = 0; i < m; i++) {
          const prev = pts[(i - 1 + m) % m];
          const cur = pts[i];
          const nxt = pts[(i + 1) % m];

          let fx = ((prev[0] + nxt[0]) * 0.5 - cur[0]) * 0.36;
          let fy = ((prev[1] + nxt[1]) * 0.5 - cur[1]) * 0.36;

          const tx = nxt[0] - prev[0];
          const ty = nxt[1] - prev[1];
          const tl = Math.hypot(tx, ty) || 1;
          const onx = ty / tl;
          const ony = -tx / tl;

          const wave =
            0.23 +
            0.13 * Math.sin(cur[0] * 0.48 + cur[1] * 0.35 + ci * 1.7) +
            0.09 * Math.cos(cur[0] * 0.72 - cur[1] * 0.61 + col.age * 0.14);
          fx += onx * wave;
          fy += ony * wave;

          const repR = 2.85;
          for (let k = 0; k < allNodes.length; k++) {
            const o = allNodes[k];
            if (o.ci === ci) {
              const di = Math.min((o.ni - i + m) % m, (i - o.ni + m) % m);
              if (di <= 2) continue;
            }
            const dx = cur[0] - o.x;
            const dy = cur[1] - o.y;
            const d2 = dx * dx + dy * dy;
            if (d2 > 1e-4 && d2 < repR * repR) {
              const d = Math.sqrt(d2);
              const f = ((repR - d) / repR) * (o.ci === ci ? 0.32 : 0.52);
              fx += (dx / d) * f;
              fy += (dy / d) * f;
            }
          }

          let nx = Math.max(2.2, Math.min(PAPER_W_MM - 2.2, cur[0] + Math.max(-0.46, Math.min(0.46, fx))));
          let ny = Math.max(2.2, Math.min(PAPER_H_MM - 2.2, cur[1] + Math.max(-0.46, Math.min(0.46, fy))));
          if (field.sampleDist(nx, ny) < 0.85) {
            nx = cur[0];
            ny = cur[1];
          }
          next[i] = [nx, ny];
        }

        const sub: Array<[number, number]> = [];
        for (let i = 0; i < next.length; i++) {
          const a = next[i];
          const b = next[(i + 1) % next.length];
          sub.push(a);
          if (Math.hypot(b[0] - a[0], b[1] - a[1]) > 1.28 && sub.length < 240) {
            sub.push([
              (a[0] + b[0]) * 0.5 + (this.rng() - 0.5) * 0.05,
              (a[1] + b[1]) * 0.5 + (this.rng() - 0.5) * 0.05,
            ]);
          }
        }
        col.pts = sub;
        if (col.age % 4 === 0) {
          this.enqueueStroke([...sub.map((p): [number, number] => [p[0], p[1]]), [sub[0][0], sub[0][1]]]);
        }
      }
    }
  }

  // =========================================================================
  // ALGORITHM 3: EVOLVING ORGANIC CONTOURS (Localized Banded Agate Strata)
  // =========================================================================
  private growOrganicContours(
    field: GrowthField,
    newSeeds: SeedRegion[],
    st: number,
    isPulse: boolean,
  ): void {
    const n = GW * GH;
    const combinedSolid = new Uint8Array(n);
    for (let i = 0; i < n; i++) {
      combinedSolid[i] = field.solid[i] || this.contourInkMask[i] ? 1 : 0;
    }

    const baseDist = st === 0 ? field.distMm : computeExactEdtMm(combinedSolid);
    const elev = new Float32Array(baseDist);
    const buf = new Float32Array(n);
    for (let pass = 0; pass < 14; pass++) {
      buf.set(elev);
      for (let y = 1; y < GH - 1; y++) {
        const row = y * GW;
        for (let x = 1; x < GW - 1; x++) {
          const i = row + x;
          if (combinedSolid[i]) {
            elev[i] = 0;
            continue;
          }
          const avg = (buf[i - 1] + buf[i + 1] + buf[i - GW] + buf[i + GW]) * 0.25;
          const relax = Math.min(0.65, baseDist[i] / 3.5);
          elev[i] = buf[i] * (1 - relax) + avg * relax;
        }
      }
    }

    for (let y = 0; y < GH; y++) {
      const ym = y / PPM;
      for (let x = 0; x < GW; x++) {
        const i = y * GW + x;
        if (combinedSolid[i]) continue;
        const xm = x / PPM;
        const ramp = Math.min(1, elev[i] / 4.0);
        const warp =
          organicNoise(xm, ym, 2.4 + st * 0.35) * 2.15 +
          Math.sin(xm * 0.09 - ym * 0.07) * 0.85;
        elev[i] = Math.max(0.05, elev[i] + warp * ramp);
      }
    }

    const bandLevels = isPulse ? [1.15, 2.5, 4.0] : [1.05, 2.2, 3.45, 4.8, 6.25];
    const clipOutside = (
      pts: Array<[number, number]>,
      closed: boolean,
      maskFn: (x: number, y: number) => boolean,
    ): Array<Array<[number, number]>> => {
      const pieces: Array<Array<[number, number]>> = [];
      let cur: Array<[number, number]> = [];
      const m = closed ? pts.length + 1 : pts.length;
      for (let i = 0; i < m; i++) {
        const p = pts[i % pts.length];
        const gx = Math.round(p[0] * PPM);
        const gy = Math.round(p[1] * PPM);
        const inBounds = p[0] > 2.4 && p[0] < PAPER_W_MM - 2.4 && p[1] > 2.4 && p[1] < PAPER_H_MM - 2.4;
        const ok =
          inBounds &&
          field.sampleDist(p[0], p[1]) >= 0.72 &&
          gx >= 0 && gx < GW && gy >= 0 && gy < GH &&
          this.contourInkMask[gy * GW + gx] === 0 &&
          maskFn(p[0], p[1]);
        if (ok) {
          cur.push(p);
        } else {
          if (cur.length >= 6) pieces.push(cur);
          cur = [];
        }
      }
      if (cur.length >= 6) pieces.push(cur);
      return pieces;
    };

    const stageBatch: Array<Array<[number, number]>> = [];
    for (const iso of bandLevels) {
      const chains = extractScalarContours(elev, iso, 7, false);
      for (const ch of chains) {
        if (ch.pts.length < 10) continue;
        const resampled = resamplePolyline(ch.pts, 0.72, ch.closed);
        const smooth = smoothPolyline(resampled, ch.closed, 3);
        const localMask =
          newSeeds.length > 0 && !isPulse
            ? (px: number, py: number) =>
                newSeeds.some((ns) => Math.hypot(px - ns.cx, py - ns.cy) < 16.0) &&
                field.sampleDist(px, py) < 11.5 + organicNoise(px, py, 6.3) * 2.2
            : (px: number, py: number) =>
                field.sampleDist(px, py) < 12.5 + organicNoise(px, py, 6.3) * 2.4;

        for (const piece of clipOutside(smooth, ch.closed, localMask)) {
          const isLoop =
            ch.closed &&
            Math.hypot(piece[0][0] - piece[piece.length - 1][0], piece[0][1] - piece[piece.length - 1][1]) < 1.2;
          stageBatch.push(isLoop ? [...piece, piece[0]] : piece);
        }
      }
    }

    for (const pts of stageBatch) {
      this.enqueueStroke(pts);
    }
  }

  // =========================================================================
  // ALGORITHM 4: GEODESIC ORGANIC VORONOI (Obstacle-Safe Cellular Growing)
  // =========================================================================
  private growGeodesicVoronoi(field: GrowthField, targetSeeds: SeedRegion[], expandOuter = false): void {
    const n = GW * GH;
    const MIN_SEED_CLEAR = 0.8;
    const BORDER_PX = 8;

    interface StageCell {
      id: number;
      gx: number;
      gy: number;
      idx: number;
      budget: number;
      ring: number;
      dist: number;
    }

    const stageCells: StageCell[] = [];
    const tryAddNucleus = (x: number, y: number, minSpacing: number, budget: number, ring: number): boolean => {
      if (x < 3.4 || x > PAPER_W_MM - 3.4 || y < 3.4 || y > PAPER_H_MM - 3.4) return false;
      const gx = Math.round(x * PPM);
      const gy = Math.round(y * PPM);
      const idx = gy * GW + gx;
      if (this.voronoiOwner[idx] !== 0 || field.distMm[idx] < MIN_SEED_CLEAR + 0.35) return false;
      for (const p of this.voronoiSites) {
        const gap = (minSpacing + p.r) * 0.5;
        if ((p.x - x) * (p.x - x) + (p.y - y) * (p.y - y) < gap * gap) return false;
      }
      const id = this.nextVoronoiCellId++;
      this.voronoiSites.push({ x, y, r: minSpacing });
      stageCells.push({ id, gx, gy, idx, budget, ring, dist: field.distMm[idx] });
      return true;
    };

    const ring1Loops = !expandOuter ? extractScalarContours(field.distMm, 2.15, 7, true) : [];
    for (const ns of targetSeeds) {
      if (!expandOuter) {
        for (const loop of ring1Loops) {
          const samplePt = loop.pts[0];
          if (Math.hypot(samplePt[0] - ns.cx, samplePt[1] - ns.cy) > 22) continue;
          const pts = resamplePolyline(loop.pts, 3.6, true);
          for (const p of pts) {
            const jitter = (this.rng() - 0.5) * 0.45;
            const [unx, uny] = field.sampleNormal(p[0], p[1]);
            tryAddNucleus(p[0] + unx * jitter, p[1] + uny * jitter, 3.3, 2.55 + this.rng() * 0.45, 1);
          }
        }
      }
      const attempts = expandOuter ? 180 : 280;
      const maxOuter = expandOuter ? 11.2 : 8.4;
      for (let k = 0; k < attempts; k++) {
        const ang = this.rng() * Math.PI * 2;
        const rad = 5.0 + this.rng() * 12.5;
        const x = ns.cx + Math.cos(ang) * rad;
        const y = ns.cy + Math.sin(ang) * rad;
        const d = field.sampleDist(x, y);
        const organicLimit = maxOuter + organicNoise(x, y, 6.2) * 2.2;
        if (d < 3.8 || d > organicLimit) continue;
        const spacing = 4.6 + (d - 3.8) * 0.45;
        const budget = 3.2 + (d - 3.8) * 0.25 + this.rng() * 0.55;
        tryAddNucleus(x, y, spacing, budget, 2);
      }
    }

    if (stageCells.length === 0) return;

    const heap = new MinHeap();
    const bestCost = new Float32Array(n).fill(1e9);
    const bboxes = new Map<
      number,
      { minX: number; maxX: number; minY: number; maxY: number; count: number }
    >();

    for (const c of stageCells) {
      bestCost[c.idx] = 0;
      heap.push(0, c.idx, c.id, c.budget);
      bboxes.set(c.id, { minX: c.gx, maxX: c.gx, minY: c.gy, maxY: c.gy, count: 0 });
    }

    while (heap.length > 0) {
      const cur = heap.pop()!;
      if (this.voronoiOwner[cur.idx] !== 0) continue;
      if (cur.cost > cur.budget) continue;

      this.voronoiOwner[cur.idx] = cur.id;
      const cx = cur.idx % GW;
      const cy = (cur.idx / GW) | 0;
      const bb = bboxes.get(cur.id)!;
      if (cx < bb.minX) bb.minX = cx;
      if (cx > bb.maxX) bb.maxX = cx;
      if (cy < bb.minY) bb.minY = cy;
      if (cy > bb.maxY) bb.maxY = cy;
      bb.count++;

      const speedWarp = 1.0 + 0.36 * organicNoise(cx / PPM, cy / PPM, 3.7);
      for (let d = 0; d < 8; d++) {
        const nx = cx + VORONOI_DIRS[d][0];
        const ny = cy + VORONOI_DIRS[d][1];
        if (nx < BORDER_PX || nx >= GW - BORDER_PX || ny < BORDER_PX || ny >= GH - BORDER_PX) continue;
        const nIdx = ny * GW + nx;
        if (this.voronoiOwner[nIdx] !== 0) continue;
        // Hard SDF barrier: mathematically impossible to grow across any hand-drawn crystal seed!
        if (field.distMm[nIdx] < MIN_SEED_CLEAR) continue;
        const nextCost = cur.cost + (VORONOI_DIRS[d][2] / PPM) * speedWarp;
        if (nextCost <= cur.budget && nextCost < bestCost[nIdx]) {
          bestCost[nIdx] = nextCost;
          heap.push(nextCost, nIdx, cur.id, cur.budget);
        }
      }
    }

    const extractCellContour = (
      cellId: number,
      bbox: { minX: number; maxX: number; minY: number; maxY: number },
      erodePx: number,
    ): Array<Array<[number, number]>> => {
      const pad = 2;
      const x0 = Math.max(1, bbox.minX - pad);
      const y0 = Math.max(1, bbox.minY - pad);
      const x1 = Math.min(GW - 2, bbox.maxX + pad);
      const y1 = Math.min(GH - 2, bbox.maxY + pad);
      const lw = x1 - x0 + 1;
      const lh = y1 - y0 + 1;
      if (lw < 5 || lh < 5) return [];

      let mask = new Uint8Array(lw * lh);
      for (let ly = 0; ly < lh; ly++) {
        const gy = y0 + ly;
        for (let lx = 0; lx < lw; lx++) {
          if (this.voronoiOwner[gy * GW + (x0 + lx)] === cellId) mask[ly * lw + lx] = 1;
        }
      }
      for (let e = 0; e < erodePx; e++) {
        const nxt = new Uint8Array(lw * lh);
        for (let ly = 1; ly < lh - 1; ly++) {
          for (let lx = 1; lx < lw - 1; lx++) {
            const i = ly * lw + lx;
            if (mask[i] && mask[i - 1] && mask[i + 1] && mask[i - lw] && mask[i + lw]) nxt[i] = 1;
          }
        }
        mask = nxt;
      }

      const scalar = new Float32Array(lw * lh);
      for (let ly = 1; ly < lh - 1; ly++) {
        for (let lx = 1; lx < lw - 1; lx++) {
          const i = ly * lw + lx;
          scalar[i] =
            (mask[i] * 2 +
              mask[i - 1] + mask[i + 1] + mask[i - lw] + mask[i + lw] +
              mask[i - lw - 1] + mask[i - lw + 1] + mask[i + lw - 1] + mask[i + lw + 1]) /
            10;
        }
      }

      const segs: Array<[[number, number], [number, number]]> = [];
      const interp = (v1: number, v2: number) => {
        const d = v2 - v1;
        return Math.abs(d) < 1e-6 ? 0.5 : Math.max(0, Math.min(1, (0.5 - v1) / d));
      };
      for (let ly = 0; ly < lh - 1; ly++) {
        for (let lx = 0; lx < lw - 1; lx++) {
          const v0 = scalar[ly * lw + lx];
          const v1 = scalar[ly * lw + lx + 1];
          const v2 = scalar[(ly + 1) * lw + lx + 1];
          const v3 = scalar[(ly + 1) * lw + lx];
          const idx =
            (v0 >= 0.5 ? 1 : 0) |
            (v1 >= 0.5 ? 2 : 0) |
            (v2 >= 0.5 ? 4 : 0) |
            (v3 >= 0.5 ? 8 : 0);
          if (idx === 0 || idx === 15) continue;
          const pts: Array<[number, number]> = [];
          if ((v0 >= 0.5) !== (v1 >= 0.5)) pts.push([(x0 + lx + interp(v0, v1)) / PPM, (y0 + ly) / PPM]);
          if ((v1 >= 0.5) !== (v2 >= 0.5)) pts.push([(x0 + lx + 1) / PPM, (y0 + ly + interp(v1, v2)) / PPM]);
          if ((v2 >= 0.5) !== (v3 >= 0.5)) pts.push([(x0 + lx + 1 - interp(v2, v3)) / PPM, (y0 + ly + 1) / PPM]);
          if ((v3 >= 0.5) !== (v0 >= 0.5)) pts.push([(x0 + lx) / PPM, (y0 + ly + 1 - interp(v3, v0)) / PPM]);
          if (pts.length >= 2) segs.push([pts[0], pts[1]]);
          if (pts.length === 4) segs.push([pts[2], pts[3]]);
        }
      }

      const used = new Uint8Array(segs.length);
      const loops: Array<Array<[number, number]>> = [];
      for (let i = 0; i < segs.length; i++) {
        if (used[i]) continue;
        used[i] = 1;
        const chain: Array<[number, number]> = [segs[i][0], segs[i][1]];
        while (true) {
          const tail = chain[chain.length - 1];
          let found = false;
          for (let j = 0; j < segs.length; j++) {
            if (used[j]) continue;
            const [a, b] = segs[j];
            if (Math.hypot(a[0] - tail[0], a[1] - tail[1]) < 0.08) {
              used[j] = 1;
              chain.push(b);
              found = true;
              break;
            }
            if (Math.hypot(b[0] - tail[0], b[1] - tail[1]) < 0.08) {
              used[j] = 1;
              chain.push(a);
              found = true;
              break;
            }
          }
          if (!found) break;
        }
        if (
          chain.length > 8 &&
          Math.hypot(chain[0][0] - chain[chain.length - 1][0], chain[0][1] - chain[chain.length - 1][1]) < 0.5
        ) {
          chain.pop();
          const res = resamplePolyline(chain, 0.65, true);
          const sm = smoothPolyline(res, true, 2);
          if (sm.length >= 6) loops.push([...sm, sm[0]]);
        }
      }
      return loops;
    };

    stageCells.sort((a, b) => a.dist - b.dist);
    for (const c of stageCells) {
      const bb = bboxes.get(c.id)!;
      const areaMm2 = bb.count / (PPM * PPM);
      if (areaMm2 < 3.2) continue;

      for (const loop of extractCellContour(c.id, bb, 1)) {
        this.enqueueStroke(loop);
      }
      if (c.ring === 1 && areaMm2 > 7.5) {
        for (const inner of extractCellContour(c.id, bb, 3)) {
          this.enqueueStroke(inner);
        }
      }
    }
  }
}
