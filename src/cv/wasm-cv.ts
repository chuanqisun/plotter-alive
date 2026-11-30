// Strongly-typed zero-copy TypeScript wrapper around our hand-written WAT SIMD128 binary (cv_hand_simd.wasm).
// Pipeline: homography (+ optional lens intrinsics) warp -> color segmentation of human & plotter ink
// (saturation gate + nearest reference color) -> additive per-pixel latch -> planner fields (grid, SDF,
// normals, gravity wells).

import { projectPoint, type HomographyMatrix } from './homography.ts';
import { distortPoint, type CameraIntrinsics } from './intrinsics.ts';

export type WorkloadId = 0 | 1 | 2; // 0=Ricochet, 1=Erosion & Memory, 2=Refraction & Gravity

export interface GravityWell {
  x: number; // paper mm
  y: number; // paper mm
  mass: number;
}

export interface CVTimings {
  warpMs: number;
  classifyMs: number;
  fieldsMs: number;
  totalMs: number;
}

export type RGB = [number, number, number];

/** Reference colors for the two inks on the paper (rectified-view RGB). Only their hue matters. */
export interface InkColorRefs {
  plotter: RGB;
  human: RGB;
}

/**
 * Defaults measured on the Logitech C930e rig (white paper): BLUE human marker, RED plotter pen.
 * Hues are the centres of the measured ink hue spreads: blue 221..238 deg -> 234, red -14..+1 deg -> -6.7;
 * the kernel accepts +-14 deg. Paper / gray pencil / black arm / white clamp fail the saturation gate.
 */
export const DEFAULT_INK_COLORS: InkColorRefs = {
  human: [5, 20, 85],
  plotter: [140, 5, 20],
};

/**
 * Opponent-color hue vector (2R-G-B, 2(G-B)) used by the kernel. Its direction is the hue; it is
 * unchanged (up to scale) when ink blends with gray paper, so thin/faint strokes keep their hue.
 */
export function hueVector([r, g, b]: RGB): [number, number] {
  return [Math.round(2 * r - g - b), Math.round(2 * (g - b))];
}

/**
 * A pixel is "colored" (ink candidate) when chroma/max > SAT_THRESH/256 (~0.45) and chroma >= 20.
 * Measured on a 15 s live recording (hand, blue-tipped pen and shadows moving over the sheet):
 * real blue ink saturation p5 0.47 / median 0.92; shadows and blurred pen edges median 0.38 (p25 0.33).
 * Paper < 0.08.
 */
export const SAT_THRESH = 115;

/**
 * Seconds an ink color must be (mostly) present at a pixel before it latches permanently. On the same
 * recording, 2 s rejected every transient (hand, pen tip, shadows: 78 px latched at the old ~0.27 s)
 * while still latching all real ink, including a blob the hand covered ~40% of the time.
 */
export const DEFAULT_LATCH_SECONDS = 2;
/** @deprecated frame-count latch; prefer latchSeconds. */
export const DEFAULT_PERSIST_FRAMES = 8;

export interface CVProcessOptions {
  workload: WorkloadId;
  /** Ink reference colors (default DEFAULT_INK_COLORS). */
  inkColors?: InkColorRefs;
  /**
   * Seconds of (mostly) continuous presence before ink latches permanently (default DEFAULT_LATCH_SECONDS).
   * Converted to frames from the measured process() call rate, so it is independent of the page's frame rate.
   */
  latchSeconds?: number;
  /** Explicit latch length in frames (overrides latchSeconds; used by tests). */
  persistFrames?: number;
  /** 3x3 opening on the human ink mask (removes specks, but also strokes < 3 px wide). Default false. */
  denoise?: boolean;
  /** Optional calibrated camera intrinsics. When provided, fused lens undistortion runs at 0ms extra cost. */
  intrinsics?: CameraIntrinsics | null;
}

export interface CVResult {
  width: number;
  height: number;
  /** Planner grid: 0 free, 1 human ink, 2 hardened plotter ink (workload 1), 3 gravity lens (workload 2). */
  grid: Uint8Array;
  /** Latched (additive) plotter ink mask, 0 or 255. Human ink is grid 1 / 3. */
  plotterMask: Uint8Array;
  /** Unsigned 3-4 Chamfer distance field (units: 3 = 1 pixel; distMm = distU16 / (3 * pxPerMm)). */
  distU16: Uint16Array;
  normX: Float32Array;
  normY: Float32Array;
  visRgba: Uint8ClampedArray;
  warpRgba: Uint8ClampedArray;
  wells: GravityWell[];
  timings: CVTimings;
}

interface WatSimdExports {
  memory: WebAssembly.Memory;
  ptr_cam_rgba(): number;
  ptr_warp_rgba(): number;
  ptr_plotter_mask(): number;
  ptr_hardened_mask(): number;
  ptr_obstacle_grid(): number;
  ptr_dist_u16(): number;
  ptr_norm_x(): number;
  ptr_norm_y(): number;
  ptr_vis_rgba(): number;
  ptr_lut_offsets(): number;
  ptr_wells_out(): number;
  reset_persistence(n: number): void;
  build_homography_lut(
    sw: number, sh: number, dw: number, dh: number,
    h0: number, h1: number, h2: number,
    h3: number, h4: number, h5: number,
    h6: number, h7: number, h8: number,
  ): void;
  remap_lut_fast(dw: number, dh: number): void;
  classify_ink_simd(
    w: number, h: number, humanA: number, humanB: number, plotterA: number, plotterB: number,
    satThr: number, pf: number,
  ): void;
  build_fields_simd(
    w: number, h: number, workload: number, pxPerMm: number, denoise: number,
  ): number;
}

/** Largest camera frame the kernel's CAM_RGBA buffer holds. */
export const MAX_CAM_W = 1280;
export const MAX_CAM_H = 720;

export class WatSimdCVEngine {
  public ready = false;
  public binaryBytes = 0;
  public width = 240;
  public height = 360;

  private exports: WatSimdExports | null = null;
  private lutKey = '';
  private lastCallMs = 0;
  private callDtMs = 1000 / 30; // smoothed time between process() calls

  /** Measured process() call rate (Hz). */
  get callRateHz(): number {
    return 1000 / this.callDtMs;
  }

  async initFromUrl(url = '/cv_hand_simd.wasm'): Promise<void> {
    const resp = await fetch(url);
    if (!resp.ok) throw new Error(`Failed to fetch WASM binary: ${resp.status} ${url}`);
    const bytes = new Uint8Array(await resp.arrayBuffer());
    await this.initFromBytes(bytes);
  }

  async initFromBytes(bytes: Uint8Array): Promise<void> {
    this.binaryBytes = bytes.byteLength;
    const buf = bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength) as ArrayBuffer;
    const mod = await WebAssembly.compile(buf);
    const instance = await WebAssembly.instantiate(mod, {});
    this.exports = instance.exports as unknown as WatSimdExports;
    this.ready = true;
    this.lutKey = '';
  }

  configure(w: number, h: number): void {
    this.width = w;
    this.height = h;
    this.lutKey = '';
    this.exports?.reset_persistence(w * h);
  }

  resetPersistence(): void {
    this.exports?.reset_persistence(this.width * this.height);
  }

  /**
   * Populates WASM's static LUT_OFFSETS buffer directly with fused
   * (perspective homography -> optional Brown-Conrady lens distortion) camera byte offsets.
   */
  private rebuildFusedLut(
    camW: number,
    camH: number,
    hDst2Src: HomographyMatrix,
    intrinsics: CameraIntrinsics | null | undefined,
  ): void {
    const ex = this.exports!;
    const w = this.width;
    const h = this.height;

    if (!intrinsics) {
      ex.build_homography_lut(
        camW, camH, w, h,
        hDst2Src[0], hDst2Src[1], hDst2Src[2],
        hDst2Src[3], hDst2Src[4], hDst2Src[5],
        hDst2Src[6], hDst2Src[7], hDst2Src[8],
      );
      return;
    }

    // Scale intrinsics cleanly if camera capture resolution differs from calibrated resolution
    const sxScale = camW / Math.max(1, intrinsics.width);
    const syScale = camH / Math.max(1, intrinsics.height);
    const scaledIntr: CameraIntrinsics = {
      ...intrinsics,
      width: camW,
      height: camH,
      fx: intrinsics.fx * sxScale,
      fy: intrinsics.fy * syScale,
      cx: intrinsics.cx * sxScale,
      cy: intrinsics.cy * syScale,
    };

    const lutView = new Uint32Array(ex.memory.buffer, ex.ptr_lut_offsets(), w * h);
    // LUT entries are absolute byte addresses into CAM_RGBA; the white sentinel follows the max frame
    const camBase = ex.ptr_cam_rgba();
    const sentinel = camBase + MAX_CAM_W * MAX_CAM_H * 4;
    const maxX = camW - 1;
    const maxY = camH - 1;

    for (let y = 0; y < h; y++) {
      const row = y * w;
      for (let x = 0; x < w; x++) {
        // 1. Paper (x, y) -> ideal undistorted camera (ux, uy)
        const [ux, uy] = projectPoint(hDst2Src, x, y);
        // 2. Ideal undistorted (ux, uy) -> raw distorted camera pixel (sx, sy)
        const [sx, sy] = distortPoint(scaledIntr, ux, uy);
        const ix = Math.round(sx);
        const iy = Math.round(sy);
        if (ix >= 0 && iy >= 0 && ix <= maxX && iy <= maxY) {
          lutView[row + x] = camBase + ((iy * camW + ix) << 2);
        } else {
          lutView[row + x] = sentinel;
        }
      }
    }
  }

  process(
    camRgba: Uint8Array | Uint8ClampedArray,
    camW: number,
    camH: number,
    hDst2Src: HomographyMatrix,
    opts: CVProcessOptions,
    /** Workload 1 only: age-gated plotter stroke mask (non-zero = old enough to harden). */
    hardenedMaskU8?: Uint8Array,
  ): CVResult {
    if (!this.exports) throw new Error('WatSimdCVEngine not initialized');
    const ex = this.exports;
    const w = this.width;
    const h = this.height;
    const n = w * h;
    const mem = ex.memory.buffer;

    if (camW * camH > MAX_CAM_W * MAX_CAM_H) throw new Error(`Camera frame ${camW}x${camH} exceeds ${MAX_CAM_W}x${MAX_CAM_H}`);
    const camView = new Uint8Array(mem, ex.ptr_cam_rgba(), camW * camH * 4);
    const hardView = new Uint8Array(mem, ex.ptr_hardened_mask(), n);

    const intrKey = opts.intrinsics
      ? `${opts.intrinsics.fx.toFixed(2)},${opts.intrinsics.fy.toFixed(2)},${opts.intrinsics.cx.toFixed(1)},${opts.intrinsics.cy.toFixed(1)},${opts.intrinsics.k1.toFixed(4)},${opts.intrinsics.k2.toFixed(4)}`
      : 'none';
    const key = `${camW}x${camH}->${w}x${h}:${hDst2Src.map((v) => v.toFixed(4)).join(',')}|${intrKey}`;
    if (this.lutKey !== key) {
      this.rebuildFusedLut(camW, camH, hDst2Src, opts.intrinsics);
      this.lutKey = key;
      // Latched ink lives in paper coordinates; a new mapping invalidates it.
      ex.reset_persistence(n);
    }

    const t0 = performance.now();
    if (this.lastCallMs) {
      const dt = Math.min(500, Math.max(1, t0 - this.lastCallMs));
      this.callDtMs += (dt - this.callDtMs) * 0.1;
    }
    this.lastCallMs = t0;
    camView.set(camRgba);
    if (opts.workload === 1) {
      if (hardenedMaskU8) hardView.set(hardenedMaskU8); else hardView.fill(0);
    }

    ex.remap_lut_fast(w, h);
    const t1 = performance.now();

    const ink = opts.inkColors ?? DEFAULT_INK_COLORS;
    ex.classify_ink_simd(
      w, h,
      ...hueVector(ink.human),
      ...hueVector(ink.plotter),
      SAT_THRESH,
      // Latch counter: +2 per frame the ink is seen, -1 per frame it is not; latches at 2 * latch frames
      // (u8 counter: at most 127 frames, i.e. ~4 s at 30 Hz / ~2 s at 60 Hz).
      2 * Math.max(1, Math.min(127, Math.round(opts.persistFrames ?? (opts.latchSeconds ?? DEFAULT_LATCH_SECONDS) * this.callRateHz))),
    );
    const t2 = performance.now();

    const wellCount = ex.build_fields_simd(w, h, opts.workload, w / 60.0, opts.denoise ? 1 : 0);
    const t3 = performance.now();

    const grid = new Uint8Array(mem, ex.ptr_obstacle_grid(), n);
    const plotterMask = new Uint8Array(mem, ex.ptr_plotter_mask(), n);
    const distU16 = new Uint16Array(mem, ex.ptr_dist_u16(), n);
    const normX = new Float32Array(mem, ex.ptr_norm_x(), n);
    const normY = new Float32Array(mem, ex.ptr_norm_y(), n);
    const visRgba = new Uint8ClampedArray(mem, ex.ptr_vis_rgba(), n * 4);
    const warpRgba = new Uint8ClampedArray(mem, ex.ptr_warp_rgba(), n * 4);
    const wellsRaw = new Float32Array(mem, ex.ptr_wells_out(), wellCount * 3);

    const wells: GravityWell[] = [];
    for (let i = 0; i < wellCount; i++) {
      wells.push({
        x: wellsRaw[i * 3],
        y: wellsRaw[i * 3 + 1],
        mass: wellsRaw[i * 3 + 2],
      });
    }

    return {
      width: w,
      height: h,
      grid,
      plotterMask,
      distU16,
      normX,
      normY,
      visRgba,
      warpRgba,
      wells,
      timings: {
        warpMs: t1 - t0,
        classifyMs: t2 - t1,
        fieldsMs: t3 - t2,
        totalMs: t3 - t0,
      },
    };
  }
}
