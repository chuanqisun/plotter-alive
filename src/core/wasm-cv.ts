// Strongly-typed zero-copy TypeScript wrapper around our hand-written WAT SIMD128 binary (cv_hand_simd.wasm).
// Supports instantiation from both browser URL (fetch) and Node/Vitest raw Uint8Array bytes.

import type { HomographyMatrix } from './homography.ts';

export type WorkloadId = 0 | 1 | 2; // 0=Ricochet, 1=Erosion & Memory, 2=Refraction & Gravity
export type InkSepMode = 0 | 1 | 2; // 0=Hybrid, 1=Chroma Only, 2=Trajectory Mask Only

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

export interface CVProcessOptions {
  workload: WorkloadId;
  sepMode: InkSepMode;
  satThresh: number;
  valThresh: number;
  persistFrames: number;
  useArmMask: boolean;
  denoise: boolean;
}

export interface CVResult {
  width: number;
  height: number;
  grid: Uint8Array;
  normX: Float32Array;
  normY: Float32Array;
  visRgba: Uint8ClampedArray;
  wells: GravityWell[];
  timings: CVTimings;
}

interface WatSimdExports {
  memory: WebAssembly.Memory;
  ptr_cam_rgba(): number;
  ptr_warp_rgba(): number;
  ptr_traj_mask(): number;
  ptr_arm_mask(): number;
  ptr_hardened_mask(): number;
  ptr_obstacle_grid(): number;
  ptr_norm_x(): number;
  ptr_norm_y(): number;
  ptr_vis_rgba(): number;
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
    w: number, h: number, cvMode: number,
    satThr: number, valThr: number, pf: number, useArm: number,
  ): void;
  build_fields_simd(
    w: number, h: number, workload: number, pxPerMm: number, denoise: number,
  ): number;
}

export class WatSimdCVEngine {
  public ready = false;
  public binaryBytes = 0;
  public width = 240;
  public height = 360;

  private exports: WatSimdExports | null = null;
  private lutKey = '';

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

  process(
    camRgba: Uint8Array | Uint8ClampedArray,
    camW: number,
    camH: number,
    hDst2Src: HomographyMatrix,
    trajMaskU8: Uint8Array,
    armMaskU8: Uint8Array,
    hardenedMaskU8: Uint8Array,
    opts: CVProcessOptions,
  ): CVResult {
    if (!this.exports) throw new Error('WatSimdCVEngine not initialized');
    const ex = this.exports;
    const w = this.width;
    const h = this.height;
    const n = w * h;
    const mem = ex.memory.buffer;

    const camView = new Uint8Array(mem, ex.ptr_cam_rgba(), camW * camH * 4);
    const trajView = new Uint8Array(mem, ex.ptr_traj_mask(), n);
    const armView = new Uint8Array(mem, ex.ptr_arm_mask(), n);
    const hardView = new Uint8Array(mem, ex.ptr_hardened_mask(), n);

    const key = `${camW}x${camH}->${w}x${h}:${hDst2Src.map((v) => v.toFixed(4)).join(',')}`;
    if (this.lutKey !== key) {
      ex.build_homography_lut(
        camW, camH, w, h,
        hDst2Src[0], hDst2Src[1], hDst2Src[2],
        hDst2Src[3], hDst2Src[4], hDst2Src[5],
        hDst2Src[6], hDst2Src[7], hDst2Src[8],
      );
      this.lutKey = key;
    }

    const t0 = performance.now();
    camView.set(camRgba);
    trajView.set(trajMaskU8);
    armView.set(armMaskU8);
    if (opts.workload === 1) hardView.set(hardenedMaskU8);

    ex.remap_lut_fast(w, h);
    const t1 = performance.now();

    ex.classify_ink_simd(
      w, h,
      opts.sepMode,
      opts.satThresh,
      opts.valThresh,
      opts.persistFrames,
      opts.useArmMask ? 1 : 0,
    );
    const t2 = performance.now();

    const wellCount = ex.build_fields_simd(w, h, opts.workload, w / 60.0, opts.denoise ? 1 : 0);
    const t3 = performance.now();

    const grid = new Uint8Array(mem, ex.ptr_obstacle_grid(), n);
    const normX = new Float32Array(mem, ex.ptr_norm_x(), n);
    const normY = new Float32Array(mem, ex.ptr_norm_y(), n);
    const visRgba = new Uint8ClampedArray(mem, ex.ptr_vis_rgba(), n * 4);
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
      normX,
      normY,
      visRgba,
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
