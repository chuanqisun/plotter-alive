// Shared calibration & optional camera intrinsics persistence across all utilities and prototypes.

import type { QuadPoints } from './homography.ts';
import type { FocusSettings } from './camera.ts';
import type { CameraIntrinsics } from './intrinsics.ts';
import type { InkColorRefs, RGB } from './wasm-cv.ts';

export interface CalibrationProfile {
  cameraDeviceId: string; // 'sim' or MediaDeviceInfo.deviceId
  simQuad: QuadPoints;
  webcamQuad: QuadPoints;
  satThresh: number;
  valThresh: number;
  persistFrames: number;
  trajDilationMm: number;
  endpointUrl: string;
  useIntrinsics: boolean;
  intrinsics: CameraIntrinsics | null;
  /** Ink colors sampled from the webcam (rectified view). Null until sampled. */
  plotterInkRgb: RGB | null;
  humanInkRgb: RGB | null;
  inkColorTolerance: number;
  useInkColors: boolean;
  /** Per-webcam focus settings keyed by MediaDeviceInfo.deviceId. */
  cameraFocus: Record<string, FocusSettings>;
}

const STORAGE_KEY = 'plotter-alive:calibration:v3';

export const DEFAULT_CALIBRATION: CalibrationProfile = {
  cameraDeviceId: 'sim',
  simQuad: [
    [112, 22],
    [352, 30],
    [386, 336],
    [84, 326],
  ],
  webcamQuad: [
    [120, 18],
    [360, 18],
    [360, 342],
    [120, 342],
  ],
  satThresh: 68,
  valThresh: 175,
  persistFrames: 3,
  trajDilationMm: 1.8,
  endpointUrl: 'ws://localhost:1338',
  useIntrinsics: false,
  intrinsics: null,
  plotterInkRgb: null,
  humanInkRgb: null,
  inkColorTolerance: 120,
  useInkColors: true,
  cameraFocus: {},
};

export function loadCalibration(): CalibrationProfile {
  try {
    const raw = globalThis.localStorage?.getItem(STORAGE_KEY);
    if (!raw) return structuredClone(DEFAULT_CALIBRATION);
    return { ...structuredClone(DEFAULT_CALIBRATION), ...JSON.parse(raw) };
  } catch {
    return structuredClone(DEFAULT_CALIBRATION);
  }
}

export function saveCalibration(cal: CalibrationProfile): void {
  try {
    globalThis.localStorage?.setItem(STORAGE_KEY, JSON.stringify(cal));
  } catch {
    // ignore storage errors
  }
}

export function resetCalibration(): CalibrationProfile {
  try {
    globalThis.localStorage?.removeItem(STORAGE_KEY);
  } catch {
    // ignore
  }
  return structuredClone(DEFAULT_CALIBRATION);
}

/** Returns calibrated intrinsics ONLY if enabled by the user (making intrinsics 100% optional). */
export function getActiveIntrinsics(cal: CalibrationProfile): CameraIntrinsics | null {
  return cal.useIntrinsics && cal.intrinsics ? cal.intrinsics : null;
}

/** Saved focus for a webcam, or null (leave the camera's own default / autofocus) if none. */
export function getCameraFocus(cal: CalibrationProfile, deviceId: string): FocusSettings | null {
  return cal.cameraFocus?.[deviceId] ?? null;
}

/** Returns sampled ink color refs ONLY if both colors were sampled and the feature is enabled. */
export function getActiveInkColors(cal: CalibrationProfile): InkColorRefs | null {
  return cal.useInkColors && cal.plotterInkRgb && cal.humanInkRgb
    ? { plotter: cal.plotterInkRgb, human: cal.humanInkRgb, tolerance: cal.inkColorTolerance }
    : null;
}

export function exportIntrinsicsJson(intr: CameraIntrinsics): string {
  return JSON.stringify(intr, null, 2);
}

export function parseIntrinsicsJson(jsonText: string): CameraIntrinsics {
  const obj = JSON.parse(jsonText) as Partial<CameraIntrinsics>;
  const req: Array<keyof CameraIntrinsics> = ['width', 'height', 'fx', 'fy', 'cx', 'cy', 'k1', 'k2'];
  for (const k of req) {
    if (typeof obj[k] !== 'number' || !Number.isFinite(obj[k] as number)) {
      throw new Error(`Invalid or missing numeric field "${k}" in intrinsics JSON`);
    }
  }
  return {
    width: obj.width!,
    height: obj.height!,
    fx: obj.fx!,
    fy: obj.fy!,
    cx: obj.cx!,
    cy: obj.cy!,
    k1: obj.k1!,
    k2: obj.k2!,
    p1: obj.p1 ?? 0,
    p2: obj.p2 ?? 0,
    rmsError: obj.rmsError ?? 0,
    sampleCount: obj.sampleCount ?? 0,
    timestamp: obj.timestamp ?? new Date().toISOString(),
  };
}
