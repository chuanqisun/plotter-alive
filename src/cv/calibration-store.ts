// Shared calibration & optional camera intrinsics persistence across all utilities and prototypes.

import { solveHomography, type HomographyMatrix, type QuadPoints } from './homography.ts';
import type { FocusSettings } from './camera.ts';
import { undistortPoint, type CameraIntrinsics } from './intrinsics.ts';
import { DEFAULT_INK_COLORS, DEFAULT_PERSIST_FRAMES, type InkColorRefs, type RGB } from './wasm-cv.ts';

export interface CalibrationProfile {
  cameraDeviceId: string; // 'sim' or MediaDeviceInfo.deviceId
  simQuad: QuadPoints;
  webcamQuad: QuadPoints;
  /** Consecutive frames an ink color must be seen before it latches (additive ink). */
  persistFrames: number;
  endpointUrl: string;
  useIntrinsics: boolean;
  intrinsics: CameraIntrinsics | null;
  /** Ink reference colors (rectified-view RGB); defaults = red human marker, blue plotter pen. */
  plotterInkRgb: RGB;
  humanInkRgb: RGB;
  /** Per-webcam focus settings keyed by MediaDeviceInfo.deviceId. */
  cameraFocus: Record<string, FocusSettings>;
  /**
   * Arm calibration: affine paper mm -> Line-us machine mm [a,b,c,d,e,f] fitted from camera-detected
   * plotter dots (null = nominal placement). Install with robotics setArmCalibration().
   */
  armAffine: [number, number, number, number, number, number] | null;
  /** RMS residual of the last arm fit (mm) and camera-measured verification error (mm). */
  armFitRmsMm: number | null;
  armVerifyMaxMm: number | null;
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
  persistFrames: DEFAULT_PERSIST_FRAMES,
  endpointUrl: 'ws://localhost:1338',
  useIntrinsics: false,
  intrinsics: null,
  plotterInkRgb: [...DEFAULT_INK_COLORS.plotter],
  humanInkRgb: [...DEFAULT_INK_COLORS.human],
  cameraFocus: {},
  armAffine: null,
  armFitRmsMm: null,
  armVerifyMaxMm: null,
};

export function loadCalibration(): CalibrationProfile {
  try {
    const raw = globalThis.localStorage?.getItem(STORAGE_KEY);
    if (!raw) return structuredClone(DEFAULT_CALIBRATION);
    const cal: CalibrationProfile = { ...structuredClone(DEFAULT_CALIBRATION), ...JSON.parse(raw) };
    // Older profiles stored unsampled ink colors as null
    cal.plotterInkRgb ??= [...DEFAULT_INK_COLORS.plotter];
    cal.humanInkRgb ??= [...DEFAULT_INK_COLORS.human];
    return cal;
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

/**
 * Homography for the warp (rectified paper raster w x h -> camera). Quads are stored as the raw
 * pixels the user clicked; when lens intrinsics are active the warp works in undistorted camera
 * coordinates, so the corners are undistorted first.
 */
export function warpHomography(
  quad: QuadPoints,
  w: number,
  h: number,
  intrinsics: CameraIntrinsics | null,
): HomographyMatrix {
  const q = intrinsics ? (quad.map(([x, y]) => undistortPoint(intrinsics, x, y)) as QuadPoints) : quad;
  return solveHomography(q, [[0, 0], [w, 0], [w, h], [0, h]]);
}

/** Saved focus for a webcam, or null (leave the camera's own default / autofocus) if none. */
export function getCameraFocus(cal: CalibrationProfile, deviceId: string): FocusSettings | null {
  return cal.cameraFocus?.[deviceId] ?? null;
}

/** Ink reference colors for the CV pipeline. */
export function getInkColors(cal: CalibrationProfile): InkColorRefs {
  return { plotter: cal.plotterInkRgb, human: cal.humanInkRgb };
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
