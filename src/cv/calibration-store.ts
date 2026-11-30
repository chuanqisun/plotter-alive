// Shared calibration & optional camera intrinsics persistence across all utilities and prototypes.

import { solveHomography, type HomographyMatrix, type QuadPoints } from './homography.ts';
import type { FocusSettings } from './camera.ts';
import { undistortPoint, type CameraIntrinsics } from './intrinsics.ts';
import { DEFAULT_INK_COLORS, DEFAULT_LATCH_SECONDS, type InkColorRefs, type RGB } from './wasm-cv.ts';

export interface CalibrationProfile {
  cameraDeviceId: string; // 'sim' or MediaDeviceInfo.deviceId
  /** Paper corners as clicked on the camera frame (CAMERA_FRAME pixels), sim and webcam. */
  simQuad: QuadPoints;
  webcamQuad: QuadPoints;
  /** Camera frame the corners / lens / arm fit were made in; a mismatch resets them on load. */
  cameraFrame: string;
  /** Seconds an ink color must be present before it latches (additive ink; rejects shadows, hands, pens). */
  inkLatchSeconds: number;
  endpointUrl: string;
  useIntrinsics: boolean;
  intrinsics: CameraIntrinsics | null;
  /** Ink reference colors (rectified-view RGB); defaults = blue human marker, red plotter pen. */
  plotterInkRgb: RGB;
  humanInkRgb: RGB;
  /** Pen assignment the ink colors were stored under ('blue-human' since the pens were swapped). */
  inkAssignment: string;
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

/** Every page runs the CV pipeline on native 1280x720 webcam frames (see CAPTURE_W / CAPTURE_H). */
export const CAMERA_FRAME = '1280x720';

export const DEFAULT_CALIBRATION: CalibrationProfile = {
  cameraDeviceId: 'sim',
  simQuad: [
    [384, 44],
    [864, 60],
    [932, 672],
    [328, 652],
  ],
  webcamQuad: [
    [460, 40],
    [820, 40],
    [820, 680],
    [460, 680],
  ],
  cameraFrame: CAMERA_FRAME,
  inkLatchSeconds: DEFAULT_LATCH_SECONDS,
  endpointUrl: 'ws://localhost:1338',
  useIntrinsics: false,
  intrinsics: null,
  plotterInkRgb: [...DEFAULT_INK_COLORS.plotter],
  humanInkRgb: [...DEFAULT_INK_COLORS.human],
  inkAssignment: 'blue-human',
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
    // Pens were swapped (human: red -> blue, plotter: blue -> red): swap colors stored the old way, once
    if (cal.inkAssignment !== 'blue-human') {
      const [hr, , hb] = cal.humanInkRgb;
      const [pr, , pb] = cal.plotterInkRgb;
      if (hr > hb && pb > pr) [cal.humanInkRgb, cal.plotterInkRgb] = [cal.plotterInkRgb, cal.humanInkRgb];
      cal.inkAssignment = 'blue-human';
    }
    // Corners, lens and arm fit made in another camera frame are meaningless now: start those over
    if (cal.cameraFrame !== CAMERA_FRAME) {
      cal.simQuad = structuredClone(DEFAULT_CALIBRATION.simQuad);
      cal.webcamQuad = structuredClone(DEFAULT_CALIBRATION.webcamQuad);
      cal.intrinsics = null;
      cal.useIntrinsics = false;
      cal.armAffine = null;
      cal.armFitRmsMm = null;
      cal.armVerifyMaxMm = null;
      cal.cameraFrame = CAMERA_FRAME;
    }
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
