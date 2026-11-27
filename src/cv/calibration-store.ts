// Shared calibration & optional camera intrinsics persistence across all utilities and prototypes.

import type { QuadPoints } from './homography.ts';
import type { CameraIntrinsics } from './intrinsics.ts';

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
