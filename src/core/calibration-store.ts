// Shared calibration persistence across Studio and Calibration utility pages.

import type { QuadPoints } from './homography.ts';

export interface CalibrationProfile {
  simQuad: QuadPoints;
  webcamQuad: QuadPoints;
  satThresh: number;
  valThresh: number;
  persistFrames: number;
  trajDilationMm: number;
  endpointUrl: string;
}

const STORAGE_KEY = 'plotter-alive:calibration:v1';

export const DEFAULT_CALIBRATION: CalibrationProfile = {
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
  satThresh: 72,
  valThresh: 195,
  persistFrames: 2,
  trajDilationMm: 1.6,
  endpointUrl: 'ws://localhost:1338',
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
    // ignore storage errors in restricted contexts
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
