// Manual webcam focus control bar (Chromium Image Capture constraints: focusMode + focusDistance).
// Changes apply live and are stored in cal.cameraFocus[deviceId]; the host page persists them
// with saveCalibration(). Expects the markup in FOCUS_BAR_HTML to be present in the page.

import { getCameraFocus, type CalibrationProfile, type CameraManager } from '../cv/index.ts';

export interface FocusControl {
  /** Re-read camera capabilities / saved focus (call after switching cameras). */
  refresh(): void;
  /** Feed the latest rectified RGBA frame to update the smoothed sharpness readout. */
  updateSharpness(rgba: Uint8ClampedArray, w: number, h: number): void;
  /** Update the status line after the host page saved the calibration. */
  markSaved(): void;
}

/** Variance of the 4-neighbour Laplacian on the green channel (higher = sharper). */
export function laplacianSharpness(rgba: ArrayLike<number>, w: number, h: number): number {
  let sum = 0, sumSq = 0, n = 0;
  for (let y = 1; y < h - 1; y += 2) {
    for (let x = 1; x < w - 1; x += 2) {
      const i = (y * w + x) * 4 + 1;
      const lap = 4 * rgba[i] - rgba[i - 4] - rgba[i + 4] - rgba[i - w * 4] - rgba[i + w * 4];
      sum += lap; sumSq += lap * lap; n++;
    }
  }
  return n ? sumSq / n - (sum / n) ** 2 : 0;
}

export function mountFocusControl(opts: {
  camMgr: CameraManager;
  getDeviceId: () => string;
  getCal: () => CalibrationProfile;
  /** Called after a focus change was applied & stored in cal (e.g. to persist immediately). */
  onChange?: () => void;
}): FocusControl {
  const $ = <T extends HTMLElement>(id: string) => document.getElementById(id) as T;
  const chkManual = $<HTMLInputElement>('chkManualFocus');
  const rng = $<HTMLInputElement>('rngFocus');
  const btnMinus = $<HTMLButtonElement>('btnFocusMinus');
  const btnPlus = $<HTMLButtonElement>('btnFocusPlus');
  const valFocus = $<HTMLSpanElement>('valFocus');
  const valSharp = $<HTMLElement>('valSharp');
  const status = $<HTMLSpanElement>('focusStatus');
  const { camMgr, getDeviceId, getCal, onChange } = opts;

  let applying = false;
  let pending: { manual: boolean; distance: number } | null = null;
  let sharpEma = 0;

  const describe = (f: { manual: boolean; distance: number | null }) =>
    f.manual ? `MANUAL @ ${f.distance}` : 'AUTOFOCUS';

  function setEnabled(enabled: boolean): void {
    chkManual.disabled = !enabled;
    const manualOn = enabled && chkManual.checked;
    rng.disabled = !manualOn;
    btnMinus.disabled = !manualOn;
    btnPlus.disabled = !manualOn;
  }

  function refresh(): void {
    const deviceId = getDeviceId();
    const caps = deviceId === 'sim' ? null : camMgr.getFocusCapabilities();
    if (!caps || !caps.supportsManual) {
      chkManual.checked = false;
      setEnabled(false);
      valFocus.textContent = '—';
      status.textContent = deviceId === 'sim'
        ? 'Simulated camera has no focus.'
        : 'Manual focus not supported by this camera/browser (needs Chrome/Edge and a UVC webcam).';
      return;
    }
    rng.min = String(caps.min);
    rng.max = String(caps.max);
    rng.step = String(caps.step);
    const saved = getCameraFocus(getCal(), deviceId);
    const state = camMgr.getFocusState();
    chkManual.checked = state.mode === 'manual' || Boolean(saved?.manual);
    rng.value = String(state.distance ?? saved?.distance ?? caps.min);
    valFocus.textContent = rng.value;
    setEnabled(true);
    status.textContent = saved
      ? `Saved: ${describe(saved)} (range ${caps.min}..${caps.max}, step ${caps.step} — finest the camera supports).`
      : `Camera focus range ${caps.min}..${caps.max}, step ${caps.step} (finest the camera supports). Not saved yet.`;
  }

  async function applyFromUi(): Promise<void> {
    const req = { manual: chkManual.checked, distance: Number(rng.value) };
    valFocus.textContent = rng.value;
    // Coalesce rapid slider input: only the latest request is applied after the current one finishes.
    if (applying) { pending = req; return; }
    applying = true;
    let next: typeof req | null = req;
    while (next) {
      pending = null;
      const deviceId = getDeviceId();
      if (await camMgr.applyFocus(next)) {
        const cal = getCal();
        cal.cameraFocus = { ...cal.cameraFocus, [deviceId]: next };
        onChange?.();
        status.textContent = onChange ? `${describe(next)} (saved).` : `${describe(next)} (unsaved — press SAVE).`;
      } else {
        status.textContent = 'Camera rejected the focus setting.';
      }
      next = pending;
    }
    applying = false;
  }

  chkManual.onchange = () => {
    if (chkManual.checked) {
      // Start manual mode from the distance autofocus last settled on, so the image doesn't jump.
      const d = camMgr.getFocusState().distance;
      if (d !== null) rng.value = String(d);
    }
    setEnabled(true);
    void applyFromUi();
  };
  rng.oninput = () => { void applyFromUi(); };
  const nudge = (dir: number) => {
    rng.value = String(Number(rng.value) + dir * Number(rng.step || 1));
    void applyFromUi();
  };
  btnMinus.onclick = () => nudge(-1);
  btnPlus.onclick = () => nudge(1);

  return {
    refresh,
    updateSharpness(rgba, w, h) {
      sharpEma = sharpEma * 0.8 + laplacianSharpness(rgba, w, h) * 0.2;
      valSharp.textContent = sharpEma.toFixed(0);
    },
    markSaved() {
      const saved = getCameraFocus(getCal(), getDeviceId());
      if (saved) status.textContent = `Saved: ${describe(saved)} for this camera.`;
    },
  };
}
