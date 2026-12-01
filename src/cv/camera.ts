// Reusable multi-webcam manager supporting any connected USB/built-in camera via
// navigator.mediaDevices.enumerateDevices() plus synthetic camera fallback.

export interface CameraDeviceInfo {
  deviceId: string;
  label: string;
}

/** Persisted per-camera focus setting. `distance` is in the camera's own focusDistance units. */
export interface FocusSettings {
  manual: boolean;
  distance: number | null;
}

export interface FocusCapabilities {
  /** True if the camera + browser can switch to manual focus with an adjustable distance. */
  supportsManual: boolean;
  modes: string[];
  min: number;
  max: number;
  step: number;
}

// Image Capture extensions to MediaTrack* (Chromium). Not in TS lib.dom yet.
interface FocusTrackCapabilities extends MediaTrackCapabilities {
  focusMode?: string[];
  focusDistance?: { min: number; max: number; step?: number };
}
interface FocusTrackSettings extends MediaTrackSettings {
  focusMode?: string;
  focusDistance?: number;
}

/**
 * Webcam capture mode used by every page. All pages must use the same mode: lens intrinsics are only
 * valid for the sensor crop of the mode they were calibrated in (16:9 and 4:3 modes crop differently).
 * Pages resize the frame into their own working canvas; intrinsics are rescaled per axis to match.
 */
export const CAPTURE_W = 1280;
export const CAPTURE_H = 720;

export class CameraManager {
  private stream: MediaStream | null = null;
  public activeDeviceId: string | null = null;

  /** Lists all available videoinput devices (requests brief permission if labels are empty). */
  async listCameras(requestPermissionIfHidden = false): Promise<CameraDeviceInfo[]> {
    if (!navigator.mediaDevices?.enumerateDevices) return [];
    let devices = await navigator.mediaDevices.enumerateDevices();
    let cams = devices.filter((d) => d.kind === 'videoinput');

    if (requestPermissionIfHidden && cams.length > 0 && cams.every((c) => !c.label)) {
      try {
        const tmp = await navigator.mediaDevices.getUserMedia({ video: true });
        tmp.getTracks().forEach((t) => t.stop());
        devices = await navigator.mediaDevices.enumerateDevices();
        cams = devices.filter((d) => d.kind === 'videoinput');
      } catch {
        // user declined permission; return unlabeled list gracefully
      }
    }

    return cams.map((c, idx) => ({
      deviceId: c.deviceId,
      label: c.label || `Camera #${idx + 1} (${c.deviceId.slice(0, 6)})`,
    }));
  }

  /** Starts streaming the specified webcam deviceId (or default camera if omitted) into a <video>. */
  async start(
    videoEl: HTMLVideoElement,
    deviceId?: string,
    width = 480,
    height = 360,
    frameRate = 60,
    focus?: FocusSettings | null,
  ): Promise<MediaStream> {
    this.stop();
    const videoConstraints: MediaTrackConstraints = {
      width: { ideal: width },
      height: { ideal: height },
      frameRate: { ideal: frameRate },
    };
    if (deviceId) {
      videoConstraints.deviceId = { exact: deviceId };
    }
    const stream = await navigator.mediaDevices.getUserMedia({ video: videoConstraints, audio: false });
    this.stream = stream;
    const track = stream.getVideoTracks()[0];
    this.activeDeviceId = track?.getSettings().deviceId ?? deviceId ?? null;
    videoEl.srcObject = stream;
    await videoEl.play().catch(() => {});
    if (focus) await this.applyFocus(focus);
    return stream;
  }

  /** The live webcam stream (null when stopped), e.g. for recording. */
  get mediaStream(): MediaStream | null {
    return this.stream;
  }

  private get videoTrack(): MediaStreamTrack | null {
    return this.stream?.getVideoTracks()[0] ?? null;
  }

  /** Focus capabilities of the active webcam, or null if no webcam is streaming. */
  getFocusCapabilities(): FocusCapabilities | null {
    const track = this.videoTrack;
    if (!track || typeof track.getCapabilities !== 'function') return null;
    const caps = track.getCapabilities() as FocusTrackCapabilities;
    const modes = caps.focusMode ?? [];
    const range = caps.focusDistance;
    return {
      supportsManual: modes.includes('manual') && Boolean(range) && range!.max > range!.min,
      modes,
      min: range?.min ?? 0,
      max: range?.max ?? 0,
      step: range?.step && range.step > 0 ? range.step : 1,
    };
  }

  /** Current focus mode + distance as reported by the active webcam. */
  getFocusState(): { mode: string | null; distance: number | null } {
    const settings = (this.videoTrack?.getSettings() ?? {}) as FocusTrackSettings;
    return { mode: settings.focusMode ?? null, distance: settings.focusDistance ?? null };
  }

  /**
   * Applies manual focus (fixed distance) or returns the camera to continuous autofocus.
   * Returns false (without throwing) if the camera/browser does not support it.
   */
  async applyFocus(focus: FocusSettings): Promise<boolean> {
    const track = this.videoTrack;
    const caps = this.getFocusCapabilities();
    if (!track || !caps) return false;
    try {
      if (focus.manual) {
        if (!caps.supportsManual) return false;
        const distance = Math.min(caps.max, Math.max(caps.min, focus.distance ?? this.getFocusState().distance ?? caps.min));
        await track.applyConstraints({ advanced: [{ focusMode: 'manual', focusDistance: distance } as MediaTrackConstraintSet] });
      } else {
        if (!caps.modes.includes('continuous')) return false;
        await track.applyConstraints({ advanced: [{ focusMode: 'continuous' } as MediaTrackConstraintSet] });
      }
      return true;
    } catch {
      return false;
    }
  }

  stop(): void {
    if (this.stream) {
      this.stream.getTracks().forEach((t) => t.stop());
      this.stream = null;
    }
    this.activeDeviceId = null;
  }
}

/** Populates a <select> element with Synthetic Rig + all connected webcams. */
export async function populateCameraSelect(
  selectEl: HTMLSelectElement,
  manager: CameraManager,
  selectedValue = 'sim',
  requestPermission = false,
): Promise<CameraDeviceInfo[]> {
  const cams = await manager.listCameras(requestPermission);
  const current = selectEl.value || selectedValue;
  selectEl.innerHTML = `<option value="sim">SIMULATED OVERHEAD CAMERA</option>`;
  for (const c of cams) {
    const opt = document.createElement('option');
    opt.value = c.deviceId;
    opt.textContent = `CAM: ${c.label}`;
    selectEl.appendChild(opt);
  }
  if ([...selectEl.options].some((o) => o.value === current)) {
    selectEl.value = current;
  } else {
    selectEl.value = 'sim';
  }
  return cams;
}
