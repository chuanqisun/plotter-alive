// Reusable multi-webcam manager supporting any connected USB/built-in camera via
// navigator.mediaDevices.enumerateDevices() plus synthetic camera fallback.

export interface CameraDeviceInfo {
  deviceId: string;
  label: string;
}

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
    return stream;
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
