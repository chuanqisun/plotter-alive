import {
  CameraManager,
  WatSimdCVEngine,
  computeReprojectionError,
  distortPoint,
  getCameraFocus,
  getInkColors,
  loadCalibration,
  populateCameraSelect,
  projectPoint,
  resetCalibration,
  saveCalibration,
  solveHomography,
  type CameraIntrinsics,
  type QuadPoints,
} from '../cv/index.ts';
import { mountFocusControl } from '../ui/focus-control.ts';
import { mountNav, setNavStatus } from '../ui/nav.ts';

mountNav('projection', '// fixed-camera 4-corner perspective mapping');

const camCanvas = document.getElementById('camCanvas') as HTMLCanvasElement;
const cctx = camCanvas.getContext('2d', { willReadFrequently: true })!;
const loupeCanvas = document.getElementById('loupeCanvas') as HTMLCanvasElement;
const lctx = loupeCanvas.getContext('2d')!;
const warpRgbCanvas = document.getElementById('warpRgbCanvas') as HTMLCanvasElement;
const wRgbCtx = warpRgbCanvas.getContext('2d')!;
const warpMaskCanvas = document.getElementById('warpMaskCanvas') as HTMLCanvasElement;
const wMaskCtx = warpMaskCanvas.getContext('2d')!;
const camVideo = document.getElementById('camVideo') as HTMLVideoElement;

const selCamera = document.getElementById('selCamera') as HTMLSelectElement;
const btnRefreshCams = document.getElementById('btnRefreshCams') as HTMLButtonElement;
const btnPick4 = document.getElementById('btnPick4') as HTMLButtonElement;
const chkUseIntr = document.getElementById('chkUseIntr') as HTMLInputElement;
const chkSimDistort = document.getElementById('chkSimDistort') as HTMLInputElement;
const statusMsg = document.getElementById('statusMsg') as HTMLSpanElement;
const cornerCoords = document.getElementById('cornerCoords') as HTMLPreElement;
const homographyOut = document.getElementById('homographyOut') as HTMLPreElement;

const CAM_W = 480;
const CAM_H = 360;
const W = 240;
const H = 360;
const DST_QUAD: QuadPoints = [[0, 0], [W, 0], [W, H], [0, H]];

// Reference barrel-distortion camera model for synthetic preview testing
const SIM_BARREL_INTR: CameraIntrinsics = {
  width: CAM_W, height: CAM_H, fx: 420, fy: 420, cx: 240, cy: 180,
  k1: -0.26, k2: 0.04, p1: 0, p2: 0, rmsError: 0, sampleCount: 0, timestamp: '',
};

let cal = loadCalibration();
const camMgr = new CameraManager();
const engine = new WatSimdCVEngine();
const focusCtl = mountFocusControl({ camMgr, getDeviceId: () => selCamera.value, getCal: () => cal });

let dragIdx = -1;
let pickStep = -1; // 0..3 when clicking 4 corners sequentially
let hoverPt: [number, number] = [CAM_W / 2, CAM_H / 2];

chkUseIntr.checked = cal.useIntrinsics && Boolean(cal.intrinsics);

function activeQuad(): QuadPoints {
  return selCamera.value === 'sim' ? cal.simQuad : cal.webcamQuad;
}

const rawOff = document.createElement('canvas');
rawOff.width = CAM_W; rawOff.height = CAM_H;
const rawOffCtx = rawOff.getContext('2d', { willReadFrequently: true })!;

function renderSimulatedFixedCamera(): Uint8ClampedArray {
  rawOffCtx.fillStyle = '#222';
  rawOffCtx.fillRect(0, 0, CAM_W, CAM_H);
  const [tl, tr, br, bl] = cal.simQuad;
  const applyBarrel = chkSimDistort.checked;
  const mapPt = (x: number, y: number): [number, number] =>
    applyBarrel ? distortPoint(SIM_BARREL_INTR, x, y) : [x, y];

  // Draw paper polygon (subdivided edges so barrel distortion visibly curves the borders!)
  rawOffCtx.fillStyle = '#fafaf8';
  rawOffCtx.beginPath();
  const sampleEdge = (a: [number, number], b: [number, number], first = false) => {
    for (let i = first ? 0 : 1; i <= 16; i++) {
      const t = i / 16;
      const [px, py] = mapPt(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t);
      if (first && i === 0) rawOffCtx.moveTo(px, py);
      else rawOffCtx.lineTo(px, py);
    }
  };
  sampleEdge(tl, tr, true);
  sampleEdge(tr, br);
  sampleEdge(br, bl);
  sampleEdge(bl, tl);
  rawOffCtx.closePath();
  rawOffCtx.fill();

  // Exact projective mapping from normalized paper (u, v) in [0,1]^2 -> camera pixels
  const hUv2Cam = solveHomography(cal.simQuad, [[0, 0], [1, 0], [1, 1], [0, 1]]);
  const paperToCam = (u: number, v: number): [number, number] => {
    const [cx, cy] = projectPoint(hUv2Cam, u, v);
    return mapPt(cx, cy);
  };

  rawOffCtx.strokeStyle = '#ccc';
  rawOffCtx.lineWidth = 1;
  for (let g = 1; g < 6; g++) {
    rawOffCtx.beginPath();
    for (let s = 0; s <= 16; s++) {
      const [x, y] = paperToCam(g / 6, s / 16);
      if (s === 0) rawOffCtx.moveTo(x, y); else rawOffCtx.lineTo(x, y);
    }
    rawOffCtx.stroke();
  }
  for (let g = 1; g < 9; g++) {
    rawOffCtx.beginPath();
    for (let s = 0; s <= 16; s++) {
      const [x, y] = paperToCam(s / 16, g / 9);
      if (s === 0) rawOffCtx.moveTo(x, y); else rawOffCtx.lineTo(x, y);
    }
    rawOffCtx.stroke();
  }

  rawOffCtx.strokeStyle = '#1d4ed8';
  rawOffCtx.lineWidth = 5;
  rawOffCtx.beginPath();
  for (let s = 0; s <= 24; s++) {
    const a = -2.2 + (s / 24) * 1.3;
    const [x, y] = paperToCam(0.5 + Math.cos(a) * 0.35, 0.5 + Math.sin(a) * 0.28);
    if (s === 0) rawOffCtx.moveTo(x, y); else rawOffCtx.lineTo(x, y);
  }
  rawOffCtx.stroke();

  cctx.drawImage(rawOff, 0, 0);
  return new Uint8ClampedArray(rawOffCtx.getImageData(0, 0, CAM_W, CAM_H).data);
}

function drawOverlay(q: QuadPoints): void {
  const labels = ['0:TL', '1:TR', '2:BR', '3:BL'];
  cctx.strokeStyle = '#000';
  cctx.lineWidth = 1.5;
  cctx.beginPath();
  cctx.moveTo(q[0][0], q[0][1]);
  for (let i = 1; i < 4; i++) cctx.lineTo(q[i][0], q[i][1]);
  cctx.closePath();
  cctx.stroke();

  for (let i = 0; i < 4; i++) {
    const active = dragIdx === i || pickStep === i;
    cctx.fillStyle = active ? '#000' : '#fff';
    cctx.strokeStyle = '#000';
    cctx.fillRect(q[i][0] - 6, q[i][1] - 6, 12, 12);
    cctx.strokeRect(q[i][0] - 6, q[i][1] - 6, 12, 12);
    cctx.fillStyle = '#000';
    cctx.font = '10px monospace';
    cctx.fillText(labels[i], q[i][0] + 8, q[i][1] - 5);
  }

  // 4x Zoom Loupe around cursor/dragged corner
  const [lx, ly] = dragIdx >= 0 ? q[dragIdx] : hoverPt;
  const half = 16;
  lctx.fillStyle = '#fff';
  lctx.fillRect(0, 0, 128, 128);
  lctx.imageSmoothingEnabled = false;
  lctx.drawImage(rawOff, lx - half, ly - half, half * 2, half * 2, 0, 0, 128, 128);
  lctx.strokeStyle = '#000';
  lctx.lineWidth = 1;
  lctx.beginPath();
  lctx.moveTo(64, 0); lctx.lineTo(64, 128);
  lctx.moveTo(0, 64); lctx.lineTo(128, 64);
  lctx.stroke();

  cornerCoords.textContent =
`CORNERS (px)
TL: ${q[0][0]}, ${q[0][1]}
TR: ${q[1][0]}, ${q[1][1]}
BR: ${q[2][0]}, ${q[2][1]}
BL: ${q[3][0]}, ${q[3][1]}
-----------
CURSOR:
${Math.round(lx)}, ${Math.round(ly)}`;
}

function getCamPt(ev: PointerEvent): [number, number] {
  const r = camCanvas.getBoundingClientRect();
  return [
    Math.max(0, Math.min(CAM_W - 1, Math.round((ev.clientX - r.left) * (CAM_W / r.width)))),
    Math.max(0, Math.min(CAM_H - 1, Math.round((ev.clientY - r.top) * (CAM_H / r.height)))),
  ];
}

camCanvas.addEventListener('pointerdown', (ev) => {
  const pt = getCamPt(ev);
  hoverPt = pt;
  const q = activeQuad();

  if (pickStep >= 0) {
    q[pickStep] = pt;
    pickStep++;
    if (pickStep >= 4) {
      pickStep = -1;
      btnPick4.classList.remove('active');
      statusMsg.textContent = '4 corners captured. Fine-tune by dragging or click SAVE PROJECTION.';
    } else {
      const names = ['TL', 'TR', 'BR', 'BL'];
      statusMsg.textContent = `Click corner ${pickStep + 1}/4 (${names[pickStep]})...`;
    }
    return;
  }

  dragIdx = q.findIndex(([qx, qy]) => Math.hypot(qx - pt[0], qy - pt[1]) < 16);
  if (dragIdx >= 0) camCanvas.setPointerCapture(ev.pointerId);
});

camCanvas.addEventListener('pointermove', (ev) => {
  const pt = getCamPt(ev);
  hoverPt = pt;
  if (dragIdx >= 0) activeQuad()[dragIdx] = pt;
});
camCanvas.addEventListener('pointerup', () => { dragIdx = -1; });

btnPick4.onclick = () => {
  pickStep = 0;
  btnPick4.classList.add('active');
  statusMsg.textContent = 'Click corner 1/4 (TOP-LEFT of 60x90mm paper)...';
};

async function switchCamera(deviceId: string): Promise<void> {
  if (deviceId === 'sim') {
    camMgr.stop();
  } else {
    try {
      await camMgr.start(camVideo, deviceId, CAM_W, CAM_H, 60, getCameraFocus(cal, deviceId));
    } catch (e) {
      alert(`Camera failed: ${(e as Error).message}`);
      selCamera.value = 'sim';
      camMgr.stop();
    }
  }
  cal.cameraDeviceId = selCamera.value;
  focusCtl.refresh();
}

selCamera.onchange = () => { void switchCamera(selCamera.value); };
btnRefreshCams.onclick = async () => {
  await populateCameraSelect(selCamera, camMgr, cal.cameraDeviceId, true);
};

(document.getElementById('btnSave') as HTMLButtonElement).onclick = () => {
  cal.useIntrinsics = chkUseIntr.checked;
  saveCalibration(cal);
  statusMsg.textContent = 'Saved projection quad, camera & focus to localStorage (active in Studio & CV Sandbox).';
  focusCtl.markSaved();
};
(document.getElementById('btnReset') as HTMLButtonElement).onclick = () => {
  cal = resetCalibration();
  statusMsg.textContent = 'Reset projection quad to defaults.';
  focusCtl.refresh();
};
(document.getElementById('btnPrint') as HTMLButtonElement).onclick = () => window.print();

// 80x110mm registration card with the 60x90mm drawing area centered (10mm margin on all sides).
// The card outline is a thin cut guide. The scale bar + label sit outside the card (below the cut line)
// so nothing but the fiducials and drawing-area outline is inside the marked region. Equal padding
// above keeps the card itself centered when the SVG is centered. Printed 2-up on US Letter.
const REGISTRATION_SVG = `
  <svg xmlns="http://www.w3.org/2000/svg" width="80mm" height="126mm" viewBox="0 -8 80 126" style="background:#fff;">
    <rect x="0.1" y="0.1" width="79.8" height="109.8" fill="none" stroke="#000" stroke-width="0.2" />
    <rect x="10" y="10" width="60" height="90" fill="none" stroke="#000" stroke-width="0.4" />
    <rect x="4" y="4" width="6" height="6" fill="#000" />
    <rect x="70" y="4" width="6" height="6" fill="#000" />
    <rect x="70" y="100" width="6" height="6" fill="#000" />
    <rect x="4" y="100" width="6" height="6" fill="#000" />
    <line x1="0" y1="114" x2="10" y2="114" stroke="#000" stroke-width="0.5" />
    <text x="12" y="115" font-family="monospace" font-size="2.4" fill="#000">10mm SCALE | 60x90mm SAFE PAPER (X:700..1900)</text>
  </svg>
`;
(document.getElementById('printSheet') as HTMLDivElement).innerHTML = `
  <div class="sheet-half">${REGISTRATION_SVG}</div>
  <div class="sheet-half print-only">${REGISTRATION_SVG}</div>
`;

function loop(): void {
  let raw: Uint8ClampedArray | null = null;
  if (selCamera.value !== 'sim' && camVideo.videoWidth) {
    rawOffCtx.drawImage(camVideo, 0, 0, CAM_W, CAM_H);
    cctx.drawImage(rawOff, 0, 0);
    raw = new Uint8ClampedArray(rawOffCtx.getImageData(0, 0, CAM_W, CAM_H).data);
  } else {
    raw = renderSimulatedFixedCamera();
  }

  const q = activeQuad();
  drawOverlay(q);

  try {
    const Hmat = solveHomography(q, DST_QUAD);
    const rms = computeReprojectionError(Hmat, q, DST_QUAD);
    const activeIntr = chkUseIntr.checked
      ? (selCamera.value === 'sim' && chkSimDistort.checked ? SIM_BARREL_INTR : cal.intrinsics)
      : null;

    homographyOut.textContent =
`HOMOGRAPHY RMS: ${rms.toFixed(6)} px | INTRINSICS: ${activeIntr ? `APPLIED (k1=${activeIntr.k1.toFixed(3)})` : 'OFF (PURE HOMOGRAPHY)'}
[${Hmat[0].toFixed(4)}, ${Hmat[1].toFixed(4)}, ${Hmat[2].toFixed(2)}]
[${Hmat[3].toFixed(4)}, ${Hmat[4].toFixed(4)}, ${Hmat[5].toFixed(2)}]
[${Hmat[6].toFixed(6)}, ${Hmat[7].toFixed(6)}, ${Hmat[8].toFixed(2)}]`;

    if (engine.ready && raw) {
      const res = engine.process(raw, CAM_W, CAM_H, Hmat, {
        workload: 0, inkColors: getInkColors(cal), persistFrames: cal.persistFrames, intrinsics: activeIntr,
      });
      wRgbCtx.putImageData(new ImageData(new Uint8ClampedArray(res.warpRgba), W, H), 0, 0);
      focusCtl.updateSharpness(res.warpRgba, W, H);
      wMaskCtx.putImageData(new ImageData(new Uint8ClampedArray(res.visRgba), W, H), 0, 0);
    }
  } catch (e) {
    homographyOut.textContent = `HOMOGRAPHY ERROR: ${(e as Error).message}`;
  }

  requestAnimationFrame(loop);
}

(async () => {
  await populateCameraSelect(selCamera, camMgr, cal.cameraDeviceId, false);
  await engine.initFromUrl('/cv_hand_simd.wasm');
  engine.configure(W, H);
  setNavStatus(`// WAT SIMD128 (${(engine.binaryBytes / 1024).toFixed(2)} KB)`);
  if (selCamera.value !== 'sim') await switchCamera(selCamera.value);
  requestAnimationFrame(loop);
})();
