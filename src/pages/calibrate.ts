// 03 CALIBRATE — one page, five steps: camera focus, lens (optional), paper corners, ink colors, arm position.
// Everything is saved as soon as it changes.

import {
  CameraManager,
  DEFAULT_BOARD_SPEC,
  DEFAULT_CALIBRATION,
  DEFAULT_INK_COLORS,
  REGISTRATION_SVG,
  WatSimdCVEngine,
  buildPrintableChessboardSvg,
  calibrateCameraZhang,
  detectChessboardCorners,
  getActiveIntrinsics,
  getCameraFocus,
  getInkColors,
  loadCalibration,
  populateCameraSelect,
  rgbToHex,
  sampleInkColor,
  saveCalibration,
  warpHomography,
  CAPTURE_H,
  CAPTURE_W,
  poseDistancePx,
  type CVResult,
  type Corners,
  type QuadPoints,
} from '../cv/index.ts';
import {
  CALIBRATION_REGION,
  LineUsDrawingEngine,
  WebSocketLineUsTransport,
  calibrationTargets,
  fitAffine,
  paperToMachine,
  setArmCalibration,
  verificationTargets,
  type LevelCorner,
  type Point2D,
} from '../robotics/index.ts';
import { mountFocusControl } from '../ui/focus-control.ts';
import { mountNav, setNavStatus } from '../ui/nav.ts';

mountNav('calibrate', '// camera, lens, paper, ink & arm calibration');

// The whole pipeline runs on native 1280x720 webcam frames; the camera canvas is shown at half size.
const CAM_W = CAPTURE_W;
const CAM_H = CAPTURE_H;
const UI = CAM_H / 360; // overlay sizes are authored for the 640x360 on-screen view
const W = 480; // rectified paper raster (8 px/mm: precise corner checks and dot clicking)
const H = 720;
const PX_PER_MM = W / 60;

const $ = <T extends HTMLElement>(id: string) => document.getElementById(id) as T;
const selCamera = $<HTMLSelectElement>('selCamera');
const camCanvas = $<HTMLCanvasElement>('camCanvas');
const cctx = camCanvas.getContext('2d')!;
const camVideo = $<HTMLVideoElement>('camVideo');
const rectCanvas = $<HTMLCanvasElement>('rectCanvas');
const rectCtx = rectCanvas.getContext('2d')!;
const inkCtx = $<HTMLCanvasElement>('inkCanvas').getContext('2d')!;
const loupeCtx = $<HTMLCanvasElement>('loupeCanvas').getContext('2d')!;
const armLoupeCtx = $<HTMLCanvasElement>('armLoupe').getContext('2d')!;

const rawOff = document.createElement('canvas');
rawOff.width = CAM_W;
rawOff.height = CAM_H;
const rawCtx = rawOff.getContext('2d', { willReadFrequently: true })!;

const cal = loadCalibration();
setArmCalibration(cal.armAffine);
const save = () => { saveCalibration(cal); refreshDoneMarks(); };

const camMgr = new CameraManager();
const engine = new WatSimdCVEngine();
const robot = new LineUsDrawingEngine();
let lastRes: CVResult | null = null;

const isSim = () => selCamera.value === 'sim';
const activeQuad = (): QuadPoints => (isSim() ? cal.simQuad : cal.webcamQuad);
const activeIntr = () => (isSim() ? null : getActiveIntrinsics(cal));

// ---------------------------------------------------------------------------
// Steps
// ---------------------------------------------------------------------------
const STEP_TITLES: Record<number, string> = {
  1: '1. CAMERA FOCUS',
  2: '2. LENS CORRECTION (OPTIONAL)',
  3: '3. PAPER CORNERS (PROJECTION MAPPING)',
  4: '4. INK COLORS',
  5: '5. ARM POSITION',
};
let step = 1;

function setStep(n: number): void {
  step = n;
  document.querySelectorAll<HTMLElement>('.step-body').forEach((el) => el.classList.toggle('active', Number(el.dataset.step) === n));
  document.querySelectorAll<HTMLButtonElement>('.steps button').forEach((b) => b.classList.toggle('active', Number(b.dataset.step) === n));
  $('stepTitle').textContent = STEP_TITLES[n];
  sampleTarget = null;
  pickStep = -1;
  selIdx = -1;
  camCanvas.classList.toggle('clickable', n === 3);
  rectCanvas.classList.toggle('clickable', n === 4 || n === 5);
  // Bigger paper view while clicking dots
  rectCanvas.style.width = n === 5 ? '400px' : '';
  rectCanvas.style.height = n === 5 ? '600px' : '';
  renderInkUi();
}

function refreshDoneMarks(): void {
  const done: Record<number, boolean> = {
    1: !isSim() && Boolean(getCameraFocus(cal, selCamera.value)?.manual),
    2: cal.useIntrinsics && Boolean(cal.intrinsics),
    3: !isSim() && JSON.stringify(cal.webcamQuad) !== JSON.stringify(DEFAULT_CALIBRATION.webcamQuad),
    4: false,
    5: cal.armAffine !== null,
  };
  document.querySelectorAll<HTMLButtonElement>('.steps button').forEach((b) => b.classList.toggle('done', done[Number(b.dataset.step)]));
}

document.querySelectorAll<HTMLButtonElement>('.steps button').forEach((b) => {
  b.onclick = () => setStep(Number(b.dataset.step));
});

// ---------------------------------------------------------------------------
// Camera + 1. focus
// ---------------------------------------------------------------------------
const focusCtl = mountFocusControl({ camMgr, getDeviceId: () => selCamera.value, getCal: () => cal, onChange: save });

async function switchCamera(deviceId: string): Promise<void> {
  if (deviceId === 'sim') {
    camMgr.stop();
  } else {
    try {
      await camMgr.start(camVideo, deviceId, CAPTURE_W, CAPTURE_H, 30, getCameraFocus(cal, deviceId));
    } catch (e) {
      alert(`Camera failed: ${(e as Error).message}`);
      selCamera.value = 'sim';
      camMgr.stop();
    }
  }
  cal.cameraDeviceId = selCamera.value;
  save();
  focusCtl.refresh();
  refreshLensUi();
}
selCamera.onchange = () => { void switchCamera(selCamera.value); };
$<HTMLButtonElement>('btnRefreshCams').onclick = () => { void populateCameraSelect(selCamera, camMgr, cal.cameraDeviceId, true); };

/** Simulated rig (no webcam): paper with a red human stroke and a blue plotter dot. */
function renderSimFrame(): void {
  rawCtx.fillStyle = '#222';
  rawCtx.fillRect(0, 0, CAM_W, CAM_H);
  const [tl, tr, br, bl] = cal.simQuad;
  rawCtx.fillStyle = '#f4f4f2';
  rawCtx.beginPath();
  rawCtx.moveTo(tl[0], tl[1]); rawCtx.lineTo(tr[0], tr[1]); rawCtx.lineTo(br[0], br[1]); rawCtx.lineTo(bl[0], bl[1]);
  rawCtx.closePath();
  rawCtx.fill();
  const cx = (tl[0] + tr[0] + br[0] + bl[0]) / 4;
  const cy = (tl[1] + tr[1] + br[1] + bl[1]) / 4;
  rawCtx.strokeStyle = '#0a2090'; // human (blue)
  rawCtx.lineWidth = 5 * UI;
  rawCtx.beginPath(); rawCtx.arc(cx - 20 * UI, cy - 30 * UI, 40 * UI, -2.4, -0.6); rawCtx.stroke();
  rawCtx.fillStyle = '#c81e1e'; // plotter (red)
  rawCtx.beginPath(); rawCtx.arc(cx + 40 * UI, cy + 60 * UI, 6 * UI, 0, Math.PI * 2); rawCtx.fill();
}

// ---------------------------------------------------------------------------
// 2. Lens (optional)
// ---------------------------------------------------------------------------
const chkUseLens = $<HTMLInputElement>('chkUseLens');
const btnSolve = $<HTMLButtonElement>('btnSolve');
let lensPoses: Corners[] = [];
let lensCorners: Corners | null = null; // live detection (~5 Hz), only a preview
let lastLensDetect = 0;
/**
 * Capture-still-and-verify: CAPTURE STILL freezes one frame and detects the board on it; the user checks
 * the overlay and KEEPs or RETAKEs it. No automatic stillness detection (the camera itself drifts ~1-2 px/s
 * at 720p, which made "wait until still" unreliable).
 */
let still: { image: ImageData; corners: Corners | null } | null = null;

function refreshLensUi(msg?: string): void {
  chkUseLens.checked = cal.useIntrinsics && Boolean(cal.intrinsics);
  chkUseLens.disabled = !cal.intrinsics;
  $<HTMLButtonElement>('btnDownloadLens').disabled = !cal.intrinsics;
  btnSolve.disabled = lensPoses.length < 5 || still !== null;
  $<HTMLButtonElement>('btnCapture').disabled = isSim() || still !== null;
  $<HTMLButtonElement>('btnKeep').disabled = !still?.corners;
  $<HTMLButtonElement>('btnRetake').disabled = !still;
  const intr = cal.intrinsics;
  $('lensStatus').textContent = msg ?? (isSim()
    ? 'Lens calibration needs a real webcam.'
    : `Kept ${lensPoses.length} pose(s) (need 5+, 6-8 recommended). ` +
      (intr ? `Current: ${intr.width}x${intr.height}, k1=${intr.k1.toFixed(3)}, k2=${intr.k2.toFixed(3)}, RMS ${intr.rmsError.toFixed(2)} px.` : 'No lens correction yet.'));
}

$<HTMLButtonElement>('btnCapture').onclick = () => {
  if (isSim()) return;
  const image = rawCtx.getImageData(0, 0, CAM_W, CAM_H);
  still = { image, corners: detectChessboardCorners(image.data, CAM_W, CAM_H, DEFAULT_BOARD_SPEC) };
  refreshLensUi(still.corners
    ? 'Check the still: every dot on a square corner, rows joined in order (red = first). KEEP or RETAKE.'
    : 'Chessboard not found in this still (blurred, cut off or glare?). RETAKE.');
};
$<HTMLButtonElement>('btnKeep').onclick = () => {
  if (!still?.corners) return;
  const corners = still.corners;
  const minDist = Math.min(...lensPoses.map((p) => poseDistancePx(p, corners)));
  still = null;
  if (minDist < 0.04 * CAM_W) {
    refreshLensUi('Not kept: too similar to an earlier pose — tilt or move the board more, then CAPTURE STILL.');
    return;
  }
  lensPoses.push(corners);
  refreshLensUi(`Kept pose ${lensPoses.length}. Tilt the board differently (~20-40 deg, also near the frame edges) and CAPTURE STILL again.`);
};
$<HTMLButtonElement>('btnRetake').onclick = () => {
  still = null;
  refreshLensUi();
};

/** Overlay detected corners: rows joined in order, first corner red. */
function drawBoardCorners(corners: Corners, strong: boolean): void {
  const cols = DEFAULT_BOARD_SPEC.innerCols;
  cctx.strokeStyle = strong ? '#1d4ed8' : 'rgba(29,78,216,0.5)';
  cctx.lineWidth = (strong ? 1.5 : 1) * UI;
  for (let r = 0; r < DEFAULT_BOARD_SPEC.innerRows; r++) {
    cctx.beginPath();
    for (let c = 0; c < cols; c++) {
      const [x, y] = corners[r * cols + c];
      if (c === 0) cctx.moveTo(x, y); else cctx.lineTo(x, y);
    }
    cctx.stroke();
  }
  corners.forEach(([x, y], k) => {
    cctx.fillStyle = k === 0 ? '#c81e1e' : '#1d4ed8';
    cctx.beginPath(); cctx.arc(x, y, (k === 0 ? 4 : 3) * UI, 0, Math.PI * 2); cctx.fill();
  });
}

btnSolve.onclick = () => {
  try {
    cal.intrinsics = calibrateCameraZhang(lensPoses, DEFAULT_BOARD_SPEC, CAM_W, CAM_H);
    cal.useIntrinsics = true;
    save();
    const rms = cal.intrinsics.rmsError;
    refreshLensUi(`Solved (RMS ${rms.toFixed(2)} px) and enabled. ` +
      (rms > 1 ? 'RMS is high — CLEAR and recapture with steadier, more varied tilts. ' : '') + 'Redo step 5 (arm) afterwards.');
  } catch (e) {
    refreshLensUi(`Solve failed: ${(e as Error).message}`);
  }
};
$<HTMLButtonElement>('btnClearLens').onclick = () => {
  lensPoses = [];
  still = null;
  cal.intrinsics = null;
  cal.useIntrinsics = false;
  save();
  refreshLensUi();
};
$<HTMLButtonElement>('btnDownloadLens').onclick = () => {
  const intr = cal.intrinsics;
  if (!intr) return;
  const body = JSON.stringify({ ...intr, board: DEFAULT_BOARD_SPEC }, null, 2) + '\n';
  const url = URL.createObjectURL(new Blob([body], { type: 'application/json' }));
  const a = document.createElement('a');
  a.href = url;
  a.download = `plotter-alive-intrinsics-${intr.width}x${intr.height}.json`;
  a.click();
  URL.revokeObjectURL(url);
};
chkUseLens.onchange = () => { cal.useIntrinsics = chkUseLens.checked; save(); refreshLensUi(); };

// ---------------------------------------------------------------------------
// 3. Paper corners
// ---------------------------------------------------------------------------
const btnPick4 = $<HTMLButtonElement>('btnPick4');
const CORNER_NAMES = ['TOP-LEFT', 'TOP-RIGHT', 'BOTTOM-RIGHT', 'BOTTOM-LEFT'];
let pickStep = -1;
let dragIdx = -1; // corner being dragged on the camera view
let selIdx = -1; // corner the magnifier is locked to (-1: magnifier follows the cursor)
let hoverPt: [number, number] = [CAM_W / 2, CAM_H / 2];

// Magnifier: LOUPE_SRC x LOUPE_SRC camera px shown on the LOUPE_PX canvas (6x).
const LOUPE_PX = 192;
const LOUPE_SRC = 32;
const LOUPE_ZOOM = LOUPE_PX / LOUPE_SRC;
const loupeCanvas = $<HTMLCanvasElement>('loupeCanvas');
let loupeDrag: { startX: number; startY: number; corner: [number, number]; view: [number, number] } | null = null;

function paperStatus(msg: string): void { $('paperStatus').textContent = msg; }

function camPoint(ev: PointerEvent): [number, number] {
  const r = camCanvas.getBoundingClientRect();
  return [
    Math.max(0, Math.min(CAM_W - 1, Math.round((ev.clientX - r.left) * (CAM_W / r.width)))),
    Math.max(0, Math.min(CAM_H - 1, Math.round((ev.clientY - r.top) * (CAM_H / r.height)))),
  ];
}

const fmt = ([x, y]: [number, number]) => `(${x.toFixed(2)}, ${y.toFixed(2)})`;
function selectCorner(i: number): void {
  selIdx = i;
  paperStatus(i < 0 ? '' : `${CORNER_NAMES[i]} selected ${fmt(activeQuad()[i])}. Drag inside the magnifier ` +
    '(or use the arrow keys) to fine-tune; click another corner to switch.');
}

btnPick4.onclick = () => {
  pickStep = 0;
  selIdx = -1;
  paperStatus(`Click corner 1/4: ${CORNER_NAMES[0]}.`);
};
camCanvas.addEventListener('pointerdown', (ev) => {
  if (step !== 3) return;
  const pt = camPoint(ev);
  hoverPt = pt;
  const q = activeQuad();
  if (pickStep >= 0) {
    q[pickStep] = pt;
    const just = pickStep;
    pickStep++;
    if (pickStep >= 4) {
      pickStep = -1;
      save();
      selectCorner(just);
    } else {
      paperStatus(`Click corner ${pickStep + 1}/4: ${CORNER_NAMES[pickStep]}.`);
    }
    return;
  }
  dragIdx = q.findIndex(([qx, qy]) => Math.hypot(qx - pt[0], qy - pt[1]) < 16 * UI);
  if (dragIdx >= 0) {
    selectCorner(dragIdx);
    camCanvas.setPointerCapture(ev.pointerId);
  }
});
camCanvas.addEventListener('pointermove', (ev) => {
  if (step !== 3) return;
  hoverPt = camPoint(ev);
  if (dragIdx >= 0) activeQuad()[dragIdx] = hoverPt;
});
camCanvas.addEventListener('pointerup', () => {
  if (dragIdx >= 0) { const i = dragIdx; dragIdx = -1; save(); selectCorner(i); }
});

// Fine-tuning inside the magnifier: drag moves the selected corner at 1/LOUPE_ZOOM of the mouse motion
// (sub-pixel). The view stays put while dragging and recentres on release.
loupeCanvas.addEventListener('pointerdown', (ev) => {
  if (step !== 3 || selIdx < 0) return;
  const c = activeQuad()[selIdx];
  loupeDrag = { startX: ev.clientX, startY: ev.clientY, corner: [c[0], c[1]], view: [c[0], c[1]] };
  loupeCanvas.setPointerCapture(ev.pointerId);
});
loupeCanvas.addEventListener('pointermove', (ev) => {
  if (!loupeDrag || selIdx < 0) return;
  const r = loupeCanvas.getBoundingClientRect();
  const k = (LOUPE_PX / r.width) / LOUPE_ZOOM; // screen px -> camera px
  const x = loupeDrag.corner[0] + (ev.clientX - loupeDrag.startX) * k;
  const y = loupeDrag.corner[1] + (ev.clientY - loupeDrag.startY) * k;
  activeQuad()[selIdx] = [Math.max(0, Math.min(CAM_W - 1, x)), Math.max(0, Math.min(CAM_H - 1, y))];
});
const endLoupeDrag = () => {
  if (!loupeDrag) return;
  loupeDrag = null;
  save();
  selectCorner(selIdx);
};
loupeCanvas.addEventListener('pointerup', endLoupeDrag);
loupeCanvas.addEventListener('pointercancel', endLoupeDrag);

// Arrow keys nudge the selected corner by 0.25 camera px (Shift: 2 px)
window.addEventListener('keydown', (ev) => {
  if (step !== 3 || selIdx < 0 || !ev.key.startsWith('Arrow')) return;
  if ((ev.target as HTMLElement)?.closest?.('input, select, textarea')) return;
  const d = ev.shiftKey ? 2 : 0.25;
  const c = activeQuad()[selIdx];
  const nx = c[0] + (ev.key === 'ArrowLeft' ? -d : ev.key === 'ArrowRight' ? d : 0);
  const ny = c[1] + (ev.key === 'ArrowUp' ? -d : ev.key === 'ArrowDown' ? d : 0);
  activeQuad()[selIdx] = [Math.max(0, Math.min(CAM_W - 1, nx)), Math.max(0, Math.min(CAM_H - 1, ny))];
  ev.preventDefault();
  save();
  selectCorner(selIdx);
});

function drawQuadOverlay(editing: boolean): void {
  const q = activeQuad();
  cctx.strokeStyle = editing ? '#000' : 'rgba(0,0,0,0.35)';
  cctx.lineWidth = (editing ? 1.5 : 1) * UI;
  cctx.beginPath();
  cctx.moveTo(q[0][0], q[0][1]);
  for (let i = 1; i < 4; i++) cctx.lineTo(q[i][0], q[i][1]);
  cctx.closePath();
  cctx.stroke();
  if (!editing) return;
  // Hollow handles so the paper corner itself stays visible; selected / active corner in red
  for (let i = 0; i < 4; i++) {
    const hot = i === selIdx || i === dragIdx || i === pickStep;
    cctx.strokeStyle = hot ? '#c81e1e' : '#000';
    cctx.lineWidth = (hot ? 2 : 1.5) * UI;
    cctx.strokeRect(q[i][0] - 6 * UI, q[i][1] - 6 * UI, 12 * UI, 12 * UI);
  }
  cctx.lineWidth = 1.5 * UI;

  // Magnifier: locked to the selected corner (view frozen while dragging inside it), else follows the cursor
  const view = loupeDrag ? loupeDrag.view : selIdx >= 0 ? q[selIdx] : hoverPt;
  const half = LOUPE_SRC / 2;
  loupeCtx.fillStyle = '#000';
  loupeCtx.fillRect(0, 0, LOUPE_PX, LOUPE_PX);
  loupeCtx.imageSmoothingEnabled = false;
  loupeCtx.drawImage(rawOff, view[0] - half, view[1] - half, LOUPE_SRC, LOUPE_SRC, 0, 0, LOUPE_PX, LOUPE_PX);
  if (selIdx >= 0) {
    // Corner marker at its (sub-pixel) position within the view
    const mx = (q[selIdx][0] - (view[0] - half)) * LOUPE_ZOOM;
    const my = (q[selIdx][1] - (view[1] - half)) * LOUPE_ZOOM;
    loupeCtx.strokeStyle = '#c81e1e';
    loupeCtx.lineWidth = 1;
    loupeCtx.beginPath();
    loupeCtx.moveTo(mx, 0); loupeCtx.lineTo(mx, LOUPE_PX);
    loupeCtx.moveTo(0, my); loupeCtx.lineTo(LOUPE_PX, my);
    loupeCtx.stroke();
    loupeCtx.beginPath(); loupeCtx.arc(mx, my, 6, 0, Math.PI * 2); loupeCtx.stroke();
  } else {
    loupeCtx.strokeStyle = 'rgba(200,30,30,0.6)';
    loupeCtx.beginPath();
    loupeCtx.moveTo(LOUPE_PX / 2, 0); loupeCtx.lineTo(LOUPE_PX / 2, LOUPE_PX);
    loupeCtx.moveTo(0, LOUPE_PX / 2); loupeCtx.lineTo(LOUPE_PX, LOUPE_PX / 2);
    loupeCtx.stroke();
  }
  loupeCanvas.style.cursor = selIdx >= 0 ? (loupeDrag ? 'grabbing' : 'grab') : 'default';
}

// ---------------------------------------------------------------------------
// 4. Ink colors
// ---------------------------------------------------------------------------
type InkTarget = 'human' | 'plotter';
let sampleTarget: InkTarget | null = null;
let dragCircle: { cx: number; cy: number; r: number } | null = null;

function renderInkUi(): void {
  for (const [key, rgb] of [['Human', cal.humanInkRgb], ['Plotter', cal.plotterInkRgb]] as const) {
    $(`sw${key}`).style.background = rgbToHex(rgb);
    $(`txt${key}`).textContent = `${rgbToHex(rgb)} (${rgb.join(',')})`;
  }
  $('btnSampleHuman').classList.toggle('active', sampleTarget === 'human');
  $('btnSamplePlotter').classList.toggle('active', sampleTarget === 'plotter');
}
const inkStatus = (msg: string) => { $('inkStatus').textContent = msg; };
const armSampling = (t: InkTarget) => {
  sampleTarget = sampleTarget === t ? null : t;
  inkStatus(sampleTarget ? `Drag a circle over the ${sampleTarget.toUpperCase()} ink on the RECTIFIED view.` : '');
  renderInkUi();
};
$<HTMLButtonElement>('btnSampleHuman').onclick = () => armSampling('human');
$<HTMLButtonElement>('btnSamplePlotter').onclick = () => armSampling('plotter');
$<HTMLButtonElement>('btnDefaultInk').onclick = () => {
  cal.humanInkRgb = [...DEFAULT_INK_COLORS.human];
  cal.plotterInkRgb = [...DEFAULT_INK_COLORS.plotter];
  save();
  engine.resetPersistence();
  inkStatus('Restored default colors (blue human, red plotter).');
  renderInkUi();
};
$<HTMLButtonElement>('btnClearLatch').onclick = () => {
  engine.resetPersistence();
  inkStatus('Cleared latched ink.');
};

function rectPoint(ev: PointerEvent): [number, number] {
  const r = rectCanvas.getBoundingClientRect();
  return [((ev.clientX - r.left) / r.width) * W, ((ev.clientY - r.top) / r.height) * H];
}

rectCanvas.addEventListener('pointerdown', (ev) => {
  const [x, y] = rectPoint(ev);
  if (step === 4 && sampleTarget) {
    dragCircle = { cx: x, cy: y, r: 0 };
    rectCanvas.setPointerCapture(ev.pointerId);
  } else if (step === 5) {
    placeTouchdown({ x: x / PX_PER_MM, y: y / PX_PER_MM });
  }
});
rectCanvas.addEventListener('pointerleave', () => { armHover = null; });
rectCanvas.addEventListener('pointermove', (ev) => {
  if (step === 5) armHover = rectPoint(ev);
  if (!dragCircle) return;
  const [x, y] = rectPoint(ev);
  dragCircle.r = Math.hypot(x - dragCircle.cx, y - dragCircle.cy);
});
rectCanvas.addEventListener('pointerup', () => {
  if (!dragCircle || !sampleTarget || !lastRes) { dragCircle = null; return; }
  const rgb = sampleInkColor(lastRes.warpRgba, W, H, dragCircle.cx, dragCircle.cy, Math.max(dragCircle.r, PX_PER_MM));
  dragCircle = null;
  if (!rgb) return;
  if (sampleTarget === 'human') cal.humanInkRgb = rgb; else cal.plotterInkRgb = rgb;
  save();
  engine.resetPersistence();
  inkStatus(`Saved ${sampleTarget.toUpperCase()} ink ${rgbToHex(rgb)}.`);
  sampleTarget = null;
  renderInkUi();
});

// ---------------------------------------------------------------------------
// 5. Arm position (manual touchdown: no CV detection of the dots)
// ---------------------------------------------------------------------------
const inpUrl = $<HTMLInputElement>('inpUrl');
const btnConnect = $<HTMLButtonElement>('btnConnect');
const btnArmCal = $<HTMLButtonElement>('btnArmCal');
const btnArmVerify = $<HTMLButtonElement>('btnArmVerify');
const armResult = $<HTMLPreElement>('armResult');
inpUrl.value = cal.endpointUrl;

interface ArmRun {
  mode: 'calibrate' | 'verify';
  targets: Point2D[]; // intended paper mm (the printed crosshairs for CALIBRATE)
  commanded: Array<Point2D | null>; // machine mm the arm was sent to for each point
  measured: Array<Point2D | null>; // paper mm where the user saw the pen touch down (clicked)
  done?: boolean;
}
let armRun: ArmRun | null = null;
let armHover: [number, number] | null = null; // cursor over the RECTIFIED view (raster px), for the magnifier
let armBusy = false;

const connected = () => robot.transport?.state === 'CONNECTED';
function setArmButtons(): void {
  btnConnect.textContent = connected() ? 'DISCONNECT' : 'CONNECT';
  btnArmCal.disabled = !connected() || armBusy;
  btnArmVerify.disabled = !connected() || armBusy;
  $<HTMLButtonElement>('btnLvlGo').disabled = !connected() || armBusy;
  $<HTMLButtonElement>('btnArmCenter').disabled = !connected() || armBusy;
  $<HTMLButtonElement>('btnArmPen').disabled = !connected() || armBusy;
  $<HTMLButtonElement>('btnLvlApply').disabled = !connected() || armBusy;
}

function describeArm(): string {
  if (!cal.armAffine) return 'Arm mapping: NOMINAL (not calibrated).';
  const [a, b, c, d, e, f] = cal.armAffine;
  const rot = (Math.atan2(d, a) * 180) / Math.PI;
  const sx = Math.hypot(a, d);
  const sy = Math.hypot(b, e);
  return `Arm mapping: CALIBRATED (fit RMS ${cal.armFitRmsMm?.toFixed(2)} mm` +
    (cal.armVerifyMaxMm !== null ? `, verified max error ${cal.armVerifyMaxMm.toFixed(2)} mm` : ', not verified') + ')\n' +
    `  paper origin at machine (${c.toFixed(2)}, ${f.toFixed(2)}) mm, rotation ${rot.toFixed(2)} deg, scale ${sx.toFixed(3)} x ${sy.toFixed(3)}`;
}
const armStatus = (msg = '') => { armResult.textContent = `${describeArm()}${msg ? `\n\n${msg}` : ''}`; };

$<HTMLButtonElement>('btnFind').onclick = async () => {
  armStatus('Scanning the network for a Line-us...');
  try {
    const data = (await (await fetch('/api/discover-lineus')).json()) as { devices?: Array<{ wsUrl: string; name: string }> };
    if (data.devices?.length) {
      inpUrl.value = data.devices[0].wsUrl;
      armStatus(`Found ${data.devices[0].name} at ${data.devices[0].wsUrl}.`);
    } else {
      armStatus('No Line-us found. Type its address (ws://<ip>:1337) or use the emulator (ws://localhost:1338).');
    }
  } catch (e) {
    armStatus(`Discovery failed: ${(e as Error).message}`);
  }
};

btnConnect.onclick = async () => {
  if (connected()) {
    robot.transport?.disconnect();
    robot.attach(null);
    $('connState').textContent = '[DISCONNECTED]';
    setArmButtons();
    return;
  }
  cal.endpointUrl = inpUrl.value.trim();
  save();
  const t = new WebSocketLineUsTransport(cal.endpointUrl, { commandTimeoutMs: 6000 });
  $('connState').textContent = '[CONNECTING...]';
  try {
    const hello = await t.connect();
    robot.attach(t);
    await robot.applyMotionSettings(6, true);
    await robot.syncPosition();
    $('connState').textContent = `[CONNECTED: ${hello.name}]`;
    setNavStatus(`// connected to ${hello.name}`);
  } catch (e) {
    t.disconnect();
    robot.attach(null);
    $('connState').textContent = `[ERROR: ${(e as Error).message}]`;
  }
  setArmButtons();
};

const sleep = (ms: number) => new Promise((r) => setTimeout(r, ms));
async function waitRobotIdle(timeoutMs = 180_000): Promise<void> {
  const t0 = performance.now();
  while ((robot.running || robot.queue.length > 0) && performance.now() - t0 < timeoutMs) await sleep(100);
}

/** Lift the pen if needed and travel to point k (through the current arm mapping). */
async function goToPoint(k: number): Promise<void> {
  const run = armRun;
  if (!run) return;
  armBusy = true;
  setArmButtons();
  const t = run.targets[k];
  if (robot.penDown) await robot.setPen(false);
  run.commanded[k] = paperToMachine(t.x, t.y);
  robot.moveTo(t, false);
  await waitRobotIdle();
  armBusy = false;
  setArmButtons();
  continueArmRun();
}

function startArmRun(mode: ArmRun['mode'], targets: Point2D[]): void {
  armRun = { mode, targets, commanded: targets.map(() => null), measured: targets.map(() => null) };
  void goToPoint(0);
}

/** The user clicked where the pen touched down for the current point. */
function placeTouchdown(p: Point2D): void {
  const run = armRun;
  if (!run || run.done || armBusy) return;
  const k = run.measured.indexOf(null);
  if (k < 0) return;
  run.measured[k] = p;
  if (k + 1 < run.targets.length) void goToPoint(k + 1);
  else continueArmRun();
}

function undoPoint(): void {
  const run = armRun;
  if (!run || run.done || armBusy) return;
  const prev = run.measured.indexOf(null) - 1;
  if (prev < 0) return;
  run.measured[prev] = null;
  void goToPoint(prev);
}

function continueArmRun(): void {
  const run = armRun;
  $<HTMLButtonElement>('btnArmUndo').disabled = !run || !!run.done || armBusy || run.measured[0] === null;
  if (!run) return;
  const k = run.measured.indexOf(null);
  if (k >= 0) {
    armStatus(`Point ${k + 1} of ${run.targets.length}: the arm is above ${run.mode === 'calibrate' ? 'crosshair' : 'point'} #${k + 1}.\n` +
      'Press PEN DOWN, then PEN UP (repeat if needed). Then click exactly where the pen touched on the\n' +
      'RECTIFIED view (use the magnifier). The arm then moves to the next point. UNDO goes back one point.');
    return;
  }
  if (robot.penDown) void robot.setPen(false);
  const targets = run.targets;
  const commanded = run.commanded as Point2D[];
  const measured = run.measured as Point2D[];
  if (run.mode === 'calibrate') {
    try {
      const fit = fitAffine(measured, commanded);
      cal.armAffine = fit.affine;
      cal.armFitRmsMm = fit.rmsMm;
      cal.armVerifyMaxMm = null;
      setArmCalibration(fit.affine);
      save();
      armStatus(`Calibrated from ${measured.length} touchdowns. Residuals (mm): ${fit.residualsMm.map((r) => r.toFixed(2)).join(' ')}\n` +
        (fit.maxMm > 1 ? 'Some residuals exceed 1 mm — a click may be off, or the paper moved. Run CALIBRATE again.\n' : '') +
        'Now press VERIFY.');
    } catch (e) {
      armStatus(`Fit failed: ${(e as Error).message}`);
    }
  } else {
    const errs = measured.map((m, i) => Math.hypot(m.x - targets[i].x, m.y - targets[i].y));
    const max = Math.max(...errs);
    cal.armVerifyMaxMm = max;
    save();
    armStatus(`Error per touchdown (mm): ${errs.map((e) => e.toFixed(2)).join(' ')}\n` +
      (max <= 0.5 ? 'PASS: camera and arm overlap within 0.5 mm.' : max <= 1.0 ? 'OK: within 1 mm.' : 'FAIL: over 1 mm — run CALIBRATE again.'));
  }
  run.done = true;
  $<HTMLButtonElement>('btnArmUndo').disabled = true;
}

// Manual jog: travel pen-up to the centre of the drawing area, then pen up/down in place
const PAPER_CENTER = { x: 30, y: 45 };
$<HTMLButtonElement>('btnArmCenter').onclick = async () => {
  if (robot.penDown) await robot.setPen(false); // never drag a line to the centre
  robot.moveTo(PAPER_CENTER, false);
};
$<HTMLButtonElement>('btnArmPen').onclick = () => { void robot.setPen(!robot.penDown); };
robot.onChange(() => {
  $('btnArmPen').textContent = robot.penDown ? 'PEN: DOWN (click to lift)' : 'PEN: UP (click to lower)';
  const p = robot.armPos;
  $('armPos').textContent = p ? `arm at paper (${p.x.toFixed(1)}, ${p.y.toFixed(1)}) mm${robot.running ? ' — moving' : ''}` : '';
});

btnArmCal.onclick = () => startArmRun('calibrate', calibrationTargets());
btnArmVerify.onclick = () => startArmRun('verify', verificationTargets());
$<HTMLButtonElement>('btnArmUndo').onclick = undoPoint;
$<HTMLButtonElement>('btnArmReset').onclick = () => {
  cal.armAffine = null;
  cal.armFitRmsMm = null;
  cal.armVerifyMaxMm = null;
  setArmCalibration(null);
  armRun = null;
  save();
  armStatus();
};

// Pen height (G31)
const lvl = (c: string) => Number($<HTMLInputElement>(`lvl${c}`).value) || 0;
$<HTMLButtonElement>('btnLvlGo').onclick = () => {
  const c = $<HTMLSelectElement>('selLvlCorner').value as LevelCorner;
  void robot.moveToLevelCorner(c, lvl(c));
};
$<HTMLButtonElement>('btnLvlApply').onclick = async () => {
  const n = await robot.applyZLevel(lvl('TL'), lvl('TR'), lvl('BR'), lvl('BL'));
  for (const [c, v] of Object.entries({ TL: n.tl, TR: n.tr, BR: n.br, BL: n.bl })) $<HTMLInputElement>(`lvl${c}`).value = String(v);
  armStatus(`Applied pen height G31 S${n.tl};${n.tr};${n.br};${n.bl}.`);
};

function drawArmOverlay(): void {
  const s = PX_PER_MM;
  const r = CALIBRATION_REGION;
  rectCtx.save();
  rectCtx.setLineDash([4, 3]);
  rectCtx.strokeStyle = 'rgba(0,0,0,0.6)';
  rectCtx.strokeRect(r.x0 * s, r.y0 * s, (r.x1 - r.x0) * s, (r.y1 - r.y0) * s);
  rectCtx.setLineDash([]);
  const targets = armRun?.targets ?? calibrationTargets();
  const next = armRun && !armRun.done ? armRun.measured.indexOf(null) : -1;
  rectCtx.font = 'bold 12px monospace';
  rectCtx.lineWidth = 1.5;
  targets.forEach((t, i) => {
    const m = armRun?.measured[i];
    if (i === next) {
      rectCtx.strokeStyle = '#c81e1e';
      rectCtx.beginPath(); rectCtx.arc(t.x * s, t.y * s, 3 * s, 0, Math.PI * 2); rectCtx.stroke();
    }
    rectCtx.fillStyle = i === next ? '#c81e1e' : '#000';
    rectCtx.fillText(String(i + 1), t.x * s + 3 * s, t.y * s - 2 * s);
    if (m) {
      // clicked centre: small blue cross + line from where it was aimed
      rectCtx.strokeStyle = '#1d4ed8';
      rectCtx.beginPath();
      rectCtx.moveTo(m.x * s - 6, m.y * s); rectCtx.lineTo(m.x * s + 6, m.y * s);
      rectCtx.moveTo(m.x * s, m.y * s - 6); rectCtx.lineTo(m.x * s, m.y * s + 6);
      rectCtx.moveTo(t.x * s, t.y * s); rectCtx.lineTo(m.x * s, m.y * s);
      rectCtx.stroke();
    }
  });
  rectCtx.restore();
}

// ---------------------------------------------------------------------------
// Printing
// ---------------------------------------------------------------------------
$('printRegistration').innerHTML =
  `<div class="sheet-half">${REGISTRATION_SVG}</div><div class="sheet-half">${REGISTRATION_SVG}</div>`;
$('printChessboard').innerHTML = buildPrintableChessboardSvg(DEFAULT_BOARD_SPEC);
const printSheet = (kind: 'registration' | 'chessboard') => { document.body.dataset.print = kind; window.print(); };
$<HTMLButtonElement>('btnPrintSheet').onclick = () => printSheet('registration');
$<HTMLButtonElement>('btnPrintBoard').onclick = () => printSheet('chessboard');

// ---------------------------------------------------------------------------
// Live loop
// ---------------------------------------------------------------------------
function loop(now: number): void {
  if (!isSim() && camVideo.videoWidth) rawCtx.drawImage(camVideo, 0, 0, CAM_W, CAM_H);
  else renderSimFrame();
  cctx.drawImage(rawOff, 0, 0);
  const raw = rawCtx.getImageData(0, 0, CAM_W, CAM_H).data;

  if (engine.ready) {
    const intr = activeIntr();
    lastRes = engine.process(raw, CAM_W, CAM_H, warpHomography(activeQuad(), W, H, intr), {
      workload: 0, inkColors: getInkColors(cal), latchSeconds: cal.inkLatchSeconds, intrinsics: intr,
    });
    rectCtx.putImageData(new ImageData(new Uint8ClampedArray(lastRes.warpRgba), W, H), 0, 0);
    inkCtx.putImageData(new ImageData(new Uint8ClampedArray(lastRes.visRgba), W, H), 0, 0);
    focusCtl.updateSharpness(lastRes.warpRgba, W, H);
  }

  if (step === 2 && !isSim()) {
    if (still) {
      // Frozen frame under review
      cctx.putImageData(still.image, 0, 0);
      if (still.corners) drawBoardCorners(still.corners, true);
      cctx.fillStyle = 'rgba(0,0,0,0.7)';
      cctx.fillRect(0, 0, 150 * UI, 18 * UI);
      cctx.fillStyle = '#fff';
      cctx.font = `${12 * UI}px monospace`;
      cctx.fillText('STILL - KEEP / RETAKE', 6 * UI, 13 * UI);
    } else {
      if (now - lastLensDetect > 200) {
        lastLensDetect = now;
        lensCorners = detectChessboardCorners(raw, CAM_W, CAM_H, DEFAULT_BOARD_SPEC);
      }
      if (lensCorners) drawBoardCorners(lensCorners, false);
    }
  }
  drawQuadOverlay(step === 3);
  if (step === 4 && dragCircle) {
    rectCtx.setLineDash([3, 2]);
    rectCtx.strokeStyle = '#000';
    rectCtx.beginPath(); rectCtx.arc(dragCircle.cx, dragCircle.cy, Math.max(dragCircle.r, PX_PER_MM), 0, Math.PI * 2); rectCtx.stroke();
    rectCtx.setLineDash([]);
  }
  if (step === 5) {
    drawArmOverlay();
    // 4x magnifier around the cursor (5 x 5 mm of paper)
    const half = 2.5 * PX_PER_MM;
    armLoupeCtx.fillStyle = '#000';
    armLoupeCtx.fillRect(0, 0, 160, 160);
    if (armHover) {
      armLoupeCtx.imageSmoothingEnabled = false;
      armLoupeCtx.drawImage(rectCanvas, armHover[0] - half, armHover[1] - half, half * 2, half * 2, 0, 0, 160, 160);
      armLoupeCtx.strokeStyle = '#c81e1e';
      armLoupeCtx.beginPath();
      armLoupeCtx.moveTo(80, 0); armLoupeCtx.lineTo(80, 160);
      armLoupeCtx.moveTo(0, 80); armLoupeCtx.lineTo(160, 80);
      armLoupeCtx.stroke();
    }
  }
  requestAnimationFrame(loop);
}

(async () => {
  await populateCameraSelect(selCamera, camMgr, cal.cameraDeviceId, false);
  await engine.initFromUrl('/cv_hand_simd.wasm');
  engine.configure(W, H);
  if (!isSim()) await switchCamera(selCamera.value);
  setStep(1);
  refreshLensUi();
  refreshDoneMarks();
  setArmButtons();
  armStatus();
  requestAnimationFrame(loop);
})();
