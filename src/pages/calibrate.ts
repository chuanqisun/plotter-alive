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
  type CVResult,
  type QuadPoints,
} from '../cv/index.ts';
import {
  CALIBRATION_REGION,
  LineUsDrawingEngine,
  WebSocketLineUsTransport,
  calibrationTargets,
  dotStroke,
  findNewInkBlobs,
  fitAffine,
  matchBlobsToTargets,
  paperToMachine,
  setArmCalibration,
  verificationTargets,
  type LevelCorner,
  type Point2D,
} from '../robotics/index.ts';
import { mountFocusControl } from '../ui/focus-control.ts';
import { mountNav, setNavStatus } from '../ui/nav.ts';

mountNav('calibrate', '// camera, lens, paper, ink & arm calibration');

const CAM_W = 480;
const CAM_H = 360;
const W = 240; // rectified paper raster (4 px/mm)
const H = 360;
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
  camCanvas.classList.toggle('clickable', n === 3);
  rectCanvas.classList.toggle('clickable', n === 4 || n === 5);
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
      await camMgr.start(camVideo, deviceId, CAM_W, CAM_H, 30, getCameraFocus(cal, deviceId));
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
  rawCtx.strokeStyle = '#c81e1e';
  rawCtx.lineWidth = 5;
  rawCtx.beginPath(); rawCtx.arc(cx - 20, cy - 30, 40, -2.4, -0.6); rawCtx.stroke();
  rawCtx.fillStyle = '#0a2090';
  rawCtx.beginPath(); rawCtx.arc(cx + 40, cy + 60, 6, 0, Math.PI * 2); rawCtx.fill();
}

// ---------------------------------------------------------------------------
// 2. Lens (optional)
// ---------------------------------------------------------------------------
const chkUseLens = $<HTMLInputElement>('chkUseLens');
const btnSolve = $<HTMLButtonElement>('btnSolve');
let lensPoses: Array<Array<[number, number]>> = [];
let lensCorners: Array<[number, number]> | null = null;
let lastLensDetect = 0;

function refreshLensUi(msg?: string): void {
  chkUseLens.checked = cal.useIntrinsics && Boolean(cal.intrinsics);
  chkUseLens.disabled = !cal.intrinsics;
  btnSolve.disabled = lensPoses.length < 3;
  const intr = cal.intrinsics;
  $('lensStatus').textContent = msg ?? (isSim()
    ? 'Lens calibration needs a real webcam.'
    : `Captured ${lensPoses.length} pose(s) (need 3+). ` +
      (intr ? `Current: k1=${intr.k1.toFixed(3)}, k2=${intr.k2.toFixed(3)}, RMS ${intr.rmsError.toFixed(2)} px.` : 'No lens correction yet.'));
}
$<HTMLButtonElement>('btnCapture').onclick = () => {
  if (!lensCorners) { refreshLensUi('Chessboard not found — hold it flat, fully visible and well lit.'); return; }
  lensPoses.push(lensCorners.map(([x, y]) => [x, y]));
  refreshLensUi();
};
btnSolve.onclick = () => {
  try {
    cal.intrinsics = calibrateCameraZhang(lensPoses, DEFAULT_BOARD_SPEC, CAM_W, CAM_H);
    cal.useIntrinsics = true;
    save();
    refreshLensUi(`Solved (RMS ${cal.intrinsics.rmsError.toFixed(2)} px) and enabled. Redo step 5 (arm) afterwards.`);
  } catch (e) {
    refreshLensUi(`Solve failed: ${(e as Error).message}`);
  }
};
$<HTMLButtonElement>('btnClearLens').onclick = () => {
  lensPoses = [];
  cal.intrinsics = null;
  cal.useIntrinsics = false;
  save();
  refreshLensUi();
};
chkUseLens.onchange = () => { cal.useIntrinsics = chkUseLens.checked; save(); refreshLensUi(); };

// ---------------------------------------------------------------------------
// 3. Paper corners
// ---------------------------------------------------------------------------
const btnPick4 = $<HTMLButtonElement>('btnPick4');
const CORNER_NAMES = ['TOP-LEFT', 'TOP-RIGHT', 'BOTTOM-RIGHT', 'BOTTOM-LEFT'];
let pickStep = -1;
let dragIdx = -1;
let hoverPt: [number, number] = [CAM_W / 2, CAM_H / 2];

function paperStatus(msg: string): void { $('paperStatus').textContent = msg; }

function camPoint(ev: PointerEvent): [number, number] {
  const r = camCanvas.getBoundingClientRect();
  return [
    Math.max(0, Math.min(CAM_W - 1, Math.round((ev.clientX - r.left) * (CAM_W / r.width)))),
    Math.max(0, Math.min(CAM_H - 1, Math.round((ev.clientY - r.top) * (CAM_H / r.height)))),
  ];
}

btnPick4.onclick = () => {
  pickStep = 0;
  paperStatus(`Click corner 1/4: ${CORNER_NAMES[0]}.`);
};
camCanvas.addEventListener('pointerdown', (ev) => {
  if (step !== 3) return;
  const pt = camPoint(ev);
  hoverPt = pt;
  const q = activeQuad();
  if (pickStep >= 0) {
    q[pickStep] = pt;
    pickStep++;
    if (pickStep >= 4) {
      pickStep = -1;
      save();
      paperStatus('Saved. Drag any corner to fine-tune.');
    } else {
      paperStatus(`Click corner ${pickStep + 1}/4: ${CORNER_NAMES[pickStep]}.`);
    }
    return;
  }
  dragIdx = q.findIndex(([qx, qy]) => Math.hypot(qx - pt[0], qy - pt[1]) < 16);
  if (dragIdx >= 0) camCanvas.setPointerCapture(ev.pointerId);
});
camCanvas.addEventListener('pointermove', (ev) => {
  if (step !== 3) return;
  hoverPt = camPoint(ev);
  if (dragIdx >= 0) activeQuad()[dragIdx] = hoverPt;
});
camCanvas.addEventListener('pointerup', () => {
  if (dragIdx >= 0) { dragIdx = -1; save(); paperStatus('Saved.'); }
});

function drawQuadOverlay(editing: boolean): void {
  const q = activeQuad();
  cctx.strokeStyle = editing ? '#000' : 'rgba(0,0,0,0.35)';
  cctx.lineWidth = editing ? 1.5 : 1;
  cctx.beginPath();
  cctx.moveTo(q[0][0], q[0][1]);
  for (let i = 1; i < 4; i++) cctx.lineTo(q[i][0], q[i][1]);
  cctx.closePath();
  cctx.stroke();
  if (!editing) return;
  for (let i = 0; i < 4; i++) {
    cctx.fillStyle = dragIdx === i || pickStep === i ? '#000' : '#fff';
    cctx.fillRect(q[i][0] - 5, q[i][1] - 5, 10, 10);
    cctx.strokeRect(q[i][0] - 5, q[i][1] - 5, 10, 10);
  }
  // 4x magnifier around the cursor / dragged corner
  const [lx, ly] = dragIdx >= 0 ? q[dragIdx] : hoverPt;
  loupeCtx.fillStyle = '#fff';
  loupeCtx.fillRect(0, 0, 128, 128);
  loupeCtx.imageSmoothingEnabled = false;
  loupeCtx.drawImage(rawOff, lx - 16, ly - 16, 32, 32, 0, 0, 128, 128);
  loupeCtx.strokeStyle = '#000';
  loupeCtx.beginPath();
  loupeCtx.moveTo(64, 0); loupeCtx.lineTo(64, 128);
  loupeCtx.moveTo(0, 64); loupeCtx.lineTo(128, 64);
  loupeCtx.stroke();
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
  inkStatus('Restored default colors (red human, blue plotter).');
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
    placeMissingDot({ x: x / PX_PER_MM, y: y / PX_PER_MM });
  }
});
rectCanvas.addEventListener('pointermove', (ev) => {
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
// 5. Arm position (camera closed loop)
// ---------------------------------------------------------------------------
const inpUrl = $<HTMLInputElement>('inpUrl');
const btnConnect = $<HTMLButtonElement>('btnConnect');
const btnArmCal = $<HTMLButtonElement>('btnArmCal');
const btnArmVerify = $<HTMLButtonElement>('btnArmVerify');
const armResult = $<HTMLPreElement>('armResult');
inpUrl.value = cal.endpointUrl;

interface ArmRun {
  mode: 'calibrate' | 'verify';
  targets: Point2D[]; // intended paper mm
  commanded: Point2D[]; // machine mm actually sent
  measured: Array<Point2D | null>; // camera paper mm
}
let armRun: ArmRun | null = null;
let armBusy = false;

const connected = () => robot.transport?.state === 'CONNECTED';
function setArmButtons(): void {
  btnConnect.textContent = connected() ? 'DISCONNECT' : 'CONNECT';
  btnArmCal.disabled = !connected() || armBusy;
  btnArmVerify.disabled = !connected() || armBusy;
  $<HTMLButtonElement>('btnLvlGo').disabled = !connected() || armBusy;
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

/** Draw a dot at each target (through the current arm mapping), park the arm, find the new dots. */
async function drawAndDetect(mode: ArmRun['mode'], targets: Point2D[]): Promise<void> {
  if (!lastRes) return;
  armBusy = true;
  setArmButtons();
  armRun = null;
  const baseline = Uint8Array.from(lastRes.plotterMask);
  const commanded = targets.map((t) => paperToMachine(t.x, t.y));
  armStatus(`Drawing ${targets.length} dots...`);
  for (const t of targets) {
    const pts = dotStroke(t);
    robot.startStroke(pts[0]);
    for (const p of pts.slice(1)) robot.extendStroke(p, 0);
    robot.endStroke(null);
  }
  await waitRobotIdle();
  await robot.home();
  armStatus('Looking for the dots...');
  await sleep(2500); // arm leaves the paper; ink latches
  const blobs = findNewInkBlobs(lastRes.plotterMask, baseline, W, H, PX_PER_MM);
  armRun = { mode, targets, commanded, measured: matchBlobsToTargets(blobs, targets) };
  armBusy = false;
  setArmButtons();
  continueArmRun();
}

function placeMissingDot(p: Point2D): void {
  if (!armRun) return;
  const k = armRun.measured.indexOf(null);
  if (k < 0) return;
  armRun.measured[k] = p;
  continueArmRun();
}

function continueArmRun(): void {
  if (!armRun) return;
  const k = armRun.measured.indexOf(null);
  if (k >= 0) {
    armStatus(`Dot #${k + 1} was not found automatically. Click its center on the RECTIFIED view ` +
      '(the numbered cross shows where it was aimed).');
    return;
  }
  const { targets, commanded } = armRun;
  const measured = armRun.measured as Point2D[];
  if (armRun.mode === 'calibrate') {
    try {
      const fit = fitAffine(measured, commanded);
      cal.armAffine = fit.affine;
      cal.armFitRmsMm = fit.rmsMm;
      cal.armVerifyMaxMm = null;
      setArmCalibration(fit.affine);
      save();
      armStatus(`Calibrated from ${measured.length} dots. Residuals (mm): ${fit.residualsMm.map((r) => r.toFixed(2)).join(' ')}\n` +
        (fit.maxMm > 1 ? 'Some residuals exceed 1 mm — check the paper corners (step 3) and that the paper did not move.\n' : '') +
        'Now press VERIFY on a fresh area.');
    } catch (e) {
      armStatus(`Fit failed: ${(e as Error).message}`);
    }
  } else {
    const errs = measured.map((m, i) => Math.hypot(m.x - targets[i].x, m.y - targets[i].y));
    const max = Math.max(...errs);
    cal.armVerifyMaxMm = max;
    save();
    armStatus(`Camera-measured error per dot (mm): ${errs.map((e) => e.toFixed(2)).join(' ')}\n` +
      (max <= 0.5 ? 'PASS: camera and arm overlap within 0.5 mm.' : max <= 1.0 ? 'OK: within 1 mm.' : 'FAIL: over 1 mm — run CALIBRATE again.'));
  }
}

btnArmCal.onclick = () => { void drawAndDetect('calibrate', calibrationTargets()); };
btnArmVerify.onclick = () => { void drawAndDetect('verify', verificationTargets()); };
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
  rectCtx.font = '9px monospace';
  targets.forEach((t, i) => {
    rectCtx.strokeStyle = '#666';
    rectCtx.beginPath();
    rectCtx.moveTo(t.x * s - 4, t.y * s); rectCtx.lineTo(t.x * s + 4, t.y * s);
    rectCtx.moveTo(t.x * s, t.y * s - 4); rectCtx.lineTo(t.x * s, t.y * s + 4);
    rectCtx.stroke();
    rectCtx.fillStyle = '#000';
    rectCtx.fillText(String(i + 1), t.x * s + 4, t.y * s - 4);
    const m = armRun?.measured[i];
    if (m) {
      rectCtx.strokeStyle = '#1d4ed8';
      rectCtx.beginPath(); rectCtx.arc(m.x * s, m.y * s, 4, 0, Math.PI * 2); rectCtx.stroke();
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
      workload: 0, inkColors: getInkColors(cal), persistFrames: cal.persistFrames, intrinsics: intr,
    });
    rectCtx.putImageData(new ImageData(new Uint8ClampedArray(lastRes.warpRgba), W, H), 0, 0);
    inkCtx.putImageData(new ImageData(new Uint8ClampedArray(lastRes.visRgba), W, H), 0, 0);
    focusCtl.updateSharpness(lastRes.warpRgba, W, H);
  }

  if (step === 2 && !isSim()) {
    if (now - lastLensDetect > 160) {
      lastLensDetect = now;
      lensCorners = detectChessboardCorners(raw, CAM_W, CAM_H, DEFAULT_BOARD_SPEC);
    }
    for (const [x, y] of lensCorners ?? []) {
      cctx.fillStyle = '#1d4ed8';
      cctx.beginPath(); cctx.arc(x, y, 3, 0, Math.PI * 2); cctx.fill();
    }
  }
  drawQuadOverlay(step === 3);
  if (step === 4 && dragCircle) {
    rectCtx.setLineDash([3, 2]);
    rectCtx.strokeStyle = '#000';
    rectCtx.beginPath(); rectCtx.arc(dragCircle.cx, dragCircle.cy, Math.max(dragCircle.r, PX_PER_MM), 0, Math.PI * 2); rectCtx.stroke();
    rectCtx.setLineDash([]);
  }
  if (step === 5) drawArmOverlay();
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
