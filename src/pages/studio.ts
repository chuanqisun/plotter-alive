import {
  CameraManager,
  WatSimdCVEngine,
  getActiveIntrinsics,
  loadCalibration,
  populateCameraSelect,
  saveCalibration,
  solveHomography,
  type CVResult,
  type HomographyMatrix,
  type InkSepMode,
  type QuadPoints,
  type WorkloadId,
} from '../cv/index.ts';
import {
  CameraDelayQueue,
  HARDWARE_PROFILES,
  LineUsHardwareTwin,
  PAPER_H_MM,
  PAPER_W_MM,
  PAPER_X_MIN_MM,
  PAPER_Y_MAX_MM,
  WebSocketLineUsTransport,
  formatG28,
  machineToPaper,
  paperToMachine,
  type HardwareProfile,
  type NetworkProfileId,
} from '../robotics/index.ts';
import {
  createPlannerState,
  planNextSegment,
  type PlannerState,
} from '../prototypes/kinetic-planner.ts';
import { mountNav, setNavStatus } from '../ui/nav.ts';

mountNav('studio', '// loading WAT SIMD128...');

const cal = loadCalibration();
const camMgr = new CameraManager();

const stageCanvas = document.getElementById('stageCanvas') as HTMLCanvasElement;
const sctx = stageCanvas.getContext('2d')!;
const camCanvas = document.getElementById('camCanvas') as HTMLCanvasElement;
const cctx = camCanvas.getContext('2d')!;
const cvCanvas = document.getElementById('cvCanvas') as HTMLCanvasElement;
const vctx = cvCanvas.getContext('2d')!;
const webcamVideo = document.getElementById('webcamVideo') as HTMLVideoElement;
const telEl = document.getElementById('telemetry') as HTMLPreElement;

const selWorkload = document.getElementById('selWorkload') as HTMLSelectElement;
const selPen = document.getElementById('selPen') as HTMLSelectElement;
const selTarget = document.getElementById('selTarget') as HTMLSelectElement;
const selProfile = document.getElementById('selProfile') as HTMLSelectElement;
const selCamera = document.getElementById('selCamera') as HTMLSelectElement;
const btnRefreshCams = document.getElementById('btnRefreshCams') as HTMLButtonElement;
const chkIntrinsics = document.getElementById('chkIntrinsics') as HTMLInputElement;
const selRes = document.getElementById('selRes') as HTMLSelectElement;
const selSep = document.getElementById('selSep') as HTMLSelectElement;
const inpWsUrl = document.getElementById('inpWsUrl') as HTMLInputElement;
const btnWsConnect = document.getElementById('btnWsConnect') as HTMLButtonElement;
const wsStateEl = document.getElementById('wsState') as HTMLSpanElement;
const wrapWs = document.getElementById('wrapWs') as HTMLSpanElement;

inpWsUrl.value = cal.endpointUrl;
chkIntrinsics.checked = cal.useIntrinsics && Boolean(cal.intrinsics);
chkIntrinsics.disabled = !cal.intrinsics;
if (!cal.intrinsics) chkIntrinsics.title = 'No camera intrinsics calibrated yet (optional — configure in 03 INTRINSICS)';

const GT_W = 480;
const GT_H = 720;
const GT_S = 8;
const CAM_W = 480;
const CAM_H = 360;

const humanC = document.createElement('canvas');
humanC.width = GT_W; humanC.height = GT_H;
const hctx = humanC.getContext('2d')!;

const plotC = document.createElement('canvas');
plotC.width = GT_W; plotC.height = GT_H;
const pctx = plotC.getContext('2d')!;

const rawCamC = document.createElement('canvas');
rawCamC.width = CAM_W; rawCamC.height = CAM_H;
const rawCamCtx = rawCamC.getContext('2d', { willReadFrequently: true })!;

const trajMaskC = document.createElement('canvas');
const trajMaskCtx = trajMaskC.getContext('2d', { willReadFrequently: true })!;
const armMaskC = document.createElement('canvas');
const armMaskCtx = armMaskC.getContext('2d', { willReadFrequently: true })!;
const hardMaskC = document.createElement('canvas');
const hardMaskCtx = hardMaskC.getContext('2d', { willReadFrequently: true })!;

const cvEngine = new WatSimdCVEngine();
const camQueue = new CameraDelayQueue();
const hwTwin = new LineUsHardwareTwin();
let wsClient: WebSocketLineUsTransport | null = null;

let cvW = 240;
let cvH = 360;
let activeQuad: QuadPoints = cal.simQuad;
let hDst2Src: HomographyMatrix = solveHomography(activeQuad, [[0, 0], [cvW, 0], [cvW, cvH], [0, cvH]]);
let latestCV: CVResult | null = null;

let isRunning = false;
let isPlacing = false;
let isDrawing = false;
let lastDrawPt: { x: number; y: number } | null = null;
let simTimeSec = 0;
let totalInkMm = 0;
let profile: HardwareProfile = { ...HARDWARE_PROFILES.dedicated };
let plan: PlannerState = createPlannerState(32, 42, 0.66, -0.75);
let plotterSegs: Array<{ x1: number; y1: number; x2: number; y2: number; t: number }> = [];
let gcodeLog: string[] = [];

const VIEW_X0 = -14;
const VIEW_W = 122;
const VIEW_Y1 = 54;
const stageScale = stageCanvas.width / VIEW_W;
const mm2s = (x: number, y: number) => ({ x: (x - VIEW_X0) * stageScale, y: (VIEW_Y1 - y) * stageScale });
const s2mm = (x: number, y: number) => ({ x: VIEW_X0 + x / stageScale, y: VIEW_Y1 - y / stageScale });

const frameTimes: number[] = [];
const cvTimes: number[] = [];
let cvFrameCount = 0;
let lastFpsTs = performance.now();
let measuredCvFps = 0;

function pushRing(arr: number[], v: number, max = 60): void {
  arr.push(v);
  if (arr.length > max) arr.shift();
}
function pct(arr: number[], p: number): number {
  if (!arr.length) return 0;
  const s = [...arr].sort((a, b) => a - b);
  return s[Math.min(s.length - 1, Math.floor(s.length * p))];
}

function configureResolution(): void {
  const [w, h] = selRes.value.split('x').map(Number);
  cvW = w;
  cvH = h;
  cvCanvas.width = w;
  cvCanvas.height = h;
  trajMaskC.width = w; trajMaskC.height = h;
  armMaskC.width = w; armMaskC.height = h;
  hardMaskC.width = w; hardMaskC.height = h;
  activeQuad = selCamera.value === 'sim' ? cal.simQuad : cal.webcamQuad;
  hDst2Src = solveHomography(activeQuad, [[0, 0], [w, 0], [w, h], [0, h]]);
  if (cvEngine.ready) cvEngine.configure(w, h);
  latestCV = null;
}

function renderSyntheticCamera(nowMs: number): Uint8ClampedArray {
  rawCamCtx.fillStyle = '#333';
  rawCamCtx.fillRect(0, 0, CAM_W, CAM_H);

  const [tl, tr, br, bl] = activeQuad;
  const strips = 16;
  for (let i = 0; i < strips; i++) {
    const t0 = i / strips;
    const t1 = (i + 1) / strips;
    const x0t = tl[0] + (tr[0] - tl[0]) * t0;
    const y0t = tl[1] + (tr[1] - tl[1]) * t0;
    const x1t = tl[0] + (tr[0] - tl[0]) * t1;
    const y1t = tl[1] + (tr[1] - tl[1]) * t1;
    const x0b = bl[0] + (br[0] - bl[0]) * t0;
    const y0b = bl[1] + (br[1] - bl[1]) * t0;
    const x1b = bl[0] + (br[0] - bl[0]) * t1;
    const y1b = bl[1] + (br[1] - bl[1]) * t1;

    rawCamCtx.fillStyle = '#f8f8f6';
    rawCamCtx.beginPath();
    rawCamCtx.moveTo(x0t, y0t); rawCamCtx.lineTo(x1t, y1t);
    rawCamCtx.lineTo(x1b, y1b); rawCamCtx.lineTo(x0b, y0b);
    rawCamCtx.closePath();
    rawCamCtx.fill();

    rawCamCtx.save();
    rawCamCtx.beginPath();
    rawCamCtx.moveTo(x0t, y0t); rawCamCtx.lineTo(x1t + 0.8, y1t);
    rawCamCtx.lineTo(x1b + 0.8, y1b); rawCamCtx.lineTo(x0b, y0b);
    rawCamCtx.closePath();
    rawCamCtx.clip();

    const sx = t0 * GT_W;
    const sw = (t1 - t0) * GT_W;
    const a = (x1t - x0t) / sw;
    const b = (y1t - y0t) / sw;
    const c = (x0b - x0t) / GT_H;
    const d = (y0b - y0t) / GT_H;
    const e = x0t - a * sx;
    const f = y0t - b * sx;
    rawCamCtx.setTransform(a, b, c, d, e, f);
    rawCamCtx.drawImage(humanC, 0, 0);
    rawCamCtx.drawImage(plotC, 0, 0);
    rawCamCtx.restore();
  }

  const paperToCam = (px: number, py: number): [number, number] => {
    const u = px / PAPER_W_MM;
    const v = py / PAPER_H_MM;
    const tx = tl[0] + (tr[0] - tl[0]) * u;
    const ty = tl[1] + (tr[1] - tl[1]) * u;
    const bx = bl[0] + (br[0] - bl[0]) * u;
    const by = bl[1] + (br[1] - bl[1]) * u;
    return [tx + (bx - tx) * v, ty + (by - ty) * v];
  };

  const pBase = machineToPaper(0, 0);
  const pElb = machineToPaper(hwTwin.elbowX, hwTwin.elbowY);
  const pPen = machineToPaper(hwTwin.physX, hwTwin.physY);
  const cBase = paperToCam(pBase.x, pBase.y);
  const cElb = paperToCam(pElb.x, pElb.y);
  const cPen = paperToCam(pPen.x, pPen.y);

  rawCamCtx.save();
  rawCamCtx.strokeStyle = 'rgba(20,20,20,0.92)';
  rawCamCtx.lineWidth = 12;
  rawCamCtx.lineCap = 'round';
  rawCamCtx.beginPath();
  rawCamCtx.moveTo(cBase[0], cBase[1]);
  rawCamCtx.lineTo(cElb[0], cElb[1]);
  rawCamCtx.lineTo(cPen[0], cPen[1]);
  rawCamCtx.stroke();
  rawCamCtx.fillStyle = '#000';
  rawCamCtx.beginPath(); rawCamCtx.arc(cPen[0], cPen[1], 7, 0, Math.PI * 2); rawCamCtx.fill();
  rawCamCtx.restore();

  if ((document.getElementById('chkHand') as HTMLInputElement).checked) {
    const hx = 240 + Math.sin(nowMs * 0.0022) * 140;
    const hy = 180 + Math.cos(nowMs * 0.0017) * 90;
    rawCamCtx.fillStyle = 'rgba(180,120,90,0.9)';
    rawCamCtx.beginPath(); rawCamCtx.ellipse(hx, hy, 42, 20, 0.35, 0, Math.PI * 2); rawCamCtx.fill();
  }

  const grad = rawCamCtx.createRadialGradient(210, 140, 40, 240, 180, 280);
  grad.addColorStop(0, 'rgba(255,255,255,0)');
  grad.addColorStop(1, 'rgba(0,0,0,0.2)');
  rawCamCtx.fillStyle = grad;
  rawCamCtx.fillRect(0, 0, CAM_W, CAM_H);

  const img = rawCamCtx.getImageData(0, 0, CAM_W, CAM_H);
  const d = img.data;
  let seed = (nowMs | 0) ^ 0x9e3779b9;
  for (let i = 0; i < d.length; i += 4) {
    seed = (seed * 1664525 + 1013904223) >>> 0;
    const n = (((seed >>> 24) & 31) - 16) * 0.45;
    d[i] = Math.max(0, Math.min(255, d[i] + n));
    d[i + 1] = Math.max(0, Math.min(255, d[i + 1] + n));
    d[i + 2] = Math.max(0, Math.min(255, d[i + 2] + n));
  }
  rawCamCtx.putImageData(img, 0, 0);

  cctx.drawImage(rawCamC, 0, 0, camCanvas.width, camCanvas.height);
  const sx = camCanvas.width / CAM_W;
  const sy = camCanvas.height / CAM_H;
  cctx.strokeStyle = '#000';
  cctx.lineWidth = 1;
  cctx.beginPath();
  cctx.moveTo(activeQuad[0][0] * sx, activeQuad[0][1] * sy);
  for (let i = 1; i < 4; i++) cctx.lineTo(activeQuad[i][0] * sx, activeQuad[i][1] * sy);
  cctx.closePath();
  cctx.stroke();

  return new Uint8ClampedArray(d);
}

function captureWebcamFrame(): Uint8ClampedArray | null {
  if (!webcamVideo.videoWidth) return null;
  rawCamCtx.drawImage(webcamVideo, 0, 0, CAM_W, CAM_H);
  cctx.drawImage(rawCamC, 0, 0, camCanvas.width, camCanvas.height);
  const sx = camCanvas.width / CAM_W;
  const sy = camCanvas.height / CAM_H;
  cctx.strokeStyle = '#000';
  cctx.lineWidth = 1;
  cctx.beginPath();
  cctx.moveTo(activeQuad[0][0] * sx, activeQuad[0][1] * sy);
  for (let i = 1; i < 4; i++) cctx.lineTo(activeQuad[i][0] * sx, activeQuad[i][1] * sy);
  cctx.closePath();
  cctx.stroke();
  return new Uint8ClampedArray(rawCamCtx.getImageData(0, 0, CAM_W, CAM_H).data);
}

function buildMasks(): { trajU8: Uint8Array; armU8: Uint8Array; hardU8: Uint8Array } {
  const pxPerMm = cvW / PAPER_W_MM;
  const wl = Number(selWorkload.value) as WorkloadId;
  const hardenAge = Number((document.getElementById('rngHarden') as HTMLInputElement).value);

  trajMaskCtx.fillStyle = '#000';
  trajMaskCtx.fillRect(0, 0, cvW, cvH);
  trajMaskCtx.strokeStyle = '#fff';
  trajMaskCtx.lineWidth = Math.max(2, cal.trajDilationMm * 2 * pxPerMm);
  trajMaskCtx.lineCap = 'round';
  trajMaskCtx.beginPath();
  for (const s of plotterSegs) {
    trajMaskCtx.moveTo(s.x1 * pxPerMm, s.y1 * pxPerMm);
    trajMaskCtx.lineTo(s.x2 * pxPerMm, s.y2 * pxPerMm);
  }
  trajMaskCtx.stroke();

  const hardU8 = new Uint8Array(cvW * cvH);
  if (wl === 1) {
    hardMaskCtx.fillStyle = '#000';
    hardMaskCtx.fillRect(0, 0, cvW, cvH);
    hardMaskCtx.strokeStyle = '#fff';
    hardMaskCtx.lineWidth = Math.max(1.5, 0.8 * pxPerMm);
    hardMaskCtx.lineCap = 'round';
    hardMaskCtx.beginPath();
    for (const s of plotterSegs) {
      if (simTimeSec - s.t >= hardenAge) {
        hardMaskCtx.moveTo(s.x1 * pxPerMm, s.y1 * pxPerMm);
        hardMaskCtx.lineTo(s.x2 * pxPerMm, s.y2 * pxPerMm);
      }
    }
    hardMaskCtx.stroke();
    const hd = hardMaskCtx.getImageData(0, 0, cvW, cvH).data;
    for (let i = 0; i < cvW * cvH; i++) hardU8[i] = hd[i * 4];
  }

  armMaskCtx.fillStyle = '#000';
  armMaskCtx.fillRect(0, 0, cvW, cvH);
  const pBase = machineToPaper(0, 0);
  const pElb = machineToPaper(hwTwin.elbowX, hwTwin.elbowY);
  const pPen = machineToPaper(hwTwin.physX, hwTwin.physY);
  armMaskCtx.strokeStyle = '#fff';
  armMaskCtx.lineWidth = Math.max(4, 6.5 * pxPerMm);
  armMaskCtx.lineCap = 'round';
  armMaskCtx.beginPath();
  armMaskCtx.moveTo(pBase.x * pxPerMm, pBase.y * pxPerMm);
  armMaskCtx.lineTo(pElb.x * pxPerMm, pElb.y * pxPerMm);
  armMaskCtx.lineTo(pPen.x * pxPerMm, pPen.y * pxPerMm);
  armMaskCtx.stroke();
  armMaskCtx.fillStyle = '#fff';
  armMaskCtx.beginPath();
  armMaskCtx.arc(pPen.x * pxPerMm, pPen.y * pxPerMm, 4.2 * pxPerMm, 0, Math.PI * 2);
  armMaskCtx.fill();

  const td = trajMaskCtx.getImageData(0, 0, cvW, cvH).data;
  const ad = armMaskCtx.getImageData(0, 0, cvW, cvH).data;
  const trajU8 = new Uint8Array(cvW * cvH);
  const armU8 = new Uint8Array(cvW * cvH);
  for (let i = 0; i < cvW * cvH; i++) {
    trajU8[i] = td[i * 4];
    armU8[i] = ad[i * 4];
  }
  return { trajU8, armU8, hardU8 };
}

function dispatchGCode(nowMs: number, cmd: string): void {
  gcodeLog.push(cmd);
  if (gcodeLog.length > 4000) gcodeLog.shift();
  if (selTarget.value === 'ws' && wsClient && wsClient.state === 'CONNECTED') {
    wsClient.send(cmd).catch(() => {});
  }
  hwTwin.sendRawGCode(nowMs, cmd, profile);
}

function stepHostPlanner(nowMs: number): void {
  if (!isRunning || !latestCV) return;
  const useWs = selTarget.value === 'ws' && wsClient && wsClient.state === 'CONNECTED';
  const canSend = () => (useWs ? wsClient!.inFlight < 2 && hwTwin.canSend(2) : hwTwin.canSend(2));

  const cfg = {
    workload: Number(selWorkload.value) as WorkloadId,
    segmentMm: Number((document.getElementById('rngSeg') as HTMLInputElement).value),
    speedMmS: Number((document.getElementById('rngSpeed') as HTMLInputElement).value),
    gravityG: Number((document.getElementById('rngGrav') as HTMLInputElement).value),
  };

  while (canSend()) {
    const res = planNextSegment(plan, latestCV, cfg);
    for (const cmd of res.commands) dispatchGCode(nowMs, cmd);
    if (res.commands.length > 1) break;
  }
}

function renderStage(): void {
  sctx.fillStyle = '#fff';
  sctx.fillRect(0, 0, stageCanvas.width, stageCanvas.height);

  sctx.strokeStyle = '#eee';
  sctx.lineWidth = 1;
  for (let x = -10; x <= 100; x += 10) {
    const p = mm2s(x, 0);
    sctx.beginPath(); sctx.moveTo(p.x, 0); sctx.lineTo(p.x, stageCanvas.height); sctx.stroke();
  }
  for (let y = -50; y <= 50; y += 10) {
    const p = mm2s(0, y);
    sctx.beginPath(); sctx.moveTo(0, p.y); sctx.lineTo(stageCanvas.width, p.y); sctx.stroke();
  }

  const tl = mm2s(PAPER_X_MIN_MM, PAPER_Y_MAX_MM);
  const br = mm2s(PAPER_X_MIN_MM + PAPER_W_MM, PAPER_Y_MAX_MM - PAPER_H_MM);
  sctx.fillStyle = '#fff';
  sctx.fillRect(tl.x, tl.y, br.x - tl.x, br.y - tl.y);
  sctx.strokeStyle = '#000';
  sctx.lineWidth = 1.5;
  sctx.strokeRect(tl.x, tl.y, br.x - tl.x, br.y - tl.y);

  sctx.drawImage(humanC, tl.x, tl.y, br.x - tl.x, br.y - tl.y);
  sctx.drawImage(plotC, tl.x, tl.y, br.x - tl.x, br.y - tl.y);

  if (latestCV && Number(selWorkload.value) === 2) {
    sctx.strokeStyle = '#000';
    sctx.setLineDash([2, 2]);
    sctx.lineWidth = 1;
    for (const w of latestCV.wells) {
      const m = paperToMachine(w.x, w.y);
      const sp = mm2s(m.x, m.y);
      sctx.beginPath(); sctx.arc(sp.x, sp.y, w.mass * 6 * stageScale, 0, Math.PI * 2); sctx.stroke();
    }
    sctx.setLineDash([]);
  }

  const pMach = paperToMachine(plan.x, plan.y);
  const pPx = mm2s(pMach.x, pMach.y);
  sctx.strokeStyle = '#000';
  sctx.lineWidth = 1;
  sctx.beginPath();
  sctx.moveTo(pPx.x - 4, pPx.y); sctx.lineTo(pPx.x + 4, pPx.y);
  sctx.moveTo(pPx.x, pPx.y - 4); sctx.lineTo(pPx.x, pPx.y + 4);
  sctx.stroke();

  const b1 = mm2s(-10, 18);
  const b2 = mm2s(8, -18);
  sctx.fillStyle = '#fff';
  sctx.strokeStyle = '#000';
  sctx.lineWidth = 1.5;
  sctx.fillRect(b1.x, b1.y, b2.x - b1.x, b2.y - b1.y);
  sctx.strokeRect(b1.x, b1.y, b2.x - b1.x, b2.y - b1.y);

  const o = mm2s(0, 0);
  const e = mm2s(hwTwin.elbowX, hwTwin.elbowY);
  const nib = mm2s(hwTwin.physX, hwTwin.physY);
  sctx.strokeStyle = '#000';
  sctx.lineWidth = 3;
  sctx.lineCap = 'round';
  sctx.beginPath(); sctx.moveTo(o.x, o.y); sctx.lineTo(e.x, e.y); sctx.lineTo(nib.x, nib.y); sctx.stroke();

  for (const pt of [o, e]) {
    sctx.fillStyle = '#fff';
    sctx.beginPath(); sctx.arc(pt.x, pt.y, 3.5, 0, Math.PI * 2); sctx.fill();
    sctx.stroke();
  }
  sctx.fillStyle = hwTwin.physZ < 150 ? '#000' : '#fff';
  sctx.beginPath(); sctx.arc(nib.x, nib.y, 4, 0, Math.PI * 2); sctx.fill();
  sctx.stroke();
}

function loadWorkloadPreset(wl: WorkloadId): void {
  hctx.clearRect(0, 0, GT_W, GT_H);
  pctx.clearRect(0, 0, GT_W, GT_H);
  plotterSegs = [];
  gcodeLog = [];
  totalInkMm = 0;
  simTimeSec = 0;
  hwTwin.reset();
  camQueue.reset();
  cvEngine.resetPersistence();

  hctx.lineCap = 'round';
  if (wl === 0) {
    hctx.strokeStyle = '#1d4ed8';
    hctx.lineWidth = 2.2 * GT_S;
    hctx.beginPath(); hctx.arc(30 * GT_S, 45 * GT_S, 23 * GT_S, -2.25, -0.88); hctx.stroke();
    hctx.beginPath(); hctx.arc(30 * GT_S, 45 * GT_S, 25 * GT_S, 0.72, 2.42); hctx.stroke();
    plan = createPlannerState(32, 42, 0.66, -0.75);
  } else if (wl === 1) {
    hctx.strokeStyle = '#dc2626';
    hctx.lineWidth = 2.2 * GT_S;
    hctx.beginPath(); hctx.arc(30 * GT_S, 45 * GT_S, 22 * GT_S, 0.3, 1.3); hctx.stroke();
    plan = createPlannerState(28, 40, 0.78, -0.62);
  } else {
    hctx.fillStyle = '#7c3aed';
    hctx.beginPath(); hctx.arc(21 * GT_S, 34 * GT_S, 4.5 * GT_S, 0, Math.PI * 2); hctx.fill();
    hctx.beginPath(); hctx.arc(40 * GT_S, 58 * GT_S, 5.0 * GT_S, 0, Math.PI * 2); hctx.fill();
    hctx.strokeStyle = '#1d4ed8';
    hctx.lineWidth = 1.8 * GT_S;
    hctx.beginPath(); hctx.moveTo(10 * GT_S, 78 * GT_S); hctx.quadraticCurveTo(30 * GT_S, 85 * GT_S, 50 * GT_S, 76 * GT_S); hctx.stroke();
    plan = createPlannerState(14, 18, 0.84, 0.54);
  }
}

function getPaperPt(ev: PointerEvent): { x: number; y: number } | null {
  const r = stageCanvas.getBoundingClientRect();
  const m = s2mm((ev.clientX - r.left) * (stageCanvas.width / r.width), (ev.clientY - r.top) * (stageCanvas.height / r.height));
  const p = machineToPaper(m.x, m.y);
  return p.x >= 0 && p.x <= PAPER_W_MM && p.y >= 0 && p.y <= PAPER_H_MM ? p : null;
}

function drawHuman(p1: { x: number; y: number }, p2: { x: number; y: number }): void {
  const pen = selPen.value;
  hctx.save();
  if (pen === 'eraser') {
    hctx.globalCompositeOperation = 'destination-out';
    hctx.lineWidth = 6 * GT_S;
  } else {
    hctx.globalCompositeOperation = 'source-over';
    hctx.strokeStyle = pen.startsWith('blue') ? '#1d4ed8' : pen.startsWith('red') ? '#dc2626' : pen.startsWith('purple') ? '#7c3aed' : '#111';
    hctx.lineWidth = (pen === 'purple_thick' ? 6.0 : 2.0) * GT_S;
  }
  hctx.lineCap = 'round';
  hctx.beginPath();
  hctx.moveTo(p1.x * GT_S, p1.y * GT_S);
  hctx.lineTo(p2.x * GT_S, p2.y * GT_S);
  hctx.stroke();
  hctx.restore();
}

stageCanvas.addEventListener('pointerdown', (ev) => {
  const p = getPaperPt(ev);
  if (!p) return;
  if (isPlacing) {
    const a = Math.random() * Math.PI * 2;
    plan = createPlannerState(p.x, p.y, Math.cos(a), Math.sin(a));
    isPlacing = false;
    return;
  }
  isDrawing = true;
  lastDrawPt = p;
  stageCanvas.setPointerCapture(ev.pointerId);
  drawHuman(p, { x: p.x + 0.05, y: p.y + 0.05 });
});
stageCanvas.addEventListener('pointermove', (ev) => {
  if (!isDrawing) return;
  const p = getPaperPt(ev);
  if (!p || !lastDrawPt) return;
  drawHuman(lastDrawPt, p);
  lastDrawPt = p;
});
stageCanvas.addEventListener('pointerup', () => {
  isDrawing = false;
  lastDrawPt = null;
});

const btnPlay = document.getElementById('btnPlay') as HTMLButtonElement;
btnPlay.onclick = () => {
  isRunning = !isRunning;
  btnPlay.textContent = isRunning ? 'PAUSE' : 'START';
  btnPlay.classList.toggle('active', isRunning);
};
(document.getElementById('btnRelaunch') as HTMLButtonElement).onclick = () => { isPlacing = true; };
(document.getElementById('btnHome') as HTMLButtonElement).onclick = () => {
  isRunning = false;
  btnPlay.textContent = 'START';
  btnPlay.classList.remove('active');
  plan.penDown = false;
  dispatchGCode(performance.now(), formatG28());
};
(document.getElementById('btnClearPlot') as HTMLButtonElement).onclick = () => {
  pctx.clearRect(0, 0, GT_W, GT_H);
  plotterSegs = [];
  totalInkMm = 0;
  simTimeSec = 0;
  plan.bounces = 0;
};
(document.getElementById('btnClearAll') as HTMLButtonElement).onclick = () => {
  hctx.clearRect(0, 0, GT_W, GT_H);
  pctx.clearRect(0, 0, GT_W, GT_H);
  plotterSegs = [];
  totalInkMm = 0;
  simTimeSec = 0;
  plan.bounces = 0;
  cvEngine.resetPersistence();
};
(document.getElementById('btnExport') as HTMLButtonElement).onclick = () => {
  const body = ['; plotter-alive G-code export', 'G28', ...gcodeLog, 'G28'].join('\n') + '\n';
  const url = URL.createObjectURL(new Blob([body], { type: 'text/plain' }));
  const a = document.createElement('a');
  a.href = url;
  a.download = `plotter-alive-w${Number(selWorkload.value) + 1}.gcode`;
  a.click();
  URL.revokeObjectURL(url);
};

selWorkload.onchange = () => {
  const wl = Number(selWorkload.value) as WorkloadId;
  (document.getElementById('wrapHarden') as HTMLElement).style.display = wl === 1 ? 'inline' : 'none';
  (document.getElementById('wrapGrav') as HTMLElement).style.display = wl === 2 ? 'inline' : 'none';
  loadWorkloadPreset(wl);
};
selRes.onchange = configureResolution;
selProfile.onchange = () => {
  profile = { ...HARDWARE_PROFILES[selProfile.value as NetworkProfileId] };
};
selTarget.onchange = () => {
  wrapWs.style.display = selTarget.value === 'ws' ? 'inline' : 'none';
};

chkIntrinsics.onchange = () => {
  cal.useIntrinsics = chkIntrinsics.checked;
  saveCalibration(cal);
};

async function switchCamera(deviceId: string): Promise<void> {
  if (deviceId === 'sim') {
    camMgr.stop();
  } else {
    try {
      await camMgr.start(webcamVideo, deviceId, CAM_W, CAM_H, 60);
    } catch (err) {
      alert(`Camera failed: ${(err as Error).message}`);
      selCamera.value = 'sim';
      camMgr.stop();
    }
  }
  cal.cameraDeviceId = selCamera.value;
  saveCalibration(cal);
  configureResolution();
}

selCamera.onchange = () => { void switchCamera(selCamera.value); };
btnRefreshCams.onclick = async () => {
  await populateCameraSelect(selCamera, camMgr, cal.cameraDeviceId, true);
};

btnWsConnect.onclick = async () => {
  if (wsClient && wsClient.state === 'CONNECTED') {
    wsClient.disconnect();
    wsClient = null;
    wsStateEl.textContent = '[DISCONNECTED]';
    btnWsConnect.textContent = 'CONNECT';
    return;
  }
  wsClient = new WebSocketLineUsTransport(inpWsUrl.value.trim());
  wsStateEl.textContent = '[CONNECTING...]';
  try {
    const h = await wsClient.connect();
    wsStateEl.textContent = `[OK: ${h.name} v${h.version}]`;
    btnWsConnect.textContent = 'DISCONNECT';
  } catch (err) {
    wsStateEl.textContent = `[ERR: ${(err as Error).message}]`;
    wsClient = null;
  }
};

const bindRange = (id: string, valId: string) => {
  const el = document.getElementById(id) as HTMLInputElement;
  const v = document.getElementById(valId) as HTMLElement;
  el.oninput = () => { v.textContent = el.value; };
};
bindRange('rngHarden', 'valHarden');
bindRange('rngGrav', 'valGrav');
bindRange('rngSpeed', 'valSpeed');
bindRange('rngSeg', 'valSeg');

let lastNow = performance.now();
function loop(now: number): void {
  const dtMs = Math.min(50, now - lastNow);
  lastNow = now;
  pushRing(frameTimes, dtMs);

  if (camQueue.shouldCapture(now, profile.camFps)) {
    const frame = selCamera.value === 'sim' ? renderSyntheticCamera(now) : captureWebcamFrame();
    if (frame) camQueue.enqueue(now, frame, profile.camDelayMs, profile.camJitterMs);
  }

  const ready = camQueue.popLatestReady(now);
  if (ready && cvEngine.ready) {
    const { trajU8, armU8, hardU8 } = buildMasks();
    const activeIntr = chkIntrinsics.checked ? getActiveIntrinsics(cal) : null;
    latestCV = cvEngine.process(ready.rgba, CAM_W, CAM_H, hDst2Src, trajU8, armU8, hardU8, {
      workload: Number(selWorkload.value) as WorkloadId,
      sepMode: Number(selSep.value) as InkSepMode,
      satThresh: cal.satThresh,
      valThresh: cal.valThresh,
      persistFrames: cal.persistFrames,
      useArmMask: (document.getElementById('chkArmMask') as HTMLInputElement).checked,
      denoise: true,
      intrinsics: activeIntr,
    });
    pushRing(cvTimes, latestCV.timings.totalMs);
    cvFrameCount++;
    vctx.putImageData(new ImageData(new Uint8ClampedArray(latestCV.visRgba), cvW, cvH), 0, 0);
  }

  if (now - lastFpsTs >= 500) {
    measuredCvFps = (cvFrameCount * 1000) / (now - lastFpsTs);
    cvFrameCount = 0;
    lastFpsTs = now;
  }

  stepHostPlanner(now);

  if (isRunning) simTimeSec += dtMs / 1000;
  const strokes = hwTwin.step(now, dtMs, {
    isRunning,
    profile,
    drawSpeedMmS: Number((document.getElementById('rngSpeed') as HTMLInputElement).value),
    penLiftMs: 200,
  });

  if (strokes.length > 0) {
    pctx.strokeStyle = 'rgba(0,0,0,0.88)';
    pctx.lineWidth = 0.32 * GT_S;
    pctx.lineCap = 'round';
    pctx.beginPath();
    for (const s of strokes) {
      pctx.moveTo(s.x1 * GT_S, s.y1 * GT_S);
      pctx.lineTo(s.x2 * GT_S, s.y2 * GT_S);
      plotterSegs.push({ ...s, t: simTimeSec });
      totalInkMm += Math.hypot(s.x2 - s.x1, s.y2 - s.y1);
    }
    pctx.stroke();
  }

  renderStage();

  const meanF = frameTimes.reduce((a, b) => a + b, 0) / Math.max(1, frameTimes.length);
  const wsTel = wsClient?.getTelemetry();
  const activeRtt = wsTel && wsTel.state === 'CONNECTED' ? wsTel.lastRttMs : hwTwin.lastRttMs;
  const tCv = latestCV?.timings;
  const e2eMs = camQueue.lastDeliveredLatencyMs + (tCv?.totalMs ?? 0) + activeRtt + (profile.realisticServos ? 24 : 0);

  telEl.textContent =
`RENDER FPS  : ${(1000 / Math.max(1, meanF)).toFixed(1)} fps | CV: ${measuredCvFps.toFixed(1)} Hz (${cvW}x${cvH})
WAT SIMD128 : p50=${pct(cvTimes, 0.5).toFixed(2)}ms p95=${pct(cvTimes, 0.95).toFixed(2)}ms | INTR:${chkIntrinsics.checked ? 'ON' : 'OFF'}
  STAGES    : warp=${(tCv?.warpMs ?? 0).toFixed(2)} cls=${(tCv?.classifyMs ?? 0).toFixed(2)} sdf=${(tCv?.fieldsMs ?? 0).toFixed(2)} ms
-------------------------------------------
UVC DELAY   : ${camQueue.lastDeliveredLatencyMs.toFixed(1)} ms (${profile.camFps} fps)
WI-FI RTT   : ${activeRtt.toFixed(1)} ms ${hwTwin.lastSpike ? '[DTIM!]' : ''}${hwTwin.lastRetransmit ? '[RETX!]' : ''}
SERVO LAG   : ${profile.realisticServos ? `~24ms (err=${hwTwin.servoErrMm.toFixed(2)}mm)` : '0ms (ideal)'}
E2E LATENCY : ~${e2eMs.toFixed(1)} ms | SPIKES:${hwTwin.dtimSpikesTotal} RETX:${hwTwin.retransmitsTotal}
-------------------------------------------
G01 SENT/ACK: ${hwTwin.gcodeSent}/${hwTwin.gcodeAcked} | STALL:${(hwTwin.stallMsTotal / 1000).toFixed(2)}s
BOUNCES/INK : ${plan.bounces} | ${totalInkMm.toFixed(1)} mm | WELLS:${latestCV?.wells.length ?? 0}`;

  requestAnimationFrame(loop);
}

(async () => {
  await populateCameraSelect(selCamera, camMgr, cal.cameraDeviceId, false);
  await cvEngine.initFromUrl('/cv_hand_simd.wasm');
  setNavStatus(`// WAT SIMD128 (${(cvEngine.binaryBytes / 1024).toFixed(2)} KB)`);
  if (selCamera.value !== 'sim') await switchCamera(selCamera.value);
  configureResolution();
  loadWorkloadPreset(0);
  requestAnimationFrame(loop);
})();
