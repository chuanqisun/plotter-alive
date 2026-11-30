import {
  CameraManager,
  WatSimdCVEngine,
  computeReprojectionError,
  DEFAULT_INK_COLORS,
  getInkColors,
  getCameraFocus,
  getActiveIntrinsics,
  loadCalibration,
  populateCameraSelect,
  rgbToHex,
  sampleInkColor,
  saveCalibration,
  solveHomography,
  type CVResult,
  type QuadPoints,
  type WorkloadId,
} from '../cv/index.ts';
import { mountNav, setNavStatus } from '../ui/nav.ts';

mountNav('cv', '// stand-alone real-time CV exerciser & benchmark');

const rgbCanvas = document.getElementById('rgbCanvas') as HTMLCanvasElement;
const rgbCtx = rgbCanvas.getContext('2d')!;
const fieldCanvas = document.getElementById('fieldCanvas') as HTMLCanvasElement;
const fieldCtx = fieldCanvas.getContext('2d')!;
const cvVideo = document.getElementById('cvVideo') as HTMLVideoElement;

const selCamera = document.getElementById('selCamera') as HTMLSelectElement;
const btnRefreshCams = document.getElementById('btnRefreshCams') as HTMLButtonElement;
const selRes = document.getElementById('selRes') as HTMLSelectElement;
const selWorkload = document.getElementById('selWorkload') as HTMLSelectElement;
const rngPersist = document.getElementById('rngPersist') as HTMLInputElement;
const chkDenoise = document.getElementById('chkDenoise') as HTMLInputElement;
const chkNormals = document.getElementById('chkNormals') as HTMLInputElement;
const chkIntr = document.getElementById('chkIntr') as HTMLInputElement;
const liveCvStats = document.getElementById('liveCvStats') as HTMLPreElement;
const benchRows = document.getElementById('benchRows') as HTMLTableSectionElement;
const assertOut = document.getElementById('assertOut') as HTMLPreElement;
const benchStatus = document.getElementById('benchStatus') as HTMLSpanElement;
const btnSamplePlotter = document.getElementById('btnSamplePlotter') as HTMLButtonElement;
const btnSampleHuman = document.getElementById('btnSampleHuman') as HTMLButtonElement;
const inkStatus = document.getElementById('inkStatus') as HTMLSpanElement;

const CAM_W = 480;
const CAM_H = 360;
const rawOff = document.createElement('canvas');
rawOff.width = CAM_W; rawOff.height = CAM_H;
const rawCtx = rawOff.getContext('2d', { willReadFrequently: true })!;

const cal = loadCalibration();
const camMgr = new CameraManager();
const engine = new WatSimdCVEngine();

rngPersist.value = String(cal.persistFrames);
(document.getElementById('valPersist') as HTMLElement).textContent = rngPersist.value;
chkIntr.checked = cal.useIntrinsics && Boolean(cal.intrinsics);
chkIntr.disabled = !cal.intrinsics;

// ---------------------------------------------------------------------------
// Ink color sampling: arm a target (plotter / human), then drag a circle on the
// RECTIFIED RGB canvas (center = press point, radius = drag distance).
// Ink colors persist immediately (without saving other unsaved tuning) and reset the ink latch.
// ---------------------------------------------------------------------------
type InkTarget = 'plotter' | 'human';
let sampleTarget: InkTarget | null = null;
let dragCircle: { cx: number; cy: number; r: number } | null = null;
let lastRes: CVResult | null = null;

function persistInkColors(): void {
  const stored = loadCalibration();
  stored.plotterInkRgb = cal.plotterInkRgb;
  stored.humanInkRgb = cal.humanInkRgb;
  saveCalibration(stored);
  engine.resetPersistence();
}

function renderInkUi(): void {
  for (const [target, rgb] of [['plotter', cal.plotterInkRgb], ['human', cal.humanInkRgb]] as const) {
    const key = target === 'plotter' ? 'Plotter' : 'Human';
    const sw = document.getElementById(`sw${key}`) as HTMLSpanElement;
    const txt = document.getElementById(`txt${key}`) as HTMLSpanElement;
    sw.style.background = rgbToHex(rgb);
    txt.textContent = `${rgbToHex(rgb)} (${rgb.join(',')})`;
  }
  btnSamplePlotter.classList.toggle('active', sampleTarget === 'plotter');
  btnSampleHuman.classList.toggle('active', sampleTarget === 'human');
  rgbCanvas.classList.toggle('sampling', sampleTarget !== null);
}

function armSampling(target: InkTarget): void {
  sampleTarget = sampleTarget === target ? null : target;
  inkStatus.textContent = sampleTarget
    ? `Drag a circle over the ${sampleTarget.toUpperCase()} ink on RECTIFIED RGB.`
    : 'Sampling cancelled.';
  renderInkUi();
}

function canvasPoint(e: PointerEvent): [number, number] {
  const rect = rgbCanvas.getBoundingClientRect();
  return [
    ((e.clientX - rect.left) / rect.width) * rgbCanvas.width,
    ((e.clientY - rect.top) / rect.height) * rgbCanvas.height,
  ];
}

btnSamplePlotter.onclick = () => armSampling('plotter');
btnSampleHuman.onclick = () => armSampling('human');

rgbCanvas.addEventListener('pointerdown', (e) => {
  if (!sampleTarget) return;
  const [x, y] = canvasPoint(e);
  dragCircle = { cx: x, cy: y, r: 0 };
  rgbCanvas.setPointerCapture(e.pointerId);
});
rgbCanvas.addEventListener('pointermove', (e) => {
  if (!dragCircle) return;
  const [x, y] = canvasPoint(e);
  dragCircle.r = Math.hypot(x - dragCircle.cx, y - dragCircle.cy);
});
rgbCanvas.addEventListener('pointerup', () => {
  if (!dragCircle || !sampleTarget || !lastRes) { dragCircle = null; return; }
  // A plain click samples a small default circle (~1 mm radius)
  const r = Math.max(dragCircle.r, w / 60);
  const rgb = sampleInkColor(lastRes.warpRgba, lastRes.width, lastRes.height, dragCircle.cx, dragCircle.cy, r);
  dragCircle = null;
  if (!rgb) return;
  if (sampleTarget === 'plotter') cal.plotterInkRgb = rgb; else cal.humanInkRgb = rgb;
  inkStatus.textContent = `Saved ${sampleTarget.toUpperCase()} ink ${rgbToHex(rgb)}.`;
  sampleTarget = null;
  persistInkColors();
  renderInkUi();
});

(document.getElementById('btnDefaultInk') as HTMLButtonElement).onclick = () => {
  cal.plotterInkRgb = [...DEFAULT_INK_COLORS.plotter];
  cal.humanInkRgb = [...DEFAULT_INK_COLORS.human];
  sampleTarget = null;
  persistInkColors();
  inkStatus.textContent = 'Restored default ink colors (red human, blue plotter).';
  renderInkUi();
};
(document.getElementById('btnResetLatch') as HTMLButtonElement).onclick = () => {
  engine.resetPersistence();
  inkStatus.textContent = 'Cleared latched ink (start of a new drawing).';
};
renderInkUi();

let w = 240;
let h = 360;

function configureRes(): void {
  const [nw, nh] = selRes.value.split('x').map(Number);
  w = nw; h = nh;
  rgbCanvas.width = w; rgbCanvas.height = h;
  rgbCanvas.style.width = '200px'; rgbCanvas.style.height = '300px';
  fieldCanvas.width = w; fieldCanvas.height = h;
  fieldCanvas.style.width = '200px'; fieldCanvas.style.height = '300px';
  if (engine.ready) engine.configure(w, h);
}

function makeSimFrame(nowMs: number): Uint8ClampedArray {
  rawCtx.fillStyle = '#222';
  rawCtx.fillRect(0, 0, CAM_W, CAM_H);
  const [tl, tr, br, bl] = cal.simQuad;
  rawCtx.fillStyle = '#f8f8f6';
  rawCtx.beginPath();
  rawCtx.moveTo(tl[0], tl[1]); rawCtx.lineTo(tr[0], tr[1]);
  rawCtx.lineTo(br[0], br[1]); rawCtx.lineTo(bl[0], bl[1]);
  rawCtx.closePath();
  rawCtx.fill();

  const cx = (tl[0] + tr[0] + br[0] + bl[0]) / 4;
  const cy = (tl[1] + tr[1] + br[1] + bl[1]) / 4;
  const phase = Math.sin(nowMs * 0.0015) * 14;

  // Red human ink: curved stroke + a thick blob (gravity well in W3)
  rawCtx.strokeStyle = '#c81e1e';
  rawCtx.lineWidth = 7;
  rawCtx.beginPath(); rawCtx.arc(cx, cy - 10, 62, -2.2, -0.9); rawCtx.stroke();
  rawCtx.fillStyle = '#c81e1e';
  rawCtx.beginPath(); rawCtx.arc(cx + 24, cy + 42, 20, 0, Math.PI * 2); rawCtx.fill();
  // Blue plotter ink
  rawCtx.strokeStyle = '#0a2090';
  rawCtx.lineWidth = 2;
  rawCtx.beginPath(); rawCtx.moveTo(cx - 70, cy + 90); rawCtx.lineTo(cx + 60, cy - 60); rawCtx.stroke();
  // Moving black arm + white clamp + skin-toned hand occluding the paper (must never latch)
  const ax = cx + phase * 4;
  rawCtx.strokeStyle = '#151515';
  rawCtx.lineWidth = 16;
  rawCtx.beginPath(); rawCtx.moveTo(cx - 160, cy + 160); rawCtx.lineTo(ax, cy + 10); rawCtx.stroke();
  rawCtx.fillStyle = '#f4f4f2';
  rawCtx.fillRect(ax - 9, cy + 1, 18, 18);
  rawCtx.fillStyle = '#d9a184';
  rawCtx.beginPath(); rawCtx.ellipse(cx + 110 - phase * 3, cy - 90, 26, 18, 0.4, 0, Math.PI * 2); rawCtx.fill();
  return new Uint8ClampedArray(rawCtx.getImageData(0, 0, CAM_W, CAM_H).data);
}

async function switchCamera(deviceId: string): Promise<void> {
  if (deviceId === 'sim') {
    camMgr.stop();
  } else {
    try {
      await camMgr.start(cvVideo, deviceId, CAM_W, CAM_H, 60, getCameraFocus(cal, deviceId));
    } catch (e) {
      alert(`Camera failed: ${(e as Error).message}`);
      selCamera.value = 'sim';
      camMgr.stop();
    }
  }
  cal.cameraDeviceId = selCamera.value;
}


selCamera.onchange = () => { void switchCamera(selCamera.value); };
btnRefreshCams.onclick = async () => {
  await populateCameraSelect(selCamera, camMgr, cal.cameraDeviceId, true);
};
selRes.onchange = configureRes;

const bind = (el: HTMLInputElement, id: string, fn: (v: number) => void) => {
  el.oninput = () => {
    const v = Number(el.value);
    (document.getElementById(id) as HTMLElement).textContent = String(v);
    fn(v);
  };
};
bind(rngPersist, 'valPersist', (v) => { cal.persistFrames = v; });

(document.getElementById('btnSaveTuning') as HTMLButtonElement).onclick = () => {
  cal.useIntrinsics = chkIntr.checked;
  saveCalibration(cal);
  benchStatus.textContent = 'Saved optical tuning to localStorage.';
};

// 120-frame stress matrix + correctness assertions
(document.getElementById('btnRunBench') as HTMLButtonElement).onclick = () => {
  if (!engine.ready) return;
  const frame = makeSimFrame(0);
  const quad: QuadPoints = cal.simQuad;
  const logs: string[] = [];
  const check = (name: string, ok: boolean, detail: string) =>
    logs.push(`[${ok ? 'PASS' : 'FAIL'}] ${name} — ${detail}`);

  const H240 = solveHomography(quad, [[0, 0], [240, 0], [240, 360], [0, 360]]);
  const rms = computeReprojectionError(H240, quad, [[0, 0], [240, 0], [240, 360], [0, 360]]);
  check('Homography RMS', rms < 1e-4, `${rms.toFixed(6)} px`);
  check('WASM Size', engine.binaryBytes < 6000, `${(engine.binaryBytes / 1024).toFixed(2)} KB`);

  const cases: Array<{ w: number; h: number; wl: WorkloadId; name: string }> = [
    { w: 120, h: 180, wl: 0, name: 'W1' },
    { w: 240, h: 360, wl: 0, name: 'W1' },
    { w: 240, h: 360, wl: 2, name: 'W3' },
    { w: 480, h: 720, wl: 2, name: 'W3' },
  ];

  const iters = 120;
  benchRows.innerHTML = '';
  for (const c of cases) {
    engine.configure(c.w, c.h);
    const Hmat = solveHomography(quad, [[0, 0], [c.w, 0], [c.w, c.h], [0, c.h]]);
    const totals: number[] = [];
    let sw = 0, sc = 0, sf = 0;
    let lastRes = null;
    for (let i = -5; i < iters; i++) {
      const r = engine.process(frame, CAM_W, CAM_H, Hmat, { workload: c.wl, persistFrames: 1 });
      lastRes = r;
      if (i >= 0) { totals.push(r.timings.totalMs); sw += r.timings.warpMs; sc += r.timings.classifyMs; sf += r.timings.fieldsMs; }
    }
    if (c.w === 240 && c.wl === 2 && lastRes) {
      check('Gravity Wells (240x360)', lastRes.wells.length >= 1, `wells=${lastRes.wells.length}`);
    }
    const sorted = [...totals].sort((a, b) => a - b);
    const mean = totals.reduce((a, b) => a + b, 0) / totals.length;
    const p95 = sorted[Math.floor(sorted.length * 0.95)];
    const tr = document.createElement('tr');
    tr.innerHTML = `<td>${c.w}x${c.h}</td><td>${c.name}</td><td>${(sw / iters).toFixed(2)}</td><td>${(sc / iters).toFixed(2)}</td><td>${(sf / iters).toFixed(2)}</td><td><strong>${mean.toFixed(2)}</strong> (${p95.toFixed(2)})</td><td>${(1000 / mean).toFixed(0)}</td><td><strong>${p95 <= 16.67 ? 'PASS' : 'FAIL'}</strong></td>`;
    benchRows.appendChild(tr);
  }
  assertOut.textContent = logs.join('\n');
  benchStatus.textContent = `Completed (${iters} frames/case).`;
  configureRes();
};

function loop(now: number): void {
  if (engine.ready) {
    let raw: Uint8ClampedArray | null = null;
    if (selCamera.value !== 'sim' && cvVideo.videoWidth) {
      rawCtx.drawImage(cvVideo, 0, 0, CAM_W, CAM_H);
      raw = new Uint8ClampedArray(rawCtx.getImageData(0, 0, CAM_W, CAM_H).data);
    } else {
      raw = makeSimFrame(now);
    }

    const q = selCamera.value === 'sim' ? cal.simQuad : cal.webcamQuad;
    const Hmat = solveHomography(q, [[0, 0], [w, 0], [w, h], [0, h]]);
    const res = engine.process(raw, CAM_W, CAM_H, Hmat, {
      workload: Number(selWorkload.value) as WorkloadId,
      inkColors: getInkColors(cal),
      persistFrames: cal.persistFrames,
      denoise: chkDenoise.checked,
      intrinsics: chkIntr.checked ? getActiveIntrinsics(cal) : null,
    });
    lastRes = res;

    rgbCtx.putImageData(new ImageData(new Uint8ClampedArray(res.warpRgba), w, h), 0, 0);
    if (dragCircle) {
      rgbCtx.strokeStyle = '#000';
      rgbCtx.lineWidth = 1;
      rgbCtx.setLineDash([3, 2]);
      rgbCtx.beginPath();
      rgbCtx.arc(dragCircle.cx, dragCircle.cy, Math.max(dragCircle.r, w / 60), 0, Math.PI * 2);
      rgbCtx.stroke();
      rgbCtx.setLineDash([]);
    }
    fieldCtx.putImageData(new ImageData(new Uint8ClampedArray(res.visRgba), w, h), 0, 0);

    // Draw sampled Chamfer SDF normal vectors on fieldCanvas
    if (chkNormals.checked) {
      const step = Math.max(12, Math.round(w / 14));
      fieldCtx.strokeStyle = 'rgba(255,255,255,0.65)';
      fieldCtx.lineWidth = 1;
      for (let y = step; y < h - step; y += step) {
        for (let x = step; x < w - step; x += step) {
          if (res.grid[y * w + x] !== 0) continue;
          const nx = res.normX[y * w + x];
          const ny = res.normY[y * w + x];
          if (Math.hypot(nx, ny) > 0.5) {
            fieldCtx.beginPath();
            fieldCtx.moveTo(x, y);
            fieldCtx.lineTo(x + nx * 8, y + ny * 8);
            fieldCtx.stroke();
          }
        }
      }
    }

    // Draw gravity well centers
    const pxPerMm = w / 60;
    fieldCtx.strokeStyle = '#fff';
    fieldCtx.lineWidth = 1.5;
    for (const gw of res.wells) {
      fieldCtx.beginPath();
      fieldCtx.arc(gw.x * pxPerMm, gw.y * pxPerMm, gw.mass * 5 * pxPerMm, 0, Math.PI * 2);
      fieldCtx.stroke();
    }

    liveCvStats.textContent =
`CV TOTAL : ${res.timings.totalMs.toFixed(2)} ms (${(1000 / Math.max(0.05, res.timings.totalMs)).toFixed(0)} FPS) | INTRINSICS: ${chkIntr.checked ? 'ON' : 'OFF'} 
STAGES   : warp=${res.timings.warpMs.toFixed(2)}ms | classify=${res.timings.classifyMs.toFixed(2)}ms | sdf+morph=${res.timings.fieldsMs.toFixed(2)}ms
WELLS    : ${res.wells.map((gw) => `(${gw.x.toFixed(1)},${gw.y.toFixed(1)}mm m=${gw.mass.toFixed(1)})`).join(' ') || 'none'}`;
  }
  requestAnimationFrame(loop);
}

(async () => {
  await populateCameraSelect(selCamera, camMgr, cal.cameraDeviceId, false);
  await engine.initFromUrl('/cv_hand_simd.wasm');
  configureRes();
  setNavStatus(`// WAT SIMD128 (${(engine.binaryBytes / 1024).toFixed(2)} KB)`);
  if (selCamera.value !== 'sim') await switchCamera(selCamera.value);
  requestAnimationFrame(loop);
})();
