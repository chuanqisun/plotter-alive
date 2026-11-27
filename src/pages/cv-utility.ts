import {
  CameraManager,
  WatSimdCVEngine,
  computeReprojectionError,
  getActiveIntrinsics,
  loadCalibration,
  populateCameraSelect,
  saveCalibration,
  solveHomography,
  type InkSepMode,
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
const selSep = document.getElementById('selSep') as HTMLSelectElement;
const rngSat = document.getElementById('rngSat') as HTMLInputElement;
const rngVal = document.getElementById('rngVal') as HTMLInputElement;
const rngPersist = document.getElementById('rngPersist') as HTMLInputElement;
const chkDenoise = document.getElementById('chkDenoise') as HTMLInputElement;
const chkNormals = document.getElementById('chkNormals') as HTMLInputElement;
const chkIntr = document.getElementById('chkIntr') as HTMLInputElement;
const liveCvStats = document.getElementById('liveCvStats') as HTMLPreElement;
const benchRows = document.getElementById('benchRows') as HTMLTableSectionElement;
const assertOut = document.getElementById('assertOut') as HTMLPreElement;
const benchStatus = document.getElementById('benchStatus') as HTMLSpanElement;

const CAM_W = 480;
const CAM_H = 360;
const rawOff = document.createElement('canvas');
rawOff.width = CAM_W; rawOff.height = CAM_H;
const rawCtx = rawOff.getContext('2d', { willReadFrequently: true })!;

const cal = loadCalibration();
const camMgr = new CameraManager();
const engine = new WatSimdCVEngine();

rngSat.value = String(cal.satThresh);
rngVal.value = String(cal.valThresh);
rngPersist.value = String(cal.persistFrames);
(document.getElementById('valSat') as HTMLElement).textContent = rngSat.value;
(document.getElementById('valVal') as HTMLElement).textContent = rngVal.value;
(document.getElementById('valPersist') as HTMLElement).textContent = rngPersist.value;
chkIntr.checked = cal.useIntrinsics && Boolean(cal.intrinsics);
chkIntr.disabled = !cal.intrinsics;

let w = 240;
let h = 360;
let zeroMask = new Uint8Array(w * h);

function configureRes(): void {
  const [nw, nh] = selRes.value.split('x').map(Number);
  w = nw; h = nh;
  rgbCanvas.width = w; rgbCanvas.height = h;
  rgbCanvas.style.width = '200px'; rgbCanvas.style.height = '300px';
  fieldCanvas.width = w; fieldCanvas.height = h;
  fieldCanvas.style.width = '200px'; fieldCanvas.style.height = '300px';
  zeroMask = new Uint8Array(w * h);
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

  // Blue curved obstacle
  rawCtx.strokeStyle = '#1d4ed8';
  rawCtx.lineWidth = 7;
  rawCtx.beginPath(); rawCtx.arc(cx, cy - 10, 62, -2.2, -0.9); rawCtx.stroke();
  // Animated purple gravity well blob
  rawCtx.fillStyle = '#7c3aed';
  rawCtx.beginPath(); rawCtx.arc(cx + 24 + phase, cy + 42, 20, 0, Math.PI * 2); rawCtx.fill();
  return new Uint8ClampedArray(rawCtx.getImageData(0, 0, CAM_W, CAM_H).data);
}

async function switchCamera(deviceId: string): Promise<void> {
  if (deviceId === 'sim') {
    camMgr.stop();
  } else {
    try {
      await camMgr.start(cvVideo, deviceId, CAM_W, CAM_H, 60);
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
bind(rngSat, 'valSat', (v) => { cal.satThresh = v; });
bind(rngVal, 'valVal', (v) => { cal.valThresh = v; });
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
    const z = new Uint8Array(c.w * c.h);
    const totals: number[] = [];
    let sw = 0, sc = 0, sf = 0;
    let lastRes = null;
    for (let i = -5; i < iters; i++) {
      const r = engine.process(frame, CAM_W, CAM_H, Hmat, z, z, z, {
        workload: c.wl, sepMode: 0, satThresh: 68, valThresh: 175, persistFrames: 1, useArmMask: false, denoise: true,
      });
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
    const res = engine.process(raw, CAM_W, CAM_H, Hmat, zeroMask, zeroMask, zeroMask, {
      workload: Number(selWorkload.value) as WorkloadId,
      sepMode: Number(selSep.value) as InkSepMode,
      satThresh: cal.satThresh,
      valThresh: cal.valThresh,
      persistFrames: cal.persistFrames,
      useArmMask: false,
      denoise: chkDenoise.checked,
      intrinsics: chkIntr.checked ? getActiveIntrinsics(cal) : null,
    });

    rgbCtx.putImageData(new ImageData(new Uint8ClampedArray(res.warpRgba), w, h), 0, 0);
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
