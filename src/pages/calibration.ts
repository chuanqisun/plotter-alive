import { loadCalibration, resetCalibration, saveCalibration } from '../core/calibration-store.ts';
import { computeReprojectionError, solveHomography, type QuadPoints } from '../core/homography.ts';
import { WatSimdCVEngine } from '../core/wasm-cv.ts';
import { mountNav, setNavStatus } from '../ui/nav.ts';

mountNav('calibration', '// homography & optical calibration');

const camCanvas = document.getElementById('camCalCanvas') as HTMLCanvasElement;
const cctx = camCanvas.getContext('2d', { willReadFrequently: true })!;
const rectCanvas = document.getElementById('rectCanvas') as HTMLCanvasElement;
const rctx = rectCanvas.getContext('2d')!;
const calVideo = document.getElementById('calVideo') as HTMLVideoElement;
const homographyInfo = document.getElementById('homographyInfo') as HTMLPreElement;
const maskStats = document.getElementById('maskStats') as HTMLPreElement;
const saveMsg = document.getElementById('saveMsg') as HTMLSpanElement;

const selCam = document.getElementById('selCam') as HTMLSelectElement;
const rngSat = document.getElementById('rngSat') as HTMLInputElement;
const rngVal = document.getElementById('rngVal') as HTMLInputElement;
const rngPersist = document.getElementById('rngPersist') as HTMLInputElement;

const CAM_W = 480;
const CAM_H = 360;
const W = 240;
const H = 360;
const DST_QUAD: QuadPoints = [[0, 0], [W, 0], [W, H], [0, H]];

let cal = loadCalibration();
rngSat.value = String(cal.satThresh);
rngVal.value = String(cal.valThresh);
rngPersist.value = String(cal.persistFrames);
(document.getElementById('valSat') as HTMLElement).textContent = rngSat.value;
(document.getElementById('valVal') as HTMLElement).textContent = rngVal.value;
(document.getElementById('valPersist') as HTMLElement).textContent = rngPersist.value;

const engine = new WatSimdCVEngine();
const zeroMask = new Uint8Array(W * H);
let stream: MediaStream | null = null;
let dragCorner = -1;

function activeQuad(): QuadPoints {
  return selCam.value === 'webcam' ? cal.webcamQuad : cal.simQuad;
}

// Draw synthetic tilted paper with 4 corner fiducials + sample colored/black strokes
function renderSimCalibrationRig(): Uint8ClampedArray {
  cctx.fillStyle = '#333';
  cctx.fillRect(0, 0, CAM_W, CAM_H);
  const [tl, tr, br, bl] = cal.simQuad;
  cctx.fillStyle = '#f8f8f6';
  cctx.beginPath();
  cctx.moveTo(tl[0], tl[1]); cctx.lineTo(tr[0], tr[1]);
  cctx.lineTo(br[0], br[1]); cctx.lineTo(bl[0], bl[1]);
  cctx.closePath();
  cctx.fill();

  // Sample test shapes inside quad
  const cx = (tl[0] + tr[0] + br[0] + bl[0]) / 4;
  const cy = (tl[1] + tr[1] + br[1] + bl[1]) / 4;
  cctx.strokeStyle = '#1d4ed8';
  cctx.lineWidth = 7;
  cctx.beginPath(); cctx.arc(cx, cy, 55, -2.2, -0.9); cctx.stroke();
  cctx.fillStyle = '#7c3aed';
  cctx.beginPath(); cctx.arc(cx + 32, cy + 45, 18, 0, Math.PI * 2); cctx.fill();
  cctx.strokeStyle = '#111';
  cctx.lineWidth = 3;
  cctx.beginPath(); cctx.moveTo(cx - 50, cy + 60); cctx.lineTo(cx + 50, cy - 40); cctx.stroke();

  return new Uint8ClampedArray(cctx.getImageData(0, 0, CAM_W, CAM_H).data);
}

function drawQuadHandles(q: QuadPoints): void {
  cctx.strokeStyle = '#000';
  cctx.lineWidth = 1.5;
  cctx.beginPath();
  cctx.moveTo(q[0][0], q[0][1]);
  for (let i = 1; i < 4; i++) cctx.lineTo(q[i][0], q[i][1]);
  cctx.closePath();
  cctx.stroke();

  const labels = ['TL', 'TR', 'BR', 'BL'];
  for (let i = 0; i < 4; i++) {
    cctx.fillStyle = dragCorner === i ? '#000' : '#fff';
    cctx.strokeStyle = '#000';
    cctx.fillRect(q[i][0] - 6, q[i][1] - 6, 12, 12);
    cctx.strokeRect(q[i][0] - 6, q[i][1] - 6, 12, 12);
    cctx.fillStyle = '#000';
    cctx.font = '10px monospace';
    cctx.fillText(labels[i], q[i][0] + 8, q[i][1] - 6);
  }
}

camCanvas.addEventListener('pointerdown', (ev) => {
  const r = camCanvas.getBoundingClientRect();
  const x = (ev.clientX - r.left) * (CAM_W / r.width);
  const y = (ev.clientY - r.top) * (CAM_H / r.height);
  const q = activeQuad();
  dragCorner = q.findIndex(([qx, qy]) => Math.hypot(qx - x, qy - y) < 16);
  if (dragCorner >= 0) camCanvas.setPointerCapture(ev.pointerId);
});
camCanvas.addEventListener('pointermove', (ev) => {
  if (dragCorner < 0) return;
  const r = camCanvas.getBoundingClientRect();
  const x = Math.max(0, Math.min(CAM_W - 1, Math.round((ev.clientX - r.left) * (CAM_W / r.width))));
  const y = Math.max(0, Math.min(CAM_H - 1, Math.round((ev.clientY - r.top) * (CAM_H / r.height))));
  activeQuad()[dragCorner] = [x, y];
});
camCanvas.addEventListener('pointerup', () => { dragCorner = -1; });

selCam.onchange = async () => {
  if (selCam.value === 'webcam') {
    try {
      stream = await navigator.mediaDevices.getUserMedia({ video: { width: CAM_W, height: CAM_H } });
      calVideo.srcObject = stream;
    } catch (e) {
      alert(`Webcam unavailable: ${(e as Error).message}`);
      selCam.value = 'sim';
    }
  } else if (stream) {
    stream.getTracks().forEach((t) => t.stop());
    stream = null;
  }
};

const syncRange = (el: HTMLInputElement, valId: string, apply: (v: number) => void) => {
  el.oninput = () => {
    const v = Number(el.value);
    (document.getElementById(valId) as HTMLElement).textContent = String(v);
    apply(v);
  };
};
syncRange(rngSat, 'valSat', (v) => { cal.satThresh = v; });
syncRange(rngVal, 'valVal', (v) => { cal.valThresh = v; });
syncRange(rngPersist, 'valPersist', (v) => { cal.persistFrames = v; });

(document.getElementById('btnSave') as HTMLButtonElement).onclick = () => {
  saveCalibration(cal);
  saveMsg.textContent = 'Saved to localStorage (Studio will use this quad & thresholds).';
};
(document.getElementById('btnReset') as HTMLButtonElement).onclick = () => {
  cal = resetCalibration();
  rngSat.value = String(cal.satThresh);
  rngVal.value = String(cal.valThresh);
  rngPersist.value = String(cal.persistFrames);
  saveMsg.textContent = 'Reset to defaults.';
};
(document.getElementById('btnPrint') as HTMLButtonElement).onclick = () => window.print();

// Exact 1:1 millimeter printable 60x90 mm SVG registration sheet
(document.getElementById('printTarget') as HTMLDivElement).innerHTML = `
  <svg xmlns="http://www.w3.org/2000/svg" width="80mm" height="110mm" viewBox="0 0 80 110" style="border:1px solid #000; background:#fff;">
    <rect x="10" y="10" width="60" height="90" fill="none" stroke="#000" stroke-width="0.4" />
    <!-- 4 High-Contrast Corner Fiducial Squares (6x6 mm) -->
    <rect x="4" y="4" width="6" height="6" fill="#000" />
    <rect x="70" y="4" width="6" height="6" fill="#000" />
    <rect x="70" y="100" width="6" height="6" fill="#000" />
    <rect x="4" y="100" width="6" height="6" fill="#000" />
    <!-- Center Crosshair (30, 45 mm inside paper) -->
    <line x1="35" y1="55" x2="45" y2="55" stroke="#000" stroke-width="0.25" />
    <line x1="40" y1="50" x2="40" y2="60" stroke="#000" stroke-width="0.25" />
    <!-- 10mm Scale Verification Bar -->
    <line x1="10" y1="105" x2="20" y2="105" stroke="#000" stroke-width="0.5" />
    <text x="22" y="106.5" font-family="monospace" font-size="3" fill="#000">10mm CHECK | LINE-US 60x90mm (X:700..1900, Y:-900..900)</text>
  </svg>
`;

function frameLoop(): void {
  let raw: Uint8ClampedArray | null = null;
  if (selCam.value === 'webcam' && calVideo.videoWidth) {
    cctx.drawImage(calVideo, 0, 0, CAM_W, CAM_H);
    raw = new Uint8ClampedArray(cctx.getImageData(0, 0, CAM_W, CAM_H).data);
  } else {
    raw = renderSimCalibrationRig();
  }

  const q = activeQuad();
  drawQuadHandles(q);

  try {
    const Hmat = solveHomography(q, DST_QUAD);
    const rms = computeReprojectionError(Hmat, q, DST_QUAD);
    homographyInfo.textContent =
`HOMOGRAPHY H (paper -> cam) | RMS ERR: ${rms.toFixed(6)} px
[${Hmat[0].toFixed(4)}, ${Hmat[1].toFixed(4)}, ${Hmat[2].toFixed(2)}]
[${Hmat[3].toFixed(4)}, ${Hmat[4].toFixed(4)}, ${Hmat[5].toFixed(2)}]
[${Hmat[6].toFixed(6)}, ${Hmat[7].toFixed(6)}, ${Hmat[8].toFixed(2)}]`;

    if (engine.ready && raw) {
      const res = engine.process(raw, CAM_W, CAM_H, Hmat, zeroMask, zeroMask, zeroMask, {
        workload: 2,
        sepMode: 0,
        satThresh: cal.satThresh,
        valThresh: cal.valThresh,
        persistFrames: cal.persistFrames,
        useArmMask: false,
        denoise: true,
      });
      rctx.putImageData(new ImageData(new Uint8ClampedArray(res.visRgba), W, H), 0, 0);
      let wall = 0;
      let grav = 0;
      for (let i = 0; i < res.grid.length; i++) {
        if (res.grid[i] === 1) wall++;
        else if (res.grid[i] === 3) grav++;
      }
      maskStats.textContent =
`WAT SIMD128 : ${res.timings.totalMs.toFixed(2)} ms (warp=${res.timings.warpMs.toFixed(2)} cls=${res.timings.classifyMs.toFixed(2)} sdf=${res.timings.fieldsMs.toFixed(2)})
WALL PIXELS : ${wall} (${((wall / (W * H)) * 100).toFixed(2)}%)
GRAV PIXELS : ${grav} | WELLS DETECTED: ${res.wells.length}`;
    }
  } catch (e) {
    homographyInfo.textContent = `HOMOGRAPHY ERROR: ${(e as Error).message}`;
  }

  requestAnimationFrame(frameLoop);
}

(async () => {
  await engine.initFromUrl('/cv_hand_simd.wasm');
  engine.configure(W, H);
  setNavStatus(`// WAT SIMD128 (${(engine.binaryBytes / 1024).toFixed(2)} KB)`);
  requestAnimationFrame(frameLoop);
})();
