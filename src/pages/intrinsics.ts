import {
  CameraManager,
  DEFAULT_BOARD_SPEC,
  buildPrintableChessboardSvg,
  calibrateCameraZhang,
  detectChessboardCorners,
  exportIntrinsicsJson,
  getCameraFocus,
  loadCalibration,
  parseIntrinsicsJson,
  populateCameraSelect,
  saveCalibration,
  synthesizeDistortedBoardPose,
  type CameraIntrinsics,
} from '../cv/index.ts';
import { mountNav } from '../ui/nav.ts';

mountNav('intrinsics', '// optional camera intrinsics (Zhang planar solver)');

const boardCanvas = document.getElementById('boardCanvas') as HTMLCanvasElement;
const bctx = boardCanvas.getContext('2d', { willReadFrequently: true })!;
const intrVideo = document.getElementById('intrVideo') as HTMLVideoElement;
const selCamera = document.getElementById('selCamera') as HTMLSelectElement;
const btnRefreshCams = document.getElementById('btnRefreshCams') as HTMLButtonElement;
const btnCapture = document.getElementById('btnCapture') as HTMLButtonElement;
const btnAutoSim = document.getElementById('btnAutoSim') as HTMLButtonElement;
const btnSolve = document.getElementById('btnSolve') as HTMLButtonElement;
const btnClearPoses = document.getElementById('btnClearPoses') as HTMLButtonElement;
const btnPrintBoard = document.getElementById('btnPrintBoard') as HTMLButtonElement;
const chkEnableIntr = document.getElementById('chkEnableIntr') as HTMLInputElement;
const intrStatus = document.getElementById('intrStatus') as HTMLSpanElement;
const detectBadge = document.getElementById('detectBadge') as HTMLSpanElement;
const poseCount = document.getElementById('poseCount') as HTMLSpanElement;
const intrReadout = document.getElementById('intrReadout') as HTMLPreElement;
const jsonEditor = document.getElementById('jsonEditor') as HTMLTextAreaElement;
const fileImport = document.getElementById('fileImport') as HTMLInputElement;

const CAM_W = 480;
const CAM_H = 360;
const SIM_GT: CameraIntrinsics = {
  width: CAM_W, height: CAM_H, fx: 430, fy: 432, cx: 242, cy: 178,
  k1: -0.22, k2: 0.05, p1: 0, p2: 0, rmsError: 0, sampleCount: 0, timestamp: '',
};

let cal = loadCalibration();
const camMgr = new CameraManager();
let capturedPoses: Array<Array<[number, number]>> = [];
let lastDetected: Array<[number, number]> | null = null;
let simPoseIdx = 0;

const SIM_POSES = [
  { rx: 0.28, ry: -0.22, rz: 0.05, tx: -10, ty: 5, tz: 190 },
  { rx: -0.25, ry: 0.24, rz: -0.08, tx: 14, ty: -8, tz: 205 },
  { rx: 0.18, ry: 0.30, rz: 0.18, tx: -8, ty: -12, tz: 185 },
  { rx: -0.32, ry: -0.18, rz: -0.15, tx: 12, ty: 10, tz: 210 },
  { rx: 0.05, ry: -0.34, rz: 0.26, tx: 0, ty: 6, tz: 195 },
  { rx: 0.34, ry: 0.08, rz: -0.22, tx: -12, ty: -4, tz: 200 },
];

(document.getElementById('printBoard') as HTMLDivElement).innerHTML =
  buildPrintableChessboardSvg(DEFAULT_BOARD_SPEC);

function refreshIntrinsicsDisplay(): void {
  chkEnableIntr.checked = cal.useIntrinsics;
  const intr = cal.intrinsics;
  if (!intr) {
    intrReadout.textContent =
`STATUS : NO INTRINSICS LOADED (OPTIONAL)
NOTE   : The CV pipeline operates cleanly using pure perspective homography
         when intrinsics are disabled or unavailable.
         Calibrate below or import a JSON file to enable radial undistortion.`;
    jsonEditor.value = '';
  } else {
    intrReadout.textContent =
`STATUS   : ${cal.useIntrinsics ? 'ENABLED IN CV PIPELINE' : 'LOADED (CURRENTLY DISABLED)'}
IMAGE    : ${intr.width} x ${intr.height} px
FOCAL    : fx = ${intr.fx.toFixed(2)} px,  fy = ${intr.fy.toFixed(2)} px
CENTER   : cx = ${intr.cx.toFixed(2)} px,  cy = ${intr.cy.toFixed(2)} px
DISTORT  : k1 = ${intr.k1.toFixed(5)},  k2 = ${intr.k2.toFixed(5)},  p1 = ${intr.p1.toFixed(4)},  p2 = ${intr.p2.toFixed(4)}
RMS ERR  : ${intr.rmsError.toFixed(4)} px (${intr.sampleCount} poses)
UPDATED  : ${intr.timestamp}`;
    jsonEditor.value = exportIntrinsicsJson(intr);
  }
  poseCount.textContent = `CAPTURED POSES: ${capturedPoses.length} (min 3)`;
  btnSolve.disabled = capturedPoses.length < 3;
}

function drawCornersOverlay(corners: Array<[number, number]>): void {
  bctx.strokeStyle = '#000';
  bctx.lineWidth = 1;
  bctx.beginPath();
  for (let i = 0; i < corners.length; i++) {
    const [x, y] = corners[i];
    if (i === 0) bctx.moveTo(x, y); else bctx.lineTo(x, y);
  }
  bctx.stroke();
  for (let i = 0; i < corners.length; i++) {
    const [x, y] = corners[i];
    bctx.fillStyle = i === 0 ? '#000' : '#fff';
    bctx.strokeStyle = '#000';
    bctx.beginPath(); bctx.arc(x, y, 3.5, 0, Math.PI * 2); bctx.fill(); bctx.stroke();
  }
}

function renderSimulatedBoardPreview(): void {
  bctx.fillStyle = '#eee';
  bctx.fillRect(0, 0, CAM_W, CAM_H);
  const pose = SIM_POSES[simPoseIdx % SIM_POSES.length];
  const pts = synthesizeDistortedBoardPose(SIM_GT, DEFAULT_BOARD_SPEC, pose);
  lastDetected = pts;

  // Draw chessboard cells approximated from distorted inner corners
  const cols = DEFAULT_BOARD_SPEC.innerCols;
  const rows = DEFAULT_BOARD_SPEC.innerRows;
  for (let r = 0; r < rows - 1; r++) {
    for (let c = 0; c < cols - 1; c++) {
      bctx.fillStyle = (r + c) % 2 === 0 ? '#111' : '#fff';
      const p0 = pts[r * cols + c];
      const p1 = pts[r * cols + c + 1];
      const p2 = pts[(r + 1) * cols + c + 1];
      const p3 = pts[(r + 1) * cols + c];
      bctx.beginPath();
      bctx.moveTo(p0[0], p0[1]); bctx.lineTo(p1[0], p1[1]);
      bctx.lineTo(p2[0], p2[1]); bctx.lineTo(p3[0], p3[1]);
      bctx.closePath();
      bctx.fill();
    }
  }
  drawCornersOverlay(pts);
  detectBadge.textContent = `CORNERS: ${pts.length}/${cols * rows} (SIM POSE #${(simPoseIdx % SIM_POSES.length) + 1}, k1=-0.22)`;
}

let lastDetectTs = 0;
function loop(now: number): void {
  if (selCamera.value === 'sim') {
    renderSimulatedBoardPreview();
  } else if (intrVideo.videoWidth) {
    bctx.drawImage(intrVideo, 0, 0, CAM_W, CAM_H);
    // Run corner detector at ~6 Hz to keep UI responsive on live webcam
    if (now - lastDetectTs > 160) {
      lastDetectTs = now;
      const rgba = bctx.getImageData(0, 0, CAM_W, CAM_H).data;
      lastDetected = detectChessboardCorners(rgba, CAM_W, CAM_H, DEFAULT_BOARD_SPEC);
    }
    if (lastDetected) {
      drawCornersOverlay(lastDetected);
      detectBadge.textContent = `CORNERS: ${lastDetected.length}/24 LOCKED (READY TO CAPTURE)`;
    } else {
      detectBadge.textContent = 'CORNERS: searching for 6x4 inner chessboard...';
    }
  }
  requestAnimationFrame(loop);
}

btnCapture.onclick = () => {
  if (!lastDetected) {
    intrStatus.textContent = 'No 6x4 chessboard locked yet. Hold sheet flat & well lit.';
    return;
  }
  capturedPoses.push(lastDetected.map(([x, y]) => [x, y]));
  if (selCamera.value === 'sim') simPoseIdx++;
  intrStatus.textContent = `Captured pose #${capturedPoses.length}. Tilt board to a new angle.`;
  refreshIntrinsicsDisplay();
};

btnAutoSim.onclick = () => {
  capturedPoses = SIM_POSES.map((p) => synthesizeDistortedBoardPose(SIM_GT, DEFAULT_BOARD_SPEC, p));
  intrStatus.textContent = 'Synthesized 6 barrel-distorted poses (k1=-0.22). Click SOLVE INTRINSICS.';
  refreshIntrinsicsDisplay();
};

btnSolve.onclick = () => {
  try {
    const solved = calibrateCameraZhang(capturedPoses, DEFAULT_BOARD_SPEC, CAM_W, CAM_H);
    cal.intrinsics = solved;
    cal.useIntrinsics = true;
    saveCalibration(cal);
    intrStatus.textContent = `Solved! RMS=${solved.rmsError.toFixed(4)}px | k1=${solved.k1.toFixed(4)} (saved & enabled).`;
    refreshIntrinsicsDisplay();
  } catch (e) {
    intrStatus.textContent = `Solve failed: ${(e as Error).message}`;
  }
};

btnClearPoses.onclick = () => {
  capturedPoses = [];
  intrStatus.textContent = 'Cleared captured poses.';
  refreshIntrinsicsDisplay();
};

btnPrintBoard.onclick = () => window.print();

(document.getElementById('btnSaveIntr') as HTMLButtonElement).onclick = () => {
  cal.useIntrinsics = chkEnableIntr.checked;
  saveCalibration(cal);
  intrStatus.textContent = `Saved (intrinsics ${cal.useIntrinsics ? 'ENABLED' : 'DISABLED'}).`;
  refreshIntrinsicsDisplay();
};

(document.getElementById('btnClearIntr') as HTMLButtonElement).onclick = () => {
  cal.intrinsics = null;
  cal.useIntrinsics = false;
  saveCalibration(cal);
  intrStatus.textContent = 'Cleared intrinsics. Pipeline reverted to pure homography.';
  refreshIntrinsicsDisplay();
};

(document.getElementById('btnExportJson') as HTMLButtonElement).onclick = () => {
  if (!cal.intrinsics) return;
  const blob = new Blob([exportIntrinsicsJson(cal.intrinsics)], { type: 'application/json' });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = 'camera-intrinsics.json';
  a.click();
  URL.revokeObjectURL(url);
};

(document.getElementById('btnImportJson') as HTMLButtonElement).onclick = () => fileImport.click();
fileImport.onchange = async () => {
  const file = fileImport.files?.[0];
  if (!file) return;
  try {
    const text = await file.text();
    cal.intrinsics = parseIntrinsicsJson(text);
    cal.useIntrinsics = true;
    saveCalibration(cal);
    intrStatus.textContent = `Imported ${file.name} and enabled in pipeline.`;
    refreshIntrinsicsDisplay();
  } catch (e) {
    intrStatus.textContent = `Import error: ${(e as Error).message}`;
  }
};

(document.getElementById('btnApplyJson') as HTMLButtonElement).onclick = () => {
  try {
    cal.intrinsics = parseIntrinsicsJson(jsonEditor.value);
    cal.useIntrinsics = chkEnableIntr.checked;
    saveCalibration(cal);
    intrStatus.textContent = 'Loaded intrinsics JSON into pipeline.';
    refreshIntrinsicsDisplay();
  } catch (e) {
    intrStatus.textContent = `JSON error: ${(e as Error).message}`;
  }
};

async function switchCamera(deviceId: string): Promise<void> {
  if (deviceId === 'sim') {
    camMgr.stop();
  } else {
    try {
      await camMgr.start(intrVideo, deviceId, CAM_W, CAM_H, 30, getCameraFocus(cal, deviceId));
    } catch (e) {
      alert(`Camera failed: ${(e as Error).message}`);
      selCamera.value = 'sim';
      camMgr.stop();
    }
  }
}

selCamera.onchange = () => { void switchCamera(selCamera.value); };
btnRefreshCams.onclick = async () => {
  await populateCameraSelect(selCamera, camMgr, cal.cameraDeviceId, true);
};

(async () => {
  await populateCameraSelect(selCamera, camMgr, cal.cameraDeviceId, false);
  if (selCamera.value !== 'sim') await switchCamera(selCamera.value);
  refreshIntrinsicsDisplay();
  requestAnimationFrame(loop);
})();
