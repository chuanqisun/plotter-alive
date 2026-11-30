import { loadCalibration, resetCalibration, rgbToHex } from '../cv/index.ts';
import { mountNav } from '../ui/nav.ts';

mountNav('index', '// modular CV + robotics workbench');

const readout = document.getElementById('configReadout') as HTMLPreElement;
const btnReset = document.getElementById('btnResetAll') as HTMLButtonElement;

function renderConfig(): void {
  const cal = loadCalibration();
  const intr = cal.intrinsics;
  readout.textContent =
`CAMERA DEVICE : ${cal.cameraDeviceId === 'sim' ? 'SIMULATED OVERHEAD RIG' : cal.cameraDeviceId}
ROBOT TARGET  : ${cal.endpointUrl}
INTRINSICS    : ${cal.useIntrinsics && intr ? `ENABLED (RMS=${intr.rmsError.toFixed(3)}px, k1=${intr.k1.toFixed(3)})` : intr ? 'LOADED (DISABLED / OPTIONAL)' : 'NOT CALIBRATED (OPTIONAL)'}
--------------------------------------
SIM QUAD      : ${JSON.stringify(cal.simQuad)}
WEBCAM QUAD   : ${JSON.stringify(cal.webcamQuad)}
--------------------------------------
SAT THRESHOLD : ${cal.satThresh}
VAL THRESHOLD : ${cal.valThresh}
PERSISTENCE   : ${cal.persistFrames} frames
TRAJ DILATION : ${cal.trajDilationMm.toFixed(1)} mm
PLOTTER INK   : ${cal.plotterInkRgb ? rgbToHex(cal.plotterInkRgb) : 'NOT SAMPLED'}
HUMAN INK     : ${cal.humanInkRgb ? rgbToHex(cal.humanInkRgb) : 'NOT SAMPLED'}
INK COLOR REFS: ${cal.plotterInkRgb && cal.humanInkRgb ? (cal.useInkColors ? `ON (tol=${cal.inkColorTolerance})` : 'OFF') : 'INACTIVE (sample both on CV page)'}`;
}

btnReset.onclick = () => {
  resetCalibration();
  renderConfig();
};

renderConfig();
