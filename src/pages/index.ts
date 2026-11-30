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
HUMAN INK     : ${rgbToHex(cal.humanInkRgb)} (${cal.humanInkRgb.join(',')})
PLOTTER INK   : ${rgbToHex(cal.plotterInkRgb)} (${cal.plotterInkRgb.join(',')})
INK LATCH     : ${cal.persistFrames} frames
--------------------------------------
ARM MAPPING   : ${cal.armAffine ? `CALIBRATED (fit ${cal.armFitRmsMm?.toFixed(2)} mm${cal.armVerifyMaxMm !== null ? `, verified ${cal.armVerifyMaxMm.toFixed(2)} mm` : ''})` : 'NOMINAL (run 03 CALIBRATE step 5)'}`;
}

btnReset.onclick = () => {
  resetCalibration();
  renderConfig();
};

renderConfig();
