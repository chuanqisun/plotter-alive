import { computeReprojectionError, solveHomography, type QuadPoints } from '../core/homography.ts';
import { WatSimdCVEngine, type WorkloadId } from '../core/wasm-cv.ts';
import { mountNav, setNavStatus } from '../ui/nav.ts';

mountNav('benchmark', '// WAT SIMD128 profiler & self-test');

const btnRunAll = document.getElementById('btnRunAll') as HTMLButtonElement;
const selIters = document.getElementById('selIters') as HTMLSelectElement;
const benchStatus = document.getElementById('benchStatus') as HTMLSpanElement;
const benchRows = document.getElementById('benchRows') as HTMLTableSectionElement;
const assertOut = document.getElementById('assertOut') as HTMLPreElement;

const CAM_W = 480;
const CAM_H = 360;
const SIM_QUAD: QuadPoints = [[90, 24], [385, 32], [410, 340], [72, 332]];

function makeSyntheticFrame(): Uint8ClampedArray {
  const buf = new Uint8ClampedArray(CAM_W * CAM_H * 4);
  for (let y = 0; y < CAM_H; y++) {
    for (let x = 0; x < CAM_W; x++) {
      const i = (y * CAM_W + x) * 4;
      buf[i] = 244; buf[i + 1] = 244; buf[i + 2] = 240; buf[i + 3] = 255;
      if (Math.abs(Math.hypot(x - 240, y - 180) - 95) < 5 && y < 170) {
        buf[i] = 28; buf[i + 1] = 78; buf[i + 2] = 216;
      }
      if (Math.hypot(x - 200, y - 220) < 22) {
        buf[i] = 124; buf[i + 1] = 58; buf[i + 2] = 237;
      }
    }
  }
  return buf;
}

const engine = new WatSimdCVEngine();

async function runSuite(): Promise<void> {
  if (!engine.ready) return;
  btnRunAll.disabled = true;
  const iters = Number(selIters.value);
  benchStatus.textContent = `Running correctness assertions + ${iters}-frame matrix...`;
  const frame = makeSyntheticFrame();

  // 1. Correctness assertions
  const logs: string[] = [];
  const check = (name: string, pass: boolean, detail: string) => {
    logs.push(`[${pass ? 'PASS' : 'FAIL'}] ${name} — ${detail}`);
  };

  const H240 = solveHomography(SIM_QUAD, [[0, 0], [240, 0], [240, 360], [0, 360]]);
  const rms = computeReprojectionError(H240, SIM_QUAD, [[0, 0], [240, 0], [240, 360], [0, 360]]);
  check('Homography Keystone RMS', rms < 1e-4, `${rms.toFixed(6)} px`);

  engine.configure(240, 360);
  const zero = new Uint8Array(240 * 360);
  const resW2 = engine.process(frame, CAM_W, CAM_H, H240, zero, zero, zero, {
    workload: 2, sepMode: 0, satThresh: 72, valThresh: 195, persistFrames: 1, useArmMask: false, denoise: true,
  });
  check('Gravity Well Detection', resW2.wells.length >= 1, `wells=${resW2.wells.length}`);

  let normUnitOk = true;
  let checkedNormals = 0;
  for (let i = 0; i < resW2.normX.length; i += 37) {
    const l = Math.hypot(resW2.normX[i], resW2.normY[i]);
    if (l > 0.01) {
      checkedNormals++;
      if (Math.abs(l - 1.0) > 0.05) normUnitOk = false;
    }
  }
  check('Chamfer SDF Unit Normals', normUnitOk && checkedNormals > 100, `sampled=${checkedNormals}`);
  check('Binary Footprint', engine.binaryBytes < 6000, `${(engine.binaryBytes / 1024).toFixed(2)} KB`);
  assertOut.textContent = logs.join('\n');

  // 2. Performance matrix
  const cases: Array<{ w: number; h: number; wl: WorkloadId; wlName: string }> = [
    { w: 120, h: 180, wl: 0, wlName: 'W1 Ricochet' },
    { w: 240, h: 360, wl: 0, wlName: 'W1 Ricochet' },
    { w: 240, h: 360, wl: 1, wlName: 'W2 Erosion' },
    { w: 240, h: 360, wl: 2, wlName: 'W3 Gravity' },
    { w: 480, h: 720, wl: 2, wlName: 'W3 Gravity' },
  ];

  benchRows.innerHTML = '';
  for (const c of cases) {
    engine.configure(c.w, c.h);
    const Hmat = solveHomography(SIM_QUAD, [[0, 0], [c.w, 0], [c.w, c.h], [0, c.h]]);
    const z = new Uint8Array(c.w * c.h);
    const totals: number[] = [];
    let sW = 0, sC = 0, sF = 0;

    for (let i = -5; i < iters; i++) {
      const r = engine.process(frame, CAM_W, CAM_H, Hmat, z, z, z, {
        workload: c.wl, sepMode: 0, satThresh: 72, valThresh: 195, persistFrames: 1, useArmMask: false, denoise: true,
      });
      if (i >= 0) {
        totals.push(r.timings.totalMs);
        sW += r.timings.warpMs;
        sC += r.timings.classifyMs;
        sF += r.timings.fieldsMs;
      }
    }
    const sorted = [...totals].sort((a, b) => a - b);
    const mean = totals.reduce((a, b) => a + b, 0) / totals.length;
    const p95 = sorted[Math.floor(sorted.length * 0.95)];
    const fps = 1000 / Math.max(0.01, mean);
    const pass60 = p95 <= 16.67;

    const tr = document.createElement('tr');
    tr.innerHTML = `
      <td>${c.w}x${c.h}</td>
      <td>${c.wlName}</td>
      <td>${(sW / iters).toFixed(2)}ms</td>
      <td>${(sC / iters).toFixed(2)}ms</td>
      <td>${(sF / iters).toFixed(2)}ms</td>
      <td><strong>${mean.toFixed(2)}ms</strong> (${p95.toFixed(2)}ms)</td>
      <td>${fps.toFixed(0)}</td>
      <td><strong>${pass60 ? 'PASS' : 'FAIL'}</strong></td>
    `;
    benchRows.appendChild(tr);
  }

  benchStatus.textContent = `Done (${iters} frames/case).`;
  btnRunAll.disabled = false;
}

btnRunAll.onclick = () => { void runSuite(); };

(async () => {
  await engine.initFromUrl('/cv_hand_simd.wasm');
  setNavStatus(`// WAT SIMD128 (${(engine.binaryBytes / 1024).toFixed(2)} KB)`);
})();
