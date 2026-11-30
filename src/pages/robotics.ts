import { loadCalibration, saveCalibration } from '../cv/index.ts';
import {
  ALL_DIAGNOSTIC_PATTERNS,
  PAPER_H_MM,
  PAPER_W_MM,
  WebSocketLineUsTransport,
  formatG01Mm,
  formatG28,
  formatG94,
  formatM114,
  formatM291,
  machineToPaper,
  paperToMachine,
  parseGCode,
  parsePositionReply,
  unitsToMm,
  validateMoveSafety,
  type DiagnosticPattern,
} from '../robotics/index.ts';
import { mountNav, setNavStatus } from '../ui/nav.ts';

mountNav('robotics', '// stand-alone real-time Line-us exerciser');

const cal = loadCalibration();
const inpUrl = document.getElementById('inpUrl') as HTMLInputElement;
const btnConnect = document.getElementById('btnConnect') as HTMLButtonElement;
const btnDisconnect = document.getElementById('btnDisconnect') as HTMLButtonElement;
const btnHome = document.getElementById('btnHome') as HTMLButtonElement;
const btnPenToggle = document.getElementById('btnPenToggle') as HTMLButtonElement;
const connState = document.getElementById('connState') as HTMLSpanElement;
const jogCanvas = document.getElementById('jogCanvas') as HTMLCanvasElement;
const jctx = jogCanvas.getContext('2d')!;
const jogCoords = document.getElementById('jogCoords') as HTMLDivElement;
const selZoom = document.getElementById('selZoom') as HTMLSelectElement;
const selSpeed = document.getElementById('selSpeed') as HTMLSelectElement;
const chkNoGestures = document.getElementById('chkNoGestures') as HTMLInputElement;
const btnPausePlot = document.getElementById('btnPausePlot') as HTMLButtonElement;
const btnClearQueue = document.getElementById('btnClearQueue') as HTMLButtonElement;
const btnCenterArm = document.getElementById('btnCenterArm') as HTMLButtonElement;
const btnResetView = document.getElementById('btnResetView') as HTMLButtonElement;
const btnClearTrail = document.getElementById('btnClearTrail') as HTMLButtonElement;
const btnFindReal = document.getElementById('btnFindReal') as HTMLButtonElement;
const queueStatus = document.getElementById('queueStatus') as HTMLSpanElement;
const patternList = document.getElementById('patternList') as HTMLDivElement;
const btnPing = document.getElementById('btnPing') as HTMLButtonElement;
const pingSummary = document.getElementById('pingSummary') as HTMLSpanElement;
const rttCanvas = document.getElementById('rttCanvas') as HTMLCanvasElement;
const rctx = rttCanvas.getContext('2d')!;
const inpGcode = document.getElementById('inpGcode') as HTMLInputElement;
const btnSend = document.getElementById('btnSend') as HTMLButtonElement;
const safetyNote = document.getElementById('safetyNote') as HTMLDivElement;
const wireLog = document.getElementById('wireLog') as HTMLPreElement;

inpUrl.value = cal.endpointUrl;
let client: WebSocketLineUsTransport | null = null;
let penDown = false;
let armPaperPos: { x: number; y: number } | null = null;
let activePreview: DiagnosticPattern | null = ALL_DIAGNOSTIC_PATTERNS[0];
let jogTrail: Array<{ x1: number; y1: number; x2: number; y2: number; down: boolean }> = [];
const logLines: string[] = [];

const PAD = 24;
const BASE_SCALE = Math.min((jogCanvas.width - PAD * 2) / PAPER_W_MM, (jogCanvas.height - PAD * 2) / PAPER_H_MM);
let viewZoom = 1;
let viewCenterX = PAPER_W_MM / 2;
let viewCenterY = PAPER_H_MM / 2;

function clampViewCenter(): void {
  const halfW = PAPER_W_MM / (2 * viewZoom);
  const halfH = PAPER_H_MM / (2 * viewZoom);
  viewCenterX = Math.max(halfW, Math.min(PAPER_W_MM - halfW, viewCenterX));
  viewCenterY = Math.max(halfH, Math.min(PAPER_H_MM - halfH, viewCenterY));
}

function paperToCanvas(px: number, py: number): { x: number; y: number } {
  const scale = BASE_SCALE * viewZoom;
  return {
    x: jogCanvas.width / 2 + (px - viewCenterX) * scale,
    y: jogCanvas.height / 2 + (py - viewCenterY) * scale,
  };
}

function canvasToPaper(sx: number, sy: number): { x: number; y: number } {
  const scale = BASE_SCALE * viewZoom;
  return {
    x: viewCenterX + (sx - jogCanvas.width / 2) / scale,
    y: viewCenterY + (sy - jogCanvas.height / 2) / scale,
  };
}

function setZoom(nextZoom: number, anchor?: { x: number; y: number }): void {
  const clamped = Math.max(1, Math.min(8, nextZoom));
  if (anchor && clamped > 1) {
    // Keep anchor point stable under cursor while zooming
    const ratio = viewZoom / clamped;
    viewCenterX = anchor.x + (viewCenterX - anchor.x) * ratio;
    viewCenterY = anchor.y + (viewCenterY - anchor.y) * ratio;
  }
  viewZoom = clamped;
  if (viewZoom <= 1) {
    viewCenterX = PAPER_W_MM / 2;
    viewCenterY = PAPER_H_MM / 2;
  } else {
    clampViewCenter();
  }
  // Sync dropdown to nearest preset if exact match
  const preset = [1, 2, 4, 8].find((z) => Math.abs(z - viewZoom) < 0.05);
  if (preset) selZoom.value = String(preset);
  renderJogPad();
}

function appendLog(dir: 'TX' | 'RX' | 'SYS', msg: string): void {
  const ts = new Date().toISOString().slice(11, 23);
  logLines.push(`${ts} [${dir}] ${msg}`);
  if (logLines.length > 250) logLines.shift();
  wireLog.textContent = logLines.join('\n');
  wireLog.scrollTop = wireLog.scrollHeight;
}

function setConnectedUI(connected: boolean): void {
  btnConnect.disabled = connected;
  btnDisconnect.disabled = !connected;
  btnHome.disabled = !connected;
  btnPenToggle.disabled = !connected;
  btnPing.disabled = !connected;
  btnSend.disabled = !connected;
  document.querySelectorAll<HTMLButtonElement>('.run-pat').forEach((b) => { b.disabled = !connected; });
}

function renderJogPad(): void {
  const scale = BASE_SCALE * viewZoom;
  jctx.fillStyle = '#f6f6f6';
  jctx.fillRect(0, 0, jogCanvas.width, jogCanvas.height);

  // Paper rectangle in canvas coordinates
  const topLeft = paperToCanvas(0, 0);
  const paperWpx = PAPER_W_MM * scale;
  const paperHpx = PAPER_H_MM * scale;

  jctx.fillStyle = '#fff';
  jctx.fillRect(topLeft.x, topLeft.y, paperWpx, paperHpx);

  // Clip drafting grid, preview, and trails to paper bounds
  jctx.save();
  jctx.beginPath();
  jctx.rect(topLeft.x, topLeft.y, paperWpx, paperHpx);
  jctx.clip();

  // Adaptive drafting grid: 10mm major, 5mm/1mm minor as you zoom in
  const minorStep = viewZoom >= 4 ? 1 : viewZoom >= 2 ? 2 : 5;
  jctx.strokeStyle = '#f0f0f0';
  jctx.lineWidth = 1;
  for (let x = 0; x <= PAPER_W_MM; x += minorStep) {
    const p = paperToCanvas(x, 0);
    jctx.beginPath();
    jctx.moveTo(p.x, topLeft.y);
    jctx.lineTo(p.x, topLeft.y + paperHpx);
    jctx.stroke();
  }
  for (let y = 0; y <= PAPER_H_MM; y += minorStep) {
    const p = paperToCanvas(0, y);
    jctx.beginPath();
    jctx.moveTo(topLeft.x, p.y);
    jctx.lineTo(topLeft.x + paperWpx, p.y);
    jctx.stroke();
  }

  // Major 10mm grid
  jctx.strokeStyle = '#ddd';
  jctx.lineWidth = 1;
  for (let x = 0; x <= PAPER_W_MM; x += 10) {
    const p = paperToCanvas(x, 0);
    jctx.beginPath();
    jctx.moveTo(p.x, topLeft.y);
    jctx.lineTo(p.x, topLeft.y + paperHpx);
    jctx.stroke();
  }
  for (let y = 0; y <= PAPER_H_MM; y += 10) {
    const p = paperToCanvas(0, y);
    jctx.beginPath();
    jctx.moveTo(topLeft.x, p.y);
    jctx.lineTo(topLeft.x + paperWpx, p.y);
    jctx.stroke();
  }

  // Optional pattern preview overlay
  if (activePreview) {
    let cx = 0, cy = 0, cz = 1000;
    for (const raw of activePreview.commands) {
      const cmd = parseGCode(raw);
      if (cmd.code !== 'G01' && cmd.code !== 'G28') continue;
      const nx = cmd.x !== undefined ? unitsToMm(cmd.x) : cx;
      const ny = cmd.y !== undefined ? unitsToMm(cmd.y) : cy;
      const nz = cmd.z !== undefined ? cmd.z : cz;
      const p1 = machineToPaper(cx, cy);
      const p2 = machineToPaper(nx, ny);
      if (cz < 150 && nz < 150) {
        const c1 = paperToCanvas(p1.x, p1.y);
        const c2 = paperToCanvas(p2.x, p2.y);
        jctx.strokeStyle = '#bbb';
        jctx.lineWidth = 1;
        jctx.beginPath();
        jctx.moveTo(c1.x, c1.y);
        jctx.lineTo(c2.x, c2.y);
        jctx.stroke();
      }
      cx = nx; cy = ny; cz = nz;
    }
  }

  // Completed (plotted) trail in black
  for (const seg of jogTrail) {
    const c1 = paperToCanvas(seg.x1, seg.y1);
    const c2 = paperToCanvas(seg.x2, seg.y2);
    jctx.strokeStyle = seg.down ? '#000' : '#bbb';
    jctx.lineWidth = seg.down ? 1.8 : 0.7;
    jctx.setLineDash(seg.down ? [] : [3, 3]);
    jctx.beginPath();
    jctx.moveTo(c1.x, c1.y);
    jctx.lineTo(c2.x, c2.y);
    jctx.stroke();
  }
  jctx.setLineDash([]);

  // Pending (queued) trace in blue so user can draw ahead of the plotter at any speed
  if (jogQueue.length > 0) {
    let prevPt: { x: number; y: number } | null = armPaperPos;
    let prevDown = penDown;
    for (const step of jogQueue) {
      if (prevPt && Math.hypot(step.x - prevPt.x, step.y - prevPt.y) > 0.01) {
        const c1 = paperToCanvas(prevPt.x, prevPt.y);
        const c2 = paperToCanvas(step.x, step.y);
        const isDraw = step.down && prevDown;
        jctx.strokeStyle = isDraw ? '#2563eb' : 'rgba(37, 99, 235, 0.35)';
        jctx.lineWidth = isDraw ? 1.8 : 0.8;
        jctx.setLineDash(isDraw ? [] : [3, 3]);
        jctx.beginPath();
        jctx.moveTo(c1.x, c1.y);
        jctx.lineTo(c2.x, c2.y);
        jctx.stroke();
      }
      prevPt = { x: step.x, y: step.y };
      prevDown = step.down;
    }
    jctx.setLineDash([]);
  }
  jctx.restore();

  // Paper outline
  jctx.strokeStyle = '#000';
  jctx.lineWidth = 1.5;
  jctx.strokeRect(topLeft.x, topLeft.y, paperWpx, paperHpx);

  // Current arm reticle
  if (armPaperPos) {
    const a = paperToCanvas(armPaperPos.x, armPaperPos.y);
    jctx.fillStyle = penDown ? '#000' : '#fff';
    jctx.strokeStyle = '#000';
    jctx.lineWidth = 1.5;
    jctx.beginPath(); jctx.arc(a.x, a.y, 5, 0, Math.PI * 2); jctx.fill(); jctx.stroke();
  }

  // Minimap + scale badge when zoomed in (> 1x)
  if (viewZoom > 1.01) {
    const mmW = 60;
    const mmH = 90;
    const mx = jogCanvas.width - mmW - 10;
    const my = 10;
    jctx.fillStyle = 'rgba(255,255,255,0.92)';
    jctx.fillRect(mx, my, mmW, mmH);
    jctx.strokeStyle = '#000';
    jctx.lineWidth = 1;
    jctx.strokeRect(mx, my, mmW, mmH);

    // Visible viewport box inside 60x90mm sheet
    const visTL = canvasToPaper(0, 0);
    const visBR = canvasToPaper(jogCanvas.width, jogCanvas.height);
    const vx1 = Math.max(0, visTL.x);
    const vy1 = Math.max(0, visTL.y);
    const vx2 = Math.min(PAPER_W_MM, visBR.x);
    const vy2 = Math.min(PAPER_H_MM, visBR.y);
    jctx.fillStyle = 'rgba(0,0,0,0.12)';
    jctx.fillRect(mx + vx1, my + vy1, Math.max(2, vx2 - vx1), Math.max(2, vy2 - vy1));
    jctx.strokeStyle = '#000';
    jctx.lineWidth = 1.2;
    jctx.strokeRect(mx + vx1, my + vy1, Math.max(2, vx2 - vx1), Math.max(2, vy2 - vy1));

    if (armPaperPos) {
      jctx.fillStyle = '#000';
      jctx.beginPath();
      jctx.arc(mx + armPaperPos.x, my + armPaperPos.y, 2, 0, Math.PI * 2);
      jctx.fill();
    }
  }

  // Scale readout badge (top-left)
  const dragStepMm = Math.max(0.15, 1.0 / viewZoom);
  jctx.fillStyle = 'rgba(255,255,255,0.88)';
  jctx.fillRect(8, 8, 225, 18);
  jctx.fillStyle = '#000';
  jctx.font = '11px monospace';
  jctx.fillText(
    `${viewZoom.toFixed(1)}x | ${scale.toFixed(1)} px/mm | step ${dragStepMm.toFixed(2)}mm`,
    12,
    21,
  );
}

function paperFromJogEvent(ev: PointerEvent | WheelEvent): { x: number; y: number } | null {
  const r = jogCanvas.getBoundingClientRect();
  const sx = (ev.clientX - r.left) * (jogCanvas.width / r.width);
  const sy = (ev.clientY - r.top) * (jogCanvas.height / r.height);
  const pt = canvasToPaper(sx, sy);
  if (pt.x < 0 || pt.x > PAPER_W_MM || pt.y < 0 || pt.y > PAPER_H_MM) return null;
  return pt;
}

interface JogStep {
  x: number;
  y: number;
  down: boolean;
}

// Decoupled sampling vs. execution:
// - User drawing appends every sampled point into `jogQueue` with ZERO drops (even while paused or offline).
// - Background worker drains `jogQueue` strictly 1-in-flight (inFlight = 1): benchmarked on Firmware 3.2.0Beta4
//   at 11.3 ms/seg (0 congestion spikes) vs 54.3 ms/seg (2064 ms TCP backoff spikes) with 2-in-flight.
let isJogDragging = false;
let isPanning = false;
let panLastClient = { x: 0, y: 0 };
const jogQueue: JogStep[] = [];
let plotPaused = false;
let workerRunning = false;
let plottedCount = 0;

function updateQueueStatus(): void {
  const lastRtt = client ? client.getTelemetry().lastRttMs : 0;
  const rttTxt = lastRtt > 0 ? ` | ${lastRtt.toFixed(0)}ms/seg` : '';
  const stateTxt = plotPaused ? ' [PAUSED]' : workerRunning ? ' [PLOTTING]' : '';
  queueStatus.textContent = `Queued: ${jogQueue.length} | Plotted: ${plottedCount}${rttTxt}${stateTxt}`;
}

function setPenUI(down: boolean): void {
  penDown = down;
  btnPenToggle.textContent = penDown ? 'PEN: DOWN (Z0)' : 'PEN: UP (Z1000)';
}

async function runPlotterWorker(): Promise<void> {
  if (workerRunning || plotPaused) return;
  if (!client || client.state !== 'CONNECTED') return;
  workerRunning = true;
  updateQueueStatus();
  try {
    while (!plotPaused && jogQueue.length > 0 && client && client.state === 'CONNECTED') {
      const step = jogQueue.shift()!;
      const prev = armPaperPos;
      const prevDown = penDown;
      const m = paperToMachine(step.x, step.y);
      const z = step.down ? 0 : 1000;
      jogCoords.textContent = `Plotting: (${step.x.toFixed(2)}, ${step.y.toFixed(2)}mm) | G01 X${Math.round(m.x * 20)} Y${Math.round(m.y * 20)} Z${z}`;
      updateQueueStatus();

      // Strict 1-in-flight: wait for `ok` from ESP8266 before sending next segment (zero TCP congestion)
      await client.send(formatG01Mm(m.x, m.y, z)).catch(() => {});

      armPaperPos = { x: step.x, y: step.y };
      setPenUI(step.down);
      if (prev && Math.hypot(step.x - prev.x, step.y - prev.y) > 0.01) {
        jogTrail.push({ x1: prev.x, y1: prev.y, x2: step.x, y2: step.y, down: step.down && prevDown });
      }
      plottedCount++;
      renderJogPad();
      updateQueueStatus();
    }
  } finally {
    workerRunning = false;
    updateQueueStatus();
  }
}

function enqueueJog(step: JogStep): void {
  // Always record the desired trace (even if paused or not yet connected) — zero dropped points!
  jogQueue.push(step);
  renderJogPad();
  updateQueueStatus();
  void runPlotterWorker();
}

function finishJogStroke(ev: PointerEvent): void {
  if (isJogDragging) {
    const pt = paperFromJogEvent(ev);
    const last = pt ?? (jogQueue.length > 0 ? jogQueue[jogQueue.length - 1] : armPaperPos);
    if (pt) enqueueJog({ x: pt.x, y: pt.y, down: true });
    if (last) enqueueJog({ x: last.x, y: last.y, down: false });
  }
  isJogDragging = false;
  if (isPanning) {
    isPanning = false;
    jogCanvas.style.cursor = 'crosshair';
  }
}

jogCanvas.addEventListener('contextmenu', (ev) => ev.preventDefault());

jogCanvas.addEventListener('wheel', (ev) => {
  ev.preventDefault();
  const anchor = paperFromJogEvent(ev) ?? { x: viewCenterX, y: viewCenterY };
  const factor = ev.deltaY < 0 ? 1.25 : 0.8;
  setZoom(viewZoom * factor, anchor);
}, { passive: false });

jogCanvas.addEventListener('pointerdown', (ev) => {
  // Right-click, middle-click, or Shift+click pans the zoomed viewport
  if (ev.button === 2 || ev.button === 1 || ev.shiftKey) {
    isPanning = true;
    panLastClient = { x: ev.clientX, y: ev.clientY };
    jogCanvas.style.cursor = 'grabbing';
    jogCanvas.setPointerCapture(ev.pointerId);
    return;
  }
  const pt = paperFromJogEvent(ev);
  if (!pt) return;
  isJogDragging = true;
  jogCanvas.setPointerCapture(ev.pointerId);
  // Travel pen-UP to stroke start, then lower pen-DOWN while button is held
  enqueueJog({ x: pt.x, y: pt.y, down: false });
  enqueueJog({ x: pt.x, y: pt.y, down: true });
});

jogCanvas.addEventListener('pointermove', (ev) => {
  if (isPanning) {
    const r = jogCanvas.getBoundingClientRect();
    const dxPx = (ev.clientX - panLastClient.x) * (jogCanvas.width / r.width);
    const dyPx = (ev.clientY - panLastClient.y) * (jogCanvas.height / r.height);
    panLastClient = { x: ev.clientX, y: ev.clientY };
    const scale = BASE_SCALE * viewZoom;
    viewCenterX -= dxPx / scale;
    viewCenterY -= dyPx / scale;
    clampViewCenter();
    renderJogPad();
    return;
  }
  const pt = paperFromJogEvent(ev);
  if (!pt) return;
  const m = paperToMachine(pt.x, pt.y);
  jogCoords.textContent = `Cursor: (${pt.x.toFixed(2)}, ${pt.y.toFixed(2)}mm) -> X${Math.round(m.x * 20)} Y${Math.round(m.y * 20)}`;
  const dragStepMm = Math.max(0.15, 1.0 / viewZoom);
  const refPt = jogQueue.length > 0 ? jogQueue[jogQueue.length - 1] : armPaperPos;
  if (isJogDragging && (!refPt || Math.hypot(pt.x - refPt.x, pt.y - refPt.y) >= dragStepMm)) {
    enqueueJog({ x: pt.x, y: pt.y, down: true });
  }
});

jogCanvas.addEventListener('pointerup', finishJogStroke);
jogCanvas.addEventListener('pointercancel', finishJogStroke);

btnPausePlot.onclick = () => {
  plotPaused = !plotPaused;
  btnPausePlot.textContent = plotPaused ? 'RESUME PLOT' : 'PAUSE PLOT';
  updateQueueStatus();
  if (!plotPaused) void runPlotterWorker();
};

btnClearQueue.onclick = () => {
  jogQueue.length = 0;
  // Lift pen safely at current position if connected and pen is down
  if (client && client.state === 'CONNECTED' && penDown && armPaperPos) {
    jogQueue.push({ x: armPaperPos.x, y: armPaperPos.y, down: false });
    if (!plotPaused) void runPlotterWorker();
  }
  renderJogPad();
  updateQueueStatus();
};

selZoom.onchange = () => {
  const anchor = armPaperPos ?? { x: viewCenterX, y: viewCenterY };
  setZoom(Number(selZoom.value), anchor);
};

btnCenterArm.onclick = () => {
  if (armPaperPos) {
    viewCenterX = armPaperPos.x;
    viewCenterY = armPaperPos.y;
    clampViewCenter();
    renderJogPad();
  }
};

btnResetView.onclick = () => {
  setZoom(1);
};

btnClearTrail.onclick = () => {
  jogTrail = [];
  plottedCount = 0;
  renderJogPad();
  updateQueueStatus();
};

function renderRttChart(rtts: number[]): void {
  rctx.fillStyle = '#fff';
  rctx.fillRect(0, 0, rttCanvas.width, rttCanvas.height);
  if (!rtts.length) return;
  const maxVal = Math.max(80, ...rtts);
  const w = rttCanvas.width, h = rttCanvas.height;
  const bw = Math.max(4, Math.floor((w - 16) / rtts.length) - 2);
  const y60 = h - (60 / maxVal) * (h - 20) - 10;
  rctx.strokeStyle = '#888';
  rctx.setLineDash([3, 3]);
  rctx.beginPath(); rctx.moveTo(0, y60); rctx.lineTo(w, y60); rctx.stroke();
  rctx.setLineDash([]);
  for (let i = 0; i < rtts.length; i++) {
    const bh = Math.max(2, (rtts[i] / maxVal) * (h - 20));
    rctx.fillStyle = rtts[i] > 60 ? '#000' : '#555';
    rctx.fillRect(8 + i * (bw + 2), h - bh - 10, bw, bh);
  }
  rctx.fillStyle = '#000';
  rctx.font = '10px monospace';
  rctx.fillText(`MAX:${maxVal.toFixed(1)}ms | dashed=60ms DTIM threshold`, 6, 12);
}

for (const pat of ALL_DIAGNOSTIC_PATTERNS) {
  const row = document.createElement('div');
  row.style.cssText = 'border:1px solid #000; padding:5px; display:flex; justify-content:space-between; gap:8px; align-items:center;';
  row.innerHTML = `
    <div><strong>${pat.name}</strong> <span class="muted">(${pat.commands.length})</span><br /><span class="muted">${pat.description}</span></div>
    <div style="display:flex; gap:4px;">
      <button class="prev-pat">VIEW</button>
      <button class="run-pat" disabled>RUN</button>
    </div>
  `;
  row.querySelector<HTMLButtonElement>('.prev-pat')!.onclick = () => {
    activePreview = pat;
    renderJogPad();
  };
  row.querySelector<HTMLButtonElement>('.run-pat')!.onclick = async () => {
    if (!client || client.state !== 'CONNECTED') return;
    activePreview = pat;
    jogTrail = [];
    renderJogPad();
    appendLog('SYS', `Running ${pat.name} (${pat.commands.length} cmds, 1-in-flight)...`);
    const t0 = performance.now();
    let ok = 0;
    for (const cmd of pat.commands) {
      if (!client || client.state !== 'CONNECTED') break;
      const r = await client.send(cmd).catch(() => null);
      if (r?.ok) ok++;
    }
    appendLog('SYS', `Done: ${ok}/${pat.commands.length} ok in ${((performance.now() - t0) / 1000).toFixed(2)}s`);
  };
  patternList.appendChild(row);
}

function currentG94Command(): string {
  const s = Number(selSpeed.value);
  const p = s >= 18 ? 30 : s >= 6 ? 25 : 20;
  return formatG94(s, p);
}

async function applyMotionSettings(): Promise<void> {
  if (!client || client.state !== 'CONNECTED') return;
  await client.send(formatM291(!chkNoGestures.checked)).catch(() => {});
  await client.send(currentG94Command()).catch(() => {});
}

selSpeed.onchange = () => { void applyMotionSettings(); };
chkNoGestures.onchange = () => { void applyMotionSettings(); };

(document.getElementById('btnEmu') as HTMLButtonElement).onclick = () => { inpUrl.value = 'ws://localhost:1338'; };

btnFindReal.onclick = async () => {
  btnFindReal.disabled = true;
  const origText = btnFindReal.textContent;
  btnFindReal.textContent = 'SCANNING...';
  appendLog('SYS', 'Scanning Wi-Fi subnet for Line-us...');
  try {
    const res = await fetch('/api/discover-lineus');
    const data = (await res.json()) as {
      devices?: Array<{ host: string; wsUrl: string; name: string; version: string; serial: string }>;
      error?: string;
    };
    if (data.devices && data.devices.length > 0) {
      const d = data.devices[0];
      inpUrl.value = d.wsUrl;
      appendLog('SYS', `Found ${d.name} (${d.version}) at ${d.wsUrl}`);
    } else {
      appendLog('SYS', `No Line-us found${data.error ? `: ${data.error}` : ' on Wi-Fi subnet.'}`);
    }
  } catch (err) {
    appendLog('SYS', `Discovery request failed: ${(err as Error).message}`);
  } finally {
    btnFindReal.textContent = origText;
    btnFindReal.disabled = false;
  }
};

btnConnect.onclick = async () => {
  // Always tear down any existing transport before opening a new one (preserve any sketched offline trace!)
  if (client) {
    client.disconnect();
    client = null;
  }
  cal.endpointUrl = inpUrl.value.trim();
  saveCalibration(cal);
  btnConnect.disabled = true;
  client = new WebSocketLineUsTransport(cal.endpointUrl, { commandTimeoutMs: 6000 });
  client.onLog(appendLog);
  connState.textContent = '[CONNECTING...]';
  try {
    const h = await client.connect();
    connState.textContent = `[CONNECTED: ${h.name} v${h.version}]`;
    setNavStatus(`// CONNECTED (${h.name})`);
    setConnectedUI(true);

    // Apply Firmware 3.2.0 speed/gesture settings and sync physical arm position via M114
    await applyMotionSettings();
    const posRep = await client.send(formatM114()).catch(() => null);
    if (posRep?.ok) {
      const pos = parsePositionReply(posRep.reply);
      if (pos) {
        armPaperPos = machineToPaper(unitsToMm(pos.xUnits), unitsToMm(pos.yUnits));
        setPenUI(pos.z < 500);
        jogCoords.textContent = `Synced: (${armPaperPos.x.toFixed(2)}, ${armPaperPos.y.toFixed(2)}mm) | Z${Math.round(pos.z)}`;
        renderJogPad();
      }
    }
    // Automatically start draining any trace sketched before connecting
    if (!plotPaused && jogQueue.length > 0) {
      void runPlotterWorker();
    }
  } catch (e) {
    client?.disconnect();
    client = null;
    connState.textContent = `[ERR: ${(e as Error).message}]`;
    setConnectedUI(false);
  }
};

btnDisconnect.onclick = () => {
  jogQueue.length = 0;
  client?.disconnect();
  client = null;
  connState.textContent = '[DISCONNECTED]';
  setNavStatus('// disconnected');
  setConnectedUI(false);
};

window.addEventListener('beforeunload', () => {
  jogQueue.length = 0;
  client?.disconnect();
  client = null;
});

btnHome.onclick = async () => {
  if (!client || client.state !== 'CONNECTED') return;
  penDown = false;
  btnPenToggle.textContent = 'PEN: UP (Z1000)';
  btnPenToggle.classList.remove('active');
  armPaperPos = null;
  jogTrail = [];
  renderJogPad();
  await client.send(formatG28());
};

btnPenToggle.onclick = async () => {
  penDown = !penDown;
  btnPenToggle.textContent = penDown ? 'PEN: DOWN (Z0)' : 'PEN: UP (Z1000)';
  btnPenToggle.classList.toggle('active', penDown);
  if (client && client.state === 'CONNECTED' && armPaperPos) {
    const m = paperToMachine(armPaperPos.x, armPaperPos.y);
    await client.send(formatG01Mm(m.x, m.y, penDown ? 0 : 1000));
  }
  renderJogPad();
};

btnPing.onclick = async () => {
  if (!client || client.state !== 'CONNECTED') return;
  btnPing.disabled = true;
  const rtts: number[] = [];
  for (let i = 0; i < 30; i++) {
    const r = await client.send(formatG01Mm(60 + (i % 2) * 0.5, 0, 1000));
    rtts.push(r.rttMs);
    renderRttChart(rtts);
  }
  const s = [...rtts].sort((a, b) => a - b);
  const p50 = s[Math.floor(s.length * 0.5)];
  const p95 = s[Math.floor(s.length * 0.95)];
  const max = s[s.length - 1];
  const spikes = rtts.filter((v) => v > 60).length;
  pingSummary.textContent = `p50=${p50.toFixed(1)}ms | p95=${p95.toFixed(1)}ms | max=${max.toFixed(1)}ms | >60ms=${spikes}`;
  btnPing.disabled = false;
};

inpGcode.oninput = () => {
  const p = parseGCode(inpGcode.value);
  if (p.code === 'G01' && p.x !== undefined && p.y !== undefined) {
    const s = validateMoveSafety(p.x, p.y);
    safetyNote.textContent = s.safe ? 'Safety check: SAFE inside workspace.' : `WARNING: ${s.reason}`;
  } else {
    safetyNote.textContent = `Parsed: ${p.code}`;
  }
};
btnSend.onclick = async () => {
  if (client && client.state === 'CONNECTED') await client.send(inpGcode.value);
};

renderJogPad();
