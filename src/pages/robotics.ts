// Thin UI Controller for 06 Robotics — all trace queueing & hardware execution live in LineUsDrawingEngine.

import { loadCalibration, saveCalibration } from '../cv/index.ts';
import {
  LineUsDrawingEngine,
  PAPER_H_MM,
  PAPER_W_MM,
  WebSocketLineUsTransport,
  buildBoundarySweepPattern,
  paperToMachine,
  type LevelCorner,
  type PaperPoint,
} from '../robotics/index.ts';
import { mountNav, setNavStatus } from '../ui/nav.ts';

mountNav('robotics', '// real-time Line-us drawing & leveling');

const cal = loadCalibration();
const engine = new LineUsDrawingEngine();

// --- DOM refs ---
const inpUrl = document.getElementById('inpUrl') as HTMLInputElement;
const btnEmu = document.getElementById('btnEmu') as HTMLButtonElement;
const btnFindReal = document.getElementById('btnFindReal') as HTMLButtonElement;
const btnConnect = document.getElementById('btnConnect') as HTMLButtonElement;
const btnDisconnect = document.getElementById('btnDisconnect') as HTMLButtonElement;
const btnHome = document.getElementById('btnHome') as HTMLButtonElement;
const btnPenToggle = document.getElementById('btnPenToggle') as HTMLButtonElement;
const connState = document.getElementById('connState') as HTMLSpanElement;

const selZoom = document.getElementById('selZoom') as HTMLSelectElement;
const selSpeed = document.getElementById('selSpeed') as HTMLSelectElement;
const chkNoGestures = document.getElementById('chkNoGestures') as HTMLInputElement;
const btnPausePlot = document.getElementById('btnPausePlot') as HTMLButtonElement;
const btnClearQueue = document.getElementById('btnClearQueue') as HTMLButtonElement;
const btnCenterArm = document.getElementById('btnCenterArm') as HTMLButtonElement;
const btnResetView = document.getElementById('btnResetView') as HTMLButtonElement;
const btnClearTrail = document.getElementById('btnClearTrail') as HTMLButtonElement;
const queueStatus = document.getElementById('queueStatus') as HTMLSpanElement;

const jogCanvas = document.getElementById('jogCanvas') as HTMLCanvasElement;
const jctx = jogCanvas.getContext('2d')!;
const jogCoords = document.getElementById('jogCoords') as HTMLDivElement;

const btnBoundary = document.getElementById('btnBoundary') as HTMLButtonElement;
const lvlTL = document.getElementById('lvlTL') as HTMLInputElement;
const lvlTR = document.getElementById('lvlTR') as HTMLInputElement;
const lvlBR = document.getElementById('lvlBR') as HTMLInputElement;
const lvlBL = document.getElementById('lvlBL') as HTMLInputElement;
const btnLevelApply = document.getElementById('btnLevelApply') as HTMLButtonElement;
const btnLevelDefault = document.getElementById('btnLevelDefault') as HTMLButtonElement;
const btnLevelClear = document.getElementById('btnLevelClear') as HTMLButtonElement;
const levelStatus = document.getElementById('levelStatus') as HTMLDivElement;
const wireLog = document.getElementById('wireLog') as HTMLPreElement;

inpUrl.value = cal.endpointUrl;
const logLines: string[] = [];

function appendLog(dir: 'TX' | 'RX' | 'SYS', msg: string): void {
  const ts = new Date().toISOString().slice(11, 23);
  logLines.push(`${ts} [${dir}] ${msg}`);
  if (logLines.length > 200) logLines.shift();
  wireLog.textContent = logLines.join('\n');
  wireLog.scrollTop = wireLog.scrollHeight;
}

function setConnectedUI(connected: boolean): void {
  btnConnect.disabled = connected;
  btnDisconnect.disabled = !connected;
  btnHome.disabled = !connected;
  btnPenToggle.disabled = !connected;
  btnBoundary.disabled = !connected;
  btnLevelApply.disabled = !connected;
  btnLevelDefault.disabled = !connected;
  btnLevelClear.disabled = !connected;
  document.querySelectorAll<HTMLButtonElement>('.btn-lvl-go').forEach((b) => { b.disabled = !connected; });
}

// --- Viewport (Zoom & Pan) ---
const PAD = 24;
const BASE_SCALE = Math.min((jogCanvas.width - PAD * 2) / PAPER_W_MM, (jogCanvas.height - PAD * 2) / PAPER_H_MM);
let viewZoom = 1;
let viewCenterX = PAPER_W_MM / 2;
let viewCenterY = PAPER_H_MM / 2;

function clampView(): void {
  const halfW = PAPER_W_MM / (2 * viewZoom);
  const halfH = PAPER_H_MM / (2 * viewZoom);
  viewCenterX = Math.max(halfW, Math.min(PAPER_W_MM - halfW, viewCenterX));
  viewCenterY = Math.max(halfH, Math.min(PAPER_H_MM - halfH, viewCenterY));
}

function paperToCanvas(px: number, py: number): PaperPoint {
  const s = BASE_SCALE * viewZoom;
  return { x: jogCanvas.width / 2 + (px - viewCenterX) * s, y: jogCanvas.height / 2 + (py - viewCenterY) * s };
}

function canvasToPaper(sx: number, sy: number): PaperPoint {
  const s = BASE_SCALE * viewZoom;
  return { x: viewCenterX + (sx - jogCanvas.width / 2) / s, y: viewCenterY + (sy - jogCanvas.height / 2) / s };
}

function setZoom(nextZoom: number, anchor?: PaperPoint): void {
  const clamped = Math.max(1, Math.min(8, nextZoom));
  if (anchor && clamped > 1) {
    const ratio = viewZoom / clamped;
    viewCenterX = anchor.x + (viewCenterX - anchor.x) * ratio;
    viewCenterY = anchor.y + (viewCenterY - anchor.y) * ratio;
  }
  viewZoom = clamped;
  if (viewZoom <= 1) {
    viewCenterX = PAPER_W_MM / 2;
    viewCenterY = PAPER_H_MM / 2;
  } else {
    clampView();
  }
  const preset = [1, 2, 4, 8].find((z) => Math.abs(z - viewZoom) < 0.05);
  if (preset) selZoom.value = String(preset);
  renderCanvas();
}

function paperFromEvent(ev: PointerEvent | WheelEvent): PaperPoint | null {
  const r = jogCanvas.getBoundingClientRect();
  const pt = canvasToPaper(
    (ev.clientX - r.left) * (jogCanvas.width / r.width),
    (ev.clientY - r.top) * (jogCanvas.height / r.height),
  );
  return pt.x >= 0 && pt.x <= PAPER_W_MM && pt.y >= 0 && pt.y <= PAPER_H_MM ? pt : null;
}

// --- Canvas Rendering ---
function renderCanvas(): void {
  const scale = BASE_SCALE * viewZoom;
  jctx.fillStyle = '#f6f6f6';
  jctx.fillRect(0, 0, jogCanvas.width, jogCanvas.height);

  const tl = paperToCanvas(0, 0);
  const wPx = PAPER_W_MM * scale;
  const hPx = PAPER_H_MM * scale;
  jctx.fillStyle = '#fff';
  jctx.fillRect(tl.x, tl.y, wPx, hPx);

  jctx.save();
  jctx.beginPath();
  jctx.rect(tl.x, tl.y, wPx, hPx);
  jctx.clip();

  // Adaptive drafting grid
  const drawGrid = (step: number, color: string) => {
    jctx.strokeStyle = color;
    jctx.lineWidth = 1;
    for (let x = 0; x <= PAPER_W_MM; x += step) {
      const p = paperToCanvas(x, 0);
      jctx.beginPath(); jctx.moveTo(p.x, tl.y); jctx.lineTo(p.x, tl.y + hPx); jctx.stroke();
    }
    for (let y = 0; y <= PAPER_H_MM; y += step) {
      const p = paperToCanvas(0, y);
      jctx.beginPath(); jctx.moveTo(tl.x, p.y); jctx.lineTo(tl.x + wPx, p.y); jctx.stroke();
    }
  };
  drawGrid(viewZoom >= 4 ? 1 : viewZoom >= 2 ? 2 : 5, '#f0f0f0');
  drawGrid(10, '#ddd');

  // Plotted trail (black)
  for (const seg of engine.trail) {
    const c1 = paperToCanvas(seg.x1, seg.y1);
    const c2 = paperToCanvas(seg.x2, seg.y2);
    jctx.strokeStyle = seg.down ? '#000' : '#bbb';
    jctx.lineWidth = seg.down ? 1.8 : 0.7;
    jctx.setLineDash(seg.down ? [] : [3, 3]);
    jctx.beginPath(); jctx.moveTo(c1.x, c1.y); jctx.lineTo(c2.x, c2.y); jctx.stroke();
  }

  // Queued trace (blue)
  let prevPt = engine.armPos;
  let prevDown = engine.penDown;
  for (const step of engine.queue) {
    if (prevPt && Math.hypot(step.x - prevPt.x, step.y - prevPt.y) > 0.01) {
      const c1 = paperToCanvas(prevPt.x, prevPt.y);
      const c2 = paperToCanvas(step.x, step.y);
      const draw = step.down && prevDown;
      jctx.strokeStyle = draw ? '#2563eb' : 'rgba(37,99,235,0.35)';
      jctx.lineWidth = draw ? 1.8 : 0.8;
      jctx.setLineDash(draw ? [] : [3, 3]);
      jctx.beginPath(); jctx.moveTo(c1.x, c1.y); jctx.lineTo(c2.x, c2.y); jctx.stroke();
    }
    prevPt = { x: step.x, y: step.y };
    prevDown = step.down;
  }
  jctx.setLineDash([]);
  jctx.restore();

  // Paper border
  jctx.strokeStyle = '#000';
  jctx.lineWidth = 1.5;
  jctx.strokeRect(tl.x, tl.y, wPx, hPx);

  // Arm reticle
  if (engine.armPos) {
    const a = paperToCanvas(engine.armPos.x, engine.armPos.y);
    jctx.fillStyle = engine.penDown ? '#000' : '#fff';
    jctx.strokeStyle = '#000';
    jctx.lineWidth = 1.5;
    jctx.beginPath(); jctx.arc(a.x, a.y, 5, 0, Math.PI * 2); jctx.fill(); jctx.stroke();
  }

  // Minimap when zoomed in
  if (viewZoom > 1.01) {
    const mx = jogCanvas.width - 70;
    const my = 10;
    jctx.fillStyle = 'rgba(255,255,255,0.92)';
    jctx.fillRect(mx, my, 60, 90);
    jctx.strokeStyle = '#000';
    jctx.lineWidth = 1;
    jctx.strokeRect(mx, my, 60, 90);
    const vTL = canvasToPaper(0, 0);
    const vBR = canvasToPaper(jogCanvas.width, jogCanvas.height);
    const x1 = Math.max(0, vTL.x), y1 = Math.max(0, vTL.y);
    const x2 = Math.min(PAPER_W_MM, vBR.x), y2 = Math.min(PAPER_H_MM, vBR.y);
    jctx.fillStyle = 'rgba(0,0,0,0.12)';
    jctx.fillRect(mx + x1, my + y1, Math.max(2, x2 - x1), Math.max(2, y2 - y1));
    jctx.strokeRect(mx + x1, my + y1, Math.max(2, x2 - x1), Math.max(2, y2 - y1));
  }

  // Scale badge
  const stepMm = Math.max(0.15, 1.0 / viewZoom);
  jctx.fillStyle = 'rgba(255,255,255,0.88)';
  jctx.fillRect(8, 8, 225, 18);
  jctx.fillStyle = '#000';
  jctx.font = '11px monospace';
  jctx.fillText(`${viewZoom.toFixed(1)}x | ${scale.toFixed(1)} px/mm | step ${stepMm.toFixed(2)}mm`, 12, 21);
}

function syncStatusUI(): void {
  const lastRtt = engine.transport ? engine.transport.getTelemetry().lastRttMs : 0;
  const rttTxt = lastRtt > 0 ? ` | ${lastRtt.toFixed(0)}ms/seg` : '';
  const stateTxt = engine.paused ? ' [PAUSED]' : engine.running ? ' [PLOTTING]' : '';
  queueStatus.textContent = `Queued: ${engine.queue.length} | Plotted: ${engine.plottedCount}${rttTxt}${stateTxt}`;
  btnPenToggle.textContent = engine.penDown ? 'PEN: DOWN (Z0)' : 'PEN: UP (Z1000)';
  renderCanvas();
}

engine.onChange(syncStatusUI);

// --- Pointer & Wheel Events ---
let isDrawing = false;
let isPanning = false;
let panLast = { x: 0, y: 0 };

jogCanvas.addEventListener('contextmenu', (ev) => ev.preventDefault());
jogCanvas.addEventListener('wheel', (ev) => {
  ev.preventDefault();
  setZoom(viewZoom * (ev.deltaY < 0 ? 1.25 : 0.8), paperFromEvent(ev) ?? { x: viewCenterX, y: viewCenterY });
}, { passive: false });

jogCanvas.addEventListener('pointerdown', (ev) => {
  if (ev.button === 2 || ev.button === 1 || ev.shiftKey) {
    isPanning = true;
    panLast = { x: ev.clientX, y: ev.clientY };
    jogCanvas.style.cursor = 'grabbing';
    jogCanvas.setPointerCapture(ev.pointerId);
    return;
  }
  const pt = paperFromEvent(ev);
  if (!pt) return;
  isDrawing = true;
  jogCanvas.setPointerCapture(ev.pointerId);
  engine.startStroke(pt);
});

jogCanvas.addEventListener('pointermove', (ev) => {
  if (isPanning) {
    const r = jogCanvas.getBoundingClientRect();
    const s = BASE_SCALE * viewZoom;
    viewCenterX -= ((ev.clientX - panLast.x) * (jogCanvas.width / r.width)) / s;
    viewCenterY -= ((ev.clientY - panLast.y) * (jogCanvas.height / r.height)) / s;
    panLast = { x: ev.clientX, y: ev.clientY };
    clampView();
    renderCanvas();
    return;
  }
  const pt = paperFromEvent(ev);
  if (!pt) return;
  const m = paperToMachine(pt.x, pt.y);
  jogCoords.textContent = `Cursor: (${pt.x.toFixed(2)}, ${pt.y.toFixed(2)}mm) -> X${Math.round(m.x * 20)} Y${Math.round(m.y * 20)}`;
  if (isDrawing) {
    engine.extendStroke(pt, Math.max(0.15, 1.0 / viewZoom));
  }
});

function onPointerEnd(ev: PointerEvent): void {
  if (isDrawing) engine.endStroke(paperFromEvent(ev));
  isDrawing = false;
  if (isPanning) {
    isPanning = false;
    jogCanvas.style.cursor = 'crosshair';
  }
}
jogCanvas.addEventListener('pointerup', onPointerEnd);
jogCanvas.addEventListener('pointercancel', onPointerEnd);

// --- Pad & Motion Controls ---
selZoom.onchange = () => setZoom(Number(selZoom.value), engine.armPos ?? { x: viewCenterX, y: viewCenterY });
selSpeed.onchange = () => { void engine.applyMotionSettings(Number(selSpeed.value), chkNoGestures.checked); };
chkNoGestures.onchange = () => { void engine.applyMotionSettings(Number(selSpeed.value), chkNoGestures.checked); };

btnPausePlot.onclick = () => {
  engine.setPaused(!engine.paused);
  btnPausePlot.textContent = engine.paused ? 'RESUME PLOT' : 'PAUSE PLOT';
};
btnClearQueue.onclick = () => engine.clearQueue();
btnClearTrail.onclick = () => engine.clearTrail();
btnResetView.onclick = () => setZoom(1);
btnCenterArm.onclick = () => {
  if (!engine.armPos) return;
  viewCenterX = engine.armPos.x;
  viewCenterY = engine.armPos.y;
  clampView();
  renderCanvas();
};

// --- Boundary Trace ---
btnBoundary.onclick = () => {
  const pat = buildBoundarySweepPattern();
  appendLog('SYS', `Queued boundary trace (${pat.commands.length} cmds)`);
  engine.enqueueGCode(pat.commands);
};

// --- Z-Plane Auto-Leveling (G31) ---
const levelInputs: Record<LevelCorner, HTMLInputElement> = { TL: lvlTL, TR: lvlTR, BR: lvlBR, BL: lvlBL };

document.querySelectorAll<HTMLButtonElement>('.btn-lvl-go').forEach((btn) => {
  btn.onclick = async () => {
    const corner = btn.dataset.corner as LevelCorner;
    const z = Number(levelInputs[corner].value) || 0;
    levelStatus.textContent = `Testing ${corner} at Z${z}...`;
    await engine.moveToLevelCorner(corner, z);
    levelStatus.textContent = `At ${corner} (Z${z}). Adjust value until pen lightly touches paper.`;
  };
});

btnLevelApply.onclick = async () => {
  const norm = await engine.applyZLevel(
    Number(lvlTL.value) || 0,
    Number(lvlTR.value) || 0,
    Number(lvlBR.value) || 0,
    Number(lvlBL.value) || 0,
  );
  lvlTL.value = String(norm.tl);
  lvlTR.value = String(norm.tr);
  lvlBR.value = String(norm.br);
  lvlBL.value = String(norm.bl);
  levelStatus.textContent = `Saved G31 S${norm.tl};${norm.tr};${norm.br};${norm.bl}`;
};

btnLevelDefault.onclick = async () => {
  lvlTL.value = '0'; lvlTR.value = '100'; lvlBR.value = '300'; lvlBL.value = '200';
  await engine.applyZLevel(0, 100, 300, 200);
  levelStatus.textContent = 'Applied factory default G31 S0;100;300;200';
};

btnLevelClear.onclick = async () => {
  await engine.clearZLevel();
  levelStatus.textContent = 'Cleared Z-leveling (G31 Sclear)';
};

// --- Connection & Discovery ---
btnEmu.onclick = () => { inpUrl.value = 'ws://localhost:1338'; };

btnFindReal.onclick = async () => {
  btnFindReal.disabled = true;
  btnFindReal.textContent = 'SCANNING...';
  appendLog('SYS', 'Scanning Wi-Fi subnet for Line-us...');
  try {
    const res = await fetch('/api/discover-lineus');
    const data = (await res.json()) as {
      devices?: Array<{ wsUrl: string; name: string; version: string }>;
      error?: string;
    };
    if (data.devices?.length) {
      inpUrl.value = data.devices[0].wsUrl;
      appendLog('SYS', `Found ${data.devices[0].name} (${data.devices[0].version}) at ${data.devices[0].wsUrl}`);
    } else {
      appendLog('SYS', `No Line-us found${data.error ? `: ${data.error}` : ''}`);
    }
  } catch (err) {
    appendLog('SYS', `Discovery failed: ${(err as Error).message}`);
  } finally {
    btnFindReal.textContent = 'FIND REAL LINE-US';
    btnFindReal.disabled = false;
  }
};

btnConnect.onclick = async () => {
  if (engine.transport) {
    engine.transport.disconnect();
    engine.attach(null);
  }
  cal.endpointUrl = inpUrl.value.trim();
  saveCalibration(cal);
  btnConnect.disabled = true;
  const transport = new WebSocketLineUsTransport(cal.endpointUrl, { commandTimeoutMs: 6000 });
  transport.onLog(appendLog);
  connState.textContent = '[CONNECTING...]';
  try {
    const h = await transport.connect();
    engine.attach(transport);
    connState.textContent = `[CONNECTED: ${h.name} v${h.version}]`;
    setNavStatus(`// CONNECTED (${h.name})`);
    setConnectedUI(true);
    await engine.applyMotionSettings(Number(selSpeed.value), chkNoGestures.checked);
    await engine.syncPosition();
  } catch (e) {
    transport.disconnect();
    engine.attach(null);
    connState.textContent = `[ERR: ${(e as Error).message}]`;
    setConnectedUI(false);
  }
};

btnDisconnect.onclick = () => {
  engine.transport?.disconnect();
  engine.attach(null);
  connState.textContent = '[DISCONNECTED]';
  setNavStatus('// disconnected');
  setConnectedUI(false);
};

btnHome.onclick = () => { void engine.home(); };
btnPenToggle.onclick = () => { void engine.setPen(!engine.penDown); };

window.addEventListener('beforeunload', () => {
  engine.transport?.disconnect();
  engine.attach(null);
});

syncStatusUI();
