import { loadCalibration, saveCalibration } from '../cv/index.ts';
import {
  ALL_DIAGNOSTIC_PATTERNS,
  PAPER_H_MM,
  PAPER_W_MM,
  WebSocketLineUsTransport,
  formatG01Mm,
  formatG28,
  machineToPaper,
  paperToMachine,
  parseGCode,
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
const JOG_SCALE = Math.min((jogCanvas.width - PAD * 2) / PAPER_W_MM, (jogCanvas.height - PAD * 2) / PAPER_H_MM);
const JOG_OX = (jogCanvas.width - PAPER_W_MM * JOG_SCALE) / 2;
const JOG_OY = (jogCanvas.height - PAPER_H_MM * JOG_SCALE) / 2;

function appendLog(dir: 'TX' | 'RX' | 'SYS', msg: string): void {
  const ts = new Date().toISOString().slice(11, 23);
  logLines.push(`${ts} [${dir}] ${msg}`);
  if (logLines.length > 250) logLines.shift();
  wireLog.textContent = logLines.join('\n');
  wireLog.scrollTop = wireLog.scrollHeight;
}

function setConnectedUI(connected: boolean): void {
  btnDisconnect.disabled = !connected;
  btnHome.disabled = !connected;
  btnPenToggle.disabled = !connected;
  btnPing.disabled = !connected;
  btnSend.disabled = !connected;
  document.querySelectorAll<HTMLButtonElement>('.run-pat').forEach((b) => { b.disabled = !connected; });
}

function renderJogPad(): void {
  jctx.fillStyle = '#fff';
  jctx.fillRect(0, 0, jogCanvas.width, jogCanvas.height);

  // 10mm drafting grid inside 60x90mm paper
  jctx.strokeStyle = '#eee';
  jctx.lineWidth = 1;
  for (let x = 0; x <= PAPER_W_MM; x += 10) {
    jctx.beginPath();
    jctx.moveTo(JOG_OX + x * JOG_SCALE, JOG_OY);
    jctx.lineTo(JOG_OX + x * JOG_SCALE, JOG_OY + PAPER_H_MM * JOG_SCALE);
    jctx.stroke();
  }
  for (let y = 0; y <= PAPER_H_MM; y += 10) {
    jctx.beginPath();
    jctx.moveTo(JOG_OX, JOG_OY + y * JOG_SCALE);
    jctx.lineTo(JOG_OX + PAPER_W_MM * JOG_SCALE, JOG_OY + y * JOG_SCALE);
    jctx.stroke();
  }

  jctx.strokeStyle = '#000';
  jctx.lineWidth = 1.5;
  jctx.strokeRect(JOG_OX, JOG_OY, PAPER_W_MM * JOG_SCALE, PAPER_H_MM * JOG_SCALE);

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
        jctx.strokeStyle = '#bbb';
        jctx.lineWidth = 1;
        jctx.beginPath();
        jctx.moveTo(JOG_OX + p1.x * JOG_SCALE, JOG_OY + p1.y * JOG_SCALE);
        jctx.lineTo(JOG_OX + p2.x * JOG_SCALE, JOG_OY + p2.y * JOG_SCALE);
        jctx.stroke();
      }
      cx = nx; cy = ny; cz = nz;
    }
  }

  // Live jogged trail
  for (const seg of jogTrail) {
    jctx.strokeStyle = seg.down ? '#000' : '#999';
    jctx.lineWidth = seg.down ? 1.8 : 0.8;
    jctx.setLineDash(seg.down ? [] : [3, 3]);
    jctx.beginPath();
    jctx.moveTo(JOG_OX + seg.x1 * JOG_SCALE, JOG_OY + seg.y1 * JOG_SCALE);
    jctx.lineTo(JOG_OX + seg.x2 * JOG_SCALE, JOG_OY + seg.y2 * JOG_SCALE);
    jctx.stroke();
  }
  jctx.setLineDash([]);

  // Current arm reticle
  if (armPaperPos) {
    const ax = JOG_OX + armPaperPos.x * JOG_SCALE;
    const ay = JOG_OY + armPaperPos.y * JOG_SCALE;
    jctx.fillStyle = penDown ? '#000' : '#fff';
    jctx.strokeStyle = '#000';
    jctx.lineWidth = 1.5;
    jctx.beginPath(); jctx.arc(ax, ay, 5, 0, Math.PI * 2); jctx.fill(); jctx.stroke();
  }
}

function paperFromJogEvent(ev: PointerEvent): { x: number; y: number } | null {
  const r = jogCanvas.getBoundingClientRect();
  const sx = (ev.clientX - r.left) * (jogCanvas.width / r.width);
  const sy = (ev.clientY - r.top) * (jogCanvas.height / r.height);
  const px = (sx - JOG_OX) / JOG_SCALE;
  const py = (sy - JOG_OY) / JOG_SCALE;
  if (px < 0 || px > PAPER_W_MM || py < 0 || py > PAPER_H_MM) return null;
  return { x: px, y: py };
}

let isJogDragging = false;
async function jogToPaper(pt: { x: number; y: number }): Promise<void> {
  if (!client || client.state !== 'CONNECTED' || client.inFlight >= 2) return;
  const prev = armPaperPos;
  armPaperPos = pt;
  if (prev) jogTrail.push({ x1: prev.x, y1: prev.y, x2: pt.x, y2: pt.y, down: penDown });
  renderJogPad();
  const m = paperToMachine(pt.x, pt.y);
  const z = penDown ? 0 : 1000;
  jogCoords.textContent = `Paper: (${pt.x.toFixed(1)}, ${pt.y.toFixed(1)}mm) | G01 X${Math.round(m.x * 20)} Y${Math.round(m.y * 20)} Z${z}`;
  await client.send(formatG01Mm(m.x, m.y, z)).catch(() => {});
}

jogCanvas.addEventListener('pointerdown', (ev) => {
  const pt = paperFromJogEvent(ev);
  if (!pt) return;
  isJogDragging = true;
  jogCanvas.setPointerCapture(ev.pointerId);
  void jogToPaper(pt);
});
jogCanvas.addEventListener('pointermove', (ev) => {
  const pt = paperFromJogEvent(ev);
  if (!pt) return;
  const m = paperToMachine(pt.x, pt.y);
  jogCoords.textContent = `Cursor: (${pt.x.toFixed(1)}, ${pt.y.toFixed(1)}mm) -> X${Math.round(m.x * 20)} Y${Math.round(m.y * 20)}`;
  if (isJogDragging && (!armPaperPos || Math.hypot(pt.x - armPaperPos.x, pt.y - armPaperPos.y) >= 2.0)) {
    void jogToPaper(pt);
  }
});
jogCanvas.addEventListener('pointerup', () => { isJogDragging = false; });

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
    appendLog('SYS', `Running ${pat.name} (${pat.commands.length} cmds)...`);
    const t0 = performance.now();
    let ok = 0;
    for (const cmd of pat.commands) {
      const r = await client.send(cmd);
      if (r.ok) ok++;
    }
    appendLog('SYS', `Done: ${ok}/${pat.commands.length} ok in ${((performance.now() - t0) / 1000).toFixed(2)}s`);
  };
  patternList.appendChild(row);
}

(document.getElementById('btnEmu') as HTMLButtonElement).onclick = () => { inpUrl.value = 'ws://localhost:1338'; };
(document.getElementById('btnReal') as HTMLButtonElement).onclick = () => { inpUrl.value = 'ws://localhost:1339'; };

btnConnect.onclick = async () => {
  cal.endpointUrl = inpUrl.value.trim();
  saveCalibration(cal);
  client = new WebSocketLineUsTransport(cal.endpointUrl, { commandTimeoutMs: 6000 });
  client.onLog(appendLog);
  connState.textContent = '[CONNECTING...]';
  try {
    const h = await client.connect();
    connState.textContent = `[CONNECTED: ${h.name} v${h.version}]`;
    setNavStatus(`// CONNECTED (${h.name})`);
    setConnectedUI(true);
  } catch (e) {
    connState.textContent = `[ERR: ${(e as Error).message}]`;
    setConnectedUI(false);
  }
};

btnDisconnect.onclick = () => {
  client?.disconnect();
  client = null;
  connState.textContent = '[DISCONNECTED]';
  setNavStatus('// disconnected');
  setConnectedUI(false);
};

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
