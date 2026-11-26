import { loadCalibration } from '../core/calibration-store.ts';
import { PAPER_H_MM, PAPER_W_MM, machineToPaper, unitsToMm } from '../core/kinematics.ts';
import { ALL_DIAGNOSTIC_PATTERNS, type DiagnosticPattern } from '../core/patterns.ts';
import { formatG01Mm, formatG28, parseGCode, validateMoveSafety } from '../core/protocol.ts';
import { WebSocketLineUsTransport } from '../core/transport.ts';
import { mountNav, setNavStatus } from '../ui/nav.ts';

mountNav('diagnostics', '// hardware & protocol test console');

const cal = loadCalibration();
const inpUrl = document.getElementById('inpUrl') as HTMLInputElement;
const btnConnect = document.getElementById('btnConnect') as HTMLButtonElement;
const btnDisconnect = document.getElementById('btnDisconnect') as HTMLButtonElement;
const connState = document.getElementById('connState') as HTMLSpanElement;
const patternList = document.getElementById('patternList') as HTMLDivElement;
const btnPing = document.getElementById('btnPing') as HTMLButtonElement;
const pingSummary = document.getElementById('pingSummary') as HTMLSpanElement;
const rttCanvas = document.getElementById('rttCanvas') as HTMLCanvasElement;
const rctx = rttCanvas.getContext('2d')!;
const previewCanvas = document.getElementById('previewCanvas') as HTMLCanvasElement;
const pctx = previewCanvas.getContext('2d')!;
const wireLog = document.getElementById('wireLog') as HTMLPreElement;
const inpGcode = document.getElementById('inpGcode') as HTMLInputElement;
const btnSend = document.getElementById('btnSend') as HTMLButtonElement;
const btnHome = document.getElementById('btnHome') as HTMLButtonElement;
const safetyNote = document.getElementById('safetyNote') as HTMLDivElement;

inpUrl.value = cal.endpointUrl;
let client: WebSocketLineUsTransport | null = null;
const logLines: string[] = [];

function appendLog(dir: 'TX' | 'RX' | 'SYS', msg: string): void {
  const ts = new Date().toISOString().slice(11, 23);
  logLines.push(`${ts} [${dir}] ${msg}`);
  if (logLines.length > 200) logLines.shift();
  wireLog.textContent = logLines.join('\n');
  wireLog.scrollTop = wireLog.scrollHeight;
}

function setConnectedUI(connected: boolean): void {
  btnDisconnect.disabled = !connected;
  btnPing.disabled = !connected;
  btnSend.disabled = !connected;
  btnHome.disabled = !connected;
  document.querySelectorAll<HTMLButtonElement>('.run-pattern-btn').forEach((b) => {
    b.disabled = !connected;
  });
}

function renderPatternPreview(pat: DiagnosticPattern): void {
  pctx.fillStyle = '#fff';
  pctx.fillRect(0, 0, previewCanvas.width, previewCanvas.height);

  const pad = 16;
  const sc = Math.min((previewCanvas.width - pad * 2) / PAPER_W_MM, (previewCanvas.height - pad * 2) / PAPER_H_MM);
  const ox = (previewCanvas.width - PAPER_W_MM * sc) / 2;
  const oy = (previewCanvas.height - PAPER_H_MM * sc) / 2;

  pctx.strokeStyle = '#000';
  pctx.lineWidth = 1.5;
  pctx.strokeRect(ox, oy, PAPER_W_MM * sc, PAPER_H_MM * sc);

  let cx = 0;
  let cy = 0;
  let cz = 1000;
  for (const raw of pat.commands) {
    const cmd = parseGCode(raw);
    if (cmd.code !== 'G01' && cmd.code !== 'G28') continue;
    const nx = cmd.x !== undefined ? unitsToMm(cmd.x) : cx;
    const ny = cmd.y !== undefined ? unitsToMm(cmd.y) : cy;
    const nz = cmd.z !== undefined ? cmd.z : cz;
    const p1 = machineToPaper(cx, cy);
    const p2 = machineToPaper(nx, ny);
    if (cz < 150 && nz < 150) {
      pctx.strokeStyle = '#000';
      pctx.lineWidth = 1.2;
      pctx.setLineDash([]);
      pctx.beginPath();
      pctx.moveTo(ox + p1.x * sc, oy + p1.y * sc);
      pctx.lineTo(ox + p2.x * sc, oy + p2.y * sc);
      pctx.stroke();
    } else if (cx !== 0 || cy !== 0) {
      pctx.strokeStyle = '#bbb';
      pctx.lineWidth = 0.8;
      pctx.setLineDash([3, 3]);
      pctx.beginPath();
      pctx.moveTo(ox + p1.x * sc, oy + p1.y * sc);
      pctx.lineTo(ox + p2.x * sc, oy + p2.y * sc);
      pctx.stroke();
    }
    cx = nx; cy = ny; cz = nz;
  }
  pctx.setLineDash([]);
}

function renderRttChart(rtts: number[]): void {
  rctx.fillStyle = '#fff';
  rctx.fillRect(0, 0, rttCanvas.width, rttCanvas.height);
  if (!rtts.length) return;
  const maxVal = Math.max(80, ...rtts);
  const w = rttCanvas.width;
  const h = rttCanvas.height;
  const bw = Math.max(4, Math.floor((w - 16) / rtts.length) - 2);

  // 60ms DTIM spike threshold line
  const y60 = h - (60 / maxVal) * (h - 20) - 10;
  rctx.strokeStyle = '#888';
  rctx.setLineDash([3, 3]);
  rctx.beginPath(); rctx.moveTo(0, y60); rctx.lineTo(w, y60); rctx.stroke();
  rctx.setLineDash([]);

  for (let i = 0; i < rtts.length; i++) {
    const bh = Math.max(2, (rtts[i] / maxVal) * (h - 20));
    rctx.fillStyle = rtts[i] > 60 ? '#000' : '#444';
    rctx.fillRect(8 + i * (bw + 2), h - bh - 10, bw, bh);
  }
  rctx.fillStyle = '#000';
  rctx.font = '10px monospace';
  rctx.fillText(`MAX: ${maxVal.toFixed(1)}ms | dashed=60ms DTIM threshold`, 6, 12);
}

// Populate diagnostic patterns
for (const pat of ALL_DIAGNOSTIC_PATTERNS) {
  const row = document.createElement('div');
  row.style.cssText = 'border:1px solid #000; padding:6px; display:flex; justify-content:space-between; gap:8px; align-items:center;';
  row.innerHTML = `
    <div>
      <strong>${pat.name}</strong> <span class="muted">(${pat.commands.length} cmds)</span><br />
      <span class="muted">${pat.description}</span>
    </div>
    <div style="display:flex; gap:4px;">
      <button class="prev-btn">PREVIEW</button>
      <button class="run-pattern-btn" disabled>RUN</button>
    </div>
  `;
  row.querySelector<HTMLButtonElement>('.prev-btn')!.onclick = () => renderPatternPreview(pat);
  row.querySelector<HTMLButtonElement>('.run-pattern-btn')!.onclick = async () => {
    if (!client || client.state !== 'CONNECTED') return;
    renderPatternPreview(pat);
    appendLog('SYS', `--- Running pattern: ${pat.name} (${pat.commands.length} cmds) ---`);
    const t0 = performance.now();
    let okCount = 0;
    for (const cmd of pat.commands) {
      const r = await client.send(cmd);
      if (r.ok) okCount++;
    }
    const elapsed = ((performance.now() - t0) / 1000).toFixed(2);
    appendLog('SYS', `Pattern done: ${okCount}/${pat.commands.length} ok in ${elapsed}s`);
  };
  patternList.appendChild(row);
}
renderPatternPreview(ALL_DIAGNOSTIC_PATTERNS[0]);

(document.getElementById('btnPresetEmu') as HTMLButtonElement).onclick = () => { inpUrl.value = 'ws://localhost:1338'; };
(document.getElementById('btnPresetReal') as HTMLButtonElement).onclick = () => { inpUrl.value = 'ws://line-us.local'; };

btnConnect.onclick = async () => {
  client = new WebSocketLineUsTransport(inpUrl.value.trim(), { commandTimeoutMs: 6000 });
  client.onLog(appendLog);
  connState.textContent = '[CONNECTING...]';
  try {
    const hello = await client.connect();
    connState.textContent = `[CONNECTED: ${hello.name} v${hello.version} S/N:${hello.serial}]`;
    setNavStatus(`// CONNECTED (${hello.name})`);
    setConnectedUI(true);
  } catch (err) {
    connState.textContent = `[ERR: ${(err as Error).message}]`;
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

btnPing.onclick = async () => {
  if (!client || client.state !== 'CONNECTED') return;
  btnPing.disabled = true;
  const rtts: number[] = [];
  appendLog('SYS', 'Starting 30x RTT & jitter probe (0.5mm micro-moves pen-up)...');
  for (let i = 0; i < 30; i++) {
    const x = 60 + (i % 2) * 0.5;
    const r = await client.send(formatG01Mm(x, 0, 1000));
    rtts.push(r.rttMs);
    renderRttChart(rtts);
  }
  const sorted = [...rtts].sort((a, b) => a - b);
  const p50 = sorted[Math.floor(sorted.length * 0.5)];
  const p95 = sorted[Math.floor(sorted.length * 0.95)];
  const max = sorted[sorted.length - 1];
  const spikes = rtts.filter((v) => v > 60).length;
  pingSummary.textContent = `p50=${p50.toFixed(1)}ms | p95=${p95.toFixed(1)}ms | max=${max.toFixed(1)}ms | >60ms spikes=${spikes}`;
  appendLog('SYS', `Probe summary: ${pingSummary.textContent}`);
  btnPing.disabled = false;
};

inpGcode.oninput = () => {
  const p = parseGCode(inpGcode.value);
  if (p.code === 'G01' && p.x !== undefined && p.y !== undefined) {
    const s = validateMoveSafety(p.x, p.y);
    safetyNote.textContent = s.safe ? 'Safety check: SAFE inside workspace.' : `WARNING: ${s.reason}`;
  } else {
    safetyNote.textContent = `Parsed command: ${p.code}`;
  }
};

btnSend.onclick = async () => {
  if (!client || client.state !== 'CONNECTED') return;
  await client.send(inpGcode.value);
};
btnHome.onclick = async () => {
  if (!client || client.state !== 'CONNECTED') return;
  await client.send(formatG28());
};
