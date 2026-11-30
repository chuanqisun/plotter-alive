// Line-us Firmware 3.x G-code Wire Protocol Formatter & Parser.
// Reference: https://github.com/Line-us/Line-us-Programming
//
// Wire rules:
// - TCP port 1337: commands & responses terminated by \r\n\0
// - WebSockets ws://line-us.local: text frames with NO terminator required
// - Greeting on connect: hello VERSION:"3.2.0 ..." NAME:line-us SERIAL:123456
// - Motion command: G01 X<int> Y<int> Z<int> (Z=0 down, Z=1000 up)
// - Home command:   G28
// - Replies:        ok [KEY:value ...] | error [KEY:value ...]

import { HOME_UNITS, mmToUnits, unitsToMm, isReachable } from './kinematics.ts';

export interface HelloInfo {
  version: string;
  name: string;
  serial: string;
  raw: string;
}

export interface GCodeCommand {
  code: 'G01' | 'G28' | 'G31' | 'G94' | 'M114' | 'M291' | 'M550' | 'M374' | 'UNKNOWN';
  x?: number; // machine units
  y?: number; // machine units
  z?: number; // 0 (down) .. 1000 (up)
  s?: number; // G94 draw step (1..30) or M291 mode
  p?: number; // G94 pen-up travel step (1..30)
  raw: string;
}

export interface LineUsReply {
  kind: 'hello' | 'ok' | 'error' | 'unknown';
  fields: Record<string, string>;
  raw: string;
}

export function formatG01Units(xUnits: number, yUnits: number, z: number): string {
  const rx = Math.round(xUnits);
  const ry = Math.round(yUnits);
  const rz = Math.max(0, Math.min(1000, Math.round(z)));
  return `G01 X${rx} Y${ry} Z${rz}`;
}

export function formatG01Mm(xMm: number, yMm: number, z: number): string {
  return formatG01Units(mmToUnits(xMm), mmToUnits(yMm), z);
}

export function formatG28(): string {
  return 'G28';
}

/** G31: Z-plane bed leveling (TopLeft;TopRight;BottomRight;BottomLeft). Default on new Line-us: 0;100;300;200. */
export function formatG31(tl: number, tr: number, br: number, bl: number): string {
  const clamp = (v: number) => Math.max(0, Math.min(500, Math.round(v)));
  return `G31 S${clamp(tl)};${clamp(tr)};${clamp(br)};${clamp(bl)}`;
}

/** G31 Sclear: Clear custom Z-plane leveling calibration. */
export function formatG31Clear(): string {
  return 'G31 Sclear';
}

/** G94: Set drawing interpolation step size (S: pen-down 1..30, P: pen-up travel 1..30). */
export function formatG94(drawStep: number, travelStep = 25): string {
  const s = Math.max(1, Math.min(30, Math.round(drawStep)));
  const p = Math.max(1, Math.min(30, Math.round(travelStep)));
  return `G94 S${s} P${p}`;
}

/** M114: Query current physical arm position (also serves as heartbeat). */
export function formatM114(): string {
  return 'M114';
}

/** M291: Enable (S1) or disable (S2) automatic arm wave gestures. */
export function formatM291(enableGestures: boolean): string {
  return enableGestures ? 'M291 S1' : 'M291 S2';
}

/** Parse X/Y/Z machine units from an `ok X:... Y:... Z:...` reply (e.g. M114 or G01). */
export function parsePositionReply(rawLine: string): { xUnits: number; yUnits: number; z: number } | null {
  const r = parseReply(rawLine);
  if (r.kind !== 'ok') return null;
  const x = Number(r.fields.X);
  const y = Number(r.fields.Y);
  const z = Number(r.fields.Z);
  if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) return null;
  return { xUnits: x, yUnits: y, z };
}

/** Parse key:value or key:"quoted value" pairs from Line-us responses. */
export function parseKeyValues(text: string): Record<string, string> {
  const out: Record<string, string> = {};
  const re = /([A-Z0-9_]+):(?:"([^"]*)"|(\S+))/gi;
  let m: RegExpExecArray | null;
  while ((m = re.exec(text)) !== null) {
    out[m[1].toUpperCase()] = m[2] !== undefined ? m[2] : m[3];
  }
  return out;
}

export function parseReply(rawLine: string): LineUsReply {
  const cleaned = rawLine.replace(/[\r\n\0]+/g, '').trim();
  const fields = parseKeyValues(cleaned);
  if (cleaned.startsWith('hello')) {
    return { kind: 'hello', fields, raw: cleaned };
  }
  if (cleaned.startsWith('ok')) {
    return { kind: 'ok', fields, raw: cleaned };
  }
  if (cleaned.startsWith('error')) {
    return { kind: 'error', fields, raw: cleaned };
  }
  return { kind: 'unknown', fields, raw: cleaned };
}

export function parseHello(rawLine: string): HelloInfo | null {
  const r = parseReply(rawLine);
  if (r.kind !== 'hello') return null;
  return {
    version: r.fields.VERSION ?? 'unknown',
    name: r.fields.NAME ?? 'line-us',
    serial: r.fields.SERIAL ?? '000000',
    raw: r.raw,
  };
}

/** Parse an incoming Line-us G-code string (used by both Firmware Emulator and Diagnostics REPL). */
export function parseGCode(rawLine: string): GCodeCommand {
  const cleaned = rawLine.replace(/[\r\n\0]+/g, '').split(';')[0].trim();
  if (!cleaned) return { code: 'UNKNOWN', raw: cleaned };

  const tokens = cleaned.split(/\s+/);
  const head = tokens[0].toUpperCase();

  if (head === 'G28') {
    return {
      code: 'G28',
      x: HOME_UNITS.x,
      y: HOME_UNITS.y,
      z: HOME_UNITS.z,
      raw: cleaned,
    };
  }

  if (head === 'G01' || head === 'G1') {
    const cmd: GCodeCommand = { code: 'G01', raw: cleaned };
    for (let i = 1; i < tokens.length; i++) {
      const tok = tokens[i];
      const axis = tok[0]?.toUpperCase();
      const val = Number(tok.slice(1));
      if (!Number.isFinite(val)) continue;
      if (axis === 'X') cmd.x = Math.round(val);
      else if (axis === 'Y') cmd.y = Math.round(val);
      else if (axis === 'Z') cmd.z = Math.max(0, Math.min(1000, Math.round(val)));
    }
    return cmd;
  }

  if (head === 'G94') {
    const cmd: GCodeCommand = { code: 'G94', raw: cleaned };
    for (let i = 1; i < tokens.length; i++) {
      const axis = tokens[i][0]?.toUpperCase();
      const val = Number(tokens[i].slice(1));
      if (!Number.isFinite(val)) continue;
      if (axis === 'S') cmd.s = Math.max(1, Math.min(30, Math.round(val)));
      else if (axis === 'P') cmd.p = Math.max(1, Math.min(30, Math.round(val)));
    }
    return cmd;
  }

  if (head === 'G31') return { code: 'G31', raw: cleaned };
  if (head === 'M114') return { code: 'M114', raw: cleaned };
  if (head === 'M291') return { code: 'M291', raw: cleaned };
  if (head === 'M550') return { code: 'M550', raw: cleaned };
  if (head === 'M374') return { code: 'M374', raw: cleaned };
  return { code: 'UNKNOWN', raw: cleaned };
}

/** Validates whether a G01 target in machine units is mechanically safe on a physical Line-us. */
export function validateMoveSafety(xUnits: number, yUnits: number): {
  safe: boolean;
  reason?: string;
} {
  const xMm = unitsToMm(xUnits);
  const yMm = unitsToMm(yUnits);
  // Firmware <= 1.0.1 collision hazard zone warning (x < 700 when y < 0)
  if (yUnits < 0 && xUnits < 700) {
    return { safe: false, reason: 'Pen screw collision risk (X<700 with Y<0)' };
  }
  if (!isReachable(xMm, yMm)) {
    return { safe: false, reason: `Out of mechanical reach (${xMm.toFixed(1)}, ${yMm.toFixed(1)} mm)` };
  }
  return { safe: true };
}
