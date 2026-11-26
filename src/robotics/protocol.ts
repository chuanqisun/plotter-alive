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
  code: 'G01' | 'G28' | 'M550' | 'M374' | 'UNKNOWN';
  x?: number; // machine units
  y?: number; // machine units
  z?: number; // 0 (down) .. 1000 (up)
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
