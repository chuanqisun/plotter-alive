import { describe, expect, it } from 'vitest';
import {
  formatG01Mm,
  formatG01Units,
  formatG28,
  parseGCode,
  parseHello,
  parseReply,
  validateMoveSafety,
} from '../src/robotics/index.ts';
import { ALL_DIAGNOSTIC_PATTERNS } from '../src/robotics/index.ts';

describe('Line-us Wire Protocol & Diagnostic Patterns', () => {
  it('parses official Line-us hello banner with quoted VERSION', () => {
    const h = parseHello('hello VERSION:"3.2.0 Nov 17 2019 17:54:57" NAME:line-us SERIAL:123456\r\n\0');
    expect(h).not.toBeNull();
    expect(h!.version).toBe('3.2.0 Nov 17 2019 17:54:57');
    expect(h!.name).toBe('line-us');
    expect(h!.serial).toBe('123456');
  });

  it('formats and round-trip parses G01 and G28 commands', () => {
    const cmdStr = formatG01Mm(55.5, -12.25, 0);
    expect(cmdStr).toBe('G01 X1110 Y-245 Z0');
    const parsed = parseGCode(cmdStr);
    expect(parsed.code).toBe('G01');
    expect(parsed.x).toBe(1110);
    expect(parsed.y).toBe(-245);
    expect(parsed.z).toBe(0);

    const home = parseGCode(formatG28());
    expect(home.code).toBe('G28');
    expect(home.x).toBe(1000);
    expect(home.y).toBe(1000);
    expect(home.z).toBe(1000);
  });

  it('clamps Z axis to [0, 1000] and detects firmware 1.0.1 collision hazard', () => {
    expect(formatG01Units(1000, 0, -50)).toBe('G01 X1000 Y0 Z0');
    expect(formatG01Units(1000, 0, 2500)).toBe('G01 X1000 Y0 Z1000');

    expect(validateMoveSafety(600, -100).safe).toBe(false);
    expect(validateMoveSafety(1200, 0).safe).toBe(true);
    expect(validateMoveSafety(5000, 0).safe).toBe(false);
  });

  it('parses ok and error replies cleanly', () => {
    expect(parseReply('ok X:1000 Y:1000 Z:0\r\n\0').kind).toBe('ok');
    const err = parseReply('error QUEUE_OVERFLOW');
    expect(err.kind).toBe('error');
  });

  it('ensures every diagnostic pattern move is strictly within safe Line-us workspace', () => {
    for (const pat of ALL_DIAGNOSTIC_PATTERNS) {
      expect(pat.commands.length).toBeGreaterThan(5);
      for (const raw of pat.commands) {
        const parsed = parseGCode(raw);
        expect(['G01', 'G28']).toContain(parsed.code);
        if (parsed.x !== undefined && parsed.y !== undefined) {
          const check = validateMoveSafety(parsed.x, parsed.y);
          expect(check.safe, `${pat.id}: ${raw} -> ${check.reason}`).toBe(true);
        }
      }
    }
  });
});
