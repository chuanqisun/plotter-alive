// Physical integration diagnostic G-code patterns for validating a real or emulated Line-us.
// All patterns operate strictly inside the safe 60x90 mm paper workspace.

import { PAPER_H_MM, PAPER_W_MM, paperToMachine } from './kinematics.ts';
import { formatG01Mm, formatG28 } from './protocol.ts';

export interface DiagnosticPattern {
  id: string;
  name: string;
  description: string;
  commands: string[];
}

function movePaper(px: number, py: number, z: number): string {
  const m = paperToMachine(px, py);
  return formatG01Mm(m.x, m.y, z);
}

/** 1. Safe 60x90 mm boundary rectangle + 4 corner registration ticks + center crosshair. */
export function buildBoundarySweepPattern(): DiagnosticPattern {
  const m = 2.0; // 2 mm inset inside 60x90 paper
  const x0 = m, x1 = PAPER_W_MM - m;
  const y0 = m, y1 = PAPER_H_MM - m;
  const cx = PAPER_W_MM / 2, cy = PAPER_H_MM / 2;

  const cmds: string[] = [
    formatG28(),
    movePaper(x0, y0, 1000),
    movePaper(x0, y0, 0),
    movePaper(x1, y0, 0),
    movePaper(x1, y1, 0),
    movePaper(x0, y1, 0),
    movePaper(x0, y0, 0),
    movePaper(x0, y0, 1000),
    // Center crosshair
    movePaper(cx - 8, cy, 1000),
    movePaper(cx - 8, cy, 0),
    movePaper(cx + 8, cy, 0),
    movePaper(cx + 8, cy, 1000),
    movePaper(cx, cy - 8, 1000),
    movePaper(cx, cy - 8, 0),
    movePaper(cx, cy + 8, 0),
    movePaper(cx, cy + 8, 1000),
    formatG28(),
  ];

  return {
    id: 'boundary',
    name: '60×90mm Boundary & Crosshair',
    description: 'Traces paper boundary (2mm inset) and center crosshair to verify homography alignment.',
    commands: cmds,
  };
}

/**
 * 2. Mechanical Backlash & Hysteresis Test:
 * Draws identical nested squares first Clockwise, then Counter-Clockwise.
 * Any visible offset between the CW and CCW passes directly reveals RC servo gear backlash!
 */
export function buildBacklashTestPattern(): DiagnosticPattern {
  const cx = PAPER_W_MM / 2;
  const cy = PAPER_H_MM / 2;
  const radii = [8, 16, 22];
  const cmds: string[] = [formatG28()];

  for (const r of radii) {
    // Clockwise pass
    cmds.push(
      movePaper(cx - r, cy - r, 1000),
      movePaper(cx - r, cy - r, 0),
      movePaper(cx + r, cy - r, 0),
      movePaper(cx + r, cy + r, 0),
      movePaper(cx - r, cy + r, 0),
      movePaper(cx - r, cy - r, 0),
      movePaper(cx - r, cy - r, 1000),
    );
    // Counter-clockwise pass on exact same coordinates
    cmds.push(
      movePaper(cx - r, cy - r, 0),
      movePaper(cx - r, cy + r, 0),
      movePaper(cx + r, cy + r, 0),
      movePaper(cx + r, cy - r, 0),
      movePaper(cx - r, cy - r, 0),
      movePaper(cx - r, cy - r, 1000),
    );
  }
  cmds.push(formatG28());

  return {
    id: 'backlash',
    name: 'CW / CCW Servo Backlash Test',
    description: 'Draws nested squares clockwise then counter-clockwise; gap measures servo deadband.',
    commands: cmds,
  };
}

/** 3. Pen-Lift Cam Timing & Z-Axis Repeatability Test (10 dotted ticks across center). */
export function buildPenLiftTestPattern(): DiagnosticPattern {
  const cmds: string[] = [formatG28()];
  const y = PAPER_H_MM / 2;
  for (let i = 0; i < 10; i++) {
    const x = 8 + i * 4.8;
    cmds.push(
      movePaper(x, y, 1000),
      movePaper(x, y, 0),
      movePaper(x, y + 3, 0),
      movePaper(x, y + 3, 1000),
    );
  }
  cmds.push(formatG28());

  return {
    id: 'penlift',
    name: 'Pen-Lift Cam Timing (10× Z Cycle)',
    description: 'Cycles Z1000↔Z0 ten times across the paper center to measure cam servo latency.',
    commands: cmds,
  };
}

/** 4. Real-Time Micro-Segment Streaming Test (32-point circle at 2mm chord length). */
export function buildStreamingCirclePattern(): DiagnosticPattern {
  const cx = PAPER_W_MM / 2;
  const cy = PAPER_H_MM / 2;
  const r = 18;
  const steps = 48;
  const cmds: string[] = [
    formatG28(),
    movePaper(cx + r, cy, 1000),
    movePaper(cx + r, cy, 0),
  ];
  for (let i = 1; i <= steps; i++) {
    const a = (i / steps) * Math.PI * 2;
    cmds.push(movePaper(cx + Math.cos(a) * r, cy + Math.sin(a) * r, 0));
  }
  cmds.push(movePaper(cx + r, cy, 1000), formatG28());

  return {
    id: 'stream_circle',
    name: 'Pipelined 2mm Segment Stream (48-seg Circle)',
    description: 'Streams 48 short G01 segments to measure pipelined throughput, RTT jitter, and stalls.',
    commands: cmds,
  };
}

export const ALL_DIAGNOSTIC_PATTERNS: DiagnosticPattern[] = [
  buildBoundarySweepPattern(),
  buildBacklashTestPattern(),
  buildPenLiftTestPattern(),
  buildStreamingCirclePattern(),
];
