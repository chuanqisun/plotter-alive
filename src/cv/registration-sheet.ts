// Printable 1:1 paper registration card (shared by the calibration page).

// Arm-calibration targets: a 3x3 grid inside a 20% padding of the 60x90 mm drawing area (paper mm),
// i.e. x = 12 / 30 / 48, y = 18 / 45 / 72. Must match calibrationTargets() in robotics/arm-calibration.ts.
const TARGET_FRACTIONS = [0.2, 0.5, 0.8];

/** Small crosshair with an open centre (so a plotted dot on it stays visible), card mm coordinates. */
function crosshair(cx: number, cy: number): string {
  const g = 0.6, l = 2.5;
  return [[g, 0, l, 0], [-g, 0, -l, 0], [0, g, 0, l], [0, -g, 0, -l]]
    .map(([x1, y1, x2, y2]) => `<line x1="${cx + x1}" y1="${cy + y1}" x2="${cx + x2}" y2="${cy + y2}" />`)
    .join('');
}

const TARGET_CROSSHAIRS = TARGET_FRACTIONS.flatMap((fy) =>
  TARGET_FRACTIONS.map((fx) => crosshair(10 + 60 * fx, 10 + 90 * fy))).join('');

// 80x110mm registration card with the 60x90mm drawing area centered (10mm margin on all sides).
// The card outline is a thin cut guide. The scale bar + label sit outside the card (below the cut line)
// so only the fiducials, the drawing-area outline and the 9 thin arm-calibration crosshairs are inside the
// marked region (all black/gray, so the color ink tracker ignores them). Equal padding
// above keeps the card itself centered when the SVG is centered. Printed 2-up on US Letter.
export const REGISTRATION_SVG = `
  <svg xmlns="http://www.w3.org/2000/svg" width="80mm" height="126mm" viewBox="0 -8 80 126" style="background:#fff;">
    <rect x="0.1" y="0.1" width="79.8" height="109.8" fill="none" stroke="#000" stroke-width="0.2" />
    <rect x="10" y="10" width="60" height="90" fill="none" stroke="#000" stroke-width="0.4" />
    <rect x="4" y="4" width="6" height="6" fill="#000" />
    <rect x="70" y="4" width="6" height="6" fill="#000" />
    <rect x="70" y="100" width="6" height="6" fill="#000" />
    <rect x="4" y="100" width="6" height="6" fill="#000" />
    <g stroke="#666" stroke-width="0.15">${TARGET_CROSSHAIRS}</g>
    <line x1="0" y1="114" x2="10" y2="114" stroke="#000" stroke-width="0.5" />
    <text x="12" y="115" font-family="monospace" font-size="2.4" fill="#000">10mm SCALE | 60x90mm SAFE PAPER (X:700..1900)</text>
  </svg>
`;
