// Printable 1:1 paper registration card (shared by the calibration page).

// 80x110mm registration card with the 60x90mm drawing area centered (10mm margin on all sides).
// The card outline is a thin cut guide. The scale bar + label sit outside the card (below the cut line)
// so nothing but the fiducials and drawing-area outline is inside the marked region. Equal padding
// above keeps the card itself centered when the SVG is centered. Printed 2-up on US Letter.
export const REGISTRATION_SVG = `
  <svg xmlns="http://www.w3.org/2000/svg" width="80mm" height="126mm" viewBox="0 -8 80 126" style="background:#fff;">
    <rect x="0.1" y="0.1" width="79.8" height="109.8" fill="none" stroke="#000" stroke-width="0.2" />
    <rect x="10" y="10" width="60" height="90" fill="none" stroke="#000" stroke-width="0.4" />
    <rect x="4" y="4" width="6" height="6" fill="#000" />
    <rect x="70" y="4" width="6" height="6" fill="#000" />
    <rect x="70" y="100" width="6" height="6" fill="#000" />
    <rect x="4" y="100" width="6" height="6" fill="#000" />
    <line x1="0" y1="114" x2="10" y2="114" stroke="#000" stroke-width="0.5" />
    <text x="12" y="115" font-family="monospace" font-size="2.4" fill="#000">10mm SCALE | 60x90mm SAFE PAPER (X:700..1900)</text>
  </svg>
`;
