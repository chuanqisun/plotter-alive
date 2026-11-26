// Exact Line-us physical coordinate system and 2-link planar kinematics.
// Machine origin (0, 0) is at the coaxial servo shaft center.
// 100 Line-us drawing units = 5 mm => 20 units/mm.
// Home position is (1000, 1000) machine units = (50, 50) mm.

export const UNITS_PER_MM = 20;

// Safe rectangular paper area inside the non-rectangular Line-us reach crescent
// Starts at X = 700 units (35 mm) to avoid pen-screw body collision hazard (X<700 with Y<0)
export const PAPER_X_MIN_MM = 35.0; // X = 700 units
export const PAPER_X_MAX_MM = 95.0; // X = 1900 units
export const PAPER_Y_MIN_MM = -45.0; // Y = -900 units
export const PAPER_Y_MAX_MM = 45.0; // Y = +900 units
export const PAPER_W_MM = PAPER_X_MAX_MM - PAPER_X_MIN_MM; // 60 mm
export const PAPER_H_MM = PAPER_Y_MAX_MM - PAPER_Y_MIN_MM; // 90 mm

export const L1_MM = 56.0;
export const L2_MM = 56.0;
export const MIN_REACH_MM = 14.0;
export const MAX_REACH_MM = L1_MM + L2_MM - 0.5; // 111.5 mm

export const HOME_MM = { x: 50.0, y: 50.0 } as const;
export const HOME_UNITS = { x: 1000, y: 1000, z: 1000 } as const;

export interface Point2D {
  x: number;
  y: number;
}

export interface IKResult {
  t1: number; // shoulder servo angle (rad)
  t2: number; // elbow relative angle (rad)
  elbowX: number;
  elbowY: number;
  clamped: boolean;
}

export interface FKResult {
  x: number;
  y: number;
  elbowX: number;
  elbowY: number;
}

/** Paper mm (origin top-left: x in [0, 60], y in [0, 90]) -> Line-us machine mm */
export function paperToMachine(px: number, py: number): Point2D {
  return {
    x: PAPER_X_MIN_MM + px,
    y: PAPER_Y_MAX_MM - py,
  };
}

/** Line-us machine mm -> Paper mm (origin top-left) */
export function machineToPaper(mx: number, my: number): Point2D {
  return {
    x: mx - PAPER_X_MIN_MM,
    y: PAPER_Y_MAX_MM - my,
  };
}

/** Machine mm -> integer Line-us G-code units */
export function mmToUnits(mm: number): number {
  return Math.round(mm * UNITS_PER_MM);
}

/** Line-us G-code units -> machine mm */
export function unitsToMm(units: number): number {
  return units / UNITS_PER_MM;
}

/** Returns true if a machine-mm point lies inside the safe 60x90 mm paper rectangle. */
export function isInsidePaper(mx: number, my: number): boolean {
  return (
    mx >= PAPER_X_MIN_MM &&
    mx <= PAPER_X_MAX_MM &&
    my >= PAPER_Y_MIN_MM &&
    my <= PAPER_Y_MAX_MM
  );
}

/** Returns true if a machine-mm point is mechanically reachable by the 2-link arm. */
export function isReachable(mx: number, my: number): boolean {
  const r = Math.hypot(mx, my);
  return r >= MIN_REACH_MM && r <= MAX_REACH_MM && mx >= 10;
}

/** Exact 2-link inverse kinematics from coaxial servo shaft (0, 0) to (mx, my). */
export function solveIK(mx: number, my: number): IKResult {
  let d = Math.hypot(mx, my);
  let clamped = false;
  let tx = mx;
  let ty = my;

  if (d > MAX_REACH_MM) {
    tx = (mx / d) * MAX_REACH_MM;
    ty = (my / d) * MAX_REACH_MM;
    d = MAX_REACH_MM;
    clamped = true;
  } else if (d < MIN_REACH_MM) {
    if (d < 1e-6) {
      tx = MIN_REACH_MM;
      ty = 0;
    } else {
      tx = (mx / d) * MIN_REACH_MM;
      ty = (my / d) * MIN_REACH_MM;
    }
    d = MIN_REACH_MM;
    clamped = true;
  }

  const cosT2 = Math.max(
    -1,
    Math.min(1, (d * d - L1_MM * L1_MM - L2_MM * L2_MM) / (2 * L1_MM * L2_MM)),
  );
  // Elbow-up configuration matching physical Line-us linkage orientation
  const t2 = -Math.acos(cosT2);
  const k1 = L1_MM + L2_MM * Math.cos(t2);
  const k2 = L2_MM * Math.sin(t2);
  const t1 = Math.atan2(ty, tx) - Math.atan2(k2, k1);

  return {
    t1,
    t2,
    elbowX: L1_MM * Math.cos(t1),
    elbowY: L1_MM * Math.sin(t1),
    clamped,
  };
}

/** Exact 2-link forward kinematics from servo shaft angles (t1, t2) to physical nib position. */
export function forwardKinematics(t1: number, t2: number): FKResult {
  const elbowX = L1_MM * Math.cos(t1);
  const elbowY = L1_MM * Math.sin(t1);
  return {
    x: elbowX + L2_MM * Math.cos(t1 + t2),
    y: elbowY + L2_MM * Math.sin(t1 + t2),
    elbowX,
    elbowY,
  };
}
