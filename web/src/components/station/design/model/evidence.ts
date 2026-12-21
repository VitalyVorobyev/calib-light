/**
 * Rendered evidence for the soft-edged light table, as committed in the measurement records
 * (aggregates only; the renders and station files are private). Each figure names its record.
 */

/** Station id of the committed soft table (`docs/assets/station_design/table_r90_350_z0_soft.json`). */
export const SOFT_TABLE_ID = "table_r90_350_z0_soft";

export const SOURCES = {
  pitch: "etendue docs/measurements/p29_exposure_and_pitch.md",
  refit: "calib-light docs/measurements/cell_yield_refit.md",
  arms: "calib-light docs/measurements/cell_objective_p29.md",
  rejudged: "etendue docs/measurements/p29_white_cell_rejudged.md",
} as const;

/** One rendered capture of the six-camera rig: share of whole markers found. */
export interface CaptureEvidence {
  label: string;
  zMm: number;
  tiltDeg: number;
  measured4: number;
  predicted4: number;
  measured6: number;
  predicted6: number;
  note?: string;
}

/** etendue's renders of this table on the six-camera rig, 4 mm and 6 mm pitch (`SOURCES.pitch`). */
export const CAPTURES: CaptureEvidence[] = [
  { label: "75 mm, level", zMm: 75, tiltDeg: 0, measured4: 0.92, predicted4: 0.95, measured6: 0.99, predicted6: 0.97 },
  { label: "125 mm, level", zMm: 125, tiltDeg: 0, measured4: 0.84, predicted4: 0.81, measured6: 0.97, predicted6: 0.94 },
  { label: "175 mm, level", zMm: 175, tiltDeg: 0, measured4: 0.58, predicted4: 0.57, measured6: 0.75, predicted6: 0.71 },
  { label: "125 mm, 10°", zMm: 125, tiltDeg: 10, measured4: 0.82, predicted4: 0.78, measured6: 0.94, predicted6: 0.92 },
  {
    label: "100 mm, 24°",
    zMm: 100,
    tiltDeg: 24,
    measured4: 0.76,
    predicted4: 0.81,
    measured6: 0.59,
    predicted6: 0.87,
    note: "The table's mirror image crosses the pattern; two of six cameras lost their lattice at 6 mm. Not explained.",
  },
  { label: "150 mm, 24°", zMm: 150, tiltDeg: 24, measured4: 0.6, predicted4: 0.56, measured6: 0.74, predicted6: 0.69 },
];

export const CAPTURES_ALL = { measured4: 0.692, predicted4: 0.68, measured6: 0.799, predicted6: 0.8 };

/** Reprojection after the per-view affine part, both pitches (`SOURCES.pitch`). */
export const REPROJECTION_PX = 0.056;

/**
 * Predicted share found over the six-camera rig's full pose plan (114 poses, 684 views), by
 * height and tilt, at 4 mm (today) and 6 mm pitch (`SOURCES.refit`, "The marker pitch").
 */
export const PLAN_BY_HEIGHT: { label: string; p4: number; p6: number }[] = [
  { label: "≈100 mm, level", p4: 0.95, p6: 0.97 },
  { label: "≈100 mm, 12°", p4: 0.92, p6: 0.95 },
  { label: "≈100 mm, 24°", p4: 0.8, p6: 0.87 },
  { label: "150 mm, level", p4: 0.67, p6: 0.83 },
  { label: "150 mm, 12°", p4: 0.65, p6: 0.81 },
  { label: "150 mm, 24°", p4: 0.59, p6: 0.73 },
  { label: "180 mm, 12°", p4: 0.56, p6: 0.72 },
  { label: "180 mm, 24°", p4: 0.56, p6: 0.73 },
];

export const PLAN_ALL = { p4: 0.68, p6: 0.81, perView4: 87, perView6: 42 };

/**
 * The four lights etendue rendered on the six-camera rig (`SOURCES.arms`): the soft table (A)
 * against the white cell (B90), the white cell with a dark floor disc (B90d) and with a white
 * kit (C90). Found share and the centre error left after the per-view affine part, rendered.
 */
export const ARMS: { id: string; label: string; found: number; errorPx: number; radiantW: number }[] = [
  { id: "A", label: "Soft table (this design)", found: 0.69, errorPx: 0.048, radiantW: 6.86 },
  { id: "B90", label: "White cell, ρ 0.9", found: 0.67, errorPx: 0.082, radiantW: 29.97 },
  { id: "B90d", label: "White cell, dark disc", found: 0.7, errorPx: 0.065, radiantW: 40.42 },
  { id: "C90", label: "White cell, white kit", found: 0.71, errorPx: 0.086, radiantW: 14.78 },
];

/** The three-camera rig under this table: share found, rendered (`SOURCES.refit`). */
export const RIG3_FOUND = 0.962;
