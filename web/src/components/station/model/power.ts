import type { PoseKpi, StudyDefaultsResponse, StudyPowerModel } from "../../../types/api";
import type { PowerOverride } from "./types";

const W_M2_PER_W_CM2 = 1e4;
export const wCm2 = (wM2: number) => wM2 / W_M2_PER_W_CM2;
export const wM2 = (wCm2: number) => wCm2 * W_M2_PER_W_CM2;

/** The server's default rated cell load (W/m²); `null` when the defaults leave cells uncapped. */
export function defaultCellLoadWm2(defaults: StudyDefaultsResponse): number | null {
  return defaults.spec.power.rated_cell_load_w_m2?.value ?? null;
}

/**
 * The power model of every request: the server's, with the explorer's rated cell load when the
 * user set one. The value stays tagged `assumed`: it is a design choice, not a measurement.
 */
export function powerModelOf(defaults: StudyDefaultsResponse, o: PowerOverride | null): StudyPowerModel {
  const base = defaults.spec.power;
  if (!o) return base;
  return {
    ...base,
    rated_cell_load_w_m2:
      o.cellLoadWm2 === null
        ? null
        : { value: o.cellLoadWm2, provenance: "assumed", note: "Station explorer setting" },
  };
}

/** The power readouts of a pose: at the operating level when the server reports it. */
export function posePower(kpi: PoseKpi): {
  totalW: number;
  hottestCellW: number;
  referenceTotalW: number;
  /** The rated loads cap the drive below what the well fill needs. */
  limited: boolean;
  /** Worst camera's achieved / target well fill. */
  fillRatio: number;
} {
  return {
    totalW: kpi.operating_total_electrical_w ?? kpi.total_electrical_w,
    hottestCellW: kpi.operating_max_channel_electrical_w ?? kpi.max_channel_electrical_w,
    referenceTotalW: kpi.total_electrical_w,
    limited: kpi.exposure_limited ?? false,
    fillRatio: kpi.min_fill_ratio ?? 1,
  };
}

/** Why a pose is exposure-limited, for tooltips. */
export const EXPOSURE_LIMITED_HINT =
  "The rated cell load caps the drive below the level that fills every camera's well within the " +
  "longest admissible exposure: the pose runs at the cap, and the darkest camera reaches only " +
  "this share of the target well fill (lower CNR). Raise the rated cell load (Volume tab, Expert) " +
  "or change the mask to recover it.";
