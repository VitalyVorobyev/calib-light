import type { StudyDefaultsResponse, StudyTargetVariant } from "../../../types/api";

export type TargetFamily = "eink" | "ringgrid";

export function targetFamily(t: StudyTargetVariant): TargetFamily {
  if (/ringgrid/i.test(t.id) || /ringgrid/i.test(t.material.name)) return "ringgrid";
  return "eink";
}

export interface TargetVariant {
  target: StudyTargetVariant;
  /** Anti-glare roughness σ (deg), parsed from the variant id when it encodes one. */
  sigmaDeg: number | null;
  /** Reflectance at 405 nm, parsed from the variant id when it encodes one. */
  rho: number | null;
  nominal: boolean;
}

const EINK_ID = /_s(\d+)_r(\d+)_/;

export function describeVariant(defaults: StudyDefaultsResponse, t: StudyTargetVariant): TargetVariant {
  const m = EINK_ID.exec(t.id);
  return {
    target: t,
    sigmaDeg: m ? Number(m[1]) : null,
    rho: m ? Number(m[2]) / 100 : null,
    nominal: defaults.nominal_target_ids.includes(t.id),
  };
}

/** Wavelengths (nm) the defaults offer, ascending. */
export function targetWavelengths(defaults: StudyDefaultsResponse): number[] {
  return [...new Set(defaults.targets.map((t) => t.wavelength_nm))].sort((a, b) => a - b);
}

/** The nominal target of a family at a wavelength (any matching target as a fallback). */
export function nominalTarget(
  defaults: StudyDefaultsResponse,
  family: TargetFamily,
  wavelengthNm: number,
): StudyTargetVariant | undefined {
  const match = (t: StudyTargetVariant) =>
    targetFamily(t) === family && t.wavelength_nm === wavelengthNm;
  return (
    defaults.targets.find((t) => match(t) && defaults.nominal_target_ids.includes(t.id)) ??
    defaults.targets.find(match)
  );
}

/** Every variant of a family at a wavelength (nominal first). */
export function familyVariants(
  defaults: StudyDefaultsResponse,
  family: TargetFamily,
  wavelengthNm: number,
): TargetVariant[] {
  return defaults.targets
    .filter((t) => targetFamily(t) === family && t.wavelength_nm === wavelengthNm)
    .map((t) => describeVariant(defaults, t))
    .sort((a, b) => Number(b.nominal) - Number(a.nominal));
}

export function variantLabel(v: TargetVariant): string {
  if (v.sigmaDeg === null || v.rho === null) return v.nominal ? "Nominal" : v.target.id;
  return `σ ${v.sigmaDeg}° · ρ ${v.rho.toFixed(2)}`;
}
