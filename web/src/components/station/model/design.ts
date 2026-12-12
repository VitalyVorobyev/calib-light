import type {
  AnnularStationDesign,
  CrossPolarizerSpec,
  FlatTableParams,
  StationCandidateFamily,
  StudyCandidate,
  StudyDefaultsResponse,
} from "../../../types/api";
import type { DesignSpec, TableOverrides } from "./types";

export type CandidateGroup = "recommended" | "table" | "reflector" | "reference";

/** The server's first default candidate, when it is a recommended preset (`recommended_…`). */
export function recommendedCandidateId(defaults: StudyDefaultsResponse): string | null {
  const id = defaults.default_candidate_ids[0];
  return id && id.startsWith("recommended_") ? id : null;
}

type FlatFamily = Extract<StationCandidateFamily, { kind: "flat_sector_table" }>;

export function isFlatTable(family: StationCandidateFamily): family is FlatFamily {
  return family.kind === "flat_sector_table";
}

export function candidateGroup(c: StudyCandidate, recommendedId: string | null = null): CandidateGroup {
  if (c.id === recommendedId) return "recommended";
  switch (c.design.family.kind) {
    case "flat_sector_table":
      return "table";
    case "direct_ring_reference":
    case "direct_diffuse_panels":
      return "reference";
    default:
      return "reflector";
  }
}

const mm = (m: number) => Math.round(m * 1000);

/** Short, human label of a candidate, derived from its geometry (never from its id). */
export function candidateLabel(c: StudyCandidate): string {
  const f = c.design.family;
  switch (f.kind) {
    case "flat_sector_table": {
      const extras = [
        f.rim_height_m && f.rim_height_m > 0 ? "rim" : null,
        f.fill_ring
          ? `fill ${f.fill_ring.aim_elevation_deg.toFixed(0)}° ${f.fill_ring.optical_power_w_per_led.value} W`
          : null,
        c.design.cross_polarizer ? "x-pol" : null,
        f.ring_trim ? "trim" : null,
      ].filter(Boolean);
      const base = f.n_sectors === 1 && f.n_rings === 1 ? "Plain" : `${f.n_sectors}×${f.n_rings}`;
      return `${base} r${mm(f.outer_radius_m)}${extras.length ? ` ${extras.join(" ")}` : ""}`;
    }
    case "bowl_with_side_wall":
      return `Bowl, wall ${mm(f.wall_height_m)}`;
    case "annular_bowl":
      return `Bowl r${mm(f.outer_radius_m)}`;
    case "annular_cone":
      return `Cone, rise ${mm(f.rise_m)}`;
    case "faceted_annulus":
      return `Facets ${f.n_facets}`;
    case "direct_diffuse_panels":
      return `Panels ${f.n_sectors}`;
    case "direct_ring_reference":
      return `LED ring r${mm(f.radius_m)}`;
  }
}

/**
 * Candidates offered by the picker: the server's first default candidate (the recommended preset
 * when there is one), then the `extended` set (nominal + fill + polariser variants).
 */
export function pickerCandidates(defaults: StudyDefaultsResponse): StudyCandidate[] {
  const set =
    defaults.candidate_sets.find((s) => s.set === "extended") ??
    defaults.candidate_sets.find((s) => s.set === "nominal");
  const ids = [
    ...defaults.default_candidate_ids.slice(0, 1),
    ...(set?.candidate_ids ?? defaults.candidates.map((c) => c.id)),
  ];
  return [...new Set(ids)]
    .map((id) => defaults.candidates.find((c) => c.id === id))
    .filter((c): c is StudyCandidate => c !== undefined);
}

export function findCandidate(
  defaults: StudyDefaultsResponse,
  id: string,
): StudyCandidate | undefined {
  return defaults.candidates.find((c) => c.id === id);
}

export function tableOverridesOf(family: StationCandidateFamily): TableOverrides | null {
  if (!isFlatTable(family)) return null;
  return {
    outerRadiusM: family.outer_radius_m,
    innerRadiusM: family.inner_radius_m,
    nSectors: family.n_sectors,
    nRings: family.n_rings,
    rotateDeg: family.rotate_rz_deg ?? 0,
    ...(family.ring_split_radii_m ? { ringSplitsM: [...family.ring_split_radii_m] } : {}),
    ...(family.ring_trim ? { ringTrim: [...family.ring_trim] } : {}),
    rimHeightM: family.rim_height_m ?? 0,
    rimTiltDeg: family.rim_tilt_deg ?? 45,
  };
}

/** The spec of an unedited candidate. */
export function designSpecOf(c: StudyCandidate): DesignSpec {
  return {
    candidateId: c.id,
    table: tableOverridesOf(c.design.family),
    crossPolarizer: c.design.cross_polarizer !== undefined,
    quadrature: null,
  };
}

/** A cross-polariser pair offered by any default candidate (the `P` variant), if one exists. */
export function availablePolarizer(defaults: StudyDefaultsResponse): CrossPolarizerSpec | null {
  return defaults.candidates.find((c) => c.design.cross_polarizer)?.design.cross_polarizer ?? null;
}

/** Equal-area interior ring boundaries of an annulus. */
export function equalAreaSplits(inner: number, outer: number, rings: number): number[] {
  const out: number[] = [];
  for (let k = 1; k < rings; k++) {
    out.push(Math.sqrt(inner * inner + ((outer * outer - inner * inner) * k) / rings));
  }
  return out;
}

function validSplits(t: TableOverrides): number[] | undefined {
  const s = t.ringSplitsM;
  if (!s || s.length !== t.nRings - 1) return undefined;
  let prev = t.innerRadiusM;
  for (const r of s) {
    if (!(r > prev + 1e-4)) return undefined;
    prev = r;
  }
  return prev < t.outerRadiusM - 1e-4 ? [...s] : undefined;
}

function tableId(t: TableOverrides, extras: string[]): string {
  return [`table_n${t.nSectors}_m${t.nRings}_o${mm(t.outerRadiusM)}`, ...extras].join("_");
}

/** The evaluated design: the candidate's design with the spec's edits applied. */
export function resolveDesign(
  defaults: StudyDefaultsResponse,
  spec: DesignSpec,
): AnnularStationDesign | null {
  const cand = findCandidate(defaults, spec.candidateId);
  if (!cand) return null;
  const design: AnnularStationDesign = structuredClone(cand.design);
  const t = spec.table;
  const fam = design.family;
  let edited = false;
  if (t && isFlatTable(fam)) {
    const before = JSON.stringify(tableOverridesOf(fam));
    const splits = validSplits(t);
    const trim = t.ringTrim && t.ringTrim.length === t.nRings ? [...t.ringTrim] : undefined;
    const next: FlatFamily = {
      ...fam,
      inner_radius_m: t.innerRadiusM,
      outer_radius_m: t.outerRadiusM,
      n_sectors: t.nSectors,
      n_rings: t.nRings,
      rotate_rz_deg: t.rotateDeg,
      rim_height_m: t.rimHeightM,
      rim_tilt_deg: t.rimTiltDeg,
    };
    delete next.ring_split_radii_m;
    delete next.ring_trim;
    if (splits) next.ring_split_radii_m = splits;
    if (trim) next.ring_trim = trim;
    design.family = next;
    edited = JSON.stringify(tableOverridesOf(next)) !== before;
  }
  const pol = availablePolarizer(defaults);
  const hadPol = design.cross_polarizer !== undefined;
  if (spec.crossPolarizer && !hadPol && pol) design.cross_polarizer = structuredClone(pol);
  if (!spec.crossPolarizer && hadPol) delete design.cross_polarizer;
  const polEdited = spec.crossPolarizer !== hadPol;
  if ((edited || polEdited) && t && isFlatTable(design.family)) {
    const extras = [
      t.rimHeightM > 0 ? "rim" : "",
      design.family.fill_ring ? "fill" : "",
      design.cross_polarizer ? "xpol" : "",
      t.ringTrim ? "trim" : "",
    ].filter(Boolean);
    design.id = tableId(t, extras);
    design.name = design.id;
  }
  return design;
}

/** Label of a design spec as evaluated: its geometry, and whether it departs from its candidate. */
export function designSpecLabel(
  defaults: StudyDefaultsResponse,
  spec: DesignSpec,
): { label: string; edited: boolean } | null {
  const cand = findCandidate(defaults, spec.candidateId);
  const design = resolveDesign(defaults, spec);
  if (!cand || !design) return null;
  return { label: candidateLabel({ ...cand, design }), edited: design.id !== cand.design.id };
}

/** A study candidate id unique for a (design spec) — used when submitting pinned designs. */
export function designKey(design: AnnularStationDesign): string {
  return JSON.stringify(design);
}

/** Table overrides reproducing a flat-table search evaluation. */
export function tableFromSearchParams(p: FlatTableParams, base: TableOverrides): TableOverrides {
  const inner = p.inner_radius_m;
  const outer = p.outer_radius_m;
  const next: TableOverrides = {
    outerRadiusM: outer,
    innerRadiusM: inner,
    nSectors: p.n_sectors,
    nRings: p.n_rings,
    rotateDeg: p.rotate_rz_deg,
    rimHeightM: base.rimHeightM,
    rimTiltDeg: base.rimTiltDeg,
  };
  if (p.ring_split_fractions.length) {
    next.ringSplitsM = p.ring_split_fractions.map((f) => inner + f * (outer - inner));
  }
  if (p.ring_trim.some((v) => v !== 1)) next.ringTrim = [...p.ring_trim];
  return next;
}
