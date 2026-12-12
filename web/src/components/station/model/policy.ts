import type {
  PolicyPreset,
  SectorMaskParams,
  StudyCandidate,
  StudyDefaultsResponse,
  StudyPolicy,
} from "../../../types/api";
import { isFlatTable } from "./design";
import type { PolicyKind, PolicySpec } from "./types";

export interface PolicyChoice {
  kind: PolicyKind;
  label: string;
  tooltip: string;
}

export const POLICY_CHOICES: readonly PolicyChoice[] = [
  {
    kind: "all_on",
    label: "All ON",
    tooltip: "Every cell driven at the same level. The reference every mask is compared to.",
  },
  {
    kind: "geometric_mask",
    label: "Mask",
    tooltip:
      "Switch OFF every cell within the margin of a specular footprint, from geometry alone.",
  },
  {
    kind: "balanced_mask",
    label: "Balanced",
    tooltip:
      "Pick the geometric margin that best balances glare against lost light, per pose.",
  },
  {
    kind: "oracle_mask",
    label: "Oracle",
    tooltip:
      "Switch OFF cells using the true glare-to-diffuse ratio.",
  },
  {
    kind: "per_camera_mask",
    label: "Per camera",
    tooltip:
      "A separate mask and shot for every camera.",
  },
];

export function policyChoice(kind: PolicyKind): PolicyChoice {
  return POLICY_CHOICES.find((c) => c.kind === kind) ?? POLICY_CHOICES[0]!;
}

/** Policy kinds a candidate can be evaluated with (masks need a flat table). */
export function availablePolicyKinds(c: StudyCandidate | undefined): Set<PolicyKind> {
  if (!c) return new Set(["all_on"]);
  if (isFlatTable(c.design.family)) return new Set(POLICY_CHOICES.map((p) => p.kind));
  return new Set(c.policies.map((p) => p.kind));
}

function preset(defaults: StudyDefaultsResponse, kind: PolicyKind, refine = false) {
  return defaults.policies.find(
    (p) => p.policy.kind === kind && (p.policy.kind !== "balanced_mask" || p.policy.refine === refine),
  )?.policy;
}

/** The default spec of the study (geometric margin and min-ON fraction from the presets). */
export function defaultPolicySpec(defaults: StudyDefaultsResponse): PolicySpec {
  const geo = preset(defaults, "geometric_mask");
  return {
    kind: "balanced_mask",
    marginDeg: geo?.kind === "geometric_mask" ? geo.margin_deg : 15,
    refine: false,
    minOnFraction: geo?.kind === "geometric_mask" ? geo.min_on_fraction : 0.25,
  };
}

/** The wire policy of a spec, starting from the server preset of its kind. */
export function buildPolicy(defaults: StudyDefaultsResponse, spec: PolicySpec): StudyPolicy {
  const base = preset(defaults, spec.kind, spec.refine);
  switch (spec.kind) {
    case "all_on":
      return { kind: "all_on" };
    case "geometric_mask": {
      const outline = base?.kind === "geometric_mask" ? base.outline_samples : 64;
      return {
        kind: "geometric_mask",
        margin_deg: spec.marginDeg,
        min_on_fraction: spec.minOnFraction,
        outline_samples: outline,
      };
    }
    case "balanced_mask":
      return {
        kind: "balanced_mask",
        margins_deg: base?.kind === "balanced_mask" ? base.margins_deg : defaults.mask_margins_deg,
        refine: spec.refine,
        min_on_fraction: spec.minOnFraction,
      };
    case "oracle_mask":
      return {
        kind: "oracle_mask",
        max_gdr: base?.kind === "oracle_mask" ? base.max_gdr : defaults.spec.thresholds.max_gdr,
        min_on_fraction: spec.minOnFraction,
      };
    case "per_camera_mask":
      return {
        kind: "per_camera_mask",
        margins_deg: base?.kind === "per_camera_mask" ? base.margins_deg : defaults.mask_margins_deg,
        min_on_fraction: spec.minOnFraction,
      };
  }
}

/** Geometric masks seeding an oracle policy: the candidate's own, as the study seeds it. */
export function oracleSeeds(c: StudyCandidate | undefined): SectorMaskParams[] {
  if (!c || !isFlatTable(c.design.family)) return [];
  return c.policies.flatMap((p) =>
    p.kind === "geometric_mask"
      ? [{ margin_deg: p.margin_deg, min_on_fraction: p.min_on_fraction, outline_samples: p.outline_samples }]
      : [],
  );
}

/** A short label of a spec for chips and table rows. */
export function policySpecLabel(spec: PolicySpec): string {
  switch (spec.kind) {
    case "geometric_mask":
      return `Mask ${spec.marginDeg.toFixed(0)}°`;
    case "balanced_mask":
      return spec.refine ? "Balanced + oracle" : "Balanced";
    case "oracle_mask":
      return "Oracle bound";
    case "per_camera_mask":
      return "Per-camera bound";
    default:
      return policyChoice(spec.kind).label;
  }
}

/** The spec of a server policy label of a flat-table search row (`all_on`, `geo_m10`, …). */
export function policySpecFromLabel(label: string, fallback: PolicySpec): PolicySpec {
  if (label === "all_on") return { ...fallback, kind: "all_on" };
  const geo = /^geo_m(\d+(?:\.\d+)?)$/.exec(label);
  if (geo) return { ...fallback, kind: "geometric_mask", marginDeg: Number(geo[1]) };
  if (label === "balanced") return { ...fallback, kind: "balanced_mask", refine: false };
  if (label === "balanced_oracle") return { ...fallback, kind: "balanced_mask", refine: true };
  if (label.startsWith("oracle")) return { ...fallback, kind: "oracle_mask" };
  if (label.startsWith("per_camera")) return { ...fallback, kind: "per_camera_mask" };
  return fallback;
}

/**
 * The server's label of a policy (`StudyPolicy::label`): study results, pose rows and presets are
 * keyed by it, and it is unique per candidate.
 */
export function studyPolicyLabel(p: StudyPolicy): string {
  switch (p.kind) {
    case "all_on":
      return "all_on";
    case "geometric_mask":
      return `geo_m${p.margin_deg}`;
    case "oracle_mask":
      return `oracle_g${p.max_gdr}`;
    case "balanced_mask":
      return p.refine ? "balanced_oracle" : "balanced";
    case "per_camera_mask":
      return "per_camera_ub";
  }
}

/** The server preset of a policy: the one with its label, else the first of its kind. */
export function policyPreset(defaults: StudyDefaultsResponse, p: StudyPolicy): PolicyPreset | undefined {
  const label = studyPolicyLabel(p);
  return (
    defaults.policies.find((x) => x.label === label) ??
    defaults.policies.find((x) => x.policy.kind === p.kind)
  );
}

/** Whether a policy is one shot of the table, as the server's presets classify it. */
export function isSingleShot(defaults: StudyDefaultsResponse, p: StudyPolicy): boolean {
  const preset = policyPreset(defaults, p);
  return preset ? preset.implementable_single_shot : p.kind === "all_on";
}

/**
 * Whether a policy kind is offered as an upper bound: none of the server's presets of that kind
 * is implementable as one shot.
 */
export function kindIsBound(defaults: StudyDefaultsResponse, kind: PolicyKind): boolean {
  const presets = defaults.policies.filter((x) => x.policy.kind === kind);
  return presets.length > 0 && presets.every((x) => !x.implementable_single_shot);
}
