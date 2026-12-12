import { Switch } from "@vitavision/ui";
import { ChoiceGroup } from "../../ChoiceGroup";
import { useCalibLightStore } from "../../../store/useCalibLightStore";
import { useStationExplorerStore } from "../../../store/useStationExplorerStore";
import { SliderField } from "../common/SliderField";
import { useCandidate } from "../hooks/useStationDerived";
import { availablePolicyKinds, buildPolicy, isSingleShot, kindIsBound, POLICY_CHOICES } from "../model/policy";
import type { PolicyKind } from "../model/types";

export function PolicyFields() {
  const defaults = useStationExplorerStore((s) => s.defaults)!;
  const policy = useStationExplorerStore((s) => s.policy);
  const setPolicy = useStationExplorerStore((s) => s.setPolicy);
  const expert = useCalibLightStore((s) => s.uiMode) === "expert";
  const available = availablePolicyKinds(useCandidate());
  const margins = defaults.mask_margins_deg;
  const marginMax = Math.max(30, ...margins);
  const singleShot = isSingleShot(defaults, buildPolicy(defaults, policy));

  return (
    <div className="flex flex-col gap-2">
      {[false, true].map((bound) => (
        <div key={String(bound)} className="flex flex-col gap-1">
          <span className="text-[11px] text-fg-muted">
            {bound ? "Upper bounds, for comparison" : "Single shot of the table"}
          </span>
          <ChoiceGroup<PolicyKind>
            columns={bound ? 2 : 3}
            ariaLabel={bound ? "Bound policy" : "Illumination policy"}
            value={policy.kind}
            onValueChange={(kind) => setPolicy({ kind })}
            options={POLICY_CHOICES.filter((c) => kindIsBound(defaults, c.kind) === bound).map((c) => ({
              value: c.kind,
              label: c.label,
              tooltip: available.has(c.kind)
                ? c.tooltip
                : `${c.tooltip} Not available for this design (masks need a flat table).`,
              disabled: !available.has(c.kind),
            }))}
          />
        </div>
      ))}
      {!singleShot && (
        <p className="text-[11px] leading-snug text-fg-muted">
          Upper bound for comparison — not implementable as a single shot of the table.
        </p>
      )}
      {policy.kind === "geometric_mask" && (
        <SliderField
          label="Mask margin"
          value={policy.marginDeg}
          min={0}
          max={marginMax}
          step={1}
          format={(v) => `${v.toFixed(0)}°`}
          description={`Cells within this angle of a specular ray switch OFF. Study margins: ${margins.join(", ")}°.`}
          onChange={(marginDeg) => setPolicy({ marginDeg })}
        />
      )}
      {policy.kind === "balanced_mask" && (
        <p className="text-[11px] leading-snug text-fg-muted">
          Chooses among margins {margins.join(", ")}° per pose.
        </p>
      )}
      {expert && policy.kind !== "all_on" && (
        <>
          {policy.kind === "balanced_mask" && (
            <Switch
              checked={policy.refine}
              onCheckedChange={(refine) => setPolicy({ refine })}
              label="Refine with the oracle"
              description="Adds oracle refinement on top of the balanced choice (the study's balanced_oracle)."
            />
          )}
          <SliderField
            label="Minimum ON fraction"
            value={policy.minOnFraction}
            min={0}
            max={1}
            step={0.05}
            format={(v) => `${(v * 100).toFixed(0)}%`}
            description="Below it, the mask falls back and re-enables cells."
            onChange={(minOnFraction) => setPolicy({ minOnFraction })}
          />
        </>
      )}
    </div>
  );
}
