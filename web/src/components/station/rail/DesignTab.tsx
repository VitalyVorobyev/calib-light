import { useMemo } from "react";
import { Button, Section } from "@vitavision/ui";
import { RotateCcw } from "lucide-react";
import { ChoiceGroup } from "../../ChoiceGroup";
import { useStationExplorerStore } from "../../../store/useStationExplorerStore";
import { useCandidate, useResolvedDesign } from "../hooks/useStationDerived";
import {
  candidateGroup,
  candidateLabel,
  designSpecLabel,
  designSpecOf,
  isFlatTable,
  pickerCandidates,
  recommendedCandidateId,
  type CandidateGroup,
} from "../model/design";
import { PolicyFields } from "./PolicyFields";
import { TableGeometryFields } from "./TableGeometryFields";
import { SensorFields, TargetFields } from "./TargetSensorFields";

const GROUPS: { id: CandidateGroup; label: string; hint: string }[] = [
  {
    id: "recommended",
    label: "Volume study's pick (superseded)",
    hint: "The 8×3 sector table the volume study recommended; superseded by the soft light table (Current design).",
  },
  { id: "table", label: "Table", hint: "Flat, flush, sectorized Lambertian table. Cells switch individually." },
  { id: "reflector", label: "Reflector", hint: "Indirect bowl and cone reflectors of the earlier study." },
  { id: "reference", label: "Reference", hint: "Direct LED ring, kept as the baseline." },
];

export function DesignTab() {
  const defaults = useStationExplorerStore((s) => s.defaults)!;
  const spec = useStationExplorerStore((s) => s.design);
  const setDesign = useStationExplorerStore((s) => s.setDesign);
  const selectCandidate = useStationExplorerStore((s) => s.selectCandidate);
  const cand = useCandidate();
  const design = useResolvedDesign();

  const grouped = useMemo(() => {
    const all = pickerCandidates(defaults);
    const recommended = recommendedCandidateId(defaults);
    return GROUPS.map((g) => ({
      ...g,
      items: all.filter((c) => candidateGroup(c, recommended) === g.id),
    })).filter((g) => g.items.length > 0);
  }, [defaults]);

  // An edited design is no longer any preset: no preset button stays selected.
  const edited = designSpecLabel(defaults, spec)?.edited ?? false;

  return (
    <div className="flex flex-col gap-3">
      <Section title="Design">
        {edited && cand && (
          <div className="mb-2 flex items-center justify-between gap-2 rounded-control border border-line bg-ground/60 px-2 py-1">
            <span className="min-w-0 truncate text-[11px] text-fg-muted">
              Edited from <span className="text-fg">{candidateLabel(cand)}</span>
            </span>
            <Button
              size="sm"
              variant="ghost"
              onClick={() => setDesign({ ...designSpecOf(cand), quadrature: spec.quadrature })}
            >
              <RotateCcw className="size-3" />
              Reset to preset
            </Button>
          </div>
        )}
        <div className="flex flex-col gap-2">
          {grouped.map((g) => (
            <div key={g.id} className="flex flex-col gap-1">
              <span className="text-[11px] text-fg-muted" title={g.hint}>
                {g.label}
              </span>
              <ChoiceGroup
                columns={2}
                ariaLabel={`${g.label} candidates`}
                value={!edited && g.items.some((c) => c.id === spec.candidateId) ? spec.candidateId : ""}
                onValueChange={selectCandidate}
                options={g.items.map((c) => ({
                  value: c.id,
                  label: candidateLabel(c),
                  tooltip: `${c.id} (study group ${c.group})`,
                }))}
              />
            </div>
          ))}
        </div>
      </Section>

      {design && isFlatTable(design.family) ? (
        <Section title="Table geometry">
          <TableGeometryFields />
        </Section>
      ) : (
        cand && (
          <p className="rounded-control border border-line bg-ground/60 px-2 py-1.5 text-[11px] leading-snug text-fg-muted">
            {candidateLabel(cand)} keeps the study geometry. Cell masks need a flat table, so only the
            policies this candidate was studied with are offered.
          </p>
        )
      )}

      <Section title="Illumination policy">
        <PolicyFields />
      </Section>
      <Section title="Target">
        <TargetFields />
      </Section>
      <Section title="Sensor">
        <SensorFields />
      </Section>
    </div>
  );
}
