import { Field, Section, Switch, ToggleChip } from "@vitavision/ui";
import { useCalibLightStore } from "../../../store/useCalibLightStore";
import { useStationExplorerStore } from "../../../store/useStationExplorerStore";
import { SliderField } from "../common/SliderField";
import { useResolvedDesign, useSensorSelection, useTarget } from "../hooks/useStationDerived";
import { cancelSearch, cancelStudy, startSearch, startStudy } from "../model/jobs";
import { policySpecLabel } from "../model/policy";
import { samplerFor, samplerSize } from "../model/request";
import { designSpecLabel } from "../model/design";
import type { DesignSpec, SearchRanges } from "../model/types";
import { JobControls } from "./JobControls";

/** Toggle membership of `v` in a sorted numeric list, never leaving it empty. */
const toggle = (list: number[], v: number) =>
  list.includes(v) ? (list.length > 1 ? list.filter((x) => x !== v) : list) : [...list, v].sort((a, b) => a - b);

export function StudyTab() {
  const defaults = useStationExplorerStore((s) => s.defaults)!;
  const volume = useStationExplorerStore((s) => s.volume);
  const policy = useStationExplorerStore((s) => s.policy);
  const designSpec = useStationExplorerStore((s) => s.design);
  const pins = useStationExplorerStore((s) => s.pins);
  const study = useStationExplorerStore((s) => s.study);
  const search = useStationExplorerStore((s) => s.search);
  const ranges = useStationExplorerStore((s) => s.searchRanges);
  const patchStudy = useStationExplorerStore((s) => s.patchStudy);
  const setRanges = useStationExplorerStore((s) => s.setSearchRanges);
  const setPanelTab = useStationExplorerStore((s) => s.setPanelTab);
  const expert = useCalibLightStore((s) => s.uiMode) === "expert";
  const design = useResolvedDesign();
  const target = useTarget();
  const sensor = useSensorSelection();
  const poses = samplerSize(samplerFor(defaults, volume));
  const fs = defaults.flat_table_search;

  const describe = (spec: DesignSpec) => {
    const d = designSpecLabel(defaults, spec);
    return d ? `${d.label}${d.edited ? " (edited)" : ""}` : spec.candidateId;
  };
  const rows = [
    { key: "Current", text: `${describe(designSpec)} · ${policySpecLabel(policy)}` },
    ...(["A", "B"] as const).flatMap((k) => {
      const p = pins[k];
      return p ? [{ key: k, text: `${describe(p.design)} · ${policySpecLabel(p.policy)}` }] : [];
    }),
  ];

  const chipRow = (
    label: string,
    key: keyof Pick<SearchRanges, "nSectors" | "nRings" | "outerRadiiM" | "marginsDeg">,
    values: number[],
    fmt: (v: number) => string,
  ) => (
    <Field label={label} as="group">
      <div className="flex flex-wrap gap-1">
        {values.map((v) => (
          <ToggleChip
            key={v}
            checked={ranges[key].includes(v)}
            onCheckedChange={() => setRanges({ [key]: toggle(ranges[key], v) })}
          >
            {fmt(v)}
          </ToggleChip>
        ))}
      </div>
    </Field>
  );

  return (
    <div className="flex flex-col gap-3">
      <Section title="Volume study" hint="Every pose of the volume, every camera: how often each design is severe.">
        <div className="flex flex-col gap-2">
          <ul className="flex flex-col gap-0.5 rounded-control border border-line bg-ground/60 px-2 py-1.5">
            {rows.map((r) => (
              <li key={r.key} className="flex gap-2 text-[11px]">
                <span className="w-12 shrink-0 font-medium text-fg">{r.key}</span>
                <span className="truncate text-fg-muted">{r.text}</span>
              </li>
            ))}
          </ul>
          <Switch
            checked={study.includeReferences}
            onCheckedChange={(includeReferences) => patchStudy({ includeReferences })}
            label="Include reference designs"
            description="Adds the reflectors and the direct LED ring with their study policies (slower)."
          />
          <p className="font-mono text-[10px] text-fg-muted">
            {target?.id ?? "—"} · up to {poses} poses per design
          </p>
          <JobControls
            name="study"
            status={study.status}
            error={study.error}
            disabled={!design || !target || !sensor}
            disabledReason="Choose a design, a target and a sensor first."
            onStart={() => void startStudy()}
            onCancel={() => void cancelStudy()}
            hasResult={!!study.summary}
            onOpenResults={() => setPanelTab("volume")}
          />
        </div>
      </Section>

      <Section title="Flat-table search" hint="Searches sectors, rings and radius for the fewest severe views.">
        <div className="flex flex-col gap-2">
          {chipRow("Sectors N", "nSectors", fs.n_sectors, String)}
          {chipRow("Rings M", "nRings", fs.n_rings, String)}
          {chipRow("Outer radius", "outerRadiiM", fs.outer_radii_m, (v) => `${(v * 1000).toFixed(0)}`)}
          {chipRow("Mask margins", "marginsDeg", fs.margins_deg, (v) => `${v}°`)}
          {expert && (
            <>
              <SliderField
                label="Evaluation budget"
                value={ranges.maxEvals}
                min={4}
                max={Math.max(fs.max_evals * 2, 40)}
                step={2}
                format={(v) => `${v.toFixed(0)}`}
                onChange={(maxEvals) => setRanges({ maxEvals })}
              />
              <SliderField
                label="Finalists"
                value={ranges.nFinalists}
                min={1}
                max={8}
                step={1}
                format={(v) => `${v.toFixed(0)}`}
                onChange={(nFinalists) => setRanges({ nFinalists })}
              />
            </>
          )}
          <JobControls
            name="search"
            status={search.status}
            error={search.error}
            disabled={!target || !sensor}
            disabledReason="Choose a target and a sensor first."
            onStart={() => void startSearch()}
            onCancel={() => void cancelSearch()}
            hasResult={!!search.result}
            onOpenResults={() => setPanelTab("search")}
          />
        </div>
      </Section>
    </div>
  );
}
