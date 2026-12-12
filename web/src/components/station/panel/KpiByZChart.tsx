import { useState } from "react";
import { LineChart } from "@vitavision/charts";
import { SegmentedControl } from "@vitavision/ui";
import type { StudySummary, ZBreakdown } from "../../../types/api";
import type { StudyEntry } from "../../../store/useStationExplorerStore";
import { finite } from "../model/format";
import { entryAggregate } from "./useStudyEntry";

type KpiKey = "severe" | "degraded" | "cnr" | "glare" | "u";

const KPIS: { key: KpiKey; label: string; axis: string; read: (z: ZBreakdown) => number | null }[] = [
  { key: "severe", label: "Severe", axis: "Severe pairs (%)", read: (z) => z.severe_share * 100 },
  { key: "degraded", label: "Degraded", axis: "Degraded pairs (%)", read: (z) => z.degraded_share * 100 },
  { key: "cnr", label: "CNR", axis: "Minimum CNR", read: (z) => finite(z.min_cnr) },
  { key: "glare", label: "Glare ∇", axis: "Maximum glare gradient", read: (z) => finite(z.max_glare_gradient) },
  { key: "u", label: "U", axis: "Worst camera uniformity", read: (z) => finite(z.worst_camera_uniformity) },
];

/** One study KPI against target height, one line per studied design (colour follows the design). */
export function KpiByZChart({ summary, entries }: { summary: StudySummary; entries: StudyEntry[] }) {
  const [kpi, setKpi] = useState<KpiKey>("severe");
  const meta = KPIS.find((k) => k.key === kpi)!;
  const series = entries.flatMap((e) => {
    const agg = entryAggregate(summary, e);
    if (!agg) return [];
    return [
      {
        name: e.label,
        points: [...agg.per_z]
          .sort((a, b) => a.z_level_m - b.z_level_m)
          .map((z) => ({ x: z.z_level_m * 1000, y: meta.read(z) ?? Number.NaN })),
      },
    ];
  });
  return (
    <div className="flex flex-col gap-1.5">
      <SegmentedControl
        size="sm"
        value={kpi}
        onValueChange={(v) => setKpi(v as KpiKey)}
        options={KPIS.map((k) => ({ value: k.key, label: k.label }))}
        aria-label="KPI against height"
      />
      <LineChart
        series={series}
        label={`${meta.axis} against target height`}
        xLabel="Target height z (mm)"
        yLabel={meta.axis}
        xFormat={(x) => x.toFixed(0)}
        variant="fluid"
        height={170}
        {...(kpi === "severe" || kpi === "degraded" ? { yDomain: [0, 100] as [number, number] } : {})}
      />
    </div>
  );
}
