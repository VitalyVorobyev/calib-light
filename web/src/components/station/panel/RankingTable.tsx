import { DensityProvider, Table } from "@vitavision/ui";
import type { CandidateRanking, StudySummary } from "../../../types/api";
import { useStationExplorerStore, type StudyEntry } from "../../../store/useStationExplorerStore";
import { fmt, pct } from "../model/format";

interface Row {
  entry: StudyEntry;
  rank: CandidateRanking;
}

/**
 * The study's ranking, restricted to the studied entries: severe and degraded shares first,
 * then quality, size and power. Per-camera bounds keep their rank but say they are not a design.
 * A row click selects the entry for the matrix and the chart; a pinned design loads back.
 */
export function RankingTable({ summary, entries }: { summary: StudySummary; entries: StudyEntry[] }) {
  const selectedKey = useStationExplorerStore((s) => s.study.selectedEntryKey);
  const patchStudy = useStationExplorerStore((s) => s.patchStudy);
  const rows: Row[] = entries.flatMap((entry) => {
    const rank = summary.ranking.find((r) => r.candidate_id === entry.candidateId && r.policy === entry.policyLabel);
    return rank ? [{ entry, rank }] : [];
  });
  rows.sort((a, b) => a.rank.rank - b.rank.rank);

  // Compact density and no pinned first column: the table fits the panel without scrolling.
  return (
    <DensityProvider value="compact">
      <Table<Row>
        caption="Ranking of the studied designs"
        // The last header's sort button reaches 4 px past its cell: keep it inside the scroller.
        className="pr-1"
        rows={rows}
        rowKey={(r) => r.entry.key}
        onRowClick={(r) => patchStudy({ selectedEntryKey: r.entry.key })}
        isRowActive={(r) => r.entry.key === selectedKey}
        empty="No ranked designs in this study."
        columns={[
          {
            key: "design",
            header: <abbr title="Studied designs in rank order, with the policy label">Design</abbr>,
            sortValue: (r) => r.rank.rank,
            cell: (r) => (
              <span className="flex min-w-0 flex-col" title={r.entry.title}>
                <span className="truncate text-fg">{r.entry.label}</span>
                <span className="truncate font-mono text-[10px] text-fg-subtle">
                  {r.rank.policy}
                  {r.rank.requires_per_camera_shots && " · bound, one shot per camera"}
                  {r.rank.mechanical_status === "reduced_volume" && " · volume reduced by the gate"}
                </span>
              </span>
            ),
          },
          {
            key: "severe",
            header: <abbr title="Share of camera-pose pairs that are severe">Severe</abbr>,
            numeric: true,
            cell: (r) => <span className="font-semibold">{pct(r.rank.severe_share, 1)}</span>,
            sortValue: (r) => r.rank.severe_share,
          },
          {
            key: "degraded",
            header: <abbr title="Share of camera-pose pairs that are degraded">Degr.</abbr>,
            numeric: true,
            cell: (r) => pct(r.rank.degraded_share, 1),
            sortValue: (r) => r.rank.degraded_share,
          },
          {
            key: "quality",
            header: <abbr title="Ranking quality score (higher is better)">Quality</abbr>,
            numeric: true,
            cell: (r) => fmt(r.rank.quality, 2),
            sortValue: (r) => r.rank.quality,
            firstSort: "descending",
          },
          {
            // Two lines keep the size in one narrow column: channels over the outer radius.
            key: "size",
            header: <abbr title="Channel count, and the outer radius of the station">Size</abbr>,
            numeric: true,
            cell: (r) => (
              <span className="flex flex-col leading-tight">
                <span>{r.rank.n_channels} ch</span>
                <span className="text-[10px] text-fg-subtle">r{(r.rank.outer_radius_m * 1000).toFixed(0)}</span>
              </span>
            ),
            sortValue: (r) => r.rank.n_channels,
          },
          {
            key: "power",
            header: <abbr title="Largest median electrical power over the heights, at the reference exposure">Power</abbr>,
            numeric: true,
            cell: (r) => fmt(r.rank.max_median_electrical_w, 1, "W"),
            sortValue: (r) => r.rank.max_median_electrical_w,
          },
          {
            key: "handoff",
            header: (
              <abbr title="Reference only, not the acceptance criterion: the worst share of poses that pass the strict handoff thresholds (GDR and whole-target uniformity)">
                Handoff
              </abbr>
            ),
            numeric: true,
            cell: (r) => <span className="text-fg-subtle">{pct(r.rank.min_feasible_share)}</span>,
            sortValue: (r) => r.rank.min_feasible_share,
            firstSort: "descending",
          },
        ]}
      />
    </DensityProvider>
  );
}
