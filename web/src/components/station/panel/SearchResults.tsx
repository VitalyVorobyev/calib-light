import { useMemo } from "react";
import { Button, DensityProvider, Section, Table } from "@vitavision/ui";
import type { FlatTableEval, StudyDefaultsResponse } from "../../../types/api";
import { useStationExplorerStore } from "../../../store/useStationExplorerStore";
import { EmptyNote } from "../common/States";
import {
  designKey,
  isFlatTable,
  pickerCandidates,
  resolveDesign,
  tableFromSearchParams,
  tableOverridesOf,
} from "../model/design";
import { fmt, mm, pct } from "../model/format";
import { isJobActive } from "../model/jobs";
import { policySpecFromLabel } from "../model/policy";
import type { DesignSpec, PolicySpec } from "../model/types";

/**
 * The search builds plain flat tables (no rim, fill ring or polariser): load a result onto the
 * plain flat-table candidate closest in channel count, with the search's geometry as overrides.
 */
function searchDesign(d: StudyDefaultsResponse, e: FlatTableEval, quadrature: DesignSpec["quadrature"]): DesignSpec | null {
  const plain = pickerCandidates(d).filter((c) => {
    const f = c.design.family;
    return isFlatTable(f) && !(f.rim_height_m && f.rim_height_m > 0) && !f.fill_ring && !c.design.cross_polarizer;
  });
  const want = e.params.n_sectors * e.params.n_rings;
  const channels = (c: (typeof plain)[number]) =>
    isFlatTable(c.design.family) ? c.design.family.n_sectors * c.design.family.n_rings : 0;
  const base = [...plain].sort((a, b) => Math.abs(channels(a) - want) - Math.abs(channels(b) - want))[0];
  const baseTable = base && isFlatTable(base.design.family) ? tableOverridesOf(base.design.family) : null;
  if (!base || !baseTable) return null;
  return {
    candidateId: base.id,
    table: tableFromSearchParams(e.params, { ...baseTable, rimHeightM: 0 }),
    crossPolarizer: false,
    quadrature,
  };
}

interface Row {
  e: FlatTableEval;
  pareto: boolean;
  finalist: boolean;
}

/** The operating power of an evaluation's best policy, when the search reports it (W). */
function operatingPower(e: FlatTableEval): number | null {
  const levels = e.jobs.filter((j) => j.policy === e.best.policy).flatMap((j) => j.per_z);
  const values = levels.map((z) => z.median_operating_total_w).filter((v): v is number => typeof v === "number" && v > 0);
  return values.length ? Math.max(...values) : null;
}

/** Largest median power over the heights: at the operating level if reported, else at the reference exposure. */
function searchPower(e: FlatTableEval): number | null {
  return operatingPower(e) ?? e.best.max_median_electrical_w;
}

/** Identity of a loaded (design, policy): the resolved design and the policy spec. */
function loadedKey(d: StudyDefaultsResponse, design: DesignSpec, policy: PolicySpec): string | null {
  const resolved = resolveDesign(d, design);
  return resolved ? `${designKey(resolved)}|${JSON.stringify(policy)}` : null;
}

/** Flat-table search results: the finalists (full grid) and the Pareto front of the screen. */
export function SearchResults() {
  const defaults = useStationExplorerStore((s) => s.defaults);
  const search = useStationExplorerStore((s) => s.search);
  const policy = useStationExplorerStore((s) => s.policy);
  const design = useStationExplorerStore((s) => s.design);
  const quadrature = design.quadrature;
  const setDesign = useStationExplorerStore((s) => s.setDesign);
  const setPolicy = useStationExplorerStore((s) => s.setPolicy);
  const setRailTab = useStationExplorerStore((s) => s.setRailTab);
  const result = search.result;

  const rows = useMemo<Row[]>(() => {
    if (!result) return [];
    const pareto = new Set(result.pareto.map((i) => result.log[i]?.index));
    const fin = result.finalists.map((e) => ({ e, pareto: pareto.has(e.index), finalist: true }));
    const front = result.pareto
      .map((i) => result.log[i])
      .filter((e): e is FlatTableEval => !!e && !result.finalists.some((f) => f.index === e.index))
      .map((e) => ({ e, pareto: true, finalist: false }));
    return [...fin, ...front];
  }, [result]);

  const operating = rows.some((r) => operatingPower(r.e) !== null);

  // The row whose design and policy are the ones loaded now (none once they are edited).
  const loaded = useMemo(() => {
    if (!defaults) return null;
    const current = loadedKey(defaults, design, policy);
    const hit = rows.find((r) => {
      const spec = searchDesign(defaults, r.e, quadrature);
      return spec && loadedKey(defaults, spec, policySpecFromLabel(r.e.best.policy, policy)) === current;
    });
    return hit ?? null;
  }, [defaults, rows, design, policy, quadrature]);

  if (!result || !defaults) {
    const running = search.status && isJobActive(search.status);
    return (
      <EmptyNote
        action={
          !running && (
            <Button size="sm" variant="secondary" onClick={() => setRailTab("study")}>
              Open the Study tab
            </Button>
          )
        }
      >
        {running
          ? `Search running: ${search.status!.progress.completed}/${search.status!.progress.total} · ${search.status!.progress.label}`
          : "Run a flat-table search to find sector, ring and radius choices with the fewest severe views."}
      </EmptyNote>
    );
  }

  const load = (r: Row) => {
    const spec = searchDesign(defaults, r.e, quadrature);
    if (!spec) return;
    setDesign(spec);
    setPolicy(policySpecFromLabel(r.e.best.policy, policy));
    setRailTab("design");
  };

  return (
    <Section
      title="Flat-table search"
      hint={`${result.log.length} evaluations${result.cancelled ? ", cancelled" : ""}. Select a row to load it.`}
    >
      <DensityProvider value="compact">
        <Table<Row>
          caption="Search finalists and Pareto front"
          // The last header's sort button reaches 4 px past its cell: keep it inside the scroller.
          className="pr-1"
          rows={rows}
          rowKey={(r) => `${r.finalist ? "f" : "p"}${r.e.index}`}
          onRowClick={load}
          isRowActive={(r) => r === loaded}
          empty="The search produced no ranked tables."
          columns={[
            {
              key: "table",
              header: "Table",
              cell: (r) => (
                <span className="flex flex-col">
                  <span className="font-mono text-fg">
                    {r.e.params.n_sectors}×{r.e.params.n_rings} r{(r.e.params.outer_radius_m * 1000).toFixed(0)}
                  </span>
                  <span className="text-[10px] text-fg-subtle">
                    {r === loaded && <span className="font-medium text-signal">loaded · </span>}
                    {r.finalist ? "finalist" : "Pareto"} · {r.e.best.policy}
                    {r.e.params.rotate_rz_deg !== 0 && ` · rot ${r.e.params.rotate_rz_deg.toFixed(1)}°`}
                    {r.e.params.ring_trim.some((t) => t !== 1) && " · trim"}
                  </span>
                </span>
              ),
            },
            {
              key: "severe",
              header: <abbr title="Severe camera-pose pairs">Severe</abbr>,
              numeric: true,
              cell: (r) => <span className="font-semibold">{pct(r.e.best.severe_share, 1)}</span>,
              sortValue: (r) => r.e.best.severe_share,
            },
            {
              key: "degraded",
              header: <abbr title="Degraded camera-pose pairs">Degr.</abbr>,
              numeric: true,
              cell: (r) => pct(r.e.best.degraded_share, 1),
              sortValue: (r) => r.e.best.degraded_share,
            },
            {
              key: "quality",
              header: "Quality",
              numeric: true,
              cell: (r) => fmt(r.e.best.quality, 2),
              sortValue: (r) => r.e.best.quality,
              firstSort: "descending",
            },
            { key: "ch", header: "Ch.", numeric: true, cell: (r) => r.e.best.n_channels, sortValue: (r) => r.e.best.n_channels },
            {
              key: "r",
              header: <abbr title="Outer radius of the table">Radius</abbr>,
              numeric: true,
              cell: (r) => mm(r.e.params.outer_radius_m),
              sortValue: (r) => r.e.params.outer_radius_m,
            },
            {
              key: "power",
              header: (
                <abbr
                  title={
                    operating
                      ? "Largest median electrical power over the heights, at the operating level (rated loads applied)"
                      : "Largest median electrical power over the heights, at the reference exposure"
                  }
                >
                  Power
                </abbr>
              ),
              numeric: true,
              cell: (r) => fmt(searchPower(r.e), 1, "W"),
              sortValue: (r) => searchPower(r.e),
            },
            {
              key: "grid",
              header: <abbr title="Target sample grid the evaluation used (finalists use the fine grid)">Grid</abbr>,
              numeric: true,
              cell: (r) => <span className="text-fg-subtle">{r.e.sample_grid}</span>,
            },
          ]}
        />
      </DensityProvider>
    </Section>
  );
}
