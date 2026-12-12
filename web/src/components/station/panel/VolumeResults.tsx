import { Button, Section } from "@vitavision/ui";
import { useStationExplorerStore } from "../../../store/useStationExplorerStore";
import { ChoiceGroup } from "../../ChoiceGroup";
import { EmptyNote } from "../common/States";
import { cameraShort, fmt, pct, proxyWords, splitLimiting } from "../model/format";
import { isJobActive } from "../model/jobs";
import { KpiByZChart } from "./KpiByZChart";
import { RankingTable } from "./RankingTable";
import { StratumMatrix } from "./StratumMatrix";
import { entryAggregate, useSelectedStudyEntry } from "./useStudyEntry";

/** Results of the last volume study: ranking, severity by stratum, and KPIs against height. */
export function VolumeResults() {
  const study = useStationExplorerStore((s) => s.study);
  const patchStudy = useStationExplorerStore((s) => s.patchStudy);
  const setRailTab = useStationExplorerStore((s) => s.setRailTab);
  const loadPin = useStationExplorerStore((s) => s.loadPin);
  const entry = useSelectedStudyEntry();
  const summary = study.summary;

  if (!summary) {
    const running = study.status && isJobActive(study.status);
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
          ? `Volume study running: ${study.status!.progress.completed}/${study.status!.progress.total} jobs.`
          : "Run a volume study to see how the current design, the pins and the references fare over every pose of the volume."}
      </EmptyNote>
    );
  }

  // Entries the summary has results for (a cancelled study may lack some).
  const usable = study.entries.filter((e) => entryAggregate(summary, e) !== null);
  const agg = entry ? entryAggregate(summary, entry) : null;
  const sev = agg?.severity;
  const target = summary.targets[0];

  return (
    <div className="flex flex-col gap-3">
      <p className="text-[11px] text-fg-muted">
        {target ? `${target.target_id} · ${target.n_poses} poses` : ""}
        {target && target.n_rejected > 0 ? ` (${target.n_rejected} rejected by the gate)` : ""}
        {summary.cancelled ? " · cancelled, partial results" : ""}
      </p>
      <Section title="Ranking" hint="Fewest severe pairs first; select a row to inspect it.">
        <RankingTable summary={summary} entries={usable} />
      </Section>
      {entry && agg && sev && (
        <Section
          title="Severity by stratum"
          hint="Select a cell to jump to its worst pose."
        >
          {usable.length > 1 && (
            <div className="mb-2">
              <ChoiceGroup<string>
                ariaLabel="Studied design"
                columns={3}
                value={entry.key}
                onValueChange={(k) => patchStudy({ selectedEntryKey: k })}
                options={usable.map((e) => ({ value: e.key, label: e.label, tooltip: `${e.title} · ${e.policyLabel}` }))}
              />
            </div>
          )}
          <p className="mb-2 text-xs text-fg">
            {entry.label}: <span className="font-semibold">{pct(sev.severe_share, 1)}</span> severe,{" "}
            <span className="font-semibold">{pct(sev.degraded_share, 1)}</span> degraded of {sev.n_pairs} camera-pose
            pairs. Worst: {proxyWords(splitLimiting(sev.worst_limiting).proxy)} at{" "}
            {cameraShort(splitLimiting(sev.worst_limiting).cameraId ?? "—")}, margin {fmt(sev.worst_severe_margin, 2)}.
            {entry.pin && (
              <Button size="sm" variant="ghost" className="ml-1" onClick={() => loadPin(entry.pin!)}>
                Load into Design
              </Button>
            )}
          </p>
          <StratumMatrix entry={entry} strata={sev.by_stratum} />
        </Section>
      )}
      <Section title="Against height" hint="One line per studied design.">
        <KpiByZChart summary={summary} entries={usable} />
      </Section>
    </div>
  );
}
