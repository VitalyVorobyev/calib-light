import { useMemo } from "react";
import { useStationExplorerStore, type StudyEntry } from "../../../store/useStationExplorerStore";
import type { PoseKpi, Severity, StudyAggregate, StudySummary } from "../../../types/api";

/** The study entry the Volume panel and the worst-pose list show (`null` without a result). */
export function useSelectedStudyEntry(): StudyEntry | null {
  const entries = useStationExplorerStore((s) => s.study.entries);
  const key = useStationExplorerStore((s) => s.study.selectedEntryKey);
  const summary = useStationExplorerStore((s) => s.study.summary);
  return useMemo(() => {
    if (!summary) return null;
    return entries.find((e) => e.key === key) ?? entries[0] ?? null;
  }, [entries, key, summary]);
}

export function entryAggregate(summary: StudySummary, entry: StudyEntry): StudyAggregate | null {
  const job = summary.jobs.find((j) => j.candidate_id === entry.candidateId);
  return job?.policies.find((p) => p.label === entry.policyLabel)?.aggregate ?? null;
}

export function poseSeverity(kpi: PoseKpi): Severity {
  return kpi.severity.n_severe > 0 ? "severe" : kpi.severity.n_degraded > 0 ? "degraded" : "ok";
}
