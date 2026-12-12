import { useEffect, useMemo } from "react";
import { Section, SkeletonRows } from "@vitavision/ui";
import { useStationExplorerStore } from "../../../store/useStationExplorerStore";
import type { PoseStratum } from "../../../types/api";
import { SeverityIcon } from "../common/SeverityBadge";
import { proxyWords, splitLimiting, cameraShort } from "../model/format";
import { loadPoseRows } from "../model/jobs";
import { poseSeverity, useSelectedStudyEntry } from "../panel/useStudyEntry";

function strataText(s: PoseStratum): string {
  const parts = [`z ${(s.z_level_m * 1000).toFixed(0)}`, `tilt ${s.tilt_deg.toFixed(0)}°`];
  if (s.tilt_deg > 0) parts.push(`az ${s.tilt_azimuth_deg.toFixed(0)}°`);
  if (s.lateral_offset_fraction > 0) parts.push(`off ${(s.lateral_offset_fraction * 100).toFixed(0)}% @ ${s.lateral_offset_direction_deg.toFixed(0)}°`);
  return parts.join(" · ");
}

/** The study's worst poses of the selected entry; a click moves the pose sliders there. */
export function WorstPoseList() {
  const entry = useSelectedStudyEntry();
  const rows = useStationExplorerStore((s) => (entry ? s.study.poseRows[entry.key] : undefined));
  const jumpTo = useStationExplorerStore((s) => s.jumpToStudyPose);
  const shownPoseId = useStationExplorerStore((s) => s.poseOverride?.poseId ?? null);

  useEffect(() => {
    if (entry) void loadPoseRows(entry.key);
  }, [entry]);

  const worst = useMemo(() => {
    if (rows?.state !== "ready") return [];
    return [...rows.data.rows]
      .sort((a, b) => a.kpi.severity.severe_margin - b.kpi.severity.severe_margin)
      .slice(0, 10);
  }, [rows]);

  if (!entry) return null;

  return (
    <Section title={`Worst poses · ${entry.label}`} hint="From the last volume study, most severe first.">
      {rows?.state === "loading" && <SkeletonRows rows={3} />}
      {rows?.state === "error" && <p className="text-xs text-defect">{rows.error}</p>}
      <ul className="flex flex-col gap-0.5">
        {worst.map((row) => {
          const { pose: p, kpi } = row;
          const { cameraId, proxy } = splitLimiting(kpi.severity.limiting);
          const active = p.id === shownPoseId;
          return (
            <li key={p.id}>
              <button
                type="button"
                onClick={() => rows?.state === "ready" && entry && jumpTo(entry, rows.data, row)}
                aria-current={active ? "true" : undefined}
                className={`flex w-full items-center gap-2 rounded-control px-1.5 py-1 text-left transition-colors hover:bg-raised focus-visible:outline-2 focus-visible:outline-signal ${
                  active ? "bg-raised" : ""
                }`}
              >
                <SeverityIcon severity={poseSeverity(kpi)} />
                <span className="min-w-0 flex-1">
                  <span className="block truncate font-mono text-[11px] text-fg">{strataText(p.stratum)}</span>
                  <span className="block truncate text-[10px] text-fg-muted">
                    {cameraId ? `${cameraShort(cameraId)} · ` : ""}
                    {proxyWords(proxy)}
                  </span>
                </span>
              </button>
            </li>
          );
        })}
      </ul>
    </Section>
  );
}
