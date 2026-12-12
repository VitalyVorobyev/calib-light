import { useEffect } from "react";
import type { StratumSeverity, StudyPoseRowsResponse } from "../../../types/api";
import { useStationExplorerStore, type StudyEntry } from "../../../store/useStationExplorerStore";
import { loadPoseRows } from "../model/jobs";

/** The worst sampled pose of one (z, tilt) stratum, by severe margin. */
function worstInStratum(rows: StudyPoseRowsResponse, z: number, tilt: number) {
  let best: StudyPoseRowsResponse["rows"][number] | null = null;
  for (const r of rows.rows) {
    const st = r.pose.stratum;
    if (Math.abs(st.z_level_m - z) > 1e-6 || Math.abs(st.tilt_deg - tilt) > 1e-6) continue;
    if (!best || r.kpi.severity.severe_margin < best.kpi.severity.severe_margin) best = r;
  }
  return best;
}

const pctText = (x: number) => (x === 0 ? "0" : x < 0.005 ? "<1" : (x * 100).toFixed(0));

/**
 * Severity by stratum: heights down the rows (highest first), tilts across. Each cell gives the
 * severe and degraded shares of its camera-pose pairs as numbers; the tint only repeats them.
 * A click moves the pose to the stratum's worst sampled pose.
 */
export function StratumMatrix({ entry, strata }: { entry: StudyEntry; strata: StratumSeverity[] }) {
  const rows = useStationExplorerStore((s) => s.study.poseRows[entry.key]);
  const setPose = useStationExplorerStore((s) => s.setPose);
  const jumpTo = useStationExplorerStore((s) => s.jumpToStudyPose);
  const pose = useStationExplorerStore((s) => s.pose);
  useEffect(() => {
    void loadPoseRows(entry.key);
  }, [entry.key]);

  const zs = [...new Set(strata.map((s) => s.z_level_m))].sort((a, b) => b - a);
  const tilts = [...new Set(strata.map((s) => s.tilt_deg))].sort((a, b) => a - b);
  const cell = (z: number, t: number) => strata.find((s) => s.z_level_m === z && s.tilt_deg === t);

  const jump = (z: number, t: number) => {
    // The worst sampled pose, evaluated exactly as studied; the bare stratum while rows load.
    const worst = rows?.state === "ready" ? worstInStratum(rows.data, z, t) : null;
    if (rows?.state === "ready" && worst) jumpTo(entry, rows.data, worst);
    else setPose({ zM: z, tiltDeg: t, tiltAzimuthDeg: 0, lateralFraction: 0, lateralDirDeg: 0, yawDeg: 0 });
  };

  return (
    <div className="overflow-x-auto">
      <table className="w-full border-separate border-spacing-0.5 text-[11px]">
        <caption className="sr-only">
          Severe and degraded shares by target height and tilt; select a cell to move to its worst pose
        </caption>
        <thead>
          <tr>
            <th scope="col" className="px-1 text-left font-normal text-fg-subtle">
              z \ tilt
            </th>
            {tilts.map((t) => (
              <th key={t} scope="col" className="px-1 text-center font-normal text-fg-muted">
                {t.toFixed(0)}°
              </th>
            ))}
          </tr>
        </thead>
        <tbody>
          {zs.map((z) => (
            <tr key={z}>
              <th scope="row" className="px-1 text-left font-mono font-normal text-fg-muted">
                {(z * 1000).toFixed(0)}
              </th>
              {tilts.map((t) => {
                const c = cell(z, t);
                if (!c) return <td key={t} className="rounded-control bg-ground" />;
                const active = Math.abs(pose.zM - z) < 1e-6 && Math.abs(pose.tiltDeg - t) < 1e-6;
                const tint =
                  c.severe_share > 0
                    ? `color-mix(in oklab, var(--defect) ${Math.round(14 + 30 * c.severe_share)}%, var(--surface))`
                    : c.degraded_share > 0
                      ? `color-mix(in oklab, var(--warn) ${Math.round(10 + 26 * c.degraded_share)}%, var(--surface))`
                      : "var(--raised)";
                return (
                  <td key={t} className="p-0">
                    <button
                      type="button"
                      onClick={() => jump(z, t)}
                      aria-current={active ? "true" : undefined}
                      aria-label={`z ${(z * 1000).toFixed(0)} mm, tilt ${t}°: ${pctText(c.severe_share)}% severe, ${pctText(c.degraded_share)}% degraded of ${c.n_pairs} camera-pose pairs`}
                      className={`flex w-full flex-col items-center rounded-control px-1 py-1 font-mono tabular-nums text-fg transition-shadow hover:ring-1 hover:ring-line-strong focus-visible:outline-2 focus-visible:outline-signal ${
                        active ? "ring-2 ring-fg" : ""
                      }`}
                      style={{ background: tint }}
                    >
                      <span className="font-semibold">{pctText(c.severe_share)}%</span>
                      <span className="text-[10px] text-fg-muted">{pctText(c.degraded_share)}%</span>
                    </button>
                  </td>
                );
              })}
            </tr>
          ))}
        </tbody>
      </table>
      <p className="mt-1 text-[10px] text-fg-subtle">
        Each cell: <span className="font-semibold text-fg-muted">severe %</span> over degraded % of camera-pose pairs.
        z in mm.
      </p>
    </div>
  );
}
