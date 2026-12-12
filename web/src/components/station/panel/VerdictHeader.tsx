import { TriangleExclamationPoint } from "lucide-react";
import type { PoseEvalResponse, Severity } from "../../../types/api";
import { useStationExplorerStore } from "../../../store/useStationExplorerStore";
import { SeverityBadge } from "../common/SeverityBadge";
import { cameraShort, fmt, pct, proxyWords, splitLimiting } from "../model/format";
import { EXPOSURE_LIMITED_HINT, posePower } from "../model/power";
import type { EvalSlot } from "../model/types";

function poseVerdict(resp: PoseEvalResponse): Severity {
  const s = resp.kpi.severity;
  return s.n_severe > 0 ? "severe" : s.n_degraded > 0 ? "degraded" : "ok";
}

function countText(resp: PoseEvalResponse): string {
  const s = resp.kpi.severity;
  if (s.n_severe > 0) return `${s.n_severe} of ${s.n_cameras} cameras severe`;
  if (s.n_degraded > 0) return `${s.n_degraded} of ${s.n_cameras} cameras degraded`;
  return `All ${s.n_cameras} cameras within limits`;
}

/** One-line reason for the verdict, in words: which camera, which criterion, how close. */
function limitingText(resp: PoseEvalResponse): string {
  const s = resp.kpi.severity;
  const { cameraId, proxy } = splitLimiting(s.limiting);
  const who = cameraId ? `camera ${cameraShort(cameraId)}` : "no camera";
  const verdict = poseVerdict(resp);
  // Margins are ratios to a threshold: below 1 the camera has crossed it.
  const tail =
    verdict === "ok"
      ? `margin ${fmt(s.degraded_margin, 2)}× before degraded`
      : verdict === "degraded"
        ? `margin ${fmt(s.severe_margin, 2)}× before severe`
        : `${fmt(s.severe_margin, 2)}× the severe threshold`;
  return `Limited by ${proxyWords(proxy)} at ${who}; ${tail}`;
}

function Metric({ label, value, hint }: { label: string; value: string; hint?: string }) {
  return (
    <div className="flex min-w-0 flex-col" title={hint}>
      <span className="text-[10px] text-fg-subtle">{label}</span>
      <span className="truncate font-mono text-xs text-fg tabular-nums">{value}</span>
    </div>
  );
}

/** The verdict of one evaluated pose: severity, why, and what it costs. */
export function VerdictBlock({ slot, compact = false }: { slot: EvalSlot; compact?: boolean }) {
  const ev = useStationExplorerStore((s) => s.evals[slot]);
  const resp = ev.response;
  if (!resp) {
    return (
      <p className="text-xs text-fg-muted">
        {ev.error ? <span className="text-defect">{ev.error}</span> : "Evaluating…"}
      </p>
    );
  }
  const kpi = resp.kpi;
  const verdict = poseVerdict(resp);
  const nCh = resp.channel_ids.length;
  const power = posePower(kpi);
  return (
    <div className="flex flex-col gap-1.5">
      <div className="flex items-center gap-2">
        {slot !== "current" && (
          <span className="rounded-control border border-line-strong px-1 font-mono text-[10px] font-semibold text-fg">
            {slot}
          </span>
        )}
        <SeverityBadge severity={verdict} />
        <span className="truncate text-sm font-medium text-fg">{countText(resp)}</span>
      </div>
      <p className="text-xs text-fg-muted">{limitingText(resp)}</p>
      {power.limited && (
        <p className="flex items-center gap-1.5 text-xs font-medium text-fg" title={EXPOSURE_LIMITED_HINT}>
          <TriangleExclamationPoint className="size-3.5 shrink-0 text-warn" aria-label="Warning" />
          Exposure-limited · well fill {pct(power.fillRatio)}
        </p>
      )}
      {!compact && (
        <div className="grid grid-cols-4 gap-2 pt-0.5">
          <Metric
            label="Channels ON"
            value={`${kpi.n_on}/${nCh} · ${pct(kpi.on_channel_fraction)}`}
            hint="Channels the policy switches on for this pose"
          />
          <Metric
            label="Electrical"
            value={fmt(power.totalW, 1, "W")}
            hint={`Total electrical power of the ON channels at the operating level (rated loads applied). At the reference exposure: ${fmt(power.referenceTotalW, 1, "W")}.`}
          />
          <Metric
            label="Hottest cell"
            value={fmt(power.hottestCellW, 2, "W")}
            hint="Electrical power of the hottest ON cell at the operating level"
          />
          <Metric label="Policy" value={resp.policy} hint="The mask policy as the server resolved it" />
        </div>
      )}
      {resp.gate.status === "reduced_volume" && (
        <p className="flex items-start gap-1.5 text-xs text-fg">
          <TriangleExclamationPoint className="mt-0.5 size-3.5 shrink-0 text-warn" aria-label="Warning" />
          The target comes closer than {(resp.gate.clearance_m * 1000).toFixed(0)} mm to the station at this pose: the
          mechanical gate would reject it.
        </p>
      )}
      {!resp.pose.inside_volume && (
        <p className="flex items-start gap-1.5 text-xs text-fg-muted">
          <TriangleExclamationPoint className="mt-0.5 size-3.5 shrink-0 text-warn" aria-label="Warning" />
          This pose lies outside the working volume.
        </p>
      )}
      {kpi.requires_per_camera_shots && (
        <p className="text-xs text-fg-muted">
          Needs one exposure per camera: an upper bound, not a single-shot design.
        </p>
      )}
    </div>
  );
}
