import { useEffect, type ReactNode } from "react";
import { useStationExplorerStore } from "../../store/useStationExplorerStore";
import { designSpecLabel } from "./model/design";
import { fmt, pct } from "./model/format";
import { EXPOSURE_LIMITED_HINT, posePower } from "./model/power";

interface StatusItem {
  label: string;
  value: ReactNode;
}

/** Loads the station defaults the first time the Station workspace opens. */
export function useStationInit(active: boolean): void {
  const init = useStationExplorerStore((s) => s.init);
  useEffect(() => {
    if (active) void init();
  }, [active, init]);
}

/** Status-bar items of the Station workspace: what is evaluated, and what it costs. */
export function useStationStatus(): { start: StatusItem[]; end: StatusItem[] } {
  const defaults = useStationExplorerStore((s) => s.defaults);
  const spec = useStationExplorerStore((s) => s.design);
  const ev = useStationExplorerStore((s) => s.evals.current);
  const status = useStationExplorerStore((s) => s.status);
  const d = defaults ? designSpecLabel(defaults, spec) : null;
  const kpi = ev.response?.kpi;
  const power = kpi ? posePower(kpi) : null;
  return {
    start: [
      { label: "Design", value: d ? `${d.label}${d.edited ? " (edited)" : ""}` : undefined },
      { label: "Policy", value: ev.response?.policy },
      { label: "Pose", value: ev.response?.pose.id },
    ],
    end: [
      { label: "ON", value: kpi ? pct(kpi.on_channel_fraction) : undefined },
      {
        label: "Electrical",
        value: power ? (
          <span title={`At the operating level; at the reference exposure ${fmt(power.referenceTotalW, 1, "W")}`}>
            {fmt(power.totalW, 1, "W")}
          </span>
        ) : undefined,
      },
      {
        label: "Exposure-limited",
        value: power?.limited ? (
          <span className="text-warn" title={EXPOSURE_LIMITED_HINT}>
            fill {pct(power.fillRatio)}
          </span>
        ) : undefined,
      },
      {
        label: "Eval",
        value: status === "offline" ? "server offline" : ev.latencyMs !== null ? `${ev.latencyMs.toFixed(0)} ms` : undefined,
      },
    ],
  };
}
