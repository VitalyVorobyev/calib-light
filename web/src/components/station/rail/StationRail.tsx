import { SegmentedControl, Tabs } from "@vitavision/ui";
import { useCalibLightStore, type UiMode } from "../../../store/useCalibLightStore";
import { useStationExplorerStore } from "../../../store/useStationExplorerStore";
import { StationGate } from "../common/States";
import { useCandidate, useResolvedDesign } from "../hooks/useStationDerived";
import { candidateLabel } from "../model/design";
import { policySpecLabel } from "../model/policy";
import type { RailTab } from "../model/types";
import { DesignTab } from "./DesignTab";
import { PoseTab } from "./PoseTab";
import { StudyTab } from "./StudyTab";
import { VolumeTab } from "./VolumeTab";

const TABS: { id: RailTab; label: string }[] = [
  { id: "design", label: "Design" },
  { id: "pose", label: "Pose" },
  { id: "volume", label: "Volume" },
  { id: "study", label: "Study" },
];

/** The Station left rail: a fixed header and tab strip; only the tab body scrolls. */
export function StationRail() {
  const uiMode = useCalibLightStore((s) => s.uiMode);
  const setUiMode = useCalibLightStore((s) => s.setUiMode);
  const tab = useStationExplorerStore((s) => s.railTab);
  const setTab = useStationExplorerStore((s) => s.setRailTab);

  return (
    <div className="flex h-full flex-col overflow-hidden">
      <div className="flex shrink-0 flex-col gap-2 border-b border-line p-2.5">
        <div className="flex items-center justify-between gap-2">
          <span className="text-xs font-semibold text-fg">Calibration station</span>
          <SegmentedControl
            size="sm"
            value={uiMode}
            onValueChange={(v) => {
              if (v === "simple" || v === "expert") setUiMode(v as UiMode);
            }}
            options={[
              { value: "simple", label: "Simple" },
              { value: "expert", label: "Expert" },
            ]}
            aria-label="Controls complexity mode"
          />
        </div>
        <StationGate rows={1} offline="none">
          <DesignSummary />
        </StationGate>
      </div>
      <div className="shrink-0 border-b border-line px-2.5 py-1.5">
        <Tabs label="Station parameter tabs" idPrefix="station-rail" active={tab} onSelect={setTab} items={TABS} />
      </div>
      <div
        className="min-h-0 flex-1 overflow-y-auto p-2.5"
        role="tabpanel"
        id={`station-rail-panel-${tab}`}
        aria-labelledby={`station-rail-tab-${tab}`}
      >
        <StationGate>
          {tab === "design" && <DesignTab />}
          {tab === "pose" && <PoseTab />}
          {tab === "volume" && <VolumeTab />}
          {tab === "study" && <StudyTab />}
        </StationGate>
      </div>
    </div>
  );
}

/** One line naming what is being evaluated: design, policy and pinned slots. */
function DesignSummary() {
  const cand = useCandidate();
  const design = useResolvedDesign();
  const policy = useStationExplorerStore((s) => s.policy);
  const pins = useStationExplorerStore((s) => s.pins);
  if (!cand || !design) return null;
  const edited = design.id !== cand.design.id;
  return (
    <div className="flex items-center justify-between gap-2 rounded-control border border-line bg-ground/70 px-2 py-1.5">
      <div className="min-w-0">
        <div className="truncate text-xs font-medium text-fg">
          {candidateLabel({ ...cand, design })}
          {edited && <span className="ml-1.5 text-[10px] font-normal text-fg-muted">edited</span>}
        </div>
        <div className="truncate font-mono text-[10px] text-fg-muted">
          {policySpecLabel(policy)} · {design.id}
        </div>
      </div>
      <div className="flex shrink-0 gap-1 font-mono text-[10px]">
        {(["A", "B"] as const).map((k) => (
          <span
            key={k}
            title={pins[k] ? `${k} pinned` : `${k} not pinned`}
            className={`rounded-sm border px-1 ${pins[k] ? "border-line-strong text-fg" : "border-line text-fg-subtle"}`}
          >
            {k}
          </span>
        ))}
      </div>
    </div>
  );
}
