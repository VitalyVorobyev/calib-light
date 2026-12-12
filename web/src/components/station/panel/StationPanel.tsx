import { Section, Tabs } from "@vitavision/ui";
import { useStationExplorerStore } from "../../../store/useStationExplorerStore";
import { StationGate } from "../common/States";
import type { PanelTab } from "../model/types";
import { CamerasTable } from "./CamerasTable";
import { CompareBar } from "./CompareBar";
import { SearchResults } from "./SearchResults";
import { TargetMaps } from "./TargetMaps";
import { VerdictBlock } from "./VerdictHeader";
import { VolumeResults } from "./VolumeResults";

function Verdict() {
  const compare = useStationExplorerStore((s) => s.compare);
  if (compare === "AB") {
    return (
      <div className="flex flex-col gap-2">
        <VerdictBlock slot="A" compact />
        <VerdictBlock slot="B" compact />
      </div>
    );
  }
  return <VerdictBlock slot={compare === "current" ? "current" : compare} />;
}

function PoseTabBody() {
  return (
    <div className="flex flex-col gap-3">
      <Section title="Target maps" hint="Hatched samples are not seen by the camera.">
        <TargetMaps />
      </Section>
      <Section title="Cameras" hint="Select a row to isolate a camera; its limiting value is underlined.">
        <CamerasTable />
      </Section>
    </div>
  );
}

/** The right panel: the verdict, A/B pins, and the pose, volume-study and search results. */
export function StationPanel() {
  const tab = useStationExplorerStore((s) => s.panelTab);
  const setTab = useStationExplorerStore((s) => s.setPanelTab);

  return (
    <StationGate>
      <div className="flex h-full min-h-0 flex-col">
        <div className="flex shrink-0 flex-col gap-3 border-b border-line p-3">
          <Verdict />
          <CompareBar />
        </div>
        <Tabs
          label="Results"
          idPrefix="station-panel"
          active={tab}
          onSelect={(id) => setTab(id as PanelTab)}
          items={[
            { id: "pose", label: "This pose" },
            { id: "volume", label: "Volume" },
            { id: "search", label: "Search" },
          ]}
        />
        <div
          role="tabpanel"
          id={`station-panel-panel-${tab}`}
          aria-labelledby={`station-panel-tab-${tab}`}
          className="min-h-0 flex-1 overflow-y-auto p-3"
        >
          {tab === "pose" ? <PoseTabBody /> : tab === "volume" ? <VolumeResults /> : <SearchResults />}
        </div>
      </div>
    </StationGate>
  );
}
