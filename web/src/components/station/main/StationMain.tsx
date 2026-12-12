import { SegmentedControl, SkeletonRows, ToggleChip } from "@vitavision/ui";
import { useStationExplorerStore } from "../../../store/useStationExplorerStore";
import { ServerDown } from "../common/States";
import { usePoseEvaluation } from "../hooks/usePoseEvaluation";
import { useStationKeyboard } from "../hooks/useStationKeyboard";
import type { LayerToggles, MainView, View3D } from "../model/types";
import { CameraLegend } from "./CameraLegend";
import { StationScene3D } from "./scene3d/StationScene3D";
import { TopView } from "./topview/TopView";

/** Keeps every visible evaluation slot live; mounted once with the Station workspace. */
function EvaluationRuntime() {
  const ready = useStationExplorerStore((s) => s.status === "ready");
  const compare = useStationExplorerStore((s) => s.compare);
  const pins = useStationExplorerStore((s) => s.pins);
  usePoseEvaluation("current", ready);
  usePoseEvaluation("A", ready && !!pins.A && (compare === "A" || compare === "AB"));
  usePoseEvaluation("B", ready && !!pins.B && (compare === "B" || compare === "AB"));
  useStationKeyboard();
  return null;
}

const LAYERS: { key: keyof LayerToggles; label: string; view: MainView | "both" }[] = [
  { key: "footprints", label: "Footprints", view: "both" },
  { key: "hits", label: "Mirror hits", view: "top" },
  { key: "targetGrid", label: "Sample grid", view: "top" },
  { key: "volume", label: "Volume", view: "both" },
  { key: "fieldSlices", label: "Field slices", view: "3d" },
];

/** A 2 px indeterminate bar along the top edge while a newer result is on its way. */
function PendingBar() {
  const pending = useStationExplorerStore((s) => s.evals.current.pending);
  return (
    <div
      aria-hidden
      className={`pointer-events-none absolute inset-x-0 top-0 z-10 h-0.5 overflow-hidden transition-opacity duration-200 ${
        pending ? "opacity-100" : "opacity-0"
      }`}
    >
      <div className="h-full w-1/3 animate-progress-sweep bg-signal" />
    </div>
  );
}

function StaleNotice() {
  const ev = useStationExplorerStore((s) => s.evals.current);
  if (!ev.error || !ev.response) return null;
  return (
    <div
      role="status"
      className="absolute top-2 right-2 z-10 max-w-sm rounded-control border border-line bg-overlay px-2 py-1 text-[11px] text-fg-muted shadow-sm"
    >
      <span className="text-defect">Not updated:</span> {ev.error}. Showing the last evaluated pose.
    </div>
  );
}

/** Marks a pose evaluated exactly as a volume study sampled it, until a slider moves. */
function StudyPoseChip() {
  const o = useStationExplorerStore((s) => s.poseOverride);
  if (!o) return null;
  return (
    <span
      className="rounded-control border border-line bg-raised px-1.5 py-0.5 font-mono text-[10px] text-fg-muted"
      title={`Evaluated exactly as the volume study sampled it (${o.entryLabel}, pose ${o.poseId}), with the study's quadrature and radiosity. Moving a slider returns to the stratum pose.`}
    >
      study pose · {o.poseId}
    </span>
  );
}

/** Names what the views show when it is not the current design. */
function ShownSlot() {
  const compare = useStationExplorerStore((s) => s.compare);
  if (compare === "current") return null;
  return (
    <span className="rounded-control border border-line-strong px-1.5 py-0.5 text-[11px] text-fg">
      {compare === "AB" ? "Views show the current design; the panel compares A and B" : `Views show pin ${compare}`}
    </span>
  );
}

export function StationMain() {
  const status = useStationExplorerStore((s) => s.status);
  const view = useStationExplorerStore((s) => s.mainView);
  const setView = useStationExplorerStore((s) => s.setMainView);
  const layers = useStationExplorerStore((s) => s.layers);
  const toggleLayer = useStationExplorerStore((s) => s.toggleLayer);
  const view3d = useStationExplorerStore((s) => s.view3d);
  const setView3d = useStationExplorerStore((s) => s.setView3d);
  const ev = useStationExplorerStore((s) => s.evals.current);

  return (
    <div className="flex h-full flex-col overflow-hidden bg-ground">
      <EvaluationRuntime />
      <div className="flex shrink-0 flex-wrap items-center gap-2 border-b border-line bg-surface px-2.5 py-1.5">
        <SegmentedControl
          value={view}
          onValueChange={(v) => setView(v as MainView)}
          options={[
            { value: "top", label: "Top" },
            { value: "3d", label: "3D" },
          ]}
          aria-label="Main view"
        />
        <div className="flex flex-wrap items-center gap-1" role="group" aria-label="Layers">
          {LAYERS.filter((l) => l.view === "both" || l.view === view).map((l) => (
            <ToggleChip key={l.key} checked={layers[l.key]} onCheckedChange={() => toggleLayer(l.key)}>
              {l.label}
            </ToggleChip>
          ))}
        </div>
        {view === "3d" && (
          <SegmentedControl
            size="sm"
            value={view3d}
            onValueChange={(v) => setView3d(v as View3D)}
            options={[
              { value: "above", label: "Above" },
              { value: "below", label: "Under target" },
            ]}
            aria-label="3D camera: three-quarter view from above, or from under the target to see its map"
          />
        )}
        <ShownSlot />
        <StudyPoseChip />
        <span className="ml-auto font-mono text-[10px] text-fg-subtle" aria-live="off">
          {ev.latencyMs !== null && `${ev.latencyMs.toFixed(0)} ms`}
        </span>
      </div>
      <div className="relative min-h-0 flex-1">
        <PendingBar />
        <StaleNotice />
        {status === "offline" ? (
          <div className="mx-auto max-w-md p-6">
            <ServerDown />
          </div>
        ) : !ev.response ? (
          <div className="mx-auto w-full max-w-md p-6">
            {ev.error ? (
              <p className="text-xs text-defect">The first pose could not be evaluated: {ev.error}</p>
            ) : (
              <>
                <p className="mb-2 text-xs text-fg-muted">Evaluating the first pose…</p>
                <SkeletonRows rows={3} />
              </>
            )}
          </div>
        ) : view === "top" ? (
          <TopView />
        ) : (
          <StationScene3D />
        )}
      </div>
      <div className="shrink-0 border-t border-line bg-surface px-2.5 py-1.5">
        <CameraLegend />
      </div>
    </div>
  );
}
