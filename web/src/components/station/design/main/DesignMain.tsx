import { useEffect } from "react";
import { Button, SegmentedControl, SkeletonRows, ToggleChip } from "@vitavision/ui";
import { Presentation } from "lucide-react";
import {
  type DesignOverlays,
  type DesignViewPreset,
  useShownDoc,
  useShownPose,
  useShownRig,
  useStationDocStore,
} from "../../../../store/useStationDocStore";
import { focusPose } from "../model/sceneGeometry";
import { poseLabel, rigLabel } from "../model/labels";
import { DesignScene3D } from "./scene/DesignScene3D";

const OVERLAYS: { key: keyof DesignOverlays; label: string; hint: string }[] = [
  { key: "labels", label: "Labels", hint: "Name the parts of the station." },
  { key: "volume", label: "Working range", hint: "The rig's heights as a cylinder of the lateral limit." },
  { key: "frustums", label: "Fields of view", hint: "Each camera's pinhole field of view up to the target." },
  { key: "mirrorRays", label: "Mirror rays", hint: "Where each camera sees the table mirrored in the cover." },
  { key: "cutaway", label: "Cutaway", hint: "Cut the table and the head open to show the cameras." },
];

/** The Station workspace's main view in design mode: the station in 3-D, presentation first. */
export function DesignMain() {
  const loadSoftTable = useStationDocStore((s) => s.loadSoftTable);
  const softTable = useStationDocStore((s) => s.softTable);
  const preset = useStationDocStore((s) => s.viewPreset);
  const setPreset = useStationDocStore((s) => s.setViewPreset);
  const overlays = useStationDocStore((s) => s.overlays);
  const toggle = useStationDocStore((s) => s.toggleOverlay);
  const presentation = useStationDocStore((s) => s.presentation);
  const doc = useShownDoc();
  const rig = useShownRig();
  const pose = useShownPose();

  useEffect(() => {
    void loadSoftTable();
  }, [loadSoftTable]);

  const shownPose = pose?.station_se3_target ?? focusPose(rig);
  const label = pose ? poseLabel(pose) : `${Math.round(shownPose.translation[2] * 1000)} mm, level`;

  return (
    <div className="flex h-full flex-col overflow-hidden bg-ground">
      <div className="flex shrink-0 flex-wrap items-center gap-2 border-b border-line bg-surface px-2.5 py-1.5">
        <SegmentedControl
          value={preset}
          onValueChange={(v) => setPreset(v as DesignViewPreset)}
          options={[
            { value: "station", label: "Station" },
            { value: "under", label: "Under the target" },
            { value: "side", label: "Side" },
          ]}
          aria-label="Opening view"
        />
        <div className="flex flex-wrap items-center gap-1" role="group" aria-label="Overlays">
          {OVERLAYS.map((o) => (
            <ToggleChip key={o.key} checked={overlays[o.key]} onCheckedChange={() => toggle(o.key)} title={o.hint}>
              {o.label}
            </ToggleChip>
          ))}
        </div>
        <Button size="sm" variant="ghost" className="ml-auto" onClick={presentation}>
          <Presentation className="size-3.5" />
          Presentation
        </Button>
      </div>
      <div className="relative min-h-0 flex-1">
        {doc ? (
          <>
            <DesignScene3D
              doc={doc}
              rig={rig}
              pose={shownPose}
              preset={preset}
              overlays={overlays}
              poseLabel={label}
            />
            <div className="pointer-events-none absolute top-3 left-3 max-w-md rounded-control border border-black/10 bg-white/90 px-3 py-2 text-neutral-800 shadow-sm">
              <div className="text-sm font-semibold">{doc.station_name}</div>
              <div className="text-[11px] text-neutral-600">
                {rig ? rigLabel(rig) : "no rig"} · target {label} · {doc.wavelength_nm.toFixed(0)} nm
              </div>
            </div>
          </>
        ) : softTable.status === "error" ? (
          <p className="mx-auto max-w-md p-6 text-xs text-defect">The design could not be loaded: {softTable.error}</p>
        ) : (
          <div className="mx-auto w-full max-w-md p-6">
            <p className="mb-2 text-xs text-fg-muted">Loading the design…</p>
            <SkeletonRows rows={3} />
          </div>
        )}
      </div>
    </div>
  );
}
