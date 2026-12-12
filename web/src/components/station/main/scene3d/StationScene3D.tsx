import { useEffect, useMemo } from "react";
import { useThree } from "@react-three/fiber";
import { FrameAxes, SceneCanvas } from "@vitavision/three-react";
import { useStationExplorerStore } from "../../../../store/useStationExplorerStore";
import { StationVolumeSlices3D } from "../../../shared3d/StationVolumeSlices3D";
import { usePoseRequest } from "../../hooks/useStationDerived";
import { computeField, fieldKeyOf, fieldRequestOf } from "../../model/field";
import type { V3 } from "../../model/geometry";
import type { View3D, VolumeSpec } from "../../model/types";
import { mapField, mapMeta } from "../../model/maps";
import { cameraStyle } from "../../model/palette";
import { useTopViewModel } from "../topview/useTopViewModel";
import { MirrorRays3D, Pupils3D, Target3D, VolumeWireframe3D } from "./SceneParts";
import { Table3D } from "./Table3D";
import { useThemeColours } from "./useThemeColour";

const BASE_TOKENS = ["var(--cell-on)", "var(--cell-off)", "var(--line-strong)", "var(--fg-subtle)"];

/**
 * Keeps the all-ON field slices in step with the shown design (current or a pin shown alone),
 * sensor, target and volume while the layer is on. Debounced: volume edits arrive per frame.
 */
function useFieldSlices(enabled: boolean): void {
  const slot = useStationExplorerStore((s) => (s.compare === "A" || s.compare === "B" ? s.compare : "current"));
  const request = usePoseRequest(slot);
  const maxTilt = useStationExplorerStore((s) => s.volume.maxTiltDeg);
  const current = useStationExplorerStore((s) => s.field.key);
  const want = useMemo(
    () => (enabled && request ? fieldRequestOf(request, maxTilt) : null),
    [enabled, request, maxTilt],
  );
  const wantKey = want ? fieldKeyOf(want) : null;
  useEffect(() => {
    if (!want || wantKey === current) return;
    const t = window.setTimeout(() => void computeField(want), 250);
    return () => window.clearTimeout(t);
  }, [want, wantKey, current]);
}

/** Opening eye and orbit target of each 3D view (station frame, Z up). */
function viewPose(view: View3D, volume: VolumeSpec): { eye: V3; target: V3 } {
  const reach = Math.max(volume.radiusM, volume.radiusTopM, 0.12);
  const zMid = (volume.zMinM + volume.zMaxM) / 2;
  if (view === "below") {
    // Just above the table, looking up: the target's downward (reflective) face and its map,
    // far enough out that the whole target stays in view.
    return { eye: [reach * 1.6, -reach * 1.9, Math.max(0.012, volume.zMinM * 0.25)], target: [0, 0, zMid] };
  }
  // Three-quarter view from above and to the side: table, target and volume together.
  return { eye: [reach * 2.6, -reach * 3.2, volume.zMaxM + reach * 2.4], target: [0, 0, zMid * 0.6] };
}

/** Moves the camera when the view flips (the canvas takes its eye only when it opens). */
function ViewFlip({ eye }: { eye: V3 }) {
  const camera = useThree((s) => s.camera);
  const invalidate = useThree((s) => s.invalidate);
  const [x, y, z] = eye;
  useEffect(() => {
    camera.position.set(x, y, z);
    invalidate();
  }, [camera, invalidate, x, y, z]);
  return null;
}

function FieldStatus() {
  const field = useStationExplorerStore((s) => s.field);
  const on = useStationExplorerStore((s) => s.layers.fieldSlices);
  if (!on || field.status === "idle") return null;
  return (
    <div
      role="status"
      className="pointer-events-none absolute bottom-2 left-2 max-w-sm rounded-control border border-line bg-overlay px-2 py-1 text-[11px] text-fg-muted"
    >
      {field.status === "error" ? (
        <span className="text-defect">{field.error}</span>
      ) : field.status === "loading" ? (
        field.data ? "Updating the all-ON field…" : "Computing the all-ON field…"
      ) : (
        <>
          <span className="text-fg">Field slices: all-ON field</span> — every channel ON, independent of
          the mask and the pose.
        </>
      )}
    </div>
  );
}

/** The station in 3D (station frame, Z up): emitters, sensor, target with its map, volume, rays. */
export function StationScene3D() {
  const model = useTopViewModel();
  const layers = useStationExplorerStore((s) => s.layers);
  const volume = useStationExplorerStore((s) => s.volume);
  const selected = useStationExplorerStore((s) => s.selectedCameraId);
  const selectCamera = useStationExplorerStore((s) => s.selectCamera);
  const mapKind = useStationExplorerStore((s) => s.mapKind);
  const mapRender = useStationExplorerStore((s) => s.mapRender);
  const view3d = useStationExplorerStore((s) => s.view3d);
  const field = useStationExplorerStore((s) => s.field);
  const target = useStationExplorerStore((s) => s.defaults?.targets.find((t) => t.id === s.targetId));
  useFieldSlices(layers.fieldSlices);

  const camTokens = useMemo(
    () => (model?.pupils ?? []).map((p) => cameraStyle(model?.cameras.indexOf(p.camera_id) ?? 0).colour),
    [model],
  );
  const [cellOn = "#ddd", cellOff = "#333", edge = "#888", subtle = "#999"] = useThemeColours(BASE_TOKENS);
  const camColours = useThemeColours(camTokens);
  const mapData = useMemo(() => (model ? mapField(model.resp, mapKind, selected) : null), [model, mapKind, selected]);

  if (!model) return null;
  const pose = model.resp.pose.station_se3_target;
  const fps = model.resp.mask.geometric?.footprints ?? [];
  const selPupilIndex = model.pupils.findIndex((p) => p.camera_id === selected);
  const selPupil = model.pupils[selPupilIndex];
  // The opening view follows the volume and the view choice, not the pose.
  const { eye, target: orbitTarget } = viewPose(view3d, volume);

  return (
    <div className="relative h-full w-full">
      <SceneCanvas
        className="h-full w-full"
        up={[0, 0, 1]}
        eye={eye}
        target={orbitTarget}
        grid={0}
        label="Station in 3D"
        onPointerMissed={() => selectCamera(null)}
      >
        <ViewFlip eye={eye} />
        <FrameAxes size={0.05} />
        {model.drawing && (
          <Table3D
            channels={model.drawing.channels}
            cells={model.cells}
            patchQuads={model.drawing.patches}
            patchOn={model.patches.map((p) => p.on)}
            colours={{ on: cellOn, off: cellOff, edge }}
          />
        )}
        <Pupils3D
          cameras={model.pupils}
          colours={camColours}
          selected={selected}
          targetCentre={pose.translation}
          onSelect={selectCamera}
        />
        <Target3D
          pose={pose}
          width={target?.width_m ?? 0.2}
          height={target?.height_m ?? 0.15}
          field={mapData}
          colormap={mapMeta(mapKind).colormap}
          render={mapRender}
        />
        {layers.volume && <VolumeWireframe3D volume={volume} poseZ={pose.translation[2]} colour={subtle} />}
        {layers.footprints && selPupil && (
          <MirrorRays3D
            pupil={selPupil}
            footprints={fps.filter((f) => f.camera_id === selected)}
            colour={camColours[selPupilIndex] ?? subtle}
          />
        )}
        {layers.fieldSlices && field.data && (
          <StationVolumeSlices3D field={field.data} showXy showAxial clipToShape />
        )}
      </SceneCanvas>
      {layers.footprints && !selected && (
        <p className="pointer-events-none absolute top-2 left-2 rounded-control bg-surface/85 px-2 py-1 text-[11px] text-fg-muted">
          Select a camera to trace its mirror rays.
        </p>
      )}
      <FieldStatus />
    </div>
  );
}
