import { useMemo } from "react";
import { useStationExplorerStore } from "../../../../store/useStationExplorerStore";
import type {
  CameraGeometry,
  ChannelGeometry,
  PatchQuad,
  PoseEvalResponse,
  StationDrawing,
} from "../../../../types/api";
import { finite } from "../../model/format";
import { targetCorners, toStation, type V2 } from "../../model/geometry";
import { volumeRadiusAt } from "../../model/request";

/** `on_fallback`: switched back ON by the geometric mask's minimum-ON fallback. */
export type CellState = "on" | "off" | "on_fallback";

export interface CellInfo {
  index: number;
  geom: ChannelGeometry;
  state: CellState;
  clearanceDeg: number | null;
}

export interface TopViewModel {
  resp: PoseEvalResponse;
  drawing: StationDrawing | null;
  cells: CellInfo[];
  /** Reflector patches with the ON state of the channel lighting them. */
  patches: { patch: PatchQuad; on: boolean }[];
  cameras: string[];
  /** The evaluated cameras (station frame), in KPI order. */
  pupils: CameraGeometry[];
  /** Specular footprint margin (deg) of the geometric view, when there is one. */
  marginDeg: number | null;
  /** The mask shown is one camera's own shot (per-camera policies). */
  maskCameraId: string | null;
  targetOutline: V2[];
  samplePoints: V2[];
  housingRadiusM: number;
  volumeRadiusM: number;
  /** Radius every layer must fit in (m). */
  extentM: number;
}

function outerRadius(g: ChannelGeometry): number {
  switch (g.kind) {
    case "table_cell":
      return g.extent.r_outer_m;
    case "rim_cell":
      return Math.max(g.base_radius_m, g.top_radius_m);
    case "led":
      return Math.hypot(g.position_m[0], g.position_m[1]);
  }
}

/** Everything the top view draws, derived from the current evaluation. */
export function useTopViewModel(): TopViewModel | null {
  // The views follow a pin while it alone is shown; "A vs B" compares in the panel, not here.
  const ev = useStationExplorerStore((s) => s.evals[s.compare === "A" || s.compare === "B" ? s.compare : "current"]);
  const drawings = useStationExplorerStore((s) => s.drawings);
  const selected = useStationExplorerStore((s) => s.selectedCameraId);
  const defaults = useStationExplorerStore((s) => s.defaults);
  const volume = useStationExplorerStore((s) => s.volume);
  const target = useStationExplorerStore((s) => s.defaults?.targets.find((t) => t.id === s.targetId));

  return useMemo(() => {
    const resp = ev.response;
    if (!resp || !defaults) return null;
    const drawing = (ev.drawingKey && drawings[ev.drawingKey]) || null;
    const geo = resp.mask.geometric ?? null;
    const camMask = selected ? resp.mask.camera_masks.find((m) => m.camera_id === selected) : undefined;
    const on = camMask?.on ?? resp.mask.on;
    const marginDeg = geo?.margin_deg ?? null;

    // A camera's own mask (per-camera policies) has no fallback record: mark it on the shared one.
    const fallback = camMask ? [] : (geo?.reenabled_by_fallback ?? []);
    const cells: CellInfo[] = (drawing?.channels ?? []).map((geom, index) => {
      const clearanceDeg = finite(geo?.min_angular_clearance_deg[index] ?? null);
      const isOn = on[index] ?? false;
      const state = !isOn ? "off" : fallback[index] ? "on_fallback" : "on";
      return { index, geom, clearanceDeg, state };
    });
    const channelOn = new Map(
      cells.map((c) => [`${c.geom.sector_idx}:${c.geom.ring_idx}`, c.state !== "off"] as const),
    );
    const patches = (drawing?.patches ?? []).map((patch) => ({
      patch,
      on: channelOn.get(`${patch.sector_idx}:0`) ?? channelOn.get(`${patch.sector_idx}:${patch.ring_idx}`) ?? false,
    }));

    const pose = resp.pose.station_se3_target;
    const w = target?.width_m ?? 0.2;
    const h = target?.height_m ?? 0.15;
    const targetOutline = targetCorners(pose, w, h).map(([x, y]) => [x, y] as V2);
    const samplePoints = resp.maps.sample_target_xy_m.map(([x, y]) => {
      const p = toStation(pose, [x, y, 0]);
      return [p[0], p[1]] as V2;
    });

    const cameras = resp.kpi.cameras?.map((c) => c.camera_id) ?? resp.maps.cameras.map((c) => c.camera_id);
    const byId = new Map((drawing?.cameras ?? []).map((c) => [c.camera_id, c]));
    const pupils = cameras.flatMap((id) => byId.get(id) ?? []);
    const generic = defaults.spec.generic_sensor ?? undefined;
    const housingRadiusM =
      generic && resp.sensor_id === generic.id
        ? generic.max_radius_m
        : Math.max(0.03, ...pupils.map((p) => Math.hypot(p.position_m[0], p.position_m[1]) + 0.01));
    const volumeRadiusM = volumeRadiusAt(volume, pose.translation[2]);
    const extentM = Math.max(
      housingRadiusM,
      volumeRadiusM,
      volume.radiusM,
      volume.radiusTopM,
      ...cells.map((c) => outerRadius(c.geom)),
      ...targetOutline.map(([x, y]) => Math.hypot(x, y)),
    );

    return {
      resp,
      drawing,
      cells,
      patches,
      cameras,
      pupils,
      marginDeg,
      maskCameraId: camMask ? camMask.camera_id : null,
      targetOutline,
      samplePoints,
      housingRadiusM,
      volumeRadiusM,
      extentM,
    };
  }, [ev, drawings, selected, defaults, volume, target]);
}
