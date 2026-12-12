import { api } from "../../../api/client";
import { useStationExplorerStore } from "../../../store/useStationExplorerStore";
import type { PoseEvalRequest, SensorVolumeFieldRequest } from "../../../types/api";

/** Field grid of the 3D slices: coarse enough to stay interactive. */
const FIELD_SPEC = {
  voxel_dims: [6, 6, 4] as [number, number, number],
  axial_dims: [48, 32] as [number, number],
  xy_slice_dims: [28, 28] as [number, number],
  num_xy_slices: 3,
};

/**
 * The all-ON volume field request of an evaluated (design, sensor, target, volume): the explorer's
 * own sensor and working volume, the server's coarse quadrature. The field does not depend on the
 * pose or the mask, so moving the target never recomputes it.
 */
export function fieldRequestOf(req: PoseEvalRequest, maxTiltDeg: number): SensorVolumeFieldRequest {
  return {
    design: req.design,
    sensor: req.sensor,
    ...(req.volume ? { shape: req.volume } : {}),
    target: req.target,
    spec: { ...FIELD_SPEC, max_target_tilt_deg: maxTiltDeg },
  };
}

export function fieldKeyOf(req: SensorVolumeFieldRequest): string {
  return JSON.stringify(req);
}

/** Compute a volume field; a result for a request that is no longer wanted is dropped. */
export async function computeField(req: SensorVolumeFieldRequest): Promise<void> {
  const key = fieldKeyOf(req);
  const store = useStationExplorerStore.getState;
  store().patchField({ status: "loading", error: null, key });
  try {
    const data = await api.evalSensorVolumeField(req);
    if (store().field.key === key) store().patchField({ status: "ready", data });
  } catch (err) {
    if (store().field.key === key) {
      store().patchField({ status: "error", error: err instanceof Error ? err.message : String(err) });
    }
  }
}
