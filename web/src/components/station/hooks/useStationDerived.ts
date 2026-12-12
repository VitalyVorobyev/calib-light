import { useMemo } from "react";
import { useCalibLightStore } from "../../../store/useCalibLightStore";
import { useStationExplorerStore } from "../../../store/useStationExplorerStore";
import type {
  AnnularStationDesign,
  PoseEvalRequest,
  StudyCandidate,
  StudySensorSelection,
  StudyTargetVariant,
} from "../../../types/api";
import { findCandidate, resolveDesign } from "../model/design";
import { powerModelOf } from "../model/power";
import { buildPoseRequest, sensorSelection } from "../model/request";
import type { EvalSlot } from "../model/types";

export function useCandidate(): StudyCandidate | undefined {
  const defaults = useStationExplorerStore((s) => s.defaults);
  const id = useStationExplorerStore((s) => s.design.candidateId);
  return useMemo(() => (defaults ? findCandidate(defaults, id) : undefined), [defaults, id]);
}

export function useResolvedDesign(): AnnularStationDesign | null {
  const defaults = useStationExplorerStore((s) => s.defaults);
  const design = useStationExplorerStore((s) => s.design);
  return useMemo(() => (defaults ? resolveDesign(defaults, design) : null), [defaults, design]);
}

export function useTarget(): StudyTargetVariant | undefined {
  const defaults = useStationExplorerStore((s) => s.defaults);
  const id = useStationExplorerStore((s) => s.targetId);
  return useMemo(() => defaults?.targets.find((t) => t.id === id), [defaults, id]);
}

/** The sensor selection; `null` when the Studio rig is chosen but no Studio scene is loaded. */
export function useSensorSelection(): StudySensorSelection | null {
  const kind = useStationExplorerStore((s) => s.sensor);
  const scene = useCalibLightStore((s) => s.scene);
  // A Studio lighting edit yields a new (but equal) selection; the evaluator keys requests by
  // content, so it does not re-fetch.
  return useMemo(() => sensorSelection(kind, kind === "studio" ? scene : null), [kind, scene]);
}

/** The pose-evaluation request of an evaluation slot (`null` while it cannot be built). */
export function usePoseRequest(slot: EvalSlot): PoseEvalRequest | null {
  const defaults = useStationExplorerStore((s) => s.defaults);
  const designSpec = useStationExplorerStore((s) =>
    slot === "current" ? s.design : s.pins[slot]?.design,
  );
  const policySpec = useStationExplorerStore((s) =>
    slot === "current" ? s.policy : s.pins[slot]?.policy,
  );
  const volume = useStationExplorerStore((s) => s.volume);
  const pose = useStationExplorerStore((s) => s.pose);
  const sampleGrid = useStationExplorerStore((s) => s.sampleGrid);
  const override = useStationExplorerStore((s) => s.poseOverride);
  const powerOverride = useStationExplorerStore((s) => s.powerOverride);
  const isolatedCamera = useStationExplorerStore((s) => s.selectedCameraId !== null);
  const target = useTarget();
  const sensor = useSensorSelection();
  return useMemo(() => {
    if (!defaults || !designSpec || !policySpec || !target || !sensor) return null;
    return buildPoseRequest({
      defaults,
      design: designSpec,
      policy: policySpec,
      target,
      sensor,
      volume,
      pose,
      sampleGrid,
      power: powerModelOf(defaults, powerOverride),
      override,
      overridePolicy: slot === "current",
      isolatedCamera,
    });
  }, [defaults, designSpec, policySpec, target, sensor, volume, pose, sampleGrid, powerOverride, override, slot, isolatedCamera]);
}
