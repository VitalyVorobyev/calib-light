import type { ReactNode } from "react";
import { useShownDoc, useShownPose, useShownRig } from "../../../store/useStationDocStore";
import { pct, poseLabel, rigLabel } from "./model/labels";

interface StatusItem {
  label: string;
  value: ReactNode;
}

/** Status-bar items of the Station workspace in design mode. */
export function useDesignStatus(): { start: StatusItem[]; end: StatusItem[] } {
  const doc = useShownDoc();
  const rig = useShownRig();
  const pose = useShownPose();
  return {
    start: [
      { label: "Design", value: doc?.station_name },
      { label: "Rig", value: rig ? rigLabel(rig) : undefined },
      { label: "Pose", value: pose ? poseLabel(pose) : undefined },
    ],
    end: [
      { label: "White", value: pose ? pct(pose.white_well) : undefined },
      { label: "Contrast", value: pose ? pose.michelson.toFixed(2) : undefined },
      { label: "Electrical", value: doc ? `${doc.power.electrical_power_w.toFixed(0)} W` : undefined },
    ],
  };
}
