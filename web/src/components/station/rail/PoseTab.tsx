import { Button, Callout, Section } from "@vitavision/ui";
import { Crosshair } from "lucide-react";
import { useStationExplorerStore } from "../../../store/useStationExplorerStore";
import { SliderField } from "../common/SliderField";
import { volumeRadiusAt } from "../model/request";
import { WorstPoseList } from "./WorstPoseList";

const deg = (v: number) => `${v.toFixed(0)}°`;
const mmFmt = (m: number) => `${(m * 1000).toFixed(0)} mm`;

export function PoseTab() {
  const pose = useStationExplorerStore((s) => s.pose);
  const volume = useStationExplorerStore((s) => s.volume);
  const setPose = useStationExplorerStore((s) => s.setPose);
  const resolved = useStationExplorerStore((s) => s.evals.current.response?.pose);
  const error = useStationExplorerStore((s) => s.evals.current.error);
  const t = resolved?.station_se3_target.translation;

  return (
    <div className="flex flex-col gap-3">
      <Section
        title="Target pose"
        actions={
          <Button
            size="sm"
            variant="ghost"
            onClick={() => setPose({ tiltDeg: 0, tiltAzimuthDeg: 0, lateralFraction: 0, lateralDirDeg: 0, yawDeg: 0 })}
          >
            <Crosshair className="size-3" />
            Level and centre
          </Button>
        }
      >
        <div className="flex flex-col gap-2">
          <p className="text-[11px] text-fg-muted">
            Arrow keys nudge the focused slider; Page Up and Page Down move ten steps.
          </p>
          <SliderField
            label="Height z"
            value={pose.zM}
            min={volume.zMinM}
            max={volume.zMaxM}
            step={0.0025}
            format={mmFmt}
            onChange={(zM) => setPose({ zM })}
          />
          <SliderField
            label="Tilt"
            value={pose.tiltDeg}
            min={0}
            max={volume.maxTiltDeg}
            step={0.5}
            format={(v) => `${v.toFixed(1)}°`}
            onChange={(tiltDeg) => setPose({ tiltDeg })}
          />
          <SliderField
            label="Tilt azimuth"
            value={pose.tiltAzimuthDeg}
            min={0}
            max={359}
            step={1}
            format={deg}
            disabled={pose.tiltDeg === 0}
            onChange={(tiltAzimuthDeg) => setPose({ tiltAzimuthDeg })}
          />
          <SliderField
            label="Lateral offset"
            value={pose.lateralFraction}
            min={0}
            max={1}
            step={0.01}
            format={(v) => `${(v * 100).toFixed(0)}%`}
            description={`Share of the free lateral travel at this height (volume radius ${mmFmt(volumeRadiusAt(volume, pose.zM))}).`}
            onChange={(lateralFraction) => setPose({ lateralFraction })}
          />
          <SliderField
            label="Offset direction"
            value={pose.lateralDirDeg}
            min={0}
            max={359}
            step={1}
            format={deg}
            disabled={pose.lateralFraction === 0}
            onChange={(lateralDirDeg) => setPose({ lateralDirDeg })}
          />
          <SliderField
            label="Yaw"
            value={pose.yawDeg}
            min={-180}
            max={180}
            step={1}
            format={deg}
            onChange={(yawDeg) => setPose({ yawDeg })}
          />
          {t && (
            <p className="font-mono text-[10px] text-fg-muted">
              centre {t.map((v) => (v * 1000).toFixed(0)).join(", ")} mm
              {resolved && !resolved.inside_volume && " · outside the volume"}
            </p>
          )}
          {error && (
            <Callout tone="warning" title="This pose was not evaluated">
              <span className="text-xs">{error}</span>
            </Callout>
          )}
        </div>
      </Section>
      <WorstPoseList />
    </div>
  );
}
