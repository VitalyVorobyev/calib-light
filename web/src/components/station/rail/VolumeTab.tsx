import { Field, SegmentedControl, Section } from "@vitavision/ui";
import { ChoiceGroup } from "../../ChoiceGroup";
import { useCalibLightStore } from "../../../store/useCalibLightStore";
import { useStationExplorerStore } from "../../../store/useStationExplorerStore";
import { SliderField } from "../common/SliderField";
import { PowerFields } from "./PowerFields";
import { samplerFor, samplerSize } from "../model/request";
import type { SamplerDensity, VolumeShapeKind } from "../model/types";

const mmFmt = (m: number) => `${(m * 1000).toFixed(0)} mm`;
const DENSITIES: { value: SamplerDensity; label: string; tooltip: string }[] = [
  { value: "quick", label: "Quick", tooltip: "3 heights × 3 tilts, one azimuth: a first look in seconds." },
  { value: "standard", label: "Standard", tooltip: "The study's sampler, spanned over this volume." },
  { value: "dense", label: "Dense", tooltip: "Two more heights and tilts, four offset directions." },
];

export function VolumeTab() {
  const defaults = useStationExplorerStore((s) => s.defaults)!;
  const volume = useStationExplorerStore((s) => s.volume);
  const setVolume = useStationExplorerStore((s) => s.setVolume);
  const expert = useCalibLightStore((s) => s.uiMode) === "expert";
  const frustum = volume.shape === "frustum";

  return (
    <div className="flex flex-col gap-3">
      <Section title="Working volume" hint="Where the cobot holds the target centre (station frame).">
        <div className="flex flex-col gap-2">
          <Field label="Shape">
            <SegmentedControl
              value={volume.shape}
              onValueChange={(v) => setVolume({ shape: v as VolumeShapeKind })}
              options={[
                { value: "cylinder", label: "Cylinder" },
                { value: "frustum", label: "Frustum" },
              ]}
              aria-label="Volume shape"
            />
          </Field>
          <SliderField
            label={frustum ? "Bottom radius" : "Radius"}
            value={volume.radiusM}
            min={0.03}
            max={0.35}
            step={0.005}
            format={mmFmt}
            onChange={(radiusM) => setVolume(frustum ? { radiusM } : { radiusM, radiusTopM: radiusM })}
          />
          {frustum && (
            <SliderField
              label="Top radius"
              value={volume.radiusTopM}
              min={0.03}
              max={0.35}
              step={0.005}
              format={mmFmt}
              onChange={(radiusTopM) => setVolume({ radiusTopM })}
            />
          )}
          <SliderField
            label="Lowest height"
            value={volume.zMinM}
            min={0.02}
            max={volume.zMaxM - 0.02}
            step={0.005}
            format={mmFmt}
            onChange={(zMinM) => setVolume({ zMinM })}
          />
          <SliderField
            label="Highest height"
            value={volume.zMaxM}
            min={volume.zMinM + 0.02}
            max={0.5}
            step={0.005}
            format={mmFmt}
            onChange={(zMaxM) => setVolume({ zMaxM })}
          />
          <SliderField
            label="Maximum tilt"
            value={volume.maxTiltDeg}
            min={0}
            max={35}
            step={1}
            format={(v) => `${v.toFixed(0)}°`}
            onChange={(maxTiltDeg) => setVolume({ maxTiltDeg })}
          />
        </div>
      </Section>
      {expert && (
        <Section title="Pose sampler" hint="Used by the volume study and the table search.">
          <ChoiceGroup<SamplerDensity>
            columns={3}
            ariaLabel="Sampler density"
            value={volume.density}
            onValueChange={(density) => setVolume({ density })}
            options={DENSITIES.map((d) => ({
              ...d,
              note: `≤${samplerSize(samplerFor(defaults, { ...volume, density: d.value }))}`,
            }))}
          />
        </Section>
      )}
      {expert && (
        <Section title="Power model" hint="Sent with every evaluation, study and search.">
          <PowerFields />
        </Section>
      )}
    </div>
  );
}
