import { Field, SegmentedControl } from "@vitavision/ui";
import { Upload } from "lucide-react";
import { ChoiceGroup } from "../../ChoiceGroup";
import { useCalibLightStore } from "../../../store/useCalibLightStore";
import { useStationExplorerStore } from "../../../store/useStationExplorerStore";
import { useTarget } from "../hooks/useStationDerived";
import {
  familyVariants,
  nominalTarget,
  targetFamily,
  targetWavelengths,
  variantLabel,
  type TargetFamily,
} from "../model/targets";

export function TargetFields() {
  const defaults = useStationExplorerStore((s) => s.defaults)!;
  const setTargetId = useStationExplorerStore((s) => s.setTargetId);
  const sampleGrid = useStationExplorerStore((s) => s.sampleGrid);
  const setSampleGrid = useStationExplorerStore((s) => s.setSampleGrid);
  const expert = useCalibLightStore((s) => s.uiMode) === "expert";
  const target = useTarget();
  if (!target) return null;

  const family = targetFamily(target);
  const wl = target.wavelength_nm;
  const pick = (f: TargetFamily, w: number) => {
    const t = nominalTarget(defaults, f, w);
    if (t) setTargetId(t.id);
  };
  const variants = familyVariants(defaults, family, wl);
  const [gMin, gMax] = defaults.pose_eval.sample_grid_range;
  const grids = [9, 13, 17].filter((n) => n >= gMin && n <= gMax);

  return (
    <div className="flex flex-col gap-2">
      <div className="grid grid-cols-2 gap-2">
        <Field label="Panel">
          <SegmentedControl
            value={family}
            onValueChange={(v) => pick(v as TargetFamily, wl)}
            options={[
              { value: "eink", label: "E-Ink" },
              { value: "ringgrid", label: "RingGrid" },
            ]}
            aria-label="Target panel"
          />
        </Field>
        <Field label="Wavelength">
          <SegmentedControl
            value={String(wl)}
            onValueChange={(v) => pick(family, Number(v))}
            options={targetWavelengths(defaults).map((w) => ({ value: String(w), label: `${w} nm` }))}
            aria-label="Illumination wavelength"
          />
        </Field>
      </div>
      <p className="font-mono text-[10px] leading-snug text-fg-muted">
        {target.material.name} · {(target.width_m * 1000).toFixed(0)}×{(target.height_m * 1000).toFixed(0)} mm
      </p>
      {expert && variants.length > 1 && (
        <Field label="Surface variant (roughness σ · reflectance ρ)">
          <ChoiceGroup
            columns={2}
            ariaLabel="Target surface variant"
            value={target.id}
            onValueChange={setTargetId}
            options={variants.map((v) => ({
              value: v.target.id,
              label: variantLabel(v),
              note: v.nominal ? "nominal" : "",
              tooltip: v.target.material.name,
            }))}
          />
        </Field>
      )}
      {expert && (
        <Field label="Map grid">
          <ChoiceGroup
            columns={4}
            ariaLabel="Target sample grid"
            value={sampleGrid === null ? "study" : String(sampleGrid)}
            onValueChange={(v) => setSampleGrid(v === "study" ? null : Number(v))}
            options={[
              {
                value: "study",
                label: `${target.sample_grid[0]}×${target.sample_grid[1]}`,
                tooltip: "The study's grid: verdicts match the volume study exactly.",
              },
              ...grids.map((n) => ({
                value: String(n),
                label: `${n}×${n}`,
                tooltip: "Finer maps; the per-camera verdict may differ slightly from the study's.",
              })),
            ]}
          />
        </Field>
      )}
    </div>
  );
}

export function SensorFields() {
  const defaults = useStationExplorerStore((s) => s.defaults)!;
  const sensor = useStationExplorerStore((s) => s.sensor);
  const setSensor = useStationExplorerStore((s) => s.setSensor);
  const scene = useCalibLightStore((s) => s.scene);
  const g = defaults.spec.generic_sensor;
  const nGeneric = g
    ? g.pupil_ring_radii_m.reduce((n, r) => n + (r === 0 ? 1 : g.pupils_per_ring), 0)
    : 0;

  return (
    <div className="flex flex-col gap-2">
      <ChoiceGroup
        columns={2}
        ariaLabel="Sensor"
        value={sensor}
        onValueChange={setSensor}
        options={[
          {
            value: "generic",
            label: "Generic ring",
            note: `${nGeneric}c`,
            tooltip: "The study's parametric upward-looking sensor.",
            disabled: !g,
          },
          {
            value: "studio",
            label: scene ? scene.rig.name.slice(0, 16) : "Studio rig",
            note: scene ? `${scene.rig.cameras.length}c` : "",
            tooltip: "The Studio's current rig (including an imported calibration), moved to the station frame.",
            disabled: !scene,
          },
        ]}
      />
      {sensor === "generic" && g && (
        <p className="font-mono text-[10px] leading-snug text-fg-muted">
          rings {g.pupil_ring_radii_m.map((r) => (r * 1000).toFixed(0)).join(" / ")} mm × {g.pupils_per_ring} · head r
          {(g.max_radius_m * 1000).toFixed(0)} mm · aim z {(g.convergence_point_z_m * 1000).toFixed(0)} mm
        </p>
      )}
      <p className="flex items-start gap-1.5 text-[11px] leading-snug text-fg-muted">
        <Upload className="mt-0.5 size-3 shrink-0" aria-hidden />
        To use a calibrated rig, load it with Import Rig in the toolbar; it becomes the Studio rig.
      </p>
    </div>
  );
}
