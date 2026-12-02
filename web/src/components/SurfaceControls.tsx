import { useState } from "react";
import {
  Badge,
  Button,
  Field,
  Section,
  SegmentedControl,
  Slider,
  Tabs,
} from "@vitavision/ui";
import { Check, RotateCcw } from "lucide-react";
import { useCalibLightStore, type SurfacePolMode } from "../store/useCalibLightStore";
import { wavelengthToHex } from "../utils/math";
import { ChoiceGroup, type ChoiceOption } from "./ChoiceGroup";

type SurfaceSubTab = "goniometer" | "layers";

const WAVELENGTH_OPTIONS: ChoiceOption<string>[] = [
  { value: "405", label: "405", colorDot: wavelengthToHex(405) },
  { value: "450", label: "450", colorDot: wavelengthToHex(450) },
  { value: "525", label: "525", colorDot: wavelengthToHex(525) },
  { value: "630", label: "630", colorDot: wavelengthToHex(630) },
  { value: "850", label: "850", colorDot: wavelengthToHex(850) },
];

const POL_MODE_OPTIONS: ChoiceOption<SurfacePolMode>[] = [
  { value: "unpolarized", label: "Unpol" },
  { value: "parallel", label: "Parallel" },
  { value: "cross", label: "Cross-Pol" },
];

export function SurfaceControls() {
  const materialPresets = useCalibLightStore((s) => s.materialPresets);
  const surfaceMaterial = useCalibLightStore((s) => s.surfaceMaterial);
  const setSurfaceMaterial = useCalibLightStore((s) => s.setSurfaceMaterial);
  const surfaceParams = useCalibLightStore((s) => s.surfaceParams);
  const setSurfaceParams = useCalibLightStore((s) => s.setSurfaceParams);
  const applySurfaceMaterialToStudio = useCalibLightStore((s) => s.applySurfaceMaterialToStudio);
  const resetSurfaceFromStudio = useCalibLightStore((s) => s.resetSurfaceFromStudio);
  const scene = useCalibLightStore((s) => s.scene);

  const [subTab, setSubTab] = useState<SurfaceSubTab>("goniometer");

  if (!surfaceMaterial) return null;

  const activePresetId =
    materialPresets.find((p) => p.material.name === surfaceMaterial.name)?.id ?? "";

  const modelBadge =
    surfaceMaterial.surface_model.kind === "layered_dielectric"
      ? "3-Layer Stack"
      : surfaceMaterial.surface_model.kind === "conductor"
        ? "Conductor"
        : "Dielectric";

  const scaleCurve = (points: [number, number][], targetVal: number): [number, number][] => {
    const mid = points[Math.floor(points.length / 2)]?.[1] ?? 0.4;
    const ratio = mid > 1e-6 ? targetVal / mid : 1;
    return points.map(([wl, v]) => [wl, Math.min(0.99, Math.max(0.005, v * ratio))]);
  };

  const midWhite =
    surfaceMaterial.white_diffuse.value.points[
      Math.floor(surfaceMaterial.white_diffuse.value.points.length / 2)
    ]?.[1] ?? 0.46;
  const midBlack =
    surfaceMaterial.black_diffuse.value.points[
      Math.floor(surfaceMaterial.black_diffuse.value.points.length / 2)
    ]?.[1] ?? 0.05;
  const midF0 =
    surfaceMaterial.specular_f0.value.points[
      Math.floor(surfaceMaterial.specular_f0.value.points.length / 2)
    ]?.[1] ?? 0.04;

  const isDirtyVsStudio =
    scene !== null && JSON.stringify(scene.target.material) !== JSON.stringify(surfaceMaterial);

  return (
    <div className="flex h-full flex-col overflow-hidden">
      {/* Compact Fixed Material Preset Header */}
      <div className="flex shrink-0 flex-col gap-2 border-b border-line p-2.5">
        <div className="flex items-center justify-between gap-2">
          <span className="text-[11px] font-semibold tracking-wide text-fg-muted uppercase">
            Surface Lab
          </span>
          <div className="flex items-center gap-1">
            <Badge tone="info">{modelBadge}</Badge>
            <Badge
              tone={
                surfaceMaterial.white_diffuse.provenance === "measured"
                  ? "normal"
                  : surfaceMaterial.white_diffuse.provenance === "datasheet"
                    ? "neutral"
                    : "warning"
              }
            >
              {surfaceMaterial.white_diffuse.provenance}
            </Badge>
          </div>
        </div>
        <ChoiceGroup
          columns={3}
          ariaLabel="Surface material preset"
          value={activePresetId}
          onValueChange={(pid) => {
            const found = materialPresets.find((m) => m.id === pid);
            if (found) setSurfaceMaterial(structuredClone(found.material));
          }}
          options={materialPresets.map((m) => ({
            value: m.id,
            label: m.short_label,
            tooltip: `${m.label}: ${m.description}`,
          }))}
        />
      </div>

      {/* Sub-tabs */}
      <div className="shrink-0 border-b border-line px-2.5 py-1.5">
        <Tabs
          label="Surface lab controls"
          active={subTab}
          onSelect={setSubTab}
          items={[
            { id: "goniometer", label: "Test Bench" },
            { id: "layers", label: "Surface Layers" },
          ]}
        />
      </div>

      <div className="min-h-0 flex-1 overflow-y-auto p-2.5">
        {subTab === "goniometer" && (
          <div className="flex flex-col gap-2.5">
            <Section title="Test Light & Observer Geometry">
              <div className="flex flex-col gap-2">
                <Field label="Light Incidence θi (°)">
                  <Slider
                    value={surfaceParams.incidentDeg}
                    min={0}
                    max={80}
                    step={1}
                    readout={`${surfaceParams.incidentDeg.toFixed(0)}°`}
                    onValueChange={(v) => setSurfaceParams({ incidentDeg: v })}
                    aria-label="Test light incident angle"
                  />
                </Field>
                <Field label="Observer View θo (°)">
                  <Slider
                    value={surfaceParams.viewDeg}
                    min={-80}
                    max={80}
                    step={1}
                    readout={`${surfaceParams.viewDeg.toFixed(0)}°`}
                    onValueChange={(v) => setSurfaceParams({ viewDeg: v })}
                    aria-label="Observer view angle"
                  />
                </Field>
                <div className="grid grid-cols-3 gap-1">
                  <Button
                    size="sm"
                    variant="secondary"
                    onClick={() => setSurfaceParams({ viewDeg: 0 })}
                  >
                    Normal 0°
                  </Button>
                  <Button
                    size="sm"
                    variant="secondary"
                    onClick={() => setSurfaceParams({ viewDeg: -surfaceParams.incidentDeg })}
                  >
                    Specular {-surfaceParams.incidentDeg}°
                  </Button>
                  <Button
                    size="sm"
                    variant="secondary"
                    onClick={() => setSurfaceParams({ viewDeg: 30 })}
                  >
                    Off-axis 30°
                  </Button>
                </div>
              </div>
            </Section>

            <Field label="Test Source Wavelength (nm)">
              <ChoiceGroup
                columns={5}
                ariaLabel="Test light wavelength"
                value={String(surfaceParams.wavelengthNm)}
                onValueChange={(v) => setSurfaceParams({ wavelengthNm: Number(v) })}
                options={WAVELENGTH_OPTIONS}
              />
            </Field>

            <Field label="Polarization State">
              <ChoiceGroup
                columns={3}
                ariaLabel="Test polarization state"
                value={surfaceParams.polMode}
                onValueChange={(v) => setSurfaceParams({ polMode: v })}
                options={POL_MODE_OPTIONS}
              />
            </Field>

            <Field label="BRDF Plot Scale">
              <SegmentedControl
                size="sm"
                value={surfaceParams.logScale ? "log" : "linear"}
                onValueChange={(v) => {
                  if (!v) return;
                  setSurfaceParams({ logScale: v === "log" });
                }}
                options={[
                  { value: "linear", label: "Linear" },
                  { value: "log", label: "Logarithmic" },
                ]}
                aria-label="BRDF plot scale"
              />
            </Field>
          </div>
        )}

        {subTab === "layers" && (
          <div className="flex flex-col gap-2">
            {surfaceMaterial.surface_model.kind === "layered_dielectric" && (
              <Section title="Cover Glass / Anti-Glare Stack">
                <div className="flex flex-col gap-1.5">
                  <Field label="Cover IOR (n)">
                    <Slider
                      value={surfaceMaterial.surface_model.cover_ior.value}
                      min={1.3}
                      max={1.9}
                      step={0.01}
                      readout={surfaceMaterial.surface_model.cover_ior.value.toFixed(2)}
                      onValueChange={(v) =>
                        setSurfaceMaterial({
                          ...surfaceMaterial,
                          surface_model: {
                            ...(surfaceMaterial.surface_model as Extract<
                              typeof surfaceMaterial.surface_model,
                              { kind: "layered_dielectric" }
                            >),
                            cover_ior: {
                              ...(surfaceMaterial.surface_model as Extract<
                                typeof surfaceMaterial.surface_model,
                                { kind: "layered_dielectric" }
                              >).cover_ior,
                              value: v,
                            },
                          },
                        })
                      }
                      aria-label="Cover IOR"
                    />
                  </Field>
                  <Field label="Cover Thickness (mm)">
                    <Slider
                      value={surfaceMaterial.surface_model.cover_thickness_mm.value}
                      min={0}
                      max={2.0}
                      step={0.05}
                      readout={`${surfaceMaterial.surface_model.cover_thickness_mm.value.toFixed(2)} mm`}
                      onValueChange={(v) =>
                        setSurfaceMaterial({
                          ...surfaceMaterial,
                          surface_model: {
                            ...(surfaceMaterial.surface_model as Extract<
                              typeof surfaceMaterial.surface_model,
                              { kind: "layered_dielectric" }
                            >),
                            cover_thickness_mm: {
                              ...(surfaceMaterial.surface_model as Extract<
                                typeof surfaceMaterial.surface_model,
                                { kind: "layered_dielectric" }
                              >).cover_thickness_mm,
                              value: v,
                            },
                          },
                        })
                      }
                      aria-label="Cover thickness"
                    />
                  </Field>
                  <Field label="AR Coating Scale">
                    <Slider
                      value={surfaceMaterial.surface_model.ar_reflectance_scale.value}
                      min={0.05}
                      max={1.2}
                      step={0.05}
                      readout={`${(surfaceMaterial.surface_model.ar_reflectance_scale.value * 100).toFixed(0)}%`}
                      onValueChange={(v) =>
                        setSurfaceMaterial({
                          ...surfaceMaterial,
                          surface_model: {
                            ...(surfaceMaterial.surface_model as Extract<
                              typeof surfaceMaterial.surface_model,
                              { kind: "layered_dielectric" }
                            >),
                            ar_reflectance_scale: {
                              ...(surfaceMaterial.surface_model as Extract<
                                typeof surfaceMaterial.surface_model,
                                { kind: "layered_dielectric" }
                              >).ar_reflectance_scale,
                              value: v,
                            },
                          },
                        })
                      }
                      aria-label="AR reflectance scale"
                    />
                  </Field>
                  <Field label="Substrate Depolarization">
                    <Slider
                      value={surfaceMaterial.surface_model.substrate_depolarization.value}
                      min={0.1}
                      max={1.0}
                      step={0.02}
                      readout={`${(surfaceMaterial.surface_model.substrate_depolarization.value * 100).toFixed(0)}%`}
                      onValueChange={(v) =>
                        setSurfaceMaterial({
                          ...surfaceMaterial,
                          surface_model: {
                            ...(surfaceMaterial.surface_model as Extract<
                              typeof surfaceMaterial.surface_model,
                              { kind: "layered_dielectric" }
                            >),
                            substrate_depolarization: {
                              ...(surfaceMaterial.surface_model as Extract<
                                typeof surfaceMaterial.surface_model,
                                { kind: "layered_dielectric" }
                              >).substrate_depolarization,
                              value: v,
                            },
                          },
                        })
                      }
                      aria-label="Substrate depolarization"
                    />
                  </Field>
                </div>
              </Section>
            )}

            <Section title="Microfacet & Diffuse Pigment">
              <div className="flex flex-col gap-1.5">
                <Field label="Surface Roughness (GGX)">
                  <Slider
                    value={surfaceMaterial.ggx_roughness.value}
                    min={0.03}
                    max={0.75}
                    step={0.01}
                    readout={surfaceMaterial.ggx_roughness.value.toFixed(2)}
                    onValueChange={(v) =>
                      setSurfaceMaterial({
                        ...surfaceMaterial,
                        ggx_roughness: { ...surfaceMaterial.ggx_roughness, value: v },
                      })
                    }
                    aria-label="GGX roughness"
                  />
                </Field>
                <Field label="Specular Weight">
                  <Slider
                    value={surfaceMaterial.specular_scale.value}
                    min={0}
                    max={1.5}
                    step={0.05}
                    readout={surfaceMaterial.specular_scale.value.toFixed(2)}
                    onValueChange={(v) =>
                      setSurfaceMaterial({
                        ...surfaceMaterial,
                        specular_scale: { ...surfaceMaterial.specular_scale, value: v },
                      })
                    }
                    aria-label="Specular weight"
                  />
                </Field>
                {surfaceMaterial.surface_model.kind === "empirical_dielectric" && (
                  <Field label="Fresnel F0">
                    <Slider
                      value={midF0}
                      min={0.01}
                      max={0.15}
                      step={0.005}
                      readout={midF0.toFixed(3)}
                      onValueChange={(v) =>
                        setSurfaceMaterial({
                          ...surfaceMaterial,
                          specular_f0: {
                            ...surfaceMaterial.specular_f0,
                            value: {
                              points: scaleCurve(surfaceMaterial.specular_f0.value.points, v),
                            },
                          },
                        })
                      }
                      aria-label="Fresnel F0"
                    />
                  </Field>
                )}
                <Field label="White Diffuse ρ">
                  <Slider
                    value={midWhite}
                    min={0.05}
                    max={0.95}
                    step={0.01}
                    readout={midWhite.toFixed(2)}
                    onValueChange={(v) =>
                      setSurfaceMaterial({
                        ...surfaceMaterial,
                        white_diffuse: {
                          ...surfaceMaterial.white_diffuse,
                          value: {
                            points: scaleCurve(surfaceMaterial.white_diffuse.value.points, v),
                          },
                        },
                      })
                    }
                    aria-label="White diffuse reflectance"
                  />
                </Field>
                <Field label="Black Diffuse ρ">
                  <Slider
                    value={midBlack}
                    min={0.005}
                    max={0.35}
                    step={0.005}
                    readout={midBlack.toFixed(3)}
                    onValueChange={(v) =>
                      setSurfaceMaterial({
                        ...surfaceMaterial,
                        black_diffuse: {
                          ...surfaceMaterial.black_diffuse,
                          value: {
                            points: scaleCurve(surfaceMaterial.black_diffuse.value.points, v),
                          },
                        },
                      })
                    }
                    aria-label="Black diffuse reflectance"
                  />
                </Field>
              </div>
            </Section>
          </div>
        )}
      </div>

      {/* Explicit Apply to Studio Footer */}
      <div className="flex shrink-0 items-center gap-2 border-t border-line p-2.5">
        <Button
          size="sm"
          variant="secondary"
          onClick={resetSurfaceFromStudio}
          disabled={!scene}
          className="shrink-0"
        >
          <RotateCcw className="size-3.5" />
          Pull
        </Button>
        <Button
          size="sm"
          onClick={applySurfaceMaterialToStudio}
          disabled={!scene}
          className="flex-1"
        >
          <Check className="size-3.5" />
          {isDirtyVsStudio ? "Apply to Studio" : "Applied to Studio"}
        </Button>
      </div>
    </div>
  );
}
