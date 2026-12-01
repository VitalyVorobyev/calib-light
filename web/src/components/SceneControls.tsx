import { useMemo, useState } from "react";
import {
  Badge,
  Button,
  Disclosure,
  Field,
  NumberInput,
  PoseInput,
  Section,
  SegmentedControl,
  Select,
  Slider,
  Switch,
  toast,
} from "@vitavision/ui";
import { api } from "../api/client";
import { useCalibLightStore } from "../store/useCalibLightStore";
import type {
  LayoutKind,
  MountFrame,
  PolarizationState,
  Provenance,
  TargetMaterial,
} from "../types/api";
import { XYZ_EULER_ROTATION_VIEW } from "../utils/math";

function ProvenanceBadge({ p }: { p: Provenance }) {
  const tone = p === "measured" ? "normal" : p === "datasheet" ? "neutral" : "warning";
  return <Badge tone={tone}>{p}</Badge>;
}

function makeMaterialPreset(kind: string): TargetMaterial {
  const mkCurve = (v: number) => ({ points: [[400, v], [525, v], [850, v]] as [number, number][] });
  if (kind === "ceramic") {
    return {
      name: "Ceramic Matte Target (Nominal Assumed)",
      white_diffuse: { value: mkCurve(0.85), provenance: "assumed" },
      black_diffuse: { value: mkCurve(0.035), provenance: "assumed" },
      specular_f0: { value: mkCurve(0.03), provenance: "assumed" },
      ggx_roughness: { value: 0.45, provenance: "assumed" },
      specular_scale: { value: 0.35, provenance: "assumed" },
      cross_pol_diffuse_factor: { value: 0.48, provenance: "assumed" },
      cross_pol_specular_factor: { value: 0.05, provenance: "assumed" },
      parallel_pol_specular_factor: { value: 0.95, provenance: "assumed" },
    };
  }
  if (kind === "glossy") {
    return {
      name: "Glossy Glass Display (Nominal Assumed)",
      white_diffuse: { value: mkCurve(0.46), provenance: "assumed" },
      black_diffuse: { value: mkCurve(0.05), provenance: "assumed" },
      specular_f0: { value: mkCurve(0.04), provenance: "assumed" },
      ggx_roughness: { value: 0.06, provenance: "assumed" },
      specular_scale: { value: 1.2, provenance: "assumed" },
      cross_pol_diffuse_factor: { value: 0.45, provenance: "assumed" },
      cross_pol_specular_factor: { value: 0.04, provenance: "assumed" },
      parallel_pol_specular_factor: { value: 0.95, provenance: "assumed" },
    };
  }
  if (kind === "paper") {
    return {
      name: "Matte Paper Print (Nominal Assumed)",
      white_diffuse: { value: mkCurve(0.78), provenance: "assumed" },
      black_diffuse: { value: mkCurve(0.045), provenance: "assumed" },
      specular_f0: { value: mkCurve(0.02), provenance: "assumed" },
      ggx_roughness: { value: 0.55, provenance: "assumed" },
      specular_scale: { value: 0.15, provenance: "assumed" },
      cross_pol_diffuse_factor: { value: 0.47, provenance: "assumed" },
      cross_pol_specular_factor: { value: 0.05, provenance: "assumed" },
      parallel_pol_specular_factor: { value: 0.95, provenance: "assumed" },
    };
  }
  return {
    name: "Reflective E Ink (Nominal Assumed)",
    white_diffuse: {
      value: { points: [[400, 0.36], [450, 0.42], [525, 0.46], [630, 0.48], [850, 0.52]] },
      provenance: "assumed",
      note: "Unmeasured E Ink white-state prior",
    },
    black_diffuse: {
      value: { points: [[400, 0.055], [450, 0.05], [525, 0.048], [630, 0.052], [850, 0.14]] },
      provenance: "assumed",
      note: "Unmeasured E Ink black-state prior",
    },
    specular_f0: { value: mkCurve(0.04), provenance: "assumed" },
    ggx_roughness: { value: 0.18, provenance: "assumed" },
    specular_scale: { value: 1.0, provenance: "assumed" },
    cross_pol_diffuse_factor: { value: 0.45, provenance: "assumed" },
    cross_pol_specular_factor: { value: 0.04, provenance: "assumed" },
    parallel_pol_specular_factor: { value: 0.95, provenance: "assumed" },
  };
}

export function SceneControls() {
  const scene = useCalibLightStore((s) => s.scene);
  const presets = useCalibLightStore((s) => s.presets);
  const activePresetId = useCalibLightStore((s) => s.activePresetId);
  const loadPreset = useCalibLightStore((s) => s.loadPreset);
  const updateScene = useCalibLightStore((s) => s.updateScene);
  const activeCameraId = useCalibLightStore((s) => s.activeCameraId);
  const setActiveCameraId = useCalibLightStore((s) => s.setActiveCameraId);
  const showSweepEnvelope = useCalibLightStore((s) => s.showSweepEnvelope);
  const setShowSweepEnvelope = useCalibLightStore((s) => s.setShowSweepEnvelope);

  const [genKind, setGenKind] = useState<LayoutKind>("four_quadrant");
  const [genCount, setGenCount] = useState(8);
  const [genRadiusMm, setGenRadiusMm] = useState(110);
  const [genZM, setGenZM] = useState(20);
  const [genPowerW, setGenPowerW] = useState(3.2);
  const [genWavelength, setGenWavelength] = useState(525);
  const [genFwhm, setGenFwhm] = useState(55);
  const [genPol, setGenPol] = useState<PolarizationState>("unpolarized");

  const groups = useMemo(() => {
    if (!scene) return [];
    const set = new Set<string>();
    for (const src of scene.lighting.sources) set.add(src.group_id);
    return Array.from(set);
  }, [scene]);

  if (!scene) return null;

  const activeCam =
    scene.rig.cameras.find((c) => c.id === activeCameraId) ?? scene.rig.cameras[0];

  const applyGeneratedLayout = async () => {
    try {
      const mount: MountFrame =
        genKind === "target_mounted_ring" ? { frame: "target" } : { frame: "rig" };
      const { sources } = await api.generateLayout({
        kind: genKind,
        count: genCount,
        radius_or_spacing_m: genRadiusMm / 1000,
        bar_length_m: 0.16,
        z_m: genZM / 1000,
        aim_point_m: scene.active_pose.translation,
        total_optical_power_w: genPowerW,
        wavelength_nm: genWavelength,
        fwhm_deg: genFwhm,
        mount,
        polarization: genPol,
      });
      updateScene(
        (prev) => ({
          ...prev,
          lighting: { ...prev.lighting, sources, group_scales: {} },
        }),
        true,
      );
      toast({ title: `Generated ${sources.length} sources`, tone: "success" });
    } catch (err) {
      toast({
        title: "Layout generation failed",
        description: err instanceof Error ? err.message : String(err),
        tone: "error",
      });
    }
  };

  const scaleMaterialCurve = (
    points: [number, number][],
    targetVal: number,
  ): [number, number][] => {
    const mid = points[Math.floor(points.length / 2)]?.[1] ?? 0.4;
    const ratio = mid > 1e-6 ? targetVal / mid : 1;
    return points.map(([wl, v]) => [wl, Math.min(0.99, Math.max(0.005, v * ratio))]);
  };

  const midWhite =
    scene.target.material.white_diffuse.value.points[
      Math.floor(scene.target.material.white_diffuse.value.points.length / 2)
    ]?.[1] ?? 0.46;
  const midBlack =
    scene.target.material.black_diffuse.value.points[
      Math.floor(scene.target.material.black_diffuse.value.points.length / 2)
    ]?.[1] ?? 0.05;

  const currentFilterChoice =
    scene.rig.cameras.find((c) => c.id === activeCam?.id)?.filter.kind === "bandpass"
      ? String(
          (
            activeCam?.filter as Extract<NonNullable<typeof activeCam>["filter"], { kind: "bandpass" }>
          ).center_nm,
        )
      : "none";

  const tiltXDeg =
    activeCam?.sensor_tilt.kind === "scheimpflug"
      ? (activeCam.sensor_tilt.tilt_x_rad * 180) / Math.PI
      : 0;
  const tiltYDeg =
    activeCam?.sensor_tilt.kind === "scheimpflug"
      ? (activeCam.sensor_tilt.tilt_y_rad * 180) / Math.PI
      : 0;

  return (
    <div className="flex flex-col gap-3 p-3">
      <Section title="Hardware Preset">
        <Select
          value={activePresetId}
          onValueChange={(id) => void loadPreset(id)}
          options={presets.map((p) => ({
            value: p.id,
            label: p.name,
            note: `${p.camera_count} cam`,
          }))}
          aria-label="Hardware preset"
        />
      </Section>

      <Section
        title="Target Pose (World)"
        actions={
          <Switch
            checked={showSweepEnvelope}
            onCheckedChange={setShowSweepEnvelope}
            label="Sweep box"
          />
        }
      >
        <PoseInput
          value={scene.active_pose}
          rotationView={XYZ_EULER_ROTATION_VIEW}
          translationUnit="mm"
          translationPrecision={1}
          rotationPrecision={1}
          onValueChange={(pose) =>
            updateScene(
              (prev) => ({
                ...prev,
                active_pose: {
                  rotation: [...pose.rotation],
                  translation: [...pose.translation],
                },
              }),
              true,
            )
          }
        />
      </Section>

      <Section title="Illumination">
        <div className="flex flex-col gap-2">
          {groups.map((gid) => {
            const scale = scene.lighting.group_scales[gid] ?? 1;
            return (
              <Field key={gid} label={`Group ${gid}`}>
                <Slider
                  value={scale}
                  min={0}
                  max={2}
                  step={0.05}
                  readout={`${(scale * 100).toFixed(0)}%`}
                  onValueChange={(v) =>
                    updateScene((prev) => ({
                      ...prev,
                      lighting: {
                        ...prev.lighting,
                        group_scales: { ...prev.lighting.group_scales, [gid]: v },
                      },
                    }))
                  }
                  onValueCommit={() =>
                    updateScene((prev) => prev, true)
                  }
                  aria-label={`Group ${gid} scale`}
                />
              </Field>
            );
          })}

          <Field
            label="Ambient (W/m²)"
            annotation={<ProvenanceBadge p={scene.lighting.ambient.irradiance_w_m2.provenance} />}
          >
            <Slider
              value={scene.lighting.ambient.irradiance_w_m2.value}
              min={0}
              max={20}
              step={0.25}
              readout={`${scene.lighting.ambient.irradiance_w_m2.value.toFixed(2)} W/m²`}
              onValueChange={(v) =>
                updateScene((prev) => ({
                  ...prev,
                  lighting: {
                    ...prev.lighting,
                    ambient: {
                      ...prev.lighting.ambient,
                      irradiance_w_m2: { ...prev.lighting.ambient.irradiance_w_m2, value: v },
                    },
                  },
                }))
              }
              onValueCommit={() => updateScene((prev) => prev, true)}
              aria-label="Ambient irradiance"
            />
          </Field>

          <Disclosure summary="Layout Generator" defaultOpen={false}>
            <div className="mt-2 flex flex-col gap-2">
              <SegmentedControl
                value={genKind}
                onValueChange={(v) => setGenKind(v as LayoutKind)}
                options={[
                  { value: "ring", label: "Ring" },
                  { value: "dual_bars", label: "Bars" },
                  { value: "four_quadrant", label: "4-Quad" },
                  { value: "target_mounted_ring", label: "Target" },
                ]}
                aria-label="Layout kind"
              />
              <div className="grid grid-cols-2 gap-2">
                <Field label="Count">
                  <NumberInput
                    value={genCount}
                    onValueChange={(v) => v !== null && setGenCount(Math.max(1, Math.round(v)))}
                    min={1}
                    max={32}
                  />
                </Field>
                <Field label="Radius (mm)">
                  <NumberInput
                    value={genRadiusMm}
                    onValueChange={(v) => v !== null && setGenRadiusMm(v)}
                    min={15}
                    max={500}
                  />
                </Field>
                <Field label="Z offset (mm)">
                  <NumberInput
                    value={genZM}
                    onValueChange={(v) => v !== null && setGenZM(v)}
                    min={-100}
                    max={500}
                  />
                </Field>
                <Field label="Total Power (W)">
                  <NumberInput
                    value={genPowerW}
                    onValueChange={(v) => v !== null && setGenPowerW(v)}
                    min={0.1}
                    max={100}
                    step={0.2}
                  />
                </Field>
                <Field label="Wavelength (nm)">
                  <Select
                    value={String(genWavelength)}
                    onValueChange={(v) => setGenWavelength(Number(v))}
                    options={[
                      { value: "405", label: "405 nm (UV-Violet)" },
                      { value: "450", label: "450 nm (Blue)" },
                      { value: "525", label: "525 nm (Green)" },
                      { value: "630", label: "630 nm (Red)" },
                      { value: "850", label: "850 nm (NIR)" },
                    ]}
                  />
                </Field>
                <Field label="FWHM (deg)">
                  <NumberInput
                    value={genFwhm}
                    onValueChange={(v) => v !== null && setGenFwhm(v)}
                    min={10}
                    max={150}
                  />
                </Field>
              </div>
              <Field label="Polarization">
                <Select
                  value={genPol}
                  onValueChange={(v) => setGenPol(v as PolarizationState)}
                  options={[
                    { value: "unpolarized", label: "Unpolarized" },
                    { value: "linear_vertical", label: "Linear Vertical" },
                    { value: "linear_horizontal", label: "Linear Horizontal" },
                  ]}
                />
              </Field>
              <Button size="sm" onClick={() => void applyGeneratedLayout()}>
                Apply Generated Layout
              </Button>
            </div>
          </Disclosure>

          <Disclosure summary="Individual LEDs" count={scene.lighting.sources.length}>
            <div className="mt-2 flex flex-col gap-2">
              {scene.lighting.sources.map((src, idx) => (
                <div key={src.id} className="rounded-control border border-line bg-ground/60 p-2 text-xs">
                  <div className="flex items-center justify-between gap-2">
                    <span className="font-mono text-fg">{src.id} ({src.group_id})</span>
                    <Switch
                      checked={src.enabled}
                      onCheckedChange={(checked) =>
                        updateScene((prev) => {
                          const sources = [...prev.lighting.sources];
                          const cur = sources[idx];
                          if (cur) sources[idx] = { ...cur, enabled: checked };
                          return { ...prev, lighting: { ...prev.lighting, sources } };
                        }, true)
                      }
                      label="On"
                    />
                  </div>
                  <div className="mt-1.5 grid grid-cols-2 gap-1.5">
                    <Field label="Power (W)">
                      <NumberInput
                        value={src.optical_power_w.value}
                        min={0}
                        max={25}
                        step={0.05}
                        onValueChange={(v) => {
                          if (v === null) return;
                          updateScene((prev) => {
                            const sources = [...prev.lighting.sources];
                            const cur = sources[idx];
                            if (cur) {
                              sources[idx] = {
                                ...cur,
                                optical_power_w: { ...cur.optical_power_w, value: v },
                              };
                            }
                            return { ...prev, lighting: { ...prev.lighting, sources } };
                          }, true);
                        }}
                      />
                    </Field>
                    <Field label="λ (nm)">
                      <NumberInput
                        value={src.wavelength_nm}
                        min={365}
                        max={940}
                        step={5}
                        onValueChange={(v) => {
                          if (v === null) return;
                          updateScene((prev) => {
                            const sources = [...prev.lighting.sources];
                            const cur = sources[idx];
                            if (cur) sources[idx] = { ...cur, wavelength_nm: v };
                            return { ...prev, lighting: { ...prev.lighting, sources } };
                          }, true);
                        }}
                      />
                    </Field>
                  </div>
                </div>
              ))}
            </div>
          </Disclosure>
        </div>
      </Section>

      <Section
        title="Target & Material"
        actions={<ProvenanceBadge p={scene.target.material.white_diffuse.provenance} />}
      >
        <div className="flex flex-col gap-2">
          <Field label="Material Preset">
            <Select
              value=""
              placeholder={scene.target.material.name}
              onValueChange={(k) => {
                if (!k) return;
                updateScene(
                  (prev) => ({
                    ...prev,
                    target: { ...prev.target, material: makeMaterialPreset(k) },
                  }),
                  true,
                );
              }}
              options={[
                { value: "eink", label: "Reflective E Ink" },
                { value: "ceramic", label: "Ceramic Matte" },
                { value: "glossy", label: "Glossy Glass Display" },
                { value: "paper", label: "Matte Paper" },
              ]}
            />
          </Field>
          <Field label="White Diffuse">
            <Slider
              value={midWhite}
              min={0.15}
              max={0.95}
              step={0.01}
              readout={midWhite.toFixed(2)}
              onValueChange={(v) =>
                updateScene((prev) => ({
                  ...prev,
                  target: {
                    ...prev.target,
                    material: {
                      ...prev.target.material,
                      white_diffuse: {
                        ...prev.target.material.white_diffuse,
                        value: {
                          points: scaleMaterialCurve(
                            prev.target.material.white_diffuse.value.points,
                            v,
                          ),
                        },
                      },
                    },
                  },
                }))
              }
              onValueCommit={() => updateScene((prev) => prev, true)}
              aria-label="White diffuse reflectance"
            />
          </Field>
          <Field label="Black Diffuse">
            <Slider
              value={midBlack}
              min={0.01}
              max={0.35}
              step={0.005}
              readout={midBlack.toFixed(3)}
              onValueChange={(v) =>
                updateScene((prev) => ({
                  ...prev,
                  target: {
                    ...prev.target,
                    material: {
                      ...prev.target.material,
                      black_diffuse: {
                        ...prev.target.material.black_diffuse,
                        value: {
                          points: scaleMaterialCurve(
                            prev.target.material.black_diffuse.value.points,
                            v,
                          ),
                        },
                      },
                    },
                  },
                }))
              }
              onValueCommit={() => updateScene((prev) => prev, true)}
              aria-label="Black diffuse reflectance"
            />
          </Field>
          <Field label="GGX Roughness">
            <Slider
              value={scene.target.material.ggx_roughness.value}
              min={0.03}
              max={0.8}
              step={0.01}
              readout={scene.target.material.ggx_roughness.value.toFixed(2)}
              onValueChange={(v) =>
                updateScene((prev) => ({
                  ...prev,
                  target: {
                    ...prev.target,
                    material: {
                      ...prev.target.material,
                      ggx_roughness: { ...prev.target.material.ggx_roughness, value: v },
                    },
                  },
                }))
              }
              onValueCommit={() => updateScene((prev) => prev, true)}
              aria-label="GGX roughness"
            />
          </Field>
        </div>
      </Section>

      {activeCam && (
        <Section
          title="Active Camera"
          actions={<ProvenanceBadge p={activeCam.qe.provenance} />}
        >
          <div className="flex flex-col gap-2">
            {scene.rig.cameras.length > 1 && (
              <Select
                value={activeCam.id}
                onValueChange={setActiveCameraId}
                options={scene.rig.cameras.map((c) => ({
                  value: c.id,
                  label: c.name,
                }))}
              />
            )}
            <Field label="Exposure (ms)">
              <Slider
                value={activeCam.exposure_ms}
                min={0.1}
                max={20}
                step={0.1}
                readout={`${activeCam.exposure_ms.toFixed(1)} ms`}
                onValueChange={(v) =>
                  updateScene((prev) => ({
                    ...prev,
                    rig: {
                      ...prev.rig,
                      cameras: prev.rig.cameras.map((c) =>
                        c.id === activeCam.id ? { ...c, exposure_ms: v } : c,
                      ),
                    },
                  }))
                }
                onValueCommit={() => updateScene((prev) => prev, true)}
                aria-label="Camera exposure"
              />
            </Field>
            <div className="grid grid-cols-2 gap-2">
              <Field label="Polarizer">
                <Select
                  value={activeCam.polarizer}
                  onValueChange={(v) =>
                    updateScene(
                      (prev) => ({
                        ...prev,
                        rig: {
                          ...prev.rig,
                          cameras: prev.rig.cameras.map((c) =>
                            c.id === activeCam.id
                              ? { ...c, polarizer: v as PolarizationState }
                              : c,
                          ),
                        },
                      }),
                      true,
                    )
                  }
                  options={[
                    { value: "unpolarized", label: "None" },
                    { value: "linear_vertical", label: "Vertical" },
                    { value: "linear_horizontal", label: "Horizontal" },
                  ]}
                />
              </Field>
              <Field label="Bandpass Filter">
                <Select
                  value={currentFilterChoice}
                  onValueChange={(v) =>
                    updateScene(
                      (prev) => ({
                        ...prev,
                        rig: {
                          ...prev.rig,
                          cameras: prev.rig.cameras.map((c) =>
                            c.id === activeCam.id
                              ? {
                                  ...c,
                                  filter:
                                    v === "none"
                                      ? { kind: "none" }
                                      : {
                                          kind: "bandpass",
                                          center_nm: Number(v),
                                          fwhm_nm: 20,
                                          peak_transmission: 0.9,
                                          out_of_band_od: 3,
                                        },
                                }
                              : c,
                          ),
                        },
                      }),
                      true,
                    )
                  }
                  options={[
                    { value: "none", label: "None" },
                    { value: "405", label: "405 nm BP" },
                    { value: "525", label: "525 nm BP" },
                    { value: "630", label: "630 nm BP" },
                  ]}
                />
              </Field>
            </div>
            <Disclosure summary="Scheimpflug Tilt (deg)">
              <div className="mt-2 grid grid-cols-2 gap-2">
                <Field label="τx (deg)">
                  <NumberInput
                    value={Number(tiltXDeg.toFixed(2))}
                    step={0.5}
                    min={-30}
                    max={30}
                    onValueChange={(v) => {
                      if (v === null) return;
                      updateScene(
                        (prev) => ({
                          ...prev,
                          rig: {
                            ...prev.rig,
                            cameras: prev.rig.cameras.map((c) =>
                              c.id === activeCam.id
                                ? {
                                    ...c,
                                    sensor_tilt: {
                                      kind: "scheimpflug",
                                      tilt_x_rad: (v * Math.PI) / 180,
                                      tilt_y_rad: (tiltYDeg * Math.PI) / 180,
                                    },
                                  }
                                : c,
                            ),
                          },
                        }),
                        true,
                      );
                    }}
                  />
                </Field>
                <Field label="τy (deg)">
                  <NumberInput
                    value={Number(tiltYDeg.toFixed(2))}
                    step={0.5}
                    min={-30}
                    max={30}
                    onValueChange={(v) => {
                      if (v === null) return;
                      updateScene(
                        (prev) => ({
                          ...prev,
                          rig: {
                            ...prev.rig,
                            cameras: prev.rig.cameras.map((c) =>
                              c.id === activeCam.id
                                ? {
                                    ...c,
                                    sensor_tilt: {
                                      kind: "scheimpflug",
                                      tilt_x_rad: (tiltXDeg * Math.PI) / 180,
                                      tilt_y_rad: (v * Math.PI) / 180,
                                    },
                                  }
                                : c,
                            ),
                          },
                        }),
                        true,
                      );
                    }}
                  />
                </Field>
              </div>
            </Disclosure>
          </div>
        </Section>
      )}
    </div>
  );
}
