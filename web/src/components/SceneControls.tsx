import { useEffect, useMemo, useState } from "react";
import {
  Badge,
  Button,
  Callout,
  Disclosure,
  Field,
  NumberInput,
  PoseInput,
  Section,
  SegmentedControl,
  Slider,
  Switch,
  Tabs,
  toast,
} from "@vitavision/ui";
import { ArrowRight, Sparkles, Wand2 } from "lucide-react";
import { api } from "../api/client";
import { useCalibLightStore, type UiMode } from "../store/useCalibLightStore";
import type {
  CameraSpec,
  LayoutKind,
  MountFrame,
  PolarizationState,
  Provenance,
  SceneConfig,
} from "../types/api";
import { wavelengthToHex, XYZ_EULER_ROTATION_VIEW } from "../utils/math";
import { ChoiceGroup, type ChoiceOption } from "./ChoiceGroup";

type StudioSubTab = "scene" | "light" | "camera";

const WAVELENGTH_OPTIONS: ChoiceOption<string>[] = [
  { value: "405", label: "405", colorDot: wavelengthToHex(405), tooltip: "405 nm UV-Violet" },
  { value: "450", label: "450", colorDot: wavelengthToHex(450), tooltip: "450 nm Blue" },
  { value: "525", label: "525", colorDot: wavelengthToHex(525), tooltip: "525 nm Green" },
  { value: "630", label: "630", colorDot: wavelengthToHex(630), tooltip: "630 nm Red" },
  { value: "850", label: "850", colorDot: wavelengthToHex(850), tooltip: "850 nm Near-IR" },
];

const POL_OPTIONS: ChoiceOption<PolarizationState>[] = [
  { value: "unpolarized", label: "Off" },
  { value: "linear_vertical", label: "Linear V" },
  { value: "linear_horizontal", label: "Linear H" },
];

const LAYOUT_OPTIONS: ChoiceOption<LayoutKind>[] = [
  { value: "ring", label: "Ring" },
  { value: "dual_bars", label: "Bars" },
  { value: "four_quadrant", label: "4-Quad" },
  { value: "target_mounted_ring", label: "Target" },
];

const BANDPASS_OPTIONS: ChoiceOption<string>[] = [
  { value: "none", label: "Off" },
  { value: "405", label: "405" },
  { value: "525", label: "525" },
  { value: "630", label: "630" },
  { value: "850", label: "850" },
];

function ProvenanceBadge({ p }: { p: Provenance }) {
  const tone = p === "measured" ? "normal" : p === "datasheet" ? "neutral" : "warning";
  return <Badge tone={tone}>{p}</Badge>;
}

function shortPresetLabel(id: string, fallback: string): string {
  if (id === "upward_eink_mono") return "Mono E Ink";
  if (id === "stereo_highres_cmount") return "Stereo 50mm";
  if (id === "tricam_compact_rig") return "Tri-Cam 405";
  if (id === "scheimpflug_hex_rig") return "6-Cam Tilt";
  return fallback.slice(0, 14);
}

function inferLayoutKind(scene: SceneConfig): LayoutKind {
  const first = scene.lighting.sources[0];
  if (!first) return "ring";
  if (first.mount.frame === "target") return "target_mounted_ring";
  const groups = new Set(scene.lighting.sources.map((s) => s.group_id));
  if (groups.size >= 4) return "four_quadrant";
  if (groups.size === 2) return "dual_bars";
  return "ring";
}

function evalFilterTransmission(cam: CameraSpec, wl: number): number {
  if (cam.filter.kind === "none") return 1.0;
  if (cam.filter.kind === "bandpass") {
    const sigma = Math.max(cam.filter.fwhm_nm, 1) / (2 * Math.sqrt(2 * Math.LN2));
    const d = (wl - cam.filter.center_nm) / sigma;
    const pass = cam.filter.peak_transmission * Math.exp(-0.5 * d * d);
    const oob = Math.pow(10, -cam.filter.out_of_band_od);
    return Math.min(1, Math.max(pass, oob));
  }
  return 1.0;
}

export function SceneControls() {
  const scene = useCalibLightStore((s) => s.scene);
  const presets = useCalibLightStore((s) => s.presets);
  const materialPresets = useCalibLightStore((s) => s.materialPresets);
  const activePresetId = useCalibLightStore((s) => s.activePresetId);
  const loadPreset = useCalibLightStore((s) => s.loadPreset);
  const updateScene = useCalibLightStore((s) => s.updateScene);
  const activeCameraId = useCalibLightStore((s) => s.activeCameraId);
  const setActiveCameraId = useCalibLightStore((s) => s.setActiveCameraId);
  const uiMode = useCalibLightStore((s) => s.uiMode);
  const setUiMode = useCalibLightStore((s) => s.setUiMode);
  const showSweepEnvelope = useCalibLightStore((s) => s.showSweepEnvelope);
  const setShowSweepEnvelope = useCalibLightStore((s) => s.setShowSweepEnvelope);
  const setWorkspaceTab = useCalibLightStore((s) => s.setWorkspaceTab);
  const setSurfaceMaterial = useCalibLightStore((s) => s.setSurfaceMaterial);
  const optimizeGroups = useCalibLightStore((s) => s.optimizeGroups);
  const loadingOptimize = useCalibLightStore((s) => s.loadingOptimize);
  const autoExposeActiveCamera = useCalibLightStore((s) => s.autoExposeActiveCamera);
  const loadingAutoExpose = useCalibLightStore((s) => s.loadingAutoExpose);
  const renderOptions = useCalibLightStore((s) => s.renderOptions);
  const setRenderOptions = useCalibLightStore((s) => s.setRenderOptions);

  const [subTab, setSubTab] = useState<StudioSubTab>("scene");
  const [genKind, setGenKind] = useState<LayoutKind>("four_quadrant");
  const [genCount, setGenCount] = useState(8);
  const [genRadiusMm, setGenRadiusMm] = useState(110);
  const [genZMm, setGenZMm] = useState(20);
  const [genFwhm, setGenFwhm] = useState(55);

  // Sync generator defaults whenever a preset is loaded so 405 nm / count / geometry never go stale.
  useEffect(() => {
    if (!scene) return;
    setGenKind(inferLayoutKind(scene));
    setGenCount(Math.max(1, scene.lighting.sources.length));
    const s0 = scene.lighting.sources[0];
    if (s0) {
      const rMm = Math.round(Math.hypot(s0.position_m[0], s0.position_m[1]) * 1000);
      setGenRadiusMm(Math.max(20, rMm || 100));
      setGenZMm(Math.round(s0.position_m[2] * 1000));
      if (s0.beam.kind === "cosine_power") {
        setGenFwhm(Math.round(s0.beam.fwhm_deg));
      }
    }
  }, [activePresetId]); // eslint-disable-line react-hooks/exhaustive-deps

  const groups = useMemo(() => {
    if (!scene) return [];
    const set = new Set<string>();
    for (const src of scene.lighting.sources) set.add(src.group_id);
    return Array.from(set);
  }, [scene]);

  if (!scene) return null;

  const activeCam =
    scene.rig.cameras.find((c) => c.id === activeCameraId) ?? scene.rig.cameras[0];

  const totalEffectivePowerW = scene.lighting.sources.reduce(
    (acc, src) =>
      src.enabled
        ? acc + src.optical_power_w.value * (scene.lighting.group_scales[src.group_id] ?? 1)
        : acc,
    0,
  );
  const dominantWavelength = Math.round(scene.lighting.sources[0]?.wavelength_nm ?? 525);
  const wavelengthChoice = ["405", "450", "525", "630", "850"].includes(String(dominantWavelength))
    ? String(dominantWavelength)
    : "";
  const dominantPol: PolarizationState | "" =
    scene.lighting.sources.length > 0 &&
    scene.lighting.sources.every((s) => s.polarization === scene.lighting.sources[0]?.polarization)
      ? (scene.lighting.sources[0]?.polarization ?? "unpolarized")
      : "";
  const currentLayoutKind = inferLayoutKind(scene);

  const applyGeneratedLayout = async (kindOverride?: LayoutKind) => {
    const kind = kindOverride ?? genKind;
    setGenKind(kind);
    try {
      const mount: MountFrame =
        kind === "target_mounted_ring" ? { frame: "target" } : { frame: "rig" };
      const { sources } = await api.generateLayout({
        kind,
        count: genCount,
        radius_or_spacing_m: genRadiusMm / 1000,
        bar_length_m: 0.16,
        z_m: genZMm / 1000,
        aim_point_m: scene.active_pose.translation,
        total_optical_power_w: Math.max(0.2, totalEffectivePowerW || 3.2),
        wavelength_nm: dominantWavelength,
        fwhm_deg: genFwhm,
        mount,
        polarization: (dominantPol || "unpolarized") as PolarizationState,
      });
      updateScene(
        (prev) => ({
          ...prev,
          lighting: { ...prev.lighting, sources, group_scales: {} },
        }),
        true,
      );
      toast({ title: `Applied ${kind.replace(/_/g, " ")} (${sources.length} LEDs)`, tone: "success" });
    } catch (err) {
      toast({
        title: "Layout generation failed",
        description: err instanceof Error ? err.message : String(err),
        tone: "error",
      });
    }
  };

  const setTotalPower = (nextTotalW: number) => {
    const curRaw = scene.lighting.sources.reduce(
      (acc, src) =>
        src.enabled
          ? acc + src.optical_power_w.value * (scene.lighting.group_scales[src.group_id] ?? 1)
          : acc,
      0,
    );
    updateScene((prev) => {
      const enabledCount = prev.lighting.sources.filter((s) => s.enabled).length || 1;
      const ratio = curRaw > 1e-6 ? nextTotalW / curRaw : 1;
      const sources = prev.lighting.sources.map((src) => ({
        ...src,
        optical_power_w: {
          ...src.optical_power_w,
          value:
            curRaw > 1e-6
              ? Math.max(0.01, src.optical_power_w.value * ratio)
              : nextTotalW / enabledCount,
        },
      }));
      return { ...prev, lighting: { ...prev.lighting, sources } };
    }, false);
  };

  const setAllWavelength = (wl: number) => {
    updateScene(
      (prev) => ({
        ...prev,
        lighting: {
          ...prev.lighting,
          sources: prev.lighting.sources.map((s) => ({ ...s, wavelength_nm: wl })),
        },
      }),
      true,
    );
  };

  const setAllPolarization = (pol: PolarizationState) => {
    updateScene(
      (prev) => ({
        ...prev,
        lighting: {
          ...prev.lighting,
          sources: prev.lighting.sources.map((s) => ({ ...s, polarization: pol })),
        },
      }),
      true,
    );
  };

  const activeMaterialPresetId =
    materialPresets.find((p) => p.material.name === scene.target.material.name)?.id ?? "";

  const currentFilterChoice =
    activeCam?.filter.kind === "bandpass" ? String(activeCam.filter.center_nm) : "none";

  const enabledLeds = scene.lighting.sources.filter(
    (s) => s.enabled && s.optical_power_w.value * (scene.lighting.group_scales[s.group_id] ?? 1) > 0,
  );
  const maxFilterPass =
    activeCam && enabledLeds.length > 0
      ? Math.max(...enabledLeds.map((s) => evalFilterTransmission(activeCam, s.wavelength_nm)))
      : 1.0;
  const hasFilterMismatch = Boolean(activeCam && enabledLeds.length > 0 && maxFilterPass < 0.1);

  const isCrossPol =
    Boolean(activeCam && dominantPol) &&
    ((dominantPol === "linear_vertical" && activeCam?.polarizer === "linear_horizontal") ||
      (dominantPol === "linear_horizontal" && activeCam?.polarizer === "linear_vertical"));

  const zMm = scene.active_pose.translation[2] * 1000;
  const hasNonZPoseOffset =
    Math.abs(scene.active_pose.translation[0]) > 1e-4 ||
    Math.abs(scene.active_pose.translation[1]) > 1e-4 ||
    Math.abs(scene.active_pose.rotation[0]) > 1e-4 ||
    Math.abs(scene.active_pose.rotation[1]) > 1e-4 ||
    Math.abs(scene.active_pose.rotation[2]) > 1e-4;

  const tiltXDeg =
    activeCam?.sensor_tilt.kind === "scheimpflug"
      ? (activeCam.sensor_tilt.tilt_x_rad * 180) / Math.PI
      : 0;
  const tiltYDeg =
    activeCam?.sensor_tilt.kind === "scheimpflug"
      ? (activeCam.sensor_tilt.tilt_y_rad * 180) / Math.PI
      : 0;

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

  return (
    <div className="flex h-full flex-col overflow-hidden">
      {/* Compact Fixed Preset & Mode Header */}
      <div className="flex shrink-0 flex-col gap-2 border-b border-line p-2.5">
        <div className="flex items-center justify-between gap-2">
          <span className="text-[11px] font-semibold tracking-wide text-fg-muted uppercase">
            Hardware Rig
          </span>
          <SegmentedControl
            size="sm"
            value={uiMode}
            onValueChange={(v) => {
              if (v === "simple" || v === "expert") setUiMode(v as UiMode);
            }}
            options={[
              { value: "simple", label: "Simple" },
              { value: "expert", label: "Expert" },
            ]}
            aria-label="Controls complexity mode"
          />
        </div>
        <ChoiceGroup
          columns={2}
          ariaLabel="Hardware preset"
          value={activePresetId}
          onValueChange={(id) => void loadPreset(id)}
          options={presets.map((p) => ({
            value: p.id,
            label: shortPresetLabel(p.id, p.name),
            note: `${p.camera_count}c`,
            tooltip: `${p.name}: ${p.description}`,
          }))}
        />
      </div>

      {/* Sub-tabs keeping all controls on screen without outer scrollbar */}
      <div className="shrink-0 border-b border-line px-2.5 py-1.5">
        <Tabs
          label="Studio parameter tabs"
          active={subTab}
          onSelect={setSubTab}
          items={[
            { id: "scene", label: "Scene" },
            { id: "light", label: "Light" },
            { id: "camera", label: "Camera" },
          ]}
        />
      </div>

      <div className="min-h-0 flex-1 overflow-y-auto p-2.5">
        {subTab === "scene" && (
          <div className="flex flex-col gap-3">
            <Section
              title="Target Placement"
              actions={
                <Switch
                  checked={showSweepEnvelope}
                  onCheckedChange={setShowSweepEnvelope}
                  label="Sweep box"
                />
              }
            >
              {uiMode === "simple" ? (
                <div className="flex flex-col gap-2">
                  <Field label="Working Distance Z (mm)">
                    <Slider
                      value={zMm}
                      min={60}
                      max={750}
                      step={5}
                      readout={`${zMm.toFixed(0)} mm`}
                      onValueChange={(v) =>
                        updateScene((prev) => ({
                          ...prev,
                          active_pose: {
                            ...prev.active_pose,
                            translation: [
                              prev.active_pose.translation[0],
                              prev.active_pose.translation[1],
                              v / 1000,
                            ],
                          },
                        }))
                      }
                      onValueCommit={() => updateScene((prev) => prev, true)}
                      aria-label="Target working distance Z"
                    />
                  </Field>
                  {hasNonZPoseOffset && (
                    <div className="flex items-center justify-between rounded-control border border-line bg-ground/60 px-2 py-1 text-[11px]">
                      <span className="text-fg-muted">Lateral/tilt offset active</span>
                      <Button
                        size="sm"
                        variant="ghost"
                        onClick={() =>
                          updateScene(
                            (prev) => ({
                              ...prev,
                              active_pose: {
                                rotation: [0, 0, 0, 1],
                                translation: [0, 0, prev.active_pose.translation[2]],
                              },
                            }),
                            true,
                          )
                        }
                      >
                        Center
                      </Button>
                    </div>
                  )}
                </div>
              ) : (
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
              )}
            </Section>

            <Section
              title="Target Surface"
              actions={<ProvenanceBadge p={scene.target.material.white_diffuse.provenance} />}
            >
              <div className="flex flex-col gap-2">
                <ChoiceGroup
                  columns={3}
                  ariaLabel="Target material preset"
                  value={activeMaterialPresetId}
                  onValueChange={(pid) => {
                    const found = materialPresets.find((m) => m.id === pid);
                    if (!found) return;
                    updateScene(
                      (prev) => ({
                        ...prev,
                        target: { ...prev.target, material: structuredClone(found.material) },
                      }),
                      true,
                    );
                  }}
                  options={materialPresets.map((m) => ({
                    value: m.id,
                    label: m.short_label,
                    tooltip: `${m.label}: ${m.description}`,
                  }))}
                />

                {uiMode === "expert" && (
                  <div className="flex flex-col gap-1.5 pt-1">
                    <Field label="White Diffuse">
                      <Slider
                        value={midWhite}
                        min={0.08}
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
                )}

                <Button
                  size="sm"
                  variant="secondary"
                  onClick={() => {
                    setSurfaceMaterial(structuredClone(scene.target.material));
                    setWorkspaceTab("surface");
                  }}
                >
                  Inspect BRDF in Surface Lab
                  <ArrowRight className="size-3.5" />
                </Button>
              </div>
            </Section>
          </div>
        )}

        {subTab === "light" && (
          <div className="flex flex-col gap-2.5">
            <Field label="Layout Geometry">
              <ChoiceGroup
                columns={4}
                ariaLabel="LED layout geometry"
                value={currentLayoutKind}
                onValueChange={(k) => void applyGeneratedLayout(k)}
                options={LAYOUT_OPTIONS}
              />
            </Field>

            <Field label="Total Optical Power (W)">
              <Slider
                value={Math.min(20, Math.max(0.1, totalEffectivePowerW))}
                min={0.2}
                max={20}
                step={0.2}
                readout={`${totalEffectivePowerW.toFixed(2)} W`}
                onValueChange={setTotalPower}
                onValueCommit={() => updateScene((prev) => prev, true)}
                aria-label="Total optical power"
              />
            </Field>

            <Field label="LED Wavelength (nm)">
              <ChoiceGroup
                columns={5}
                ariaLabel="LED wavelength"
                value={wavelengthChoice}
                onValueChange={(v) => setAllWavelength(Number(v))}
                options={WAVELENGTH_OPTIONS}
              />
            </Field>

            <Field label="LED Polarization">
              <ChoiceGroup
                columns={3}
                ariaLabel="LED polarization"
                value={dominantPol}
                onValueChange={setAllPolarization}
                options={POL_OPTIONS}
              />
            </Field>

            {groups.length > 1 && (
              <Section
                title="LED Groups"
                actions={
                  <Button
                    size="sm"
                    variant="secondary"
                    onClick={() => void optimizeGroups()}
                    disabled={loadingOptimize}
                  >
                    <Sparkles className="size-3" />
                    {loadingOptimize ? "Balancing…" : "Balance"}
                  </Button>
                }
              >
                <div className="flex flex-col gap-1.5">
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
                          onValueCommit={() => updateScene((prev) => prev, true)}
                          aria-label={`Group ${gid} scale`}
                        />
                      </Field>
                    );
                  })}
                </div>
              </Section>
            )}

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

            {uiMode === "expert" && (
              <>
                <Disclosure summary="Array Geometry Parameters" defaultOpen={false}>
                  <div className="mt-2 flex flex-col gap-2">
                    <div className="grid grid-cols-2 gap-1.5">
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
                          value={genZMm}
                          onValueChange={(v) => v !== null && setGenZMm(v)}
                          min={-100}
                          max={500}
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
                    <Button size="sm" onClick={() => void applyGeneratedLayout()}>
                      Regenerate Geometry
                    </Button>
                  </div>
                </Disclosure>

                <Disclosure summary="Per-LED Controls" count={scene.lighting.sources.length}>
                  <div className="mt-1.5 flex max-h-44 flex-col gap-1 overflow-y-auto pr-1">
                    {scene.lighting.sources.map((src, idx) => (
                      <div
                        key={src.id}
                        className="flex items-center gap-1.5 rounded-control border border-line bg-ground/60 px-2 py-1 text-[11px]"
                      >
                        <span className="w-14 shrink-0 truncate font-mono text-fg">{src.id}</span>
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
                          label=""
                        />
                        <NumberInput
                          value={Number(src.optical_power_w.value.toFixed(2))}
                          min={0}
                          max={25}
                          step={0.05}
                          className="w-16"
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
                        <NumberInput
                          value={src.wavelength_nm}
                          min={365}
                          max={940}
                          step={5}
                          className="w-16"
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
                      </div>
                    ))}
                  </div>
                </Disclosure>
              </>
            )}
          </div>
        )}

        {subTab === "camera" && activeCam && (
          <div className="flex flex-col gap-2.5">
            {scene.rig.cameras.length > 1 && (
              <Field label="Active Camera">
                <ChoiceGroup
                  columns={scene.rig.cameras.length <= 3 ? 3 : 3}
                  ariaLabel="Active camera"
                  value={activeCam.id}
                  onValueChange={setActiveCameraId}
                  options={scene.rig.cameras.map((c, idx) => ({
                    value: c.id,
                    label: `Cam ${idx}`,
                    tooltip: c.name,
                  }))}
                />
              </Field>
            )}

            {hasFilterMismatch && (
              <Callout
                tone="warning"
                title={`Filter blocks ${dominantWavelength} nm LED (${(maxFilterPass * 100).toFixed(1)}% pass)`}
                actions={
                  <div className="flex gap-1.5">
                    <Button
                      size="sm"
                      variant="secondary"
                      onClick={() =>
                        updateScene(
                          (prev) => ({
                            ...prev,
                            rig: {
                              ...prev.rig,
                              cameras: prev.rig.cameras.map((c) => ({
                                ...c,
                                filter: {
                                  kind: "bandpass",
                                  center_nm: dominantWavelength,
                                  fwhm_nm: 20,
                                  peak_transmission: 0.9,
                                  out_of_band_od: 3,
                                },
                              })),
                            },
                          }),
                          true,
                        )
                      }
                    >
                      Match Filters
                    </Button>
                    {activeCam.filter.kind === "bandpass" && (
                      <Button
                        size="sm"
                        variant="secondary"
                        onClick={() =>
                          setAllWavelength(
                            (activeCam.filter as Extract<CameraSpec["filter"], { kind: "bandpass" }>)
                              .center_nm,
                          )
                        }
                      >
                        Match LEDs
                      </Button>
                    )}
                  </div>
                }
              >
                Bandpass filter and LED wavelength are mismatched.
              </Callout>
            )}

            <Section
              title="Exposure & Optics"
              actions={
                <Button
                  size="sm"
                  variant="secondary"
                  onClick={() => void autoExposeActiveCamera()}
                  disabled={loadingAutoExpose}
                >
                  <Wand2 className="size-3" />
                  {loadingAutoExpose ? "Solving…" : "Auto-Exp"}
                </Button>
              }
            >
              <div className="flex flex-col gap-2">
                <Field label="Exposure (ms)">
                  <Slider
                    value={activeCam.exposure_ms}
                    min={0.05}
                    max={20}
                    step={0.05}
                    readout={`${activeCam.exposure_ms.toFixed(2)} ms`}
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

                <Field
                  label="Camera Polarizer"
                  annotation={isCrossPol ? <Badge tone="normal">Cross-Pol</Badge> : undefined}
                >
                  <ChoiceGroup
                    columns={3}
                    ariaLabel="Camera polarizer"
                    value={activeCam.polarizer}
                    onValueChange={(v) =>
                      updateScene(
                        (prev) => ({
                          ...prev,
                          rig: {
                            ...prev.rig,
                            cameras: prev.rig.cameras.map((c) =>
                              c.id === activeCam.id ? { ...c, polarizer: v } : c,
                            ),
                          },
                        }),
                        true,
                      )
                    }
                    options={POL_OPTIONS}
                  />
                </Field>

                <Field label="Bandpass Filter (nm)">
                  <ChoiceGroup
                    columns={5}
                    ariaLabel="Bandpass filter"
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
                    options={BANDPASS_OPTIONS}
                  />
                </Field>
              </div>
            </Section>

            {uiMode === "expert" && (
              <Section
                title="Scheimpflug & Synth"
                actions={<ProvenanceBadge p={activeCam.qe.provenance} />}
              >
                <div className="flex flex-col gap-2">
                  <div className="grid grid-cols-2 gap-2">
                    <Field label="Tilt τx (deg)">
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
                    <Field label="Tilt τy (deg)">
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
                  <div className="flex flex-wrap items-center justify-between gap-2 pt-1">
                    <SegmentedControl
                      size="sm"
                      value={String(renderOptions.supersample)}
                      onValueChange={(v) => {
                        if (!v) return;
                        setRenderOptions({ ...renderOptions, supersample: Number(v) });
                      }}
                      options={[
                        { value: "1", label: "1× SS" },
                        { value: "2", label: "2× SS" },
                      ]}
                      aria-label="Supersampling"
                    />
                    <Switch
                      checked={renderOptions.apply_psf}
                      onCheckedChange={(v) => setRenderOptions({ ...renderOptions, apply_psf: v })}
                      label="PSF"
                    />
                    <Switch
                      checked={renderOptions.add_noise}
                      onCheckedChange={(v) => setRenderOptions({ ...renderOptions, add_noise: v })}
                      label="Noise"
                    />
                  </div>
                </div>
              </Section>
            )}
          </div>
        )}
      </div>
    </div>
  );
}
