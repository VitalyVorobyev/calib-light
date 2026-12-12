import { useEffect, useMemo, useRef, useState } from "react";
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
  Tooltip,
  toast,
} from "@vitavision/ui";
import { ArrowRight, Crosshair, RotateCcw, SlidersHorizontal, Sparkles, Wand2 } from "lucide-react";
import { api } from "../api/client";
import { useCalibLightStore, type UiMode } from "../store/useCalibLightStore";
import type {
  AimMode,
  CameraSpec,
  DofModelConfig,
  LayoutGeneratorParams,
  LayoutKind,
  MountFrame,
  OpticalModifier,
  PolarizationState,
  Provenance,
  PsfKernelKind,
  ReflectorShape,
  RingGridLattice,
  SceneConfig,
  TargetPattern,
} from "../types/api";
import { wavelengthToHex, XYZ_EULER_ROTATION_VIEW } from "../utils/math";
import { ChoiceGroup, type ChoiceOption } from "./ChoiceGroup";
import { PresetManagerDialog } from "./PresetManagerDialog";

type StudioSubTab = "scene" | "target" | "light" | "camera";
type PatternChoiceKind = "ring_coded" | "ring_plain" | "puzzleboard";

const PATTERN_KIND_OPTIONS: ChoiceOption<PatternChoiceKind>[] = [
  { value: "ring_coded", label: "Coded Rings", tooltip: "16-sector self-identifying coded RingGrid" },
  { value: "ring_plain", label: "Origin Dots", tooltip: "Markerless RingGrid with central origin-axis dot triad" },
  { value: "puzzleboard", label: "PuzzleBoard", tooltip: "Chessboard with edge-midpoint self-identifying code dots" },
];

const LATTICE_OPTIONS: ChoiceOption<RingGridLattice>[] = [
  { value: "hex", label: "Hex" },
  { value: "rect", label: "Rect" },
];

function patternChoiceKind(p: TargetPattern): PatternChoiceKind {
  if (p.kind === "puzzle_board") return "puzzleboard";
  return p.coding === "plain_origin_dots" ? "ring_plain" : "ring_coded";
}

function clampRingGeometry(
  lattice: RingGridLattice,
  coding: "coded" | "plain_origin_dots",
  pitchM: number,
  outerM: number,
  innerM: number,
  ringWidthM?: number,
): { outer_radius_m: number; inner_radius_m: number; ring_width_m?: number } {
  const minSpacing = lattice === "hex" ? pitchM * Math.sqrt(3) : pitchM;
  const maxOuter = minSpacing * 0.41;
  const outer = Math.min(maxOuter, Math.max(pitchM * 0.18, outerM));
  const inner = Math.min(outer * 0.78, Math.max(outer * 0.3, innerM));
  if (coding === "coded") {
    const rw = Math.min(minSpacing * 0.48 - outer, Math.max(outer * 0.12, ringWidthM ?? outer * 0.2));
    return {
      outer_radius_m: Number(outer.toFixed(6)),
      inner_radius_m: Number(inner.toFixed(6)),
      ring_width_m: Number(Math.max(0.00015, rw).toFixed(6)),
    };
  }
  return {
    outer_radius_m: Number(outer.toFixed(6)),
    inner_radius_m: Number(inner.toFixed(6)),
  };
}

function buildPatternForBoard(
  kind: PatternChoiceKind,
  widthM: number,
  heightM: number,
  lattice: RingGridLattice = "hex",
): TargetPattern {
  const w = Math.max(0.02, widthM);
  const h = Math.max(0.02, heightM);
  if (kind === "puzzleboard") {
    const cellM = Math.min(0.02, Math.max(0.003, Math.min(w, h) / 10));
    const cols = Math.min(20, Math.max(4, Math.floor((w * 0.86) / cellM)));
    const rows = Math.min(20, Math.max(4, Math.floor((h * 0.86) / cellM)));
    return {
      kind: "puzzle_board",
      rows,
      cols,
      cell_size_m: Number(cellM.toFixed(5)),
      origin_row: 0,
      origin_col: 0,
      dot_diameter_rel: 1 / 3,
    };
  }
  const coding = kind === "ring_plain" ? "plain_origin_dots" : "coded";
  const targetCols = 8;
  const pitchM =
    lattice === "hex"
      ? Math.min(0.025, Math.max(0.0025, (w * 0.82) / ((targetCols - 1) * Math.sqrt(3))))
      : Math.min(0.025, Math.max(0.004, (w * 0.82) / (targetCols - 1)));
  const stepX = lattice === "hex" ? pitchM * Math.sqrt(3) : pitchM;
  const stepY = lattice === "hex" ? pitchM * 1.5 : pitchM;
  const cols = Math.min(18, Math.max(4, Math.floor((w * 0.84) / stepX) + 1));
  const rows = Math.min(18, Math.max(4, Math.floor((h * 0.84) / stepY) + 1));
  const baseOuter = lattice === "hex" ? pitchM * 0.5 : pitchM * 0.34;
  const geom = clampRingGeometry(lattice, coding, pitchM, baseOuter, baseOuter * 0.55);
  return {
    kind: "ring_grid",
    lattice,
    coding,
    rows,
    long_row_cols: cols,
    pitch_m: Number(pitchM.toFixed(5)),
    ...geom,
  };
}

function fitBoardToPattern(pattern: TargetPattern): { width_m: number; height_m: number } {
  if (pattern.kind === "puzzle_board") {
    return {
      width_m: Number((pattern.cols * pattern.cell_size_m * 1.15).toFixed(4)),
      height_m: Number((pattern.rows * pattern.cell_size_m * 1.15).toFixed(4)),
    };
  }
  const stepX = pattern.lattice === "hex" ? pattern.pitch_m * Math.sqrt(3) : pattern.pitch_m;
  const stepY = pattern.lattice === "hex" ? pattern.pitch_m * 1.5 : pattern.pitch_m;
  const spanX = Math.max(0, pattern.long_row_cols - 1) * stepX + 2 * pattern.outer_radius_m;
  const spanY = Math.max(0, pattern.rows - 1) * stepY + 2 * pattern.outer_radius_m;
  return {
    width_m: Number((spanX * 1.18).toFixed(4)),
    height_m: Number((spanY * 1.18).toFixed(4)),
  };
}

const WAVELENGTH_OPTIONS: ChoiceOption<string>[] = [
  { value: "405", label: "405", colorDot: wavelengthToHex(405), tooltip: "405 nm UV-Violet" },
  { value: "450", label: "450", colorDot: wavelengthToHex(450), tooltip: "450 nm Blue" },
  { value: "525", label: "525", colorDot: wavelengthToHex(525), tooltip: "525 nm Green" },
  { value: "630", label: "630", colorDot: wavelengthToHex(630), tooltip: "630 nm Red" },
  { value: "850", label: "850", colorDot: wavelengthToHex(850), tooltip: "850 nm Near-IR" },
];

const SECONDARY_WAVELENGTH_OPTIONS: ChoiceOption<string>[] = [
  { value: "none", label: "Off", tooltip: "Single-wavelength LED array" },
  { value: "405", label: "405", colorDot: wavelengthToHex(405), tooltip: "Add alternating 405 nm bank" },
  { value: "525", label: "525", colorDot: wavelengthToHex(525), tooltip: "Add alternating 525 nm bank" },
  { value: "630", label: "630", colorDot: wavelengthToHex(630), tooltip: "Add alternating 630 nm bank" },
  { value: "850", label: "850", colorDot: wavelengthToHex(850), tooltip: "Add alternating 850 nm bank" },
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

const APERTURE_OPTIONS: ChoiceOption<string>[] = [
  { value: "2", label: "f/2" },
  { value: "2.8", label: "f/2.8" },
  { value: "4", label: "f/4" },
  { value: "5.6", label: "f/5.6" },
  { value: "8", label: "f/8" },
  { value: "11", label: "f/11" },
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
  if (id === "annular_station_study") return "Annular 405";
  return fallback.slice(0, 14);
}

function inferLayoutKind(scene: SceneConfig): LayoutKind {
  const first = scene.lighting.sources[0];
  if (!first) return "ring";
  if (first.mount.kind === "target") return "target_mounted_ring";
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

type ModifierChoice = "none" | "diffuser" | "reflector" | "baffle";

const DEFAULT_DOF_MODEL: DofModelConfig = {
  psf_kernel: "pillbox_disk",
  detector_ratio: 1.0,
  field_aberration_px: 0.25,
  oblique_tilt_blur_gain: 1.0,
  coc_criterion_px: 1.5,
};

function defaultModifier(choice: Exclude<ModifierChoice, "none">, aimZ: number): OpticalModifier {
  if (choice === "diffuser") {
    return {
      kind: "diffuser",
      id: "diffuser_0",
      enabled: true,
      mount: { kind: "rig" },
      shape: "ring_plate",
      transmission: 0.78,
      haze_fraction: 0.85,
      scatter_fwhm_deg: 90,
      effective_radius_mm: 18,
      standoff_m: 0.012,
      radius_m: 0.13,
      z_m: 0.035,
    };
  }
  if (choice === "reflector") {
    return {
      kind: "reflector",
      id: "reflector_0",
      enabled: true,
      mount: { kind: "rig" },
      shape: "dome_canopy",
      radius_m: 0.165,
      z_m: 0.045,
      height_m: 0.085,
      reflectance: 0.88,
      fwhm_deg: 115,
      block_direct_light: true,
      patch_count: 32,
    };
  }
  return {
    kind: "baffle",
    id: "baffle_0",
    enabled: true,
    mount: { kind: "rig" },
    z_min_m: 0.005,
    z_max_m: Math.min(0.08, Math.max(0.03, aimZ * 0.28)),
    inner_radius_m: 0.068,
    outer_radius_m: 0.085,
  };
}

export function SceneControls() {
  const scene = useCalibLightStore((s) => s.scene);
  const presets = useCalibLightStore((s) => s.presets);
  const customPresets = useCalibLightStore((s) => s.customPresets);
  const materialPresets = useCalibLightStore((s) => s.materialPresets);
  const activePresetId = useCalibLightStore((s) => s.activePresetId);
  const loadPreset = useCalibLightStore((s) => s.loadPreset);
  const updateScene = useCalibLightStore((s) => s.updateScene);
  const activeCameraId = useCalibLightStore((s) => s.activeCameraId);
  const setActiveCameraId = useCalibLightStore((s) => s.setActiveCameraId);
  const uiMode = useCalibLightStore((s) => s.uiMode);
  const setUiMode = useCalibLightStore((s) => s.setUiMode);
  const keepTargetOnRigSwitch = useCalibLightStore((s) => s.keepTargetOnRigSwitch);
  const setKeepTargetOnRigSwitch = useCalibLightStore((s) => s.setKeepTargetOnRigSwitch);
  const showSweepEnvelope = useCalibLightStore((s) => s.showSweepEnvelope);
  const setShowSweepEnvelope = useCalibLightStore((s) => s.setShowSweepEnvelope);
  const showFocusPlane = useCalibLightStore((s) => s.showFocusPlane);
  const setShowFocusPlane = useCalibLightStore((s) => s.setShowFocusPlane);
  const irradianceData = useCalibLightStore((s) => s.irradianceData);
  const renderData = useCalibLightStore((s) => s.renderData);
  const setWorkspaceTab = useCalibLightStore((s) => s.setWorkspaceTab);
  const setSurfaceMaterial = useCalibLightStore((s) => s.setSurfaceMaterial);
  const optimizeGroups = useCalibLightStore((s) => s.optimizeGroups);
  const loadingOptimize = useCalibLightStore((s) => s.loadingOptimize);
  const autoExposeActiveCamera = useCalibLightStore((s) => s.autoExposeActiveCamera);
  const loadingAutoExpose = useCalibLightStore((s) => s.loadingAutoExpose);
  const renderOptions = useCalibLightStore((s) => s.renderOptions);
  const setRenderOptions = useCalibLightStore((s) => s.setRenderOptions);
  const stationDesign = useCalibLightStore((s) => s.stationDesign);
  const stationDrives = useCalibLightStore((s) => s.stationDrives);
  const stationOverlayMode = useCalibLightStore((s) => s.stationOverlayMode);
  const setStationOverlayMode = useCalibLightStore((s) => s.setStationOverlayMode);
  const refreshStationAnalysis = useCalibLightStore((s) => s.refreshStationAnalysis);
  const loadingStationAnalysis = useCalibLightStore((s) => s.loadingStationAnalysis);
  const applyStationDesignToStudio = useCalibLightStore((s) => s.applyStationDesignToStudio);

  const [subTab, setSubTab] = useState<StudioSubTab>("scene");
  const [presetDialogOpen, setPresetDialogOpen] = useState(false);
  const [genKind, setGenKind] = useState<LayoutKind>("four_quadrant");
  const [genCount, setGenCount] = useState(8);
  const [genRadiusMm, setGenRadiusMm] = useState(110);
  const [genZMm, setGenZMm] = useState(20);
  const [genFwhm, setGenFwhm] = useState(55);
  const orientReqRef = useRef(0);

  // Sync generator defaults whenever a preset is loaded so 405 nm / count / geometry never go stale.
  useEffect(() => {
    if (!scene) return;
    const lp = scene.lighting.layout_params;
    if (lp) {
      setGenKind(lp.kind);
      setGenCount(lp.count);
      setGenRadiusMm(Math.round(lp.radius_or_spacing_m * 1000));
      setGenZMm(Math.round(lp.z_m * 1000));
      setGenFwhm(Math.round(lp.fwhm_deg));
      return;
    }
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
  const currentLayoutKind = scene.lighting.layout_params?.kind ?? inferLayoutKind(scene);
  const currentLp: LayoutGeneratorParams = scene.lighting.layout_params ?? {
    kind: currentLayoutKind,
    count: Math.max(1, scene.lighting.sources.length),
    radius_or_spacing_m: genRadiusMm / 1000,
    bar_length_m: 0.16,
    z_m: genZMm / 1000,
    aim_point_m: scene.active_pose.translation,
    total_optical_power_w: Math.max(0.2, totalEffectivePowerW || 3.2),
    wavelength_nm: dominantWavelength,
    fwhm_deg: genFwhm,
    mount: currentLayoutKind === "target_mounted_ring" ? { kind: "target" } : { kind: "rig" },
    polarization: (dominantPol || "unpolarized") as PolarizationState,
    aim_mode: "target_point",
    tilt_rx_deg: 0,
    tilt_ry_deg: 0,
    rotate_rz_deg: 0,
    emitter_radius_mm: scene.lighting.sources[0]?.emitter_radius_mm ?? 1.5,
  };

  const applyLayoutPatch = async (
    patch: Partial<LayoutGeneratorParams>,
    refreshRender = true,
    showToast = false,
  ) => {
    const reqId = ++orientReqRef.current;
    const nextKind = patch.kind ?? currentLp.kind;
    const mount: MountFrame =
      patch.mount ?? (nextKind === "target_mounted_ring" ? { kind: "target" } : { kind: "rig" });
    const params: LayoutGeneratorParams = {
      ...currentLp,
      ...patch,
      kind: nextKind,
      mount,
    };
    try {
      const { sources } = await api.generateLayout(params);
      if (reqId !== orientReqRef.current) return;
      updateScene(
        (prev) => ({
          ...prev,
          lighting: {
            ...prev.lighting,
            sources,
            group_scales: {},
            layout_params: params,
          },
        }),
        refreshRender,
      );
      if (showToast) {
        toast({ title: `Applied ${nextKind.replace(/_/g, " ")} (${sources.length} LEDs)`, tone: "success" });
      }
    } catch (err) {
      toast({
        title: "Layout generation failed",
        description: err instanceof Error ? err.message : String(err),
        tone: "error",
      });
    }
  };

  const applyGeneratedLayout = async (kindOverride?: LayoutKind) => {
    const kind = kindOverride ?? genKind;
    setGenKind(kind);
    await applyLayoutPatch(
      {
        kind,
        count: genCount,
        radius_or_spacing_m: genRadiusMm / 1000,
        z_m: genZMm / 1000,
        aim_point_m: scene.active_pose.translation,
        total_optical_power_w: Math.max(0.2, totalEffectivePowerW || 3.2),
        wavelength_nm: dominantWavelength,
        fwhm_deg: genFwhm,
        polarization: (dominantPol || "unpolarized") as PolarizationState,
        emitter_radius_mm: scene.lighting.sources[0]?.emitter_radius_mm ?? 1.5,
      },
      true,
      true,
    );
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
    activeCam?.sensor_tilt.type === "scheimpflug"
      ? (activeCam.sensor_tilt.tilt_x * 180) / Math.PI
      : 0;
  const tiltYDeg =
    activeCam?.sensor_tilt.type === "scheimpflug"
      ? (activeCam.sensor_tilt.tilt_y * 180) / Math.PI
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

  const activePresetSummary = presets.find((p) => p.id === activePresetId);
  const activeCustomSummary = customPresets.find((c) => c.id === activePresetId);
  const activeModifiers = scene.lighting.modifiers ?? [];
  const activeModifier = activeModifiers.find((m) => m.enabled) ?? null;
  const activeModifierChoice: ModifierChoice = activeModifier ? activeModifier.kind : "none";

  return (
    <div className="flex h-full flex-col overflow-hidden">
      {/* Compact Fixed Preset & Mode Header */}
      <div className="flex shrink-0 flex-col gap-2 border-b border-line p-2.5">
        <div className="flex items-center justify-between gap-2">
          <span className="text-[11px] font-semibold tracking-wide text-fg-muted uppercase">
            Hardware Rig
          </span>
          <div className="flex items-center gap-2">
            <Switch
              checked={keepTargetOnRigSwitch}
              onCheckedChange={setKeepTargetOnRigSwitch}
              label="Keep target"
            />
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
        </div>

        <div className="flex items-center justify-between gap-2 rounded-control border border-line bg-ground/70 px-2 py-1.5">
          <div className="min-w-0 flex-1">
            <div className="truncate text-xs font-semibold text-fg">
              {activeCustomSummary?.name ?? activePresetSummary?.name ?? scene.name}
            </div>
            <div className="truncate font-mono text-[10px] text-fg-muted">
              {activePresetSummary
                ? `${activePresetSummary.sensor_summary} · ${activePresetSummary.lens_summary}`
                : `${scene.rig.cameras.length} cam · ${scene.rig.name}`}
            </div>
          </div>
          <Button size="sm" variant="secondary" onClick={() => setPresetDialogOpen(true)}>
            <SlidersHorizontal className="size-3" />
            Edit…
          </Button>
        </div>

        <ChoiceGroup
          columns={2}
          ariaLabel="Hardware preset"
          value={activePresetId}
          onValueChange={(id) => void loadPreset(id)}
          options={[
            ...presets.map((p) => ({
              value: p.id,
              label: shortPresetLabel(p.id, p.name),
              note: `${p.camera_count}c`,
              tooltip: `${p.name} — ${p.sensor_summary} | ${p.lens_summary} | Z ${p.working_distance_mm[0].toFixed(0)}–${p.working_distance_mm[1].toFixed(0)} mm. ${p.description}`,
            })),
            ...customPresets.map((c) => ({
              value: c.id,
              label: c.name.slice(0, 14),
              note: `${c.scene.rig.cameras.length}c★`,
              tooltip: `${c.name}: ${c.description || "Custom user preset"}`,
            })),
          ]}
        />
      </div>

      <PresetManagerDialog open={presetDialogOpen} onOpenChange={setPresetDialogOpen} />

      {/* Sub-tabs keeping all controls on screen without outer scrollbar */}
      <div className="shrink-0 border-b border-line px-2.5 py-1.5">
        <Tabs
          label="Studio parameter tabs"
          active={subTab}
          onSelect={setSubTab}
          items={[
            { id: "scene", label: "Scene" },
            { id: "target", label: "Target" },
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
              title="Active Target"
              actions={<ProvenanceBadge p={scene.target.material.white_diffuse.provenance} />}
            >
              <div className="flex flex-col gap-2">
                <div className="rounded-control border border-line bg-ground/60 px-2.5 py-2 text-xs">
                  <div className="font-medium text-fg">{scene.target.material.name}</div>
                  <div className="mt-0.5 font-mono text-[11px] text-fg-muted">
                    {scene.target.pattern.kind === "puzzle_board"
                      ? `PuzzleBoard ${scene.target.pattern.rows}×${scene.target.pattern.cols} (${(scene.target.pattern.cell_size_m * 1000).toFixed(1)} mm)`
                      : `RingGrid ${scene.target.pattern.coding === "plain_origin_dots" ? "Origin Dots" : "Coded"} ${scene.target.pattern.lattice} ${scene.target.pattern.rows}×${scene.target.pattern.long_row_cols}`}{" "}
                    · {(scene.target.width_m * 1000).toFixed(0)}×
                    {(scene.target.height_m * 1000).toFixed(0)} mm
                  </div>
                </div>
                <Button size="sm" variant="secondary" onClick={() => setSubTab("target")}>
                  Configure Surface & Pattern
                  <ArrowRight className="size-3.5" />
                </Button>
              </div>
            </Section>
          </div>
        )}

        {subTab === "target" && (
          <div className="flex flex-col gap-2.5">
            <Section
              title="Surface Material"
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
                  <div className="flex flex-col gap-1 pt-0.5">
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

            <Section
              title="Calibration Pattern & Size"
              actions={
                <Button
                  size="sm"
                  variant="ghost"
                  onClick={() =>
                    updateScene((prev) => {
                      const fitted = fitBoardToPattern(prev.target.pattern);
                      return { ...prev, target: { ...prev.target, ...fitted } };
                    }, true)
                  }
                >
                  Auto-fit
                </Button>
              }
            >
              <div className="flex flex-col gap-2">
                <ChoiceGroup
                  columns={3}
                  ariaLabel="Pattern type"
                  value={patternChoiceKind(scene.target.pattern)}
                  onValueChange={(kind) =>
                    updateScene((prev) => {
                      const lat =
                        prev.target.pattern.kind === "ring_grid"
                          ? prev.target.pattern.lattice
                          : "hex";
                      return {
                        ...prev,
                        target: {
                          ...prev.target,
                          pattern: buildPatternForBoard(
                            kind,
                            prev.target.width_m,
                            prev.target.height_m,
                            lat,
                          ),
                        },
                      };
                    }, true)
                  }
                  options={PATTERN_KIND_OPTIONS}
                />

                <div className="grid grid-cols-2 gap-1.5">
                  <Field label="Board Width (mm)">
                    <NumberInput
                      value={Number((scene.target.width_m * 1000).toFixed(1))}
                      min={20}
                      max={1000}
                      step={5}
                      onValueChange={(v) => {
                        if (v === null) return;
                        updateScene(
                          (prev) => ({
                            ...prev,
                            target: { ...prev.target, width_m: Math.max(0.02, v / 1000) },
                          }),
                          true,
                        );
                      }}
                    />
                  </Field>
                  <Field label="Board Height (mm)">
                    <NumberInput
                      value={Number((scene.target.height_m * 1000).toFixed(1))}
                      min={20}
                      max={1000}
                      step={5}
                      onValueChange={(v) => {
                        if (v === null) return;
                        updateScene(
                          (prev) => ({
                            ...prev,
                            target: { ...prev.target, height_m: Math.max(0.02, v / 1000) },
                          }),
                          true,
                        );
                      }}
                    />
                  </Field>
                </div>

                {scene.target.pattern.kind === "ring_grid" ? (
                  <>
                    <Field label="Lattice">
                      <ChoiceGroup
                        columns={2}
                        ariaLabel="RingGrid lattice"
                        value={scene.target.pattern.lattice}
                        onValueChange={(lattice) =>
                          updateScene((prev) => {
                            if (prev.target.pattern.kind !== "ring_grid") return prev;
                            const pat = prev.target.pattern;
                            const geom = clampRingGeometry(
                              lattice,
                              pat.coding,
                              pat.pitch_m,
                              pat.outer_radius_m,
                              pat.inner_radius_m,
                              pat.ring_width_m,
                            );
                            return {
                              ...prev,
                              target: { ...prev.target, pattern: { ...pat, lattice, ...geom } },
                            };
                          }, true)
                        }
                        options={LATTICE_OPTIONS}
                      />
                    </Field>
                    <div className="grid grid-cols-3 gap-1.5">
                      <Field label="Rows">
                        <NumberInput
                          value={scene.target.pattern.rows}
                          min={3}
                          max={24}
                          onValueChange={(v) => {
                            if (v === null) return;
                            updateScene(
                              (prev) =>
                                prev.target.pattern.kind === "ring_grid"
                                  ? {
                                      ...prev,
                                      target: {
                                        ...prev.target,
                                        pattern: {
                                          ...prev.target.pattern,
                                          rows: Math.max(3, Math.round(v)),
                                        },
                                      },
                                    }
                                  : prev,
                              true,
                            );
                          }}
                        />
                      </Field>
                      <Field label="Cols">
                        <NumberInput
                          value={scene.target.pattern.long_row_cols}
                          min={3}
                          max={24}
                          onValueChange={(v) => {
                            if (v === null) return;
                            updateScene(
                              (prev) =>
                                prev.target.pattern.kind === "ring_grid"
                                  ? {
                                      ...prev,
                                      target: {
                                        ...prev.target,
                                        pattern: {
                                          ...prev.target.pattern,
                                          long_row_cols: Math.max(3, Math.round(v)),
                                        },
                                      },
                                    }
                                  : prev,
                              true,
                            );
                          }}
                        />
                      </Field>
                      <Field label="Pitch (mm)">
                        <NumberInput
                          value={Number((scene.target.pattern.pitch_m * 1000).toFixed(2))}
                          min={1.5}
                          max={40}
                          step={0.2}
                          onValueChange={(v) => {
                            if (v === null || v <= 0.5) return;
                            updateScene((prev) => {
                              if (prev.target.pattern.kind !== "ring_grid") return prev;
                              const pat = prev.target.pattern;
                              const newPitch = v / 1000;
                              const ratio = newPitch / Math.max(pat.pitch_m, 1e-4);
                              const geom = clampRingGeometry(
                                pat.lattice,
                                pat.coding,
                                newPitch,
                                pat.outer_radius_m * ratio,
                                pat.inner_radius_m * ratio,
                                pat.ring_width_m ? pat.ring_width_m * ratio : undefined,
                              );
                              return {
                                ...prev,
                                target: {
                                  ...prev.target,
                                  pattern: { ...pat, pitch_m: newPitch, ...geom },
                                },
                              };
                            }, true);
                          }}
                        />
                      </Field>
                    </div>
                    {uiMode === "expert" && (
                      <div className="grid grid-cols-3 gap-1.5">
                        <Field label="Outer R (mm)">
                          <NumberInput
                            value={Number((scene.target.pattern.outer_radius_m * 1000).toFixed(2))}
                            min={0.3}
                            max={15}
                            step={0.1}
                            onValueChange={(v) => {
                              if (v === null) return;
                              updateScene((prev) => {
                                if (prev.target.pattern.kind !== "ring_grid") return prev;
                                const pat = prev.target.pattern;
                                const geom = clampRingGeometry(
                                  pat.lattice,
                                  pat.coding,
                                  pat.pitch_m,
                                  v / 1000,
                                  pat.inner_radius_m,
                                  pat.ring_width_m,
                                );
                                return {
                                  ...prev,
                                  target: { ...prev.target, pattern: { ...pat, ...geom } },
                                };
                              }, true);
                            }}
                          />
                        </Field>
                        <Field label="Inner R (mm)">
                          <NumberInput
                            value={Number((scene.target.pattern.inner_radius_m * 1000).toFixed(2))}
                            min={0.15}
                            max={12}
                            step={0.1}
                            onValueChange={(v) => {
                              if (v === null) return;
                              updateScene((prev) => {
                                if (prev.target.pattern.kind !== "ring_grid") return prev;
                                const pat = prev.target.pattern;
                                const geom = clampRingGeometry(
                                  pat.lattice,
                                  pat.coding,
                                  pat.pitch_m,
                                  pat.outer_radius_m,
                                  v / 1000,
                                  pat.ring_width_m,
                                );
                                return {
                                  ...prev,
                                  target: { ...prev.target, pattern: { ...pat, ...geom } },
                                };
                              }, true);
                            }}
                          />
                        </Field>
                        {scene.target.pattern.coding === "coded" && (
                          <Field label="Ring W (mm)">
                            <NumberInput
                              value={Number(
                                (
                                  (scene.target.pattern.ring_width_m ??
                                    scene.target.pattern.outer_radius_m * 0.2) * 1000
                                ).toFixed(2),
                              )}
                              min={0.1}
                              max={5}
                              step={0.05}
                              onValueChange={(v) => {
                                if (v === null) return;
                                updateScene((prev) => {
                                  if (prev.target.pattern.kind !== "ring_grid") return prev;
                                  const pat = prev.target.pattern;
                                  const geom = clampRingGeometry(
                                    pat.lattice,
                                    pat.coding,
                                    pat.pitch_m,
                                    pat.outer_radius_m,
                                    pat.inner_radius_m,
                                    v / 1000,
                                  );
                                  return {
                                    ...prev,
                                    target: { ...prev.target, pattern: { ...pat, ...geom } },
                                  };
                                }, true);
                              }}
                            />
                          </Field>
                        )}
                      </div>
                    )}
                  </>
                ) : (
                  <div className="grid grid-cols-3 gap-1.5">
                    <Field label="Rows">
                      <NumberInput
                        value={scene.target.pattern.rows}
                        min={3}
                        max={30}
                        onValueChange={(v) => {
                          if (v === null) return;
                          updateScene(
                            (prev) =>
                              prev.target.pattern.kind === "puzzle_board"
                                ? {
                                    ...prev,
                                    target: {
                                      ...prev.target,
                                      pattern: {
                                        ...prev.target.pattern,
                                        rows: Math.max(3, Math.round(v)),
                                      },
                                    },
                                  }
                                : prev,
                            true,
                          );
                        }}
                      />
                    </Field>
                    <Field label="Cols">
                      <NumberInput
                        value={scene.target.pattern.cols}
                        min={3}
                        max={30}
                        onValueChange={(v) => {
                          if (v === null) return;
                          updateScene(
                            (prev) =>
                              prev.target.pattern.kind === "puzzle_board"
                                ? {
                                    ...prev,
                                    target: {
                                      ...prev.target,
                                      pattern: {
                                        ...prev.target.pattern,
                                        cols: Math.max(3, Math.round(v)),
                                      },
                                    },
                                  }
                                : prev,
                            true,
                          );
                        }}
                      />
                    </Field>
                    <Field label="Cell (mm)">
                      <NumberInput
                        value={Number((scene.target.pattern.cell_size_m * 1000).toFixed(2))}
                        min={1.5}
                        max={40}
                        step={0.5}
                        onValueChange={(v) => {
                          if (v === null || v <= 0.5) return;
                          updateScene(
                            (prev) =>
                              prev.target.pattern.kind === "puzzle_board"
                                ? {
                                    ...prev,
                                    target: {
                                      ...prev.target,
                                      pattern: { ...prev.target.pattern, cell_size_m: v / 1000 },
                                    },
                                  }
                                : prev,
                            true,
                          );
                        }}
                      />
                    </Field>
                    {uiMode === "expert" && (
                      <>
                        <Field label="Origin R">
                          <NumberInput
                            value={scene.target.pattern.origin_row}
                            min={0}
                            max={490}
                            onValueChange={(v) => {
                              if (v === null) return;
                              updateScene(
                                (prev) =>
                                  prev.target.pattern.kind === "puzzle_board"
                                    ? {
                                        ...prev,
                                        target: {
                                          ...prev.target,
                                          pattern: {
                                            ...prev.target.pattern,
                                            origin_row: Math.max(0, Math.round(v)),
                                          },
                                        },
                                      }
                                    : prev,
                                true,
                              );
                            }}
                          />
                        </Field>
                        <Field label="Origin C">
                          <NumberInput
                            value={scene.target.pattern.origin_col}
                            min={0}
                            max={490}
                            onValueChange={(v) => {
                              if (v === null) return;
                              updateScene(
                                (prev) =>
                                  prev.target.pattern.kind === "puzzle_board"
                                    ? {
                                        ...prev,
                                        target: {
                                          ...prev.target,
                                          pattern: {
                                            ...prev.target.pattern,
                                            origin_col: Math.max(0, Math.round(v)),
                                          },
                                        },
                                      }
                                    : prev,
                                true,
                              );
                            }}
                          />
                        </Field>
                        <Field label="Dot Ratio">
                          <NumberInput
                            value={Number(scene.target.pattern.dot_diameter_rel.toFixed(2))}
                            min={0.15}
                            max={0.6}
                            step={0.05}
                            onValueChange={(v) => {
                              if (v === null) return;
                              updateScene(
                                (prev) =>
                                  prev.target.pattern.kind === "puzzle_board"
                                    ? {
                                        ...prev,
                                        target: {
                                          ...prev.target,
                                          pattern: {
                                            ...prev.target.pattern,
                                            dot_diameter_rel: Math.min(0.6, Math.max(0.15, v)),
                                          },
                                        },
                                      }
                                    : prev,
                                true,
                              );
                            }}
                          />
                        </Field>
                      </>
                    )}
                  </div>
                )}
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
                onValueChange={(v) => {
                  const wl = Number(v);
                  if (currentLp.secondary_wavelength_nm) {
                    void applyLayoutPatch({ wavelength_nm: wl });
                  } else {
                    setAllWavelength(wl);
                  }
                }}
                options={WAVELENGTH_OPTIONS}
              />
            </Field>

            <Field
              label="Dual-Bank λ₂ (nm)"
              annotation={
                currentLp.secondary_wavelength_nm ? (
                  <Badge tone="info">Multi-λ</Badge>
                ) : undefined
              }
            >
              <ChoiceGroup
                columns={5}
                ariaLabel="Secondary LED bank wavelength"
                value={
                  currentLp.secondary_wavelength_nm
                    ? String(Math.round(currentLp.secondary_wavelength_nm))
                    : "none"
                }
                onValueChange={(v) =>
                  void applyLayoutPatch({
                    secondary_wavelength_nm: v === "none" ? null : Number(v),
                    secondary_power_fraction: currentLp.secondary_power_fraction ?? 0.5,
                  })
                }
                options={SECONDARY_WAVELENGTH_OPTIONS}
              />
            </Field>

            {currentLp.secondary_wavelength_nm && (
              <Field label="Bank λ₂ Power Split">
                <Slider
                  value={(currentLp.secondary_power_fraction ?? 0.5) * 100}
                  min={15}
                  max={85}
                  step={5}
                  readout={`${((currentLp.secondary_power_fraction ?? 0.5) * 100).toFixed(0)}%`}
                  onValueChange={(v) =>
                    void applyLayoutPatch({ secondary_power_fraction: v / 100 }, false)
                  }
                  onValueCommit={() => updateScene((prev) => prev, true)}
                  aria-label="Secondary bank power split"
                />
              </Field>
            )}

            <Field label="LED Polarization">
              <ChoiceGroup
                columns={3}
                ariaLabel="LED polarization"
                value={dominantPol}
                onValueChange={setAllPolarization}
                options={POL_OPTIONS}
              />
            </Field>

            <Section
              title="Symmetrical LED Orientation"
              actions={
                <div className="flex items-center gap-1">
                  <Button
                    size="sm"
                    variant="ghost"
                    title="Aim baseline directly at active target center"
                    onClick={() =>
                      void applyLayoutPatch({
                        aim_mode: "target_point",
                        aim_point_m: scene.active_pose.translation,
                        tilt_rx_deg: 0,
                        tilt_ry_deg: 0,
                      })
                    }
                  >
                    <Crosshair className="size-3" />
                    Target
                  </Button>
                  <Button
                    size="sm"
                    variant="ghost"
                    title="Reset Rx, Ry, Rz to 0°"
                    onClick={() =>
                      void applyLayoutPatch({
                        tilt_rx_deg: 0,
                        tilt_ry_deg: 0,
                        rotate_rz_deg: 0,
                      })
                    }
                  >
                    <RotateCcw className="size-3" />
                    0°
                  </Button>
                </div>
              }
            >
              <div className="flex flex-col gap-1.5">
                <Field label="Aim Baseline">
                  <ChoiceGroup
                    columns={2}
                    ariaLabel="LED baseline aim mode"
                    value={(currentLp.aim_mode ?? "target_point") as AimMode}
                    onValueChange={(m) => void applyLayoutPatch({ aim_mode: m })}
                    options={[
                      { value: "target_point", label: "Target Center" },
                      { value: "axial", label: "Bench +Z" },
                    ]}
                  />
                </Field>
                <Field label="Radial Tilt Ry (°)" annotation="−in / +out">
                  <Slider
                    value={currentLp.tilt_ry_deg ?? 0}
                    min={-75}
                    max={85}
                    step={1}
                    readout={`${(currentLp.tilt_ry_deg ?? 0).toFixed(0)}°`}
                    onValueChange={(v) => void applyLayoutPatch({ tilt_ry_deg: v }, false)}
                    onValueCommit={() => updateScene((prev) => prev, true)}
                    aria-label="Symmetrical radial tilt Ry"
                  />
                </Field>
                <Field label="Tangential Tilt Rx (°)" annotation="swirl">
                  <Slider
                    value={currentLp.tilt_rx_deg ?? 0}
                    min={-60}
                    max={60}
                    step={1}
                    readout={`${(currentLp.tilt_rx_deg ?? 0).toFixed(0)}°`}
                    onValueChange={(v) => void applyLayoutPatch({ tilt_rx_deg: v }, false)}
                    onValueCommit={() => updateScene((prev) => prev, true)}
                    aria-label="Symmetrical tangential tilt Rx"
                  />
                </Field>
                <Field label="Array Azimuth Rz (°)" annotation="clocking">
                  <Slider
                    value={currentLp.rotate_rz_deg ?? 0}
                    min={-180}
                    max={180}
                    step={2}
                    readout={`${(currentLp.rotate_rz_deg ?? 0).toFixed(0)}°`}
                    onValueChange={(v) => void applyLayoutPatch({ rotate_rz_deg: v }, false)}
                    onValueCommit={() => updateScene((prev) => prev, true)}
                    aria-label="Array azimuth Rz"
                  />
                </Field>
              </div>
            </Section>

            <Section title="Optical Modifiers (Anti-Glare)">
              <div className="flex flex-col gap-2">
                <ChoiceGroup
                  columns={4}
                  ariaLabel="Optical modifier"
                  value={activeModifierChoice}
                  onValueChange={(choice) => {
                    const nextMods =
                      choice === "none"
                        ? []
                        : [defaultModifier(choice, scene.active_pose.translation[2])];
                    updateScene(
                      (prev) => ({
                        ...prev,
                        lighting: { ...prev.lighting, modifiers: nextMods },
                      }),
                      true,
                    );
                  }}
                  options={[
                    { value: "none", label: "None", tooltip: "Direct bare LED emission" },
                    {
                      value: "diffuser",
                      label: "Diffuser",
                      tooltip: "Translucent opal diffuser plate broadening angle & glowing aperture",
                    },
                    {
                      value: "reflector",
                      label: "Dome",
                      tooltip: "Indirect bounce canopy/tunnel suppressing direct LED specular reflections",
                    },
                    {
                      value: "baffle",
                      label: "Baffle",
                      tooltip: "Opaque cylindrical shroud blocking grazing / direct mirror-angle rays",
                    },
                  ]}
                />

                {activeModifier?.kind === "diffuser" && (
                  <div className="flex flex-col gap-1.5 rounded-control border border-line bg-ground/60 p-2">
                    <Field label="Transmission">
                      <Slider
                        value={activeModifier.transmission}
                        min={0.35}
                        max={0.98}
                        step={0.02}
                        readout={`${(activeModifier.transmission * 100).toFixed(0)}%`}
                        onValueChange={(v) =>
                          updateScene((prev) => ({
                            ...prev,
                            lighting: {
                              ...prev.lighting,
                              modifiers: [{ ...activeModifier, transmission: v }],
                            },
                          }))
                        }
                        onValueCommit={() => updateScene((prev) => prev, true)}
                        aria-label="Diffuser transmission"
                      />
                    </Field>
                    <Field label="Scatter Haze">
                      <Slider
                        value={activeModifier.haze_fraction}
                        min={0}
                        max={1}
                        step={0.05}
                        readout={`${(activeModifier.haze_fraction * 100).toFixed(0)}%`}
                        onValueChange={(v) =>
                          updateScene((prev) => ({
                            ...prev,
                            lighting: {
                              ...prev.lighting,
                              modifiers: [{ ...activeModifier, haze_fraction: v }],
                            },
                          }))
                        }
                        onValueCommit={() => updateScene((prev) => prev, true)}
                        aria-label="Diffuser haze"
                      />
                    </Field>
                    <Field label="Diffused Exit Radius (mm)">
                      <Slider
                        value={activeModifier.effective_radius_mm}
                        min={2}
                        max={50}
                        step={1}
                        readout={`${activeModifier.effective_radius_mm.toFixed(0)} mm`}
                        onValueChange={(v) =>
                          updateScene((prev) => ({
                            ...prev,
                            lighting: {
                              ...prev.lighting,
                              modifiers: [{ ...activeModifier, effective_radius_mm: v }],
                            },
                          }))
                        }
                        onValueCommit={() => updateScene((prev) => prev, true)}
                        aria-label="Diffused exit radius"
                      />
                    </Field>
                  </div>
                )}

                {activeModifier?.kind === "reflector" && (
                  <div className="flex flex-col gap-1.5 rounded-control border border-line bg-ground/60 p-2">
                    <ChoiceGroup
                      columns={3}
                      ariaLabel="Reflector shape"
                      value={activeModifier.shape}
                      onValueChange={(shape: ReflectorShape) =>
                        updateScene(
                          (prev) => ({
                            ...prev,
                            lighting: {
                              ...prev.lighting,
                              modifiers: [{ ...activeModifier, shape }],
                            },
                          }),
                          true,
                        )
                      }
                      options={[
                        { value: "dome_canopy", label: "Dome Bowl" },
                        { value: "flat_canopy", label: "Flat Collar" },
                        { value: "side_tunnel", label: "Side Tunnel" },
                      ]}
                    />
                    <Field label="Reflectance">
                      <Slider
                        value={activeModifier.reflectance}
                        min={0.3}
                        max={0.98}
                        step={0.02}
                        readout={`${(activeModifier.reflectance * 100).toFixed(0)}%`}
                        onValueChange={(v) =>
                          updateScene((prev) => ({
                            ...prev,
                            lighting: {
                              ...prev.lighting,
                              modifiers: [{ ...activeModifier, reflectance: v }],
                            },
                          }))
                        }
                        onValueCommit={() => updateScene((prev) => prev, true)}
                        aria-label="Reflector reflectance"
                      />
                    </Field>
                    <Field label="Reflector Radius (mm)">
                      <Slider
                        value={activeModifier.radius_m * 1000}
                        min={80}
                        max={320}
                        step={5}
                        readout={`${(activeModifier.radius_m * 1000).toFixed(0)} mm`}
                        onValueChange={(v) =>
                          updateScene((prev) => ({
                            ...prev,
                            lighting: {
                              ...prev.lighting,
                              modifiers: [{ ...activeModifier, radius_m: v / 1000 }],
                            },
                          }))
                        }
                        onValueCommit={() => updateScene((prev) => prev, true)}
                        aria-label="Reflector radius"
                      />
                    </Field>
                    <div className="flex items-center justify-between gap-2 pt-0.5">
                      <Switch
                        checked={activeModifier.block_direct_light}
                        onCheckedChange={(v) =>
                          updateScene(
                            (prev) => ({
                              ...prev,
                              lighting: {
                                ...prev.lighting,
                                modifiers: [{ ...activeModifier, block_direct_light: v }],
                              },
                            }),
                            true,
                          )
                        }
                        label="Block Direct"
                      />
                      <Button
                        size="sm"
                        variant="secondary"
                        onClick={() =>
                          void applyLayoutPatch({
                            aim_mode: "axial",
                            tilt_ry_deg: activeModifier.shape === "side_tunnel" ? 70 : 78,
                            tilt_rx_deg: 0,
                          })
                        }
                      >
                        Aim into Dome
                      </Button>
                    </div>
                  </div>
                )}

                {activeModifier?.kind === "baffle" && (
                  <div className="flex flex-col gap-1.5 rounded-control border border-line bg-ground/60 p-2">
                    <Field label="Baffle Inner Radius (mm)">
                      <Slider
                        value={activeModifier.inner_radius_m * 1000}
                        min={20}
                        max={180}
                        step={2}
                        readout={`${(activeModifier.inner_radius_m * 1000).toFixed(0)} mm`}
                        onValueChange={(v) =>
                          updateScene((prev) => ({
                            ...prev,
                            lighting: {
                              ...prev.lighting,
                              modifiers: [
                                {
                                  ...activeModifier,
                                  inner_radius_m: v / 1000,
                                  outer_radius_m: Math.max(v / 1000 + 0.015, activeModifier.outer_radius_m),
                                },
                              ],
                            },
                          }))
                        }
                        onValueCommit={() => updateScene((prev) => prev, true)}
                        aria-label="Baffle inner radius"
                      />
                    </Field>
                    <Field label="Baffle Height Z (mm)">
                      <Slider
                        value={activeModifier.z_max_m * 1000}
                        min={15}
                        max={160}
                        step={5}
                        readout={`${(activeModifier.z_max_m * 1000).toFixed(0)} mm`}
                        onValueChange={(v) =>
                          updateScene((prev) => ({
                            ...prev,
                            lighting: {
                              ...prev.lighting,
                              modifiers: [{ ...activeModifier, z_max_m: v / 1000 }],
                            },
                          }))
                        }
                        onValueCommit={() => updateScene((prev) => prev, true)}
                        aria-label="Baffle height"
                      />
                    </Field>
                  </div>
                )}
              </div>
            </Section>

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

            <Disclosure summary="Annular Station & 8×2 Channels" defaultOpen={false}>
              <div className="mt-2 flex flex-col gap-2">
                <div className="text-[10px] leading-snug text-fg-subtle">
                  {stationDesign.name} · {stationDesign.led_array.n_sectors} sectors ×{" "}
                  {stationDesign.led_array.banks.length} banks (
                  {stationDesign.led_array.banks[0]?.wavelength_nm ?? 405} nm)
                </div>
                <Field label="3D Station Overlay">
                  <SegmentedControl
                    value={stationOverlayMode}
                    onValueChange={(v) =>
                      setStationOverlayMode(
                        v as "none" | "exclusion_margin" | "glare_sensitivity" | "volume_slices",
                      )
                    }
                    options={[
                      { value: "none", label: "Off" },
                      { value: "exclusion_margin", label: "Exclusion" },
                      { value: "glare_sensitivity", label: "Glare" },
                      { value: "volume_slices", label: "3D Volume" },
                    ]}
                  />
                </Field>
                <div className="grid grid-cols-2 gap-1.5">
                  <Button
                    size="sm"
                    variant="secondary"
                    disabled={loadingStationAnalysis}
                    onClick={() => void refreshStationAnalysis()}
                  >
                    {loadingStationAnalysis ? "Analysing..." : "Analyze Station"}
                  </Button>
                  <Button
                    size="sm"
                    variant="primary"
                    onClick={() => applyStationDesignToStudio(stationDesign, stationDrives)}
                  >
                    Apply to Scene
                  </Button>
                </div>
                <div className="grid grid-cols-4 gap-1">
                  {stationDrives.slice(0, 16).map((drv, idx) => (
                    <div
                      key={idx}
                      className="rounded border border-line bg-raised px-1.5 py-1 text-center font-mono text-[9px] text-fg-muted"
                    >
                      Ch{idx}: {(drv * 100).toFixed(0)}%
                    </div>
                  ))}
                </div>
              </div>
            </Disclosure>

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
                      <Field
                        label="Beam Angle FWHM (°)"
                        annotation={
                          <Tooltip content="Full width at half maximum of the LED emission cone (narrower = more focused spot, wider = softer flood)">
                            <span className="cursor-help underline decoration-dotted">?</span>
                          </Tooltip>
                        }
                      >
                        <NumberInput
                          value={genFwhm}
                          onValueChange={(v) => v !== null && setGenFwhm(v)}
                          min={10}
                          max={150}
                        />
                      </Field>
                    </div>
                    <Field
                      label="Emitter Die Radius (mm)"
                      annotation={
                        <Tooltip content="Physical glowing LED die or exit optic radius. Bare SMD LED ≈ 1.5 mm gives sharp mirror hotspots; diffused optic ≈ 15–25 mm softens glare">
                          <span className="cursor-help underline decoration-dotted">?</span>
                        </Tooltip>
                      }
                    >
                      <NumberInput
                        value={Number((scene.lighting.sources[0]?.emitter_radius_mm ?? 1.5).toFixed(2))}
                        min={0}
                        max={60}
                        step={0.5}
                        onValueChange={(v) => {
                          if (v === null) return;
                          updateScene(
                            (prev) => ({
                              ...prev,
                              lighting: {
                                ...prev.lighting,
                                ...(prev.lighting.layout_params
                                  ? {
                                      layout_params: {
                                        ...prev.lighting.layout_params,
                                        emitter_radius_mm: Math.max(0, v),
                                      },
                                    }
                                  : {}),
                                sources: prev.lighting.sources.map((s) => ({
                                  ...s,
                                  emitter_radius_mm: Math.max(0, v),
                                })),
                              },
                            }),
                            true,
                          );
                        }}
                      />
                    </Field>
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
                <div className="flex items-center gap-1">
                  <Button
                    size="sm"
                    variant="ghost"
                    title="Set focus distance to active target center"
                    onClick={() => {
                      const cam3d = irradianceData?.cameras_3d.find((c) => c.id === activeCam.id);
                      const cPos = cam3d?.world_se3_cam.translation ?? [0, 0, 0];
                      const tPos = scene.active_pose.translation;
                      const distM = Math.max(
                        0.05,
                        Math.hypot(tPos[0] - cPos[0], tPos[1] - cPos[1], tPos[2] - cPos[2]),
                      );
                      updateScene(
                        (prev) => ({
                          ...prev,
                          rig: {
                            ...prev.rig,
                            cameras: prev.rig.cameras.map((c) =>
                              c.id === activeCam.id
                                ? { ...c, focus_distance_m: Number(distM.toFixed(4)) }
                                : c,
                            ),
                          },
                        }),
                        true,
                      );
                    }}
                  >
                    Focus Z
                  </Button>
                  <Button
                    size="sm"
                    variant="secondary"
                    onClick={() => void autoExposeActiveCamera()}
                    disabled={loadingAutoExpose}
                  >
                    <Wand2 className="size-3" />
                    {loadingAutoExpose ? "Solving…" : "Auto-Exp"}
                  </Button>
                </div>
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

                <Field label="Focus Distance (mm)">
                  <Slider
                    value={activeCam.focus_distance_m * 1000}
                    min={50}
                    max={1200}
                    step={5}
                    readout={`${(activeCam.focus_distance_m * 1000).toFixed(0)} mm`}
                    onValueChange={(v) =>
                      updateScene((prev) => ({
                        ...prev,
                        rig: {
                          ...prev.rig,
                          cameras: prev.rig.cameras.map((c) =>
                            c.id === activeCam.id ? { ...c, focus_distance_m: v / 1000 } : c,
                          ),
                        },
                      }))
                    }
                    onValueCommit={() => updateScene((prev) => prev, true)}
                    aria-label="Camera focus distance"
                  />
                </Field>

                <Field label="Aperture (f/#)">
                  <ChoiceGroup
                    columns={6}
                    ariaLabel="Lens aperture f-number"
                    value={
                      ["2", "2.8", "4", "5.6", "8", "11"].find(
                        (s) => Math.abs(Number(s) - activeCam.f_number.value) < 0.15,
                      ) ?? ""
                    }
                    onValueChange={(v) =>
                      updateScene(
                        (prev) => ({
                          ...prev,
                          rig: {
                            ...prev.rig,
                            cameras: prev.rig.cameras.map((c) =>
                              c.id === activeCam.id
                                ? { ...c, f_number: { ...c.f_number, value: Number(v) } }
                                : c,
                            ),
                          },
                        }),
                        true,
                      )
                    }
                    options={APERTURE_OPTIONS}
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

                <div className="flex items-center justify-between gap-2 pt-0.5">
                  <Switch
                    checked={showFocusPlane}
                    onCheckedChange={setShowFocusPlane}
                    label="3D DoF Wedge"
                  />
                  <Switch
                    checked={activeCam.enable_dof}
                    onCheckedChange={(v) =>
                      updateScene(
                        (prev) => ({
                          ...prev,
                          rig: {
                            ...prev.rig,
                            cameras: prev.rig.cameras.map((c) =>
                              c.id === activeCam.id ? { ...c, enable_dof: v } : c,
                            ),
                          },
                        }),
                        true,
                      )
                    }
                    label="DoF Blur"
                  />
                </div>

                {(() => {
                  const fovH =
                    (2 * Math.atan(activeCam.width_px / (2 * Math.max(activeCam.fx, 1))) * 180) /
                    Math.PI;
                  const fovV =
                    (2 * Math.atan(activeCam.height_px / (2 * Math.max(activeCam.fy, 1))) * 180) /
                    Math.PI;
                  const cam3d = irradianceData?.cameras_3d.find((c) => c.id === activeCam.id);
                  const rm = renderData?.camera_id === activeCam.id ? renderData.metrics : null;
                  return (
                    <div className="rounded-control border border-line bg-ground/60 px-2 py-1 font-mono text-[10px] text-fg-muted">
                      FOV {fovH.toFixed(1)}°×{fovV.toFixed(1)}°
                      {cam3d && (
                        <>
                          {" "}
                          · DoF {(cam3d.dof_near_m * 1000).toFixed(0)}–
                          {cam3d.dof_far_m !== null
                            ? `${(cam3d.dof_far_m * 1000).toFixed(0)} mm`
                            : "∞"}
                          {" · "}σdiff {cam3d.diffraction_sigma_px.toFixed(2)}px
                          {cam3d.has_scheimpflug ? ` · PoSF ${cam3d.posf_tilt_deg.toFixed(1)}°` : ""}
                        </>
                      )}
                      {rm?.max_coc_px !== undefined && (
                        <>
                          {" · "}CoC max {rm.max_coc_px.toFixed(1)}px ({((rm.in_focus_fraction ?? 1) * 100).toFixed(0)}% sharp)
                        </>
                      )}
                    </div>
                  );
                })()}
              </div>
            </Section>

            {uiMode === "expert" && (
              <>
                <Section
                  title="Optical System & Sensor"
                  actions={
                    scene.rig.cameras.length > 1 ? (
                      <Button
                        size="sm"
                        variant="ghost"
                        onClick={() =>
                          updateScene(
                            (prev) => ({
                              ...prev,
                              rig: {
                                ...prev.rig,
                                cameras: prev.rig.cameras.map((c) => ({
                                  ...c,
                                  focal_length_mm: { ...activeCam.focal_length_mm },
                                  fx: activeCam.fx,
                                  fy: activeCam.fy,
                                  f_number: { ...activeCam.f_number },
                                  focus_distance_m: activeCam.focus_distance_m,
                                  pixel_pitch_um: { ...activeCam.pixel_pitch_um },
                                  psf_sigma_px: { ...activeCam.psf_sigma_px },
                                  enable_dof: activeCam.enable_dof,
                                })),
                              },
                            }),
                            true,
                          )
                        }
                      >
                        Sync to All
                      </Button>
                    ) : undefined
                  }
                >
                  <div className="grid grid-cols-3 gap-1.5">
                    <Field label="Focal (mm)">
                      <NumberInput
                        value={Number(activeCam.focal_length_mm.value.toFixed(2))}
                        min={2}
                        max={200}
                        step={0.5}
                        onValueChange={(v) => {
                          if (v === null || v <= 0.5) return;
                          updateScene(
                            (prev) => ({
                              ...prev,
                              rig: {
                                ...prev.rig,
                                cameras: prev.rig.cameras.map((c) => {
                                  if (c.id !== activeCam.id) return c;
                                  const fPx = (v * 1000) / Math.max(c.pixel_pitch_um.value, 0.1);
                                  return {
                                    ...c,
                                    focal_length_mm: { ...c.focal_length_mm, value: v },
                                    fx: fPx,
                                    fy: fPx,
                                  };
                                }),
                              },
                            }),
                            true,
                          );
                        }}
                      />
                    </Field>
                    <Field label="f-number">
                      <NumberInput
                        value={Number(activeCam.f_number.value.toFixed(2))}
                        min={1.2}
                        max={22}
                        step={0.2}
                        onValueChange={(v) => {
                          if (v === null || v < 0.8) return;
                          updateScene(
                            (prev) => ({
                              ...prev,
                              rig: {
                                ...prev.rig,
                                cameras: prev.rig.cameras.map((c) =>
                                  c.id === activeCam.id
                                    ? { ...c, f_number: { ...c.f_number, value: v } }
                                    : c,
                                ),
                              },
                            }),
                            true,
                          );
                        }}
                      />
                    </Field>
                    <Field label="Pupil mag. m_p">
                      <NumberInput
                        value={Number((activeCam.pupil_magnification?.value ?? 1).toFixed(2))}
                        min={0.3}
                        max={4}
                        step={0.1}
                        onValueChange={(v) => {
                          if (v === null || v <= 0) return;
                          updateScene(
                            (prev) => ({
                              ...prev,
                              rig: {
                                ...prev.rig,
                                cameras: prev.rig.cameras.map((c) =>
                                  c.id === activeCam.id
                                    ? {
                                        ...c,
                                        pupil_magnification: {
                                          ...(c.pupil_magnification ?? { provenance: "assumed" as const }),
                                          value: v,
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
                    <Field label="Pitch (µm)">
                      <NumberInput
                        value={Number(activeCam.pixel_pitch_um.value.toFixed(2))}
                        min={1.0}
                        max={20.0}
                        step={0.05}
                        onValueChange={(v) => {
                          if (v === null || v <= 0.2) return;
                          updateScene(
                            (prev) => ({
                              ...prev,
                              rig: {
                                ...prev.rig,
                                cameras: prev.rig.cameras.map((c) => {
                                  if (c.id !== activeCam.id) return c;
                                  const fPx = (c.focal_length_mm.value * 1000) / v;
                                  return {
                                    ...c,
                                    pixel_pitch_um: { ...c.pixel_pitch_um, value: v },
                                    fx: fPx,
                                    fy: fPx,
                                  };
                                }),
                              },
                            }),
                            true,
                          );
                        }}
                      />
                    </Field>
                    <Field label="Floor σ (px)">
                      <NumberInput
                        value={Number(activeCam.psf_sigma_px.value.toFixed(2))}
                        min={0}
                        max={5}
                        step={0.05}
                        onValueChange={(v) => {
                          if (v === null || v < 0) return;
                          updateScene(
                            (prev) => ({
                              ...prev,
                              rig: {
                                ...prev.rig,
                                cameras: prev.rig.cameras.map((c) =>
                                  c.id === activeCam.id
                                    ? { ...c, psf_sigma_px: { ...c.psf_sigma_px, value: v } }
                                    : c,
                                ),
                              },
                            }),
                            true,
                          );
                        }}
                      />
                    </Field>
                    <Field label="Width (px)">
                      <NumberInput
                        value={activeCam.width_px}
                        min={120}
                        max={4096}
                        step={16}
                        onValueChange={(v) => {
                          if (v === null) return;
                          const wPx = Math.max(120, Math.round(v));
                          updateScene(
                            (prev) => ({
                              ...prev,
                              rig: {
                                ...prev.rig,
                                cameras: prev.rig.cameras.map((c) =>
                                  c.id === activeCam.id
                                    ? { ...c, width_px: wPx, cx: wPx * 0.5 }
                                    : c,
                                ),
                              },
                            }),
                            true,
                          );
                        }}
                      />
                    </Field>
                    <Field label="Height (px)">
                      <NumberInput
                        value={activeCam.height_px}
                        min={120}
                        max={4096}
                        step={16}
                        onValueChange={(v) => {
                          if (v === null) return;
                          const hPx = Math.max(120, Math.round(v));
                          updateScene(
                            (prev) => ({
                              ...prev,
                              rig: {
                                ...prev.rig,
                                cameras: prev.rig.cameras.map((c) =>
                                  c.id === activeCam.id
                                    ? { ...c, height_px: hPx, cy: hPx * 0.5 }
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
                </Section>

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
                                            type: "scheimpflug",
                                            tilt_x: (v * Math.PI) / 180,
                                            tilt_y: (tiltYDeg * Math.PI) / 180,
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
                                            type: "scheimpflug",
                                            tilt_x: (tiltXDeg * Math.PI) / 180,
                                            tilt_y: (v * Math.PI) / 180,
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
                      <Switch
                        checked={renderOptions.apply_cover_parallax}
                        onCheckedChange={(v) =>
                          setRenderOptions({ ...renderOptions, apply_cover_parallax: v })
                        }
                        label="Cover Refr."
                      />
                    </div>
                    {(() => {
                      const dof = activeCam.dof_model ?? DEFAULT_DOF_MODEL;
                      const updateDof = (patch: Partial<DofModelConfig>, refresh = false) =>
                        updateScene(
                          (prev) => ({
                            ...prev,
                            rig: {
                              ...prev.rig,
                              cameras: prev.rig.cameras.map((c) =>
                                c.id === activeCam.id
                                  ? { ...c, dof_model: { ...(c.dof_model ?? DEFAULT_DOF_MODEL), ...patch } }
                                  : c,
                              ),
                            },
                          }),
                          refresh,
                        );
                      return (
                        <div className="flex flex-col gap-1.5 border-t border-line pt-2">
                          <Field label="Defocus Kernel">
                            <ChoiceGroup<PsfKernelKind>
                              columns={2}
                              ariaLabel="Defocus PSF kernel"
                              value={dof.psf_kernel}
                              onValueChange={(psf_kernel) => updateDof({ psf_kernel }, true)}
                              options={[
                                { value: "pillbox_disk", label: "Pillbox Disk" },
                                { value: "gaussian", label: "Gaussian" },
                              ]}
                            />
                          </Field>
                          <div className="grid grid-cols-2 gap-1.5">
                            <Field label="Detector Ratio k_d">
                              <NumberInput
                                value={Number(dof.detector_ratio.toFixed(2))}
                                min={0.2}
                                max={3.0}
                                step={0.02}
                                onValueChange={(v) => v !== null && updateDof({ detector_ratio: v }, true)}
                              />
                            </Field>
                            <Field label="Tilt Blur Gain">
                              <NumberInput
                                value={Number(dof.oblique_tilt_blur_gain.toFixed(2))}
                                min={0}
                                max={4.0}
                                step={0.1}
                                onValueChange={(v) =>
                                  v !== null && updateDof({ oblique_tilt_blur_gain: v }, true)
                                }
                              />
                            </Field>
                            <Field label="Corner Aberr. (px)">
                              <NumberInput
                                value={Number(dof.field_aberration_px.toFixed(2))}
                                min={0}
                                max={4.0}
                                step={0.05}
                                onValueChange={(v) =>
                                  v !== null && updateDof({ field_aberration_px: v }, true)
                                }
                              />
                            </Field>
                            <Field label="DoF Limit (px)">
                              <NumberInput
                                value={Number(dof.coc_criterion_px.toFixed(2))}
                                min={0.3}
                                max={8.0}
                                step={0.1}
                                onValueChange={(v) =>
                                  v !== null && updateDof({ coc_criterion_px: v }, true)
                                }
                              />
                            </Field>
                          </div>
                        </div>
                      );
                    })()}
                  </div>
                </Section>
              </>
            )}
          </div>
        )}
      </div>
    </div>
  );
}
