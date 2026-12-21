import { create } from "zustand";
import { toast } from "@vitavision/ui";
import { api } from "../api/client";
import { upgradeLegacyScene } from "../api/legacy";
import type {
  AnnularStationDesign,
  BrdfEvalReport,
  CalibrationSetupItem,
  CompareResponse,
  ExclusionReport,
  IrradianceResponse,
  LightSource,
  LightingLayout,
  MaterialPreset,
  PolarizationState,
  PresetSummary,
  RenderOptions,
  RenderResponse,
  RigPriority,
  RigStationInput,
  SceneConfig,
  StationEnvelopeConstraints,
  StationOptimizationRequest,
  StationOptimizationResult,
  StationVerifyResponse,
  SuiteIntegralMetrics,
  SweepResponse,
  SystemOptimizationRequest,
  SystemOptimizationResult,
  TargetMaterial,
  VolumeIlluminationField,
} from "../types/api";

export type WorkspaceTab = "studio" | "station" | "surface" | "sweep" | "fleet" | "optimize" | "compare";

const WORKSPACE_TABS: readonly WorkspaceTab[] = ["studio", "station", "surface", "sweep", "fleet", "optimize", "compare"];

/** The tab a link opens on (`?tab=station`, as etendue's studio frames the Station tab), else Studio. */
export function initialWorkspaceTab(): WorkspaceTab {
  try {
    const tab = new URLSearchParams(window.location.search).get("tab");
    return WORKSPACE_TABS.find((t) => t === tab) ?? "studio";
  } catch {
    return "studio";
  }
}
export type AnalysisTab = "irradiance" | "camera";
export type UiMode = "simple" | "expert";
export type SurfacePolMode = "unpolarized" | "parallel" | "cross";
export type StationOverlayMode =
  | "none"
  | "volume_slices"
  | "exclusion_margin"
  | "glare_sensitivity"
  | "drive_glare";

export interface CustomPresetRecord {
  id: string;
  name: string;
  description: string;
  scene: SceneConfig;
  updatedAt: string;
}

const CUSTOM_PRESETS_KEY = "calib-light-custom-presets-v1";

function readCustomPresets(): CustomPresetRecord[] {
  try {
    const raw = localStorage.getItem(CUSTOM_PRESETS_KEY);
    if (!raw) return [];
    const parsed = JSON.parse(raw) as CustomPresetRecord[];
    // Presets saved by older Studio builds carry pre-version-2 names.
    return Array.isArray(parsed) ? parsed.map((p) => ({ ...p, scene: upgradeLegacyScene(p.scene) })) : [];
  } catch {
    return [];
  }
}

function writeCustomPresets(items: CustomPresetRecord[]) {
  try {
    localStorage.setItem(CUSTOM_PRESETS_KEY, JSON.stringify(items));
  } catch {
    // ignore storage quota errors
  }
}

export interface SurfaceParams {
  incidentDeg: number;
  viewDeg: number;
  wavelengthNm: number;
  polMode: SurfacePolMode;
  logScale: boolean;
}

function polStatesForMode(mode: SurfacePolMode): {
  source_pol: PolarizationState;
  camera_pol: PolarizationState;
} {
  if (mode === "parallel") {
    return { source_pol: "linear_vertical", camera_pol: "linear_vertical" };
  }
  if (mode === "cross") {
    return { source_pol: "linear_vertical", camera_pol: "linear_horizontal" };
  }
  return { source_pol: "unpolarized", camera_pol: "unpolarized" };
}

interface CalibLightState {
  presets: PresetSummary[];
  builtinScenes: Record<string, SceneConfig>;
  customPresets: CustomPresetRecord[];
  materialPresets: MaterialPreset[];
  activePresetId: string;
  scene: SceneConfig | null;
  baselineScene: SceneConfig | null;
  activeCameraId: string;
  workspaceTab: WorkspaceTab;
  analysisTab: AnalysisTab;
  uiMode: UiMode;
  keepTargetOnRigSwitch: boolean;
  showSweepEnvelope: boolean;
  showFocusPlane: boolean;
  runDetectorOnRender: boolean;
  runDetectorOnSweep: boolean;
  renderOptions: RenderOptions;
  irradianceData: IrradianceResponse | null;
  renderData: RenderResponse | null;
  sweepData: SweepResponse | null;
  compareData: CompareResponse | null;

  // Multi-device Fleet state
  fleetSetupIds: string[];
  fleetWeights: Record<string, number>;
  fleetAutoExpose: boolean;
  fleetUseExact: boolean;
  fleetResult: SuiteIntegralMetrics | null;

  // System Optimizer state
  optResult: SystemOptimizationResult | null;

  // Annular Station Study, Work Volume, Exclusion & 3D Volumetric Field state
  stationDesign: AnnularStationDesign;
  stationDrives: number[];
  stationEnvelope: StationEnvelopeConstraints | null;
  stationExclusion: ExclusionReport | null;
  stationVolumeField: VolumeIlluminationField | null;
  stationOverlayMode: StationOverlayMode;
  stationOptJobId: string | null;
  stationOptStatus: string | null;
  stationOptResult: StationOptimizationResult | null;
  stationVerifyResult: StationVerifyResponse | null;
  loadingStationAnalysis: boolean;

  // Surface / BRDF Lab sandbox state (applied explicitly to Studio)
  surfaceMaterial: TargetMaterial | null;
  surfaceParams: SurfaceParams;
  surfaceEval: BrdfEvalReport | null;

  loadingPresets: boolean;
  loadingIrradiance: boolean;
  loadingRender: boolean;
  loadingSweep: boolean;
  loadingCompare: boolean;
  loadingFleet: boolean;
  loadingSystemOpt: boolean;
  loadingSurfaceEval: boolean;
  loadingOptimize: boolean;
  loadingAutoExpose: boolean;
  error: string | null;

  init: () => Promise<void>;
  loadPreset: (id: string) => Promise<void>;
  saveCustomPreset: (name: string, description: string, scene?: SceneConfig) => string;
  updateCustomPreset: (id: string, name: string, description: string, scene: SceneConfig) => void;
  deleteCustomPreset: (id: string) => void;
  loadSetupWithCurrentLight: (setupId: string) => Promise<void>;
  setScene: (scene: SceneConfig, refreshRender?: boolean) => void;
  updateScene: (updater: (prev: SceneConfig) => SceneConfig, refreshRender?: boolean) => void;
  setActiveCameraId: (id: string) => void;
  setWorkspaceTab: (tab: WorkspaceTab) => void;
  setAnalysisTab: (tab: AnalysisTab) => void;
  setUiMode: (mode: UiMode) => void;
  setKeepTargetOnRigSwitch: (v: boolean) => void;
  setShowSweepEnvelope: (v: boolean) => void;
  setShowFocusPlane: (v: boolean) => void;
  setRunDetectorOnRender: (v: boolean) => void;
  setRunDetectorOnSweep: (v: boolean) => void;
  setRenderOptions: (opts: RenderOptions) => void;
  refreshIrradiance: () => Promise<void>;
  refreshRender: () => Promise<void>;
  runSweep: () => Promise<void>;
  pinBaseline: () => void;
  runCompare: (cameraId?: string) => Promise<void>;
  optimizeGroups: () => Promise<void>;
  autoExposeActiveCamera: () => Promise<void>;

  toggleFleetSetup: (id: string) => void;
  setFleetWeight: (id: string, weight: number) => void;
  setFleetAutoExpose: (v: boolean) => void;
  setFleetUseExact: (v: boolean) => void;
  buildFleetSetupItems: () => Promise<CalibrationSetupItem[]>;
  runFleetEval: () => Promise<void>;

  runSystemOptimize: (req: SystemOptimizationRequest) => Promise<void>;
  applyOptimizedLighting: (lighting?: LightingLayout) => void;
  compareOptimizedLighting: (lighting?: LightingLayout) => void;

  setStationOverlayMode: (mode: StationOverlayMode) => void;
  setStationDesign: (design: AnnularStationDesign, drives?: number[]) => void;
  refreshStationAnalysis: () => Promise<void>;
  deriveMultiRigWorkVolume: (
    primaryPresetIds: string[],
    secondaryPresetIds: string[],
  ) => Promise<{ envelope: StationEnvelopeConstraints; rigInputs: RigStationInput[] } | null>;
  startStationOptimize: (req: StationOptimizationRequest) => Promise<void>;
  cancelStationOptimize: () => Promise<void>;
  verifyStationFinalist: (rankIdx?: number) => Promise<void>;
  applyStationDesignToStudio: (design: AnnularStationDesign, drives?: number[]) => void;

  setSurfaceMaterial: (mat: TargetMaterial) => void;
  setSurfaceParams: (patch: Partial<SurfaceParams>) => void;
  refreshSurfaceEval: () => Promise<void>;
  applySurfaceMaterialToStudio: () => void;
  resetSurfaceFromStudio: () => void;
}

let irrTimer: ReturnType<typeof setTimeout> | null = null;
let renderTimer: ReturnType<typeof setTimeout> | null = null;
let surfaceTimer: ReturnType<typeof setTimeout> | null = null;

export const useCalibLightStore = create<CalibLightState>((set, get) => ({
  presets: [],
  builtinScenes: {},
  customPresets: readCustomPresets(),
  materialPresets: [],
  activePresetId: "upward_eink_mono",
  scene: null,
  baselineScene: null,
  activeCameraId: "cam_0",
  workspaceTab: initialWorkspaceTab(),
  analysisTab: "camera",
  uiMode: "simple",
  keepTargetOnRigSwitch: false,
  showSweepEnvelope: false,
  showFocusPlane: false,
  runDetectorOnRender: true,
  runDetectorOnSweep: false,
  renderOptions: {
    supersample: 2,
    add_noise: true,
    seed: 42,
    apply_psf: true,
    apply_cover_parallax: false,
  },
  irradianceData: null,
  renderData: null,
  sweepData: null,
  compareData: null,

  fleetSetupIds: [],
  fleetWeights: {},
  fleetAutoExpose: true,
  fleetUseExact: false,
  fleetResult: null,
  optResult: null,

  stationDesign: {
    id: "annular_bowl_405",
    name: "Indirect Annular Bowl (405 nm, 8x2)",
    mount: { kind: "rig" },
    family: {
      kind: "annular_bowl",
      inner_radius_m: 0.134,
      outer_radius_m: 0.255,
      base_z_m: 0.008,
      rise_m: 0.088,
      exponent_p: 1.65,
    },
    material: {
      id: "ptfe_spectralon",
      name: "PTFE / Spectralon",
      reflectance_curve: {
        value: {
          points: [
            [365, 0.94],
            [405, 0.955],
            [525, 0.98],
            [850, 0.985],
          ],
        },
        provenance: "datasheet",
      },
      scatter_fwhm_deg: 120,
      depolarizing: true,
      output_polarizer: "unpolarized",
    },
    baffle: {
      enabled: true,
      inner_radius_m: 0.120,
      outer_radius_m: 0.125,
      z_bottom_m: -0.01,
      z_top_m: 0.068,
      overhang_inner_m: 0.0,
      reflectance: 0.03,
    },
    led_array: {
      n_sectors: 8,
      rotate_rz_deg: 0,
      banks: [
        {
          bank_id: "b0_low",
          radius_m: 0.130,
          z_m: 0.022,
          aim_elevation_deg: 18,
          aim_azimuth_offset_deg: 0,
          fwhm_deg: 45,
          wavelength_nm: 405,
          max_optical_power_w_per_led: { value: 1.0, provenance: "assumed" },
          electrical_efficiency_opt_per_elec: { value: 0.35, provenance: "assumed" },
          emitter_radius_mm: 1.8,
          polarization: "unpolarized",
        },
        {
          bank_id: "b1_high",
          radius_m: 0.130,
          z_m: 0.036,
          aim_elevation_deg: 34,
          aim_azimuth_offset_deg: 0,
          fwhm_deg: 45,
          wavelength_nm: 405,
          max_optical_power_w_per_led: { value: 1.0, provenance: "assumed" },
          electrical_efficiency_opt_per_elec: { value: 0.35, provenance: "assumed" },
          emitter_radius_mm: 1.8,
          polarization: "unpolarized",
        },
      ],
    },
    quadrature: { n_radial: 6, n_azimuth: 32 },
    holder_radius_m: 0.118,
    holder_z_min_m: -0.055,
    holder_z_max_m: -0.004,
    transport_mode: "physical_visibility",
  },
  stationDrives: Array.from({ length: 16 }, () => 0.75),
  stationEnvelope: null,
  stationExclusion: null,
  stationVolumeField: null,
  stationOverlayMode: "none",
  stationOptJobId: null,
  stationOptStatus: null,
  stationOptResult: null,
  stationVerifyResult: null,
  loadingStationAnalysis: false,

  surfaceMaterial: null,
  surfaceParams: {
    incidentDeg: 30,
    viewDeg: -30,
    wavelengthNm: 525,
    polMode: "unpolarized",
    logScale: false,
  },
  surfaceEval: null,

  loadingPresets: false,
  loadingIrradiance: false,
  loadingRender: false,
  loadingSweep: false,
  loadingCompare: false,
  loadingFleet: false,
  loadingSystemOpt: false,
  loadingSurfaceEval: false,
  loadingOptimize: false,
  loadingAutoExpose: false,
  error: null,

  init: async () => {
    set({ loadingPresets: true, error: null });
    try {
      const [presets, materialPresets] = await Promise.all([
        api.listPresets(),
        api.listMaterialPresets(),
      ]);
      const firstId = presets[0]?.id ?? "upward_eink_mono";
      const allIds = presets.map((p) => p.id);
      set((s) => ({
        presets,
        materialPresets,
        activePresetId: firstId,
        loadingPresets: false,
        fleetSetupIds: s.fleetSetupIds.length > 0 ? s.fleetSetupIds : allIds,
      }));
      await get().loadPreset(firstId);
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      set({ loadingPresets: false, error: msg });
      toast({ title: "Failed to connect to CalibLight server", description: msg, tone: "error" });
    }
  },

  loadPreset: async (id: string) => {
    set({ loadingIrradiance: true, loadingRender: true, error: null });
    try {
      const custom = get().customPresets.find((c) => c.id === id);
      const loaded = custom ? structuredClone(custom.scene) : await api.getPreset(id);
      if (!custom) {
        set((s) => ({
          builtinScenes: { ...s.builtinScenes, [id]: structuredClone(loaded) },
        }));
      }
      const prevScene = get().scene;
      const scene =
        get().keepTargetOnRigSwitch && prevScene
          ? { ...loaded, target: structuredClone(prevScene.target) }
          : loaded;
      const firstCam = scene.rig.cameras[0]?.id ?? "cam_0";
      const ledWl = scene.lighting.sources[0]?.wavelength_nm ?? 525;
      set((s) => ({
        activePresetId: id,
        scene,
        baselineScene: structuredClone(scene),
        activeCameraId: firstCam,
        sweepData: null,
        compareData: null,
        surfaceMaterial: s.surfaceMaterial ?? structuredClone(scene.target.material),
        surfaceParams: s.surfaceMaterial
          ? s.surfaceParams
          : { ...s.surfaceParams, wavelengthNm: ledWl },
      }));
      await Promise.all([
        get().refreshIrradiance(),
        get().refreshRender(),
        get().refreshSurfaceEval(),
      ]);
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      set({ loadingIrradiance: false, loadingRender: false, error: msg });
      toast({ title: "Failed to load preset", description: msg, tone: "error" });
    }
  },

  saveCustomPreset: (name, description, sceneOverride) => {
    const src = sceneOverride ?? get().scene;
    const id = `custom_${Date.now()}`;
    if (!src) return id;
    const nextScene: SceneConfig = {
      ...structuredClone(src),
      name,
      description,
    };
    const rec: CustomPresetRecord = {
      id,
      name,
      description,
      scene: nextScene,
      updatedAt: new Date().toISOString(),
    };
    const nextList = [...get().customPresets, rec];
    writeCustomPresets(nextList);
    set((s) => ({
      customPresets: nextList,
      activePresetId: id,
      scene: structuredClone(nextScene),
      fleetSetupIds: s.fleetSetupIds.includes(id) ? s.fleetSetupIds : [...s.fleetSetupIds, id],
    }));
    toast({ title: `Saved custom preset: ${name}`, tone: "success" });
    return id;
  },

  updateCustomPreset: (id, name, description, scene) => {
    const nextScene: SceneConfig = { ...structuredClone(scene), name, description };
    const nextList = get().customPresets.map((c) =>
      c.id === id
        ? { ...c, name, description, scene: nextScene, updatedAt: new Date().toISOString() }
        : c,
    );
    writeCustomPresets(nextList);
    set((s) => ({
      customPresets: nextList,
      ...(s.activePresetId === id ? { scene: structuredClone(nextScene) } : {}),
    }));
    toast({ title: `Updated preset: ${name}`, tone: "success" });
  },

  deleteCustomPreset: (id) => {
    const nextList = get().customPresets.filter((c) => c.id !== id);
    writeCustomPresets(nextList);
    set((s) => ({
      customPresets: nextList,
      fleetSetupIds: s.fleetSetupIds.filter((fid) => fid !== id),
      activePresetId: s.activePresetId === id ? (s.presets[0]?.id ?? "upward_eink_mono") : s.activePresetId,
    }));
    toast({ title: "Deleted custom preset", tone: "info" });
  },

  loadSetupWithCurrentLight: async (setupId: string) => {
    const currentLight = get().scene?.lighting;
    if (!currentLight) return;
    const items = await get().buildFleetSetupItems();
    const match = items.find((i) => i.id === setupId);
    if (!match) return;
    const nextScene: SceneConfig = {
      ...structuredClone(match.scene),
      lighting: structuredClone(currentLight),
    };
    set({
      activePresetId: setupId,
      workspaceTab: "studio",
      analysisTab: "camera",
    });
    get().setScene(nextScene, true);
    toast({ title: `Loaded ${match.name} with shared light`, tone: "info" });
  },

  setScene: (scene, refreshRender = false) => {
    const camStillExists = scene.rig.cameras.some((c) => c.id === get().activeCameraId);
    const nextCam = camStillExists ? get().activeCameraId : (scene.rig.cameras[0]?.id ?? "cam_0");
    set({ scene, activeCameraId: nextCam });
    if (irrTimer) clearTimeout(irrTimer);
    irrTimer = setTimeout(() => {
      void get().refreshIrradiance();
    }, 60);
    if (refreshRender) {
      if (renderTimer) clearTimeout(renderTimer);
      renderTimer = setTimeout(() => {
        void get().refreshRender();
      }, 200);
    }
  },

  updateScene: (updater, refreshRender = false) => {
    const prev = get().scene;
    if (!prev) return;
    get().setScene(updater(prev), refreshRender);
  },

  setActiveCameraId: (id) => {
    set({ activeCameraId: id });
    void get().refreshRender();
  },

  setWorkspaceTab: (workspaceTab) => set({ workspaceTab }),
  setAnalysisTab: (analysisTab) => set({ analysisTab }),
  setUiMode: (uiMode) => set({ uiMode }),
  setKeepTargetOnRigSwitch: (keepTargetOnRigSwitch) => set({ keepTargetOnRigSwitch }),
  setShowSweepEnvelope: (showSweepEnvelope) => set({ showSweepEnvelope }),
  setShowFocusPlane: (showFocusPlane) => set({ showFocusPlane }),
  setRunDetectorOnRender: (runDetectorOnRender) => {
    set({ runDetectorOnRender });
    void get().refreshRender();
  },
  setRunDetectorOnSweep: (runDetectorOnSweep) => set({ runDetectorOnSweep }),
  setRenderOptions: (renderOptions) => {
    set({ renderOptions });
    void get().refreshRender();
  },

  refreshIrradiance: async () => {
    const { scene } = get();
    if (!scene) return;
    set({ loadingIrradiance: true });
    try {
      const data = await api.evalIrradiance(scene, scene.active_pose, 48, 48);
      set({ irradianceData: data, loadingIrradiance: false, error: null });
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      set({ loadingIrradiance: false, error: msg });
    }
  },

  refreshRender: async () => {
    const { scene, activeCameraId, runDetectorOnRender, renderOptions } = get();
    if (!scene) return;
    set({ loadingRender: true });
    try {
      const data = await api.renderCamera(
        scene,
        activeCameraId,
        runDetectorOnRender,
        renderOptions,
        scene.active_pose,
      );
      set({ renderData: data, loadingRender: false, error: null });
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      set({ loadingRender: false, error: msg });
      toast({ title: "Render failed", description: msg, tone: "error" });
    }
  },

  runSweep: async () => {
    const { scene, runDetectorOnSweep } = get();
    if (!scene) return;
    set({ loadingSweep: true });
    try {
      const sweepData = await api.runSweep(scene, runDetectorOnSweep);
      set({ sweepData, loadingSweep: false });
      toast({
        title: "Pose sweep completed",
        description: `${sweepData.sweep.summary.pose_count} poses × ${sweepData.sweep.summary.camera_count} cameras`,
        tone: "success",
      });
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      set({ loadingSweep: false });
      toast({ title: "Pose sweep failed", description: msg, tone: "error" });
    }
  },

  pinBaseline: () => {
    const { scene } = get();
    if (!scene) return;
    set({ baselineScene: structuredClone(scene), compareData: null });
    toast({ title: "Pinned current design as Baseline (A)", tone: "info" });
  },

  runCompare: async (cameraId?: string) => {
    const { baselineScene, scene, runDetectorOnSweep, activeCameraId } = get();
    if (!baselineScene || !scene) return;
    set({ loadingCompare: true });
    try {
      const compareData = await api.runCompare(
        baselineScene,
        scene,
        runDetectorOnSweep,
        cameraId ?? activeCameraId,
      );
      set({ compareData, loadingCompare: false });
      toast({ title: "Comparison complete", tone: "success" });
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      set({ loadingCompare: false });
      toast({ title: "Comparison failed", description: msg, tone: "error" });
    }
  },

  optimizeGroups: async () => {
    const { scene } = get();
    if (!scene) return;
    set({ loadingOptimize: true });
    try {
      const res = await api.optimizeGroups(scene, true);
      set({ loadingOptimize: false });
      get().updateScene(
        (prev) => ({
          ...prev,
          lighting: { ...prev.lighting, group_scales: res.group_scales },
        }),
        true,
      );
      toast({
        title: "Balanced LED group powers",
        description: `CV ${(res.before.cv * 100).toFixed(1)}% → ${(res.after.cv * 100).toFixed(1)}% (Min/Max ${(res.after.uniformity_min_over_max * 100).toFixed(1)}%)`,
        tone: "success",
      });
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      set({ loadingOptimize: false });
      toast({ title: "Group optimization failed", description: msg, tone: "error" });
    }
  },

  autoExposeActiveCamera: async () => {
    const { scene, activeCameraId } = get();
    if (!scene) return;
    set({ loadingAutoExpose: true });
    try {
      const res = await api.autoExpose(scene, activeCameraId, 0.7);
      set({ loadingAutoExpose: false });
      get().updateScene(
        (prev) => ({
          ...prev,
          rig: {
            ...prev.rig,
            cameras: prev.rig.cameras.map((c) =>
              c.id === activeCameraId ? { ...c, exposure_ms: res.exposure_ms } : c,
            ),
          },
        }),
        true,
      );
      toast({
        title: res.filter_pass_warning ? "Exposure adjusted (filter warning)" : "Auto-exposure applied",
        description:
          res.filter_pass_warning ??
          `${res.exposure_ms.toFixed(2)} ms → White ${res.predicted_white_dn.toFixed(0)} DN`,
        tone: res.filter_pass_warning ? "warn" : "success",
      });
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      set({ loadingAutoExpose: false });
      toast({ title: "Auto-exposure failed", description: msg, tone: "error" });
    }
  },

  setSurfaceMaterial: (surfaceMaterial) => {
    set({ surfaceMaterial });
    if (surfaceTimer) clearTimeout(surfaceTimer);
    surfaceTimer = setTimeout(() => {
      void get().refreshSurfaceEval();
    }, 55);
  },

  setSurfaceParams: (patch) => {
    set((s) => ({ surfaceParams: { ...s.surfaceParams, ...patch } }));
    if (surfaceTimer) clearTimeout(surfaceTimer);
    surfaceTimer = setTimeout(() => {
      void get().refreshSurfaceEval();
    }, 45);
  },

  refreshSurfaceEval: async () => {
    const { surfaceMaterial, surfaceParams } = get();
    if (!surfaceMaterial) return;
    set({ loadingSurfaceEval: true });
    try {
      const pol = polStatesForMode(surfaceParams.polMode);
      const surfaceEval = await api.evaluateMaterial({
        material: surfaceMaterial,
        incident_deg: surfaceParams.incidentDeg,
        view_deg: surfaceParams.viewDeg,
        wavelength_nm: surfaceParams.wavelengthNm,
        ...pol,
      });
      set({ surfaceEval, loadingSurfaceEval: false });
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      set({ loadingSurfaceEval: false });
      toast({ title: "BRDF evaluation failed", description: msg, tone: "error" });
    }
  },

  applySurfaceMaterialToStudio: () => {
    const { surfaceMaterial, scene } = get();
    if (!surfaceMaterial || !scene) return;
    get().updateScene(
      (prev) => ({
        ...prev,
        target: { ...prev.target, material: structuredClone(surfaceMaterial) },
      }),
      true,
    );
    toast({
      title: "Applied material to Studio",
      description: surfaceMaterial.name,
      tone: "success",
    });
  },

  resetSurfaceFromStudio: () => {
    const { scene } = get();
    if (!scene) return;
    set({ surfaceMaterial: structuredClone(scene.target.material) });
    void get().refreshSurfaceEval();
    toast({
      title: "Pulled material from Studio",
      description: scene.target.material.name,
      tone: "info",
    });
  },

  toggleFleetSetup: (id) => {
    set((s) => ({
      fleetSetupIds: s.fleetSetupIds.includes(id)
        ? s.fleetSetupIds.filter((x) => x !== id)
        : [...s.fleetSetupIds, id],
    }));
  },

  setFleetWeight: (id, weight) => {
    set((s) => ({
      fleetWeights: { ...s.fleetWeights, [id]: Math.max(0.1, weight) },
    }));
  },

  setFleetAutoExpose: (fleetAutoExpose) => set({ fleetAutoExpose }),
  setFleetUseExact: (fleetUseExact) => set({ fleetUseExact }),

  buildFleetSetupItems: async () => {
    const { presets, customPresets, builtinScenes, fleetSetupIds, fleetWeights } = get();
    const cache = { ...builtinScenes };
    const missing = presets.filter((p) => !cache[p.id]).map((p) => p.id);
    if (missing.length > 0) {
      const fetched = await Promise.all(
        missing.map(async (id) => [id, await api.getPreset(id)] as const),
      );
      for (const [id, sc] of fetched) {
        cache[id] = sc;
      }
      set({ builtinScenes: cache });
    }
    const items: CalibrationSetupItem[] = [];
    for (const p of presets) {
      const sc = cache[p.id];
      if (!sc) continue;
      items.push({
        id: p.id,
        name: p.name,
        weight: fleetWeights[p.id] ?? 1.0,
        enabled: fleetSetupIds.includes(p.id),
        scene: sc,
      });
    }
    for (const c of customPresets) {
      items.push({
        id: c.id,
        name: c.name,
        weight: fleetWeights[c.id] ?? 1.0,
        enabled: fleetSetupIds.includes(c.id),
        scene: c.scene,
      });
    }
    return items;
  },

  runFleetEval: async () => {
    const { scene, fleetAutoExpose, fleetUseExact } = get();
    if (!scene) return;
    set({ loadingFleet: true });
    try {
      const setups = await get().buildFleetSetupItems();
      const res = await api.evaluateSuite({
        setups,
        shared_lighting: scene.lighting,
        auto_expose_per_device: fleetAutoExpose,
        target_white_fraction: 0.7,
        use_exact_render: fleetUseExact,
      });
      set({ fleetResult: res, loadingFleet: false });
      toast({
        title: `Fleet Score: ${res.fleet_score_0_100.toFixed(1)}/100`,
        description: `${res.passing_setups}/${res.total_setups} setups passing (${res.elapsed_ms} ms)`,
        tone: res.passing_setups === res.total_setups ? "success" : "warn",
      });
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      set({ loadingFleet: false });
      toast({ title: "Fleet evaluation failed", description: msg, tone: "error" });
    }
  },

  runSystemOptimize: async (req) => {
    set({ loadingSystemOpt: true });
    try {
      const optResult = await api.optimizeSystem(req);
      set({ optResult, loadingSystemOpt: false });
      toast({
        title: `Optimized (${optResult.evaluations_run} evals in ${optResult.elapsed_ms} ms)`,
        description: `Score ${optResult.before_metrics.score_0_100.toFixed(1)} → ${optResult.after_metrics.score_0_100.toFixed(1)}`,
        tone: "success",
      });
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      set({ loadingSystemOpt: false });
      toast({ title: "System optimization failed", description: msg, tone: "error" });
    }
  },

  applyOptimizedLighting: (lightingOverride) => {
    const lighting = lightingOverride ?? get().optResult?.optimized_lighting;
    if (!lighting) return;
    get().updateScene(
      (prev) => ({
        ...prev,
        lighting: structuredClone(lighting),
      }),
      true,
    );
    toast({ title: "Applied optimized lighting to Studio", tone: "success" });
  },

  compareOptimizedLighting: (lightingOverride) => {
    const { scene, optResult } = get();
    const lighting = lightingOverride ?? optResult?.optimized_lighting;
    if (!scene || !lighting) return;
    set({ baselineScene: structuredClone(scene), compareData: null });
    get().updateScene(
      (prev) => ({
        ...prev,
        lighting: structuredClone(lighting),
      }),
      true,
    );
    set({ workspaceTab: "compare" });
    void get().runCompare();
  },

  setStationOverlayMode: (stationOverlayMode) => {
    set({ stationOverlayMode });
    if (
      stationOverlayMode !== "none" &&
      (!get().stationExclusion || !get().stationVolumeField || !get().stationEnvelope)
    ) {
      void get().refreshStationAnalysis();
    }
  },

  setStationDesign: (stationDesign, drives) => {
    const nCh = stationDesign.led_array.n_sectors * stationDesign.led_array.banks.length;
    const nextDrives =
      drives ??
      (get().stationDrives.length === nCh
        ? get().stationDrives
        : Array.from({ length: nCh }, () => 0.75));
    set({ stationDesign, stationDrives: nextDrives });
  },

  deriveMultiRigWorkVolume: async (primaryPresetIds, secondaryPresetIds) => {
    const { presets, builtinScenes, customPresets } = get();
    const cache = { ...builtinScenes };
    const needed = [...primaryPresetIds, ...secondaryPresetIds].filter(
      (id) => !cache[id] && !customPresets.some((c) => c.id === id),
    );
    if (needed.length > 0) {
      const fetched = await Promise.all(
        needed.map(async (id) => [id, await api.getPreset(id)] as const),
      );
      for (const [id, sc] of fetched) {
        cache[id] = sc;
      }
      set({ builtinScenes: cache });
    }
    const buildRigInput = (id: string, priority: RigPriority): RigStationInput | null => {
      const sc = cache[id] ?? customPresets.find((c) => c.id === id)?.scene;
      if (!sc) return null;
      const pMeta = presets.find((p) => p.id === id);
      const poses =
        sc.pose_sweep.kind === "explicit"
          ? sc.pose_sweep.poses
          : [{ name: "active", pose: sc.active_pose }];
      return {
        id,
        name: pMeta?.name ?? sc.name,
        priority,
        weight: 1.0,
        rig: sc.rig,
        target: sc.target,
        poses,
        target_origin_offset_m: [0, 0, 0],
        canonicalize_rig: true,
        tool: { target_thickness_m: 0.012, wrist_radius_m: 0.036, wrist_height_m: 0.09 },
      };
    };
    const rigInputs: RigStationInput[] = [];
    for (const id of primaryPresetIds) {
      const r = buildRigInput(id, "primary_hard");
      if (r) rigInputs.push(r);
    }
    for (const id of secondaryPresetIds) {
      const r = buildRigInput(id, "secondary_soft");
      if (r) rigInputs.push(r);
    }
    if (rigInputs.length === 0) return null;
    const envelope = await api.deriveWorkVolume(rigInputs);
    set({ stationEnvelope: envelope });
    return { envelope, rigInputs };
  },

  refreshStationAnalysis: async () => {
    const { scene, stationDesign, stationDrives, activePresetId } = get();
    if (!scene) return;
    set({ loadingStationAnalysis: true });
    try {
      const envRes = await get().deriveMultiRigWorkVolume(
        [activePresetId],
        [],
      );
      const [excl, vol] = await Promise.all([
        api.evalStationExclusion(scene, stationDesign, stationDrives),
        envRes
          ? api.evalStationVolumeField(envRes.envelope, stationDesign, stationDrives)
          : Promise.resolve(null),
      ]);
      set({
        stationExclusion: excl,
        stationVolumeField: vol,
        loadingStationAnalysis: false,
      });
    } catch (err) {
      set({ loadingStationAnalysis: false });
      toast({
        title: "Station analysis failed",
        description: err instanceof Error ? err.message : String(err),
        tone: "error",
      });
    }
  },

  startStationOptimize: async (req) => {
    set({
      stationOptStatus: "running",
      stationOptResult: null,
      stationVerifyResult: null,
    });
    try {
      const { job_id } = await api.startStationOptimize(req);
      set({ stationOptJobId: job_id, stationOptStatus: "running" });

      const poll = async () => {
        const curJob = get().stationOptJobId;
        if (curJob !== job_id) return;
        try {
          const st = await api.getStationOptimizeStatus(job_id);
          set({ stationOptStatus: st.status });
          if (st.status === "running" || st.status === "cancelling") {
            setTimeout(() => void poll(), 450);
          } else if (st.result) {
            set({ stationOptResult: st.result, stationOptJobId: null });
            const best = st.result.finalists[0];
            if (best) {
              const drives =
                best.control_solution.per_pose_commands[0]?.shots[0]?.quantized_drives ??
                Array.from({ length: best.control_solution.channel_ids.length }, () => 0.75);
              set({ stationDesign: best.design, stationDrives: drives });
            }
            toast({
              title: `Station study finished (${st.result.feasible_candidates_found}/${st.result.evaluations_run} feasible)`,
              tone: st.result.feasible_candidates_found > 0 ? "success" : "warn",
            });
          } else if (st.error) {
            set({ stationOptJobId: null });
            toast({ title: "Station study failed", description: st.error, tone: "error" });
          }
        } catch {
          set({ stationOptStatus: "failed", stationOptJobId: null });
        }
      };
      setTimeout(() => void poll(), 350);
    } catch (err) {
      set({ stationOptStatus: "failed", stationOptJobId: null });
      toast({
        title: "Failed to start optimization",
        description: err instanceof Error ? err.message : String(err),
        tone: "error",
      });
    }
  },

  cancelStationOptimize: async () => {
    const jobId = get().stationOptJobId;
    if (!jobId) return;
    await api.cancelStationOptimize(jobId);
    set({ stationOptStatus: "cancelling" });
  },

  verifyStationFinalist: async (rankIdx = 0) => {
    const { stationOptResult, stationEnvelope, scene } = get();
    const finalist = stationOptResult?.finalists[rankIdx];
    const rv = stationEnvelope?.rigs[0];
    if (!finalist || !rv || !scene) return;
    try {
      const rigInput: RigStationInput = {
        id: rv.rig_id,
        name: rv.rig_name,
        priority: rv.priority,
        weight: rv.weight,
        rig: rv.canonical_rig,
        target: scene.target,
        poses: rv.canonical_poses,
        target_origin_offset_m: [0, 0, 0],
        canonicalize_rig: false,
        tool: { target_thickness_m: 0.012, wrist_radius_m: 0.036, wrist_height_m: 0.09 },
      };
      const res = await api.verifyStation(
        rigInput,
        finalist.design,
        finalist.control_solution,
        rv.split.coarse_opt_indices,
        true,
      );
      set({ stationVerifyResult: res });
      toast({
        title: "Multi-pose verification complete",
        description: `Completeness ${(res.detector_report.overall_completeness * 100).toFixed(1)}% · RMS ${res.detector_report.overall_rms_error_px.toFixed(3)} px`,
        tone: "success",
      });
    } catch (err) {
      toast({
        title: "Station verification failed",
        description: err instanceof Error ? err.message : String(err),
        tone: "error",
      });
    }
  },

  applyStationDesignToStudio: (design, drives) => {
    const { scene } = get();
    if (!scene) return;
    const nSec = design.led_array.n_sectors;
    const banks = design.led_array.banks;
    const nextDrives =
      drives ?? Array.from({ length: nSec * banks.length }, () => 0.75);
    const sources: LightSource[] = [];
    let chIdx = 0;
    for (let b = 0; b < banks.length; b++) {
      const bank = banks[b]!;
      const elev = (bank.aim_elevation_deg * Math.PI) / 180;
      for (let s = 0; s < nSec; s++) {
        const phi = (2 * Math.PI * (s + 0.5)) / nSec;
        const d = nextDrives[chIdx] ?? 0.75;
        sources.push({
          id: `s${s}_b${b}`,
          name: `S${s} B${b}`,
          group_id: `s${s}_b${b}`,
          enabled: d > 0.001,
          mount: { kind: "rig" as const },
          position_m: [bank.radius_m * Math.cos(phi), bank.radius_m * Math.sin(phi), bank.z_m] as [
            number,
            number,
            number,
          ],
          aim_direction: [
            Math.cos(elev) * Math.cos(phi),
            Math.cos(elev) * Math.sin(phi),
            Math.sin(elev),
          ] as [number, number, number],
          optical_power_w: {
            value: bank.max_optical_power_w_per_led.value * d,
            provenance: "assumed" as const,
          },
          wavelength_nm: bank.wavelength_nm,
          beam: { kind: "cosine_power" as const, fwhm_deg: bank.fwhm_deg },
          polarization: bank.polarization,
          emitter_radius_mm: bank.emitter_radius_mm,
        });
        chIdx++;
      }
    }
    const fam = design.family;
    const rOut =
      fam.kind === "direct_ring_reference"
        ? fam.radius_m
        : fam.outer_radius_m;
    const reflZ =
      fam.kind === "annular_bowl" ||
      fam.kind === "annular_cone" ||
      fam.kind === "faceted_annulus" ||
      fam.kind === "bowl_with_side_wall"
        ? fam.base_z_m + fam.rise_m
        : 0.08;
    const reflH =
      fam.kind === "annular_bowl" ||
      fam.kind === "annular_cone" ||
      fam.kind === "faceted_annulus" ||
      fam.kind === "bowl_with_side_wall"
        ? fam.rise_m
        : 0.06;

    const modifiers = [
      ...(design.baffle.enabled
        ? [
            {
              kind: "baffle" as const,
              id: "annular_lip",
              enabled: true,
              mount: { kind: "rig" as const },
              z_min_m: design.baffle.z_bottom_m,
              z_max_m: design.baffle.z_top_m,
              inner_radius_m: design.baffle.inner_radius_m,
              outer_radius_m: design.baffle.outer_radius_m,
            },
          ]
        : []),
      {
        kind: "reflector" as const,
        id: "annular_reflector",
        enabled: fam.kind !== "direct_ring_reference",
        mount: { kind: "rig" as const },
        shape: "dome_canopy" as const,
        radius_m: rOut,
        z_m: reflZ,
        height_m: reflH,
        reflectance: 0.92,
        fwhm_deg: design.material.scatter_fwhm_deg,
        block_direct_light: fam.kind !== "direct_ring_reference",
        patch_count: 64,
      },
    ];
    set({ stationDesign: design, stationDrives: nextDrives });
    get().updateScene(
      (prev) => {
        const { layout_params: _omitLp, ...lightingRest } = prev.lighting;
        return {
          ...prev,
          lighting: {
            ...lightingRest,
            sources,
            modifiers,
          },
        };
      },
      true,
    );
    void get().refreshStationAnalysis();
  },
}));
