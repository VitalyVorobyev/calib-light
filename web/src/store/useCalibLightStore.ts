import { create } from "zustand";
import { toast } from "@vitavision/ui";
import { api } from "../api/client";
import type {
  BrdfEvalReport,
  CalibrationSetupItem,
  CompareResponse,
  IrradianceResponse,
  LightingLayout,
  MaterialPreset,
  PolarizationState,
  PresetSummary,
  RenderOptions,
  RenderResponse,
  SceneConfig,
  SuiteIntegralMetrics,
  SweepResponse,
  SystemOptimizationRequest,
  SystemOptimizationResult,
  TargetMaterial,
} from "../types/api";

export type WorkspaceTab = "studio" | "surface" | "sweep" | "fleet" | "optimize" | "compare";
export type AnalysisTab = "irradiance" | "camera";
export type UiMode = "simple" | "expert";
export type SurfacePolMode = "unpolarized" | "parallel" | "cross";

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
    return Array.isArray(parsed) ? parsed : [];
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
  workspaceTab: "studio",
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
}));
