import { create } from "zustand";
import { toast } from "@vitavision/ui";
import { api } from "../api/client";
import type {
  BrdfEvalReport,
  CompareResponse,
  IrradianceResponse,
  MaterialPreset,
  PolarizationState,
  PresetSummary,
  RenderOptions,
  RenderResponse,
  SceneConfig,
  SweepResponse,
  TargetMaterial,
} from "../types/api";

export type WorkspaceTab = "studio" | "surface" | "sweep" | "compare";
export type AnalysisTab = "irradiance" | "camera";
export type UiMode = "simple" | "expert";
export type SurfacePolMode = "unpolarized" | "parallel" | "cross";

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

  // Surface / BRDF Lab sandbox state (applied explicitly to Studio)
  surfaceMaterial: TargetMaterial | null;
  surfaceParams: SurfaceParams;
  surfaceEval: BrdfEvalReport | null;

  loadingPresets: boolean;
  loadingIrradiance: boolean;
  loadingRender: boolean;
  loadingSweep: boolean;
  loadingCompare: boolean;
  loadingSurfaceEval: boolean;
  loadingOptimize: boolean;
  loadingAutoExpose: boolean;
  error: string | null;

  init: () => Promise<void>;
  loadPreset: (id: string) => Promise<void>;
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
      set({ presets, materialPresets, activePresetId: firstId, loadingPresets: false });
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
      const loaded = await api.getPreset(id);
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
}));
