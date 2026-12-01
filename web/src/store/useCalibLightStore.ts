import { create } from "zustand";
import { toast } from "@vitavision/ui";
import { api } from "../api/client";
import type {
  CompareResponse,
  IrradianceResponse,
  PresetSummary,
  RenderOptions,
  RenderResponse,
  SceneConfig,
  SweepResponse,
} from "../types/api";

export type WorkspaceTab = "studio" | "sweep" | "compare";
export type AnalysisTab = "irradiance" | "camera";

interface CalibLightState {
  presets: PresetSummary[];
  activePresetId: string;
  scene: SceneConfig | null;
  baselineScene: SceneConfig | null;
  activeCameraId: string;
  workspaceTab: WorkspaceTab;
  analysisTab: AnalysisTab;
  showSweepEnvelope: boolean;
  runDetectorOnRender: boolean;
  runDetectorOnSweep: boolean;
  renderOptions: RenderOptions;
  irradianceData: IrradianceResponse | null;
  renderData: RenderResponse | null;
  sweepData: SweepResponse | null;
  compareData: CompareResponse | null;
  loadingPresets: boolean;
  loadingIrradiance: boolean;
  loadingRender: boolean;
  loadingSweep: boolean;
  loadingCompare: boolean;
  error: string | null;

  init: () => Promise<void>;
  loadPreset: (id: string) => Promise<void>;
  setScene: (scene: SceneConfig, refreshRender?: boolean) => void;
  updateScene: (updater: (prev: SceneConfig) => SceneConfig, refreshRender?: boolean) => void;
  setActiveCameraId: (id: string) => void;
  setWorkspaceTab: (tab: WorkspaceTab) => void;
  setAnalysisTab: (tab: AnalysisTab) => void;
  setShowSweepEnvelope: (v: boolean) => void;
  setRunDetectorOnRender: (v: boolean) => void;
  setRunDetectorOnSweep: (v: boolean) => void;
  setRenderOptions: (opts: RenderOptions) => void;
  refreshIrradiance: () => Promise<void>;
  refreshRender: () => Promise<void>;
  runSweep: () => Promise<void>;
  pinBaseline: () => void;
  runCompare: () => Promise<void>;
}

let irrTimer: ReturnType<typeof setTimeout> | null = null;
let renderTimer: ReturnType<typeof setTimeout> | null = null;

export const useCalibLightStore = create<CalibLightState>((set, get) => ({
  presets: [],
  activePresetId: "upward_eink_mono",
  scene: null,
  baselineScene: null,
  activeCameraId: "cam_0",
  workspaceTab: "studio",
  analysisTab: "irradiance",
  showSweepEnvelope: false,
  runDetectorOnRender: true,
  runDetectorOnSweep: false,
  renderOptions: {
    supersample: 2,
    add_noise: true,
    seed: 42,
    apply_psf: true,
  },
  irradianceData: null,
  renderData: null,
  sweepData: null,
  compareData: null,
  loadingPresets: false,
  loadingIrradiance: false,
  loadingRender: false,
  loadingSweep: false,
  loadingCompare: false,
  error: null,

  init: async () => {
    set({ loadingPresets: true, error: null });
    try {
      const presets = await api.listPresets();
      const firstId = presets[0]?.id ?? "upward_eink_mono";
      set({ presets, activePresetId: firstId, loadingPresets: false });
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
      const scene = await api.getPreset(id);
      const firstCam = scene.rig.cameras[0]?.id ?? "cam_0";
      set({
        activePresetId: id,
        scene,
        baselineScene: structuredClone(scene),
        activeCameraId: firstCam,
        sweepData: null,
        compareData: null,
      });
      await Promise.all([get().refreshIrradiance(), get().refreshRender()]);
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
      }, 220);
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
  setShowSweepEnvelope: (showSweepEnvelope) => set({ showSweepEnvelope }),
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

  runCompare: async () => {
    const { baselineScene, scene, runDetectorOnSweep } = get();
    if (!baselineScene || !scene) return;
    set({ loadingCompare: true });
    try {
      const compareData = await api.runCompare(baselineScene, scene, runDetectorOnSweep);
      set({ compareData, loadingCompare: false });
      toast({ title: "Comparison complete", tone: "success" });
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      set({ loadingCompare: false });
      toast({ title: "Comparison failed", description: msg, tone: "error" });
    }
  },
}));
