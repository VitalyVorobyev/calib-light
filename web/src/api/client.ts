import type {
  AutoExposeResult,
  BrdfEvalReport,
  BrdfEvalRequest,
  CameraRig,
  CompareResponse,
  GroupOptimizationResult,
  ImportedCalibration,
  IrradianceResponse,
  LayoutGeneratorParams,
  LightSource,
  LightingLayout,
  MaterialPreset,
  OptimizeVerifyDetectorResponse,
  Pose3,
  PoseSweepResult,
  PresetSummary,
  RenderOptions,
  RenderResponse,
  RigGeneratorParams,
  SceneConfig,
  SuiteEvalRequest,
  SuiteIntegralMetrics,
  SweepResponse,
  SystemOptimizationRequest,
  SystemOptimizationResult,
} from "../types/api";

async function requestJson<T>(url: string, init?: RequestInit): Promise<T> {
  const res = await fetch(url, {
    headers: { "Content-Type": "application/json" },
    ...init,
  });
  if (!res.ok) {
    let msg = `HTTP ${res.status}`;
    try {
      const body = (await res.json()) as { error?: string };
      if (body.error) msg = body.error;
    } catch {
      // ignore parse failure
    }
    throw new Error(msg);
  }
  return (await res.json()) as T;
}

export const api = {
  listPresets: () => requestJson<PresetSummary[]>("/api/presets"),
  getPreset: (id: string) => requestJson<SceneConfig>(`/api/presets/${encodeURIComponent(id)}`),
  listMaterialPresets: () => requestJson<MaterialPreset[]>("/api/materials/presets"),
  evaluateMaterial: (req: BrdfEvalRequest) =>
    requestJson<BrdfEvalReport>("/api/material/evaluate", {
      method: "POST",
      body: JSON.stringify(req),
    }),
  optimizeGroups: (scene: SceneConfig, preserveTotalPower = true) =>
    requestJson<GroupOptimizationResult>("/api/lighting/optimize-groups", {
      method: "POST",
      body: JSON.stringify({ scene, preserve_total_power: preserveTotalPower }),
    }),
  autoExpose: (scene: SceneConfig, cameraId: string, targetFraction = 0.7) =>
    requestJson<AutoExposeResult>("/api/camera/auto-expose", {
      method: "POST",
      body: JSON.stringify({ scene, camera_id: cameraId, target_fraction: targetFraction }),
    }),
  generateLayout: (params: LayoutGeneratorParams) =>
    requestJson<{ sources: LightSource[] }>("/api/layout/generate", {
      method: "POST",
      body: JSON.stringify(params),
    }),
  generateRig: (params: RigGeneratorParams) =>
    requestJson<CameraRig>("/api/rig/generate", {
      method: "POST",
      body: JSON.stringify(params),
    }),
  evaluateSuite: (req: SuiteEvalRequest) =>
    requestJson<SuiteIntegralMetrics>("/api/suite/evaluate", {
      method: "POST",
      body: JSON.stringify(req),
    }),
  optimizeSystem: (req: SystemOptimizationRequest) =>
    requestJson<SystemOptimizationResult>("/api/optimize/system", {
      method: "POST",
      body: JSON.stringify(req),
    }),
  verifyOptimizedDetector: (
    scene: SceneConfig,
    optimizedLighting: LightingLayout,
    cameraId?: string,
  ) =>
    requestJson<OptimizeVerifyDetectorResponse>("/api/optimize/verify-detector", {
      method: "POST",
      body: JSON.stringify({
        scene,
        optimized_lighting: optimizedLighting,
        camera_id: cameraId,
      }),
    }),
  evalIrradiance: (scene: SceneConfig, pose?: Pose3, gridNx = 48, gridNy = 48) =>
    requestJson<IrradianceResponse>("/api/irradiance", {
      method: "POST",
      body: JSON.stringify({ scene, pose, grid_nx: gridNx, grid_ny: gridNy }),
    }),
  renderCamera: (
    scene: SceneConfig,
    cameraId: string,
    runDetector: boolean,
    renderOptions?: RenderOptions,
    pose?: Pose3,
  ) =>
    requestJson<RenderResponse>("/api/render", {
      method: "POST",
      body: JSON.stringify({
        scene,
        camera_id: cameraId,
        run_detector: runDetector,
        render_options: renderOptions,
        pose,
      }),
    }),
  runSweep: (scene: SceneConfig, runDetector: boolean) =>
    requestJson<SweepResponse>("/api/sweep", {
      method: "POST",
      body: JSON.stringify({ scene, run_detector: runDetector, grid_nx: 24, grid_ny: 24 }),
    }),
  runCompare: (
    baseline: SceneConfig,
    candidate: SceneConfig,
    runDetector: boolean,
    cameraId?: string,
  ) =>
    requestJson<CompareResponse>("/api/compare", {
      method: "POST",
      body: JSON.stringify({
        baseline,
        candidate,
        camera_id: cameraId,
        run_detector: runDetector,
        grid_nx: 24,
        grid_ny: 24,
      }),
    }),
  importCalibrationRs: (jsonText: string, sensorTemplate: "imx287" | "imx265") =>
    requestJson<ImportedCalibration>("/api/import/calibration-rs", {
      method: "POST",
      body: JSON.stringify({ json_text: jsonText, sensor_template: sensorTemplate }),
    }),
  exportCsv: async (sweep: PoseSweepResult): Promise<string> => {
    const res = await fetch("/api/export/csv", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ sweep }),
    });
    if (!res.ok) throw new Error(`CSV export failed: HTTP ${res.status}`);
    return res.text();
  },
};
