import type {
  AnnularStationDesign,
  AutoExposeResult,
  BrdfEvalReport,
  BrdfEvalRequest,
  CameraRig,
  CellOptimizeRequest,
  CellOptimizeStatusResponse,
  CellScoreRequest,
  CellScoreResponse,
  CompareResponse,
  ControlConstraints,
  ControlPolicy,
  ControlSolution,
  ExclusionReport,
  FlatTableSearchStartRequest,
  FlatTableSearchStatusResponse,
  GroupOptimizationResult,
  ImportedCalibration,
  IrradianceResponse,
  JobStatus,
  LayoutGeneratorParams,
  LightSource,
  LightingLayout,
  MaterialPreset,
  OptimizeVerifyDetectorResponse,
  Pose3,
  PoseEvalRequest,
  PoseEvalResponse,
  PoseSweepResult,
  PresetSummary,
  RenderOptions,
  RenderResponse,
  RigGeneratorParams,
  RigStationInput,
  SceneConfig,
  SensorVolumeFieldRequest,
  StationEnvelopeConstraints,
  StationVolumeFieldOptions,
  StationOptStatusResponse,
  StationOptimizationRequest,
  StationVerifyResponse,
  StudyDefaultsResponse,
  StudyPoseRowsResponse,
  StudyPosesQuery,
  StudyStartRequest,
  StudyStatusResponse,
  SuiteEvalRequest,
  SuiteIntegralMetrics,
  SweepResponse,
  SystemOptimizationRequest,
  SystemOptimizationResult,
  VolumeIlluminationField,
} from "../types/api";
import type { StationDocView } from "../types/stationDoc";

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
  deriveWorkVolume: (rigs: RigStationInput[], mechanicalClearanceM = 0.006, fovMarginDeg = 2.0) =>
    requestJson<StationEnvelopeConstraints>("/api/work-volume/derive", {
      method: "POST",
      body: JSON.stringify({
        rigs,
        mechanical_clearance_m: mechanicalClearanceM,
        fov_margin_deg: fovMarginDeg,
      }),
    }),
  evalStationExclusion: (scene: SceneConfig, design: AnnularStationDesign, drives?: number[]) =>
    requestJson<ExclusionReport>("/api/station/exclusion", {
      method: "POST",
      body: JSON.stringify({ scene, design, drives }),
    }),
  evalStationVolumeField: (
    envelope: StationEnvelopeConstraints,
    design: AnnularStationDesign,
    drives: number[],
    options: StationVolumeFieldOptions = {},
  ) =>
    requestJson<VolumeIlluminationField>("/api/station/volume-field", {
      method: "POST",
      body: JSON.stringify({ envelope, design, drives, ...options }),
    }),
  evalSensorVolumeField: (req: SensorVolumeFieldRequest) =>
    requestJson<VolumeIlluminationField>("/api/station/volume-field", {
      method: "POST",
      body: JSON.stringify(req),
    }),
  solveStationControl: (
    design: AnnularStationDesign,
    rigInputs: RigStationInput[],
    policy: ControlPolicy,
    constraints: ControlConstraints,
  ) =>
    requestJson<ControlSolution>("/api/station/control", {
      method: "POST",
      body: JSON.stringify({ design, rig_inputs: rigInputs, policy, constraints }),
    }),
  startStationOptimize: (req: StationOptimizationRequest) =>
    requestJson<{ job_id: string; status: string }>("/api/station/optimize/start", {
      method: "POST",
      body: JSON.stringify(req),
    }),
  getStationOptimizeStatus: (jobId: string) =>
    requestJson<StationOptStatusResponse>(
      `/api/station/optimize/${encodeURIComponent(jobId)}`,
    ),
  cancelStationOptimize: (jobId: string) =>
    requestJson<{ job_id: string; status: string }>(
      `/api/station/optimize/${encodeURIComponent(jobId)}/cancel`,
      { method: "POST" },
    ),
  verifyStation: (
    rigInput: RigStationInput,
    design: AnnularStationDesign,
    controlSolution: ControlSolution,
    poseIndices: number[],
    runCalibrationRoundtrip = true,
  ) =>
    requestJson<StationVerifyResponse>("/api/station/verify", {
      method: "POST",
      body: JSON.stringify({
        rig_input: rigInput,
        design,
        control_solution: controlSolution,
        pose_indices: poseIndices,
        run_calibration_roundtrip: runCalibrationRoundtrip,
      }),
    }),
  getStudyDefaults: () => requestJson<StudyDefaultsResponse>("/api/station/study/defaults"),
  evalStationPose: (req: PoseEvalRequest, signal: AbortSignal | null = null) =>
    requestJson<PoseEvalResponse>("/api/station/pose-eval", {
      method: "POST",
      body: JSON.stringify(req),
      signal,
    }),
  startStationStudy: (req: StudyStartRequest) =>
    requestJson<JobStatus>("/api/station/study/start", {
      method: "POST",
      body: JSON.stringify(req),
    }),
  getStationStudyStatus: (jobId: string) =>
    requestJson<StudyStatusResponse>(`/api/station/study/${encodeURIComponent(jobId)}`),
  getStationStudyPoses: (jobId: string, query: StudyPosesQuery) =>
    requestJson<StudyPoseRowsResponse>(
      `/api/station/study/${encodeURIComponent(jobId)}/poses?${new URLSearchParams({
        candidate: query.candidate,
        policy: query.policy,
        target: query.target,
        rig: query.rig,
      }).toString()}`,
    ),
  cancelStationStudy: (jobId: string) =>
    requestJson<JobStatus>(`/api/station/study/${encodeURIComponent(jobId)}/cancel`, {
      method: "POST",
    }),
  startFlatTableSearch: (req: FlatTableSearchStartRequest) =>
    requestJson<JobStatus>("/api/station/flat-table-search/start", {
      method: "POST",
      body: JSON.stringify(req),
    }),
  getFlatTableSearchStatus: (jobId: string) =>
    requestJson<FlatTableSearchStatusResponse>(
      `/api/station/flat-table-search/${encodeURIComponent(jobId)}`,
    ),
  cancelFlatTableSearch: (jobId: string) =>
    requestJson<JobStatus>(
      `/api/station/flat-table-search/${encodeURIComponent(jobId)}/cancel`,
      { method: "POST" },
    ),
  /** The current design: the soft-edged flat light table (the committed station document). */
  getSoftTableDesign: () => requestJson<StationDocView>("/api/station-design/soft-table"),
  /** Any station document (`calib-light station-design --export`), as its JSON text. */
  openStationDocument: (text: string) =>
    requestJson<StationDocView>("/api/station-design/open", { method: "POST", body: text }),
  scoreCell: (req: CellScoreRequest) =>
    requestJson<CellScoreResponse>("/api/cell/score", {
      method: "POST",
      body: JSON.stringify(req),
    }),
  startCellOptimize: (req: CellOptimizeRequest) =>
    requestJson<JobStatus>("/api/cell/optimize/start", {
      method: "POST",
      body: JSON.stringify(req),
    }),
  getCellOptimizeStatus: (jobId: string) =>
    requestJson<CellOptimizeStatusResponse>(`/api/cell/optimize/${encodeURIComponent(jobId)}`),
  cancelCellOptimize: (jobId: string) =>
    requestJson<JobStatus>(`/api/cell/optimize/${encodeURIComponent(jobId)}/cancel`, {
      method: "POST",
    }),
  exportStationReplay: (
    design: AnnularStationDesign,
    controlSolution: ControlSolution,
    constraints: ControlConstraints,
  ) =>
    requestJson<Record<string, unknown>>("/api/station/replay/export", {
      method: "POST",
      body: JSON.stringify({
        design,
        control_solution: controlSolution,
        constraints,
      }),
    }),
};
