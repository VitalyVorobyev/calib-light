import { useMemo, useState } from "react";
import { LineChart, type Series } from "@vitavision/charts";
import {
  Badge,
  Button,
  Field,
  NumberInput,
  ReadoutStrip,
  Section,
  Slider,
  Switch,
  Table,
  toast,
  type Column,
} from "@vitavision/ui";
import { Check, Download, GitCompare, Play, ShieldCheck, Square } from "lucide-react";
import { api } from "../api/client";
import { useCalibLightStore } from "../store/useCalibLightStore";
import type {
  CandidateFamilyKind,
  ControlConstraints,
  ControlPolicy,
  LayoutKind,
  ObjectivePreset,
  OptimizationObjective,
  OptimizedParamDelta,
  OptimizeVerifyDetectorResponse,
  OptimizerAlgorithm,
  ParetoPoint,
  ReflectorMaterial,
  RigStationInput,
  StationParetoPoint,
  VerifiedStationFinalist,
} from "../types/api";
import { ChoiceGroup } from "./ChoiceGroup";

const DEFAULT_STATION_MATERIALS: ReflectorMaterial[] = [
  {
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
  {
    id: "matte_white_paint_tio2",
    name: "Matte TiO2 Paint (405nm drop)",
    reflectance_curve: {
      value: {
        points: [
          [385, 0.28],
          [405, 0.56],
          [450, 0.88],
          [525, 0.93],
          [850, 0.92],
        ],
      },
      provenance: "datasheet",
    },
    scatter_fwhm_deg: 118,
    depolarizing: false,
    output_polarizer: "unpolarized",
  },
];

const ALL_CANDIDATE_FAMILIES: { id: CandidateFamilyKind; label: string }[] = [
  { id: "annular_bowl", label: "Annular Bowl" },
  { id: "annular_cone", label: "Annular Cone" },
  { id: "faceted_annulus", label: "Faceted Annulus" },
  { id: "bowl_with_side_wall", label: "Bowl + Side Wall" },
  { id: "direct_diffuse_panels", label: "Direct Panels" },
  { id: "direct_ring_reference", label: "Direct Ring Ref" },
];

function buildObjectiveFromPreset(preset: ObjectivePreset): OptimizationObjective {
  if (preset === "minimize_glare") {
    return {
      preset,
      w_contrast: 0.9,
      w_glare: 3.0,
      w_saturation: 2.0,
      w_uniformity: 0.5,
      w_crlb: 0.5,
      w_power: 0.1,
      w_worst_case_blend: 0.8,
      power_budget_w: 8.0,
    };
  }
  if (preset === "maximize_uniformity") {
    return {
      preset,
      w_contrast: 0.8,
      w_glare: 0.8,
      w_saturation: 1.2,
      w_uniformity: 2.8,
      w_crlb: 0.5,
      w_power: 0.1,
      w_worst_case_blend: 0.75,
      power_budget_w: 8.0,
    };
  }
  if (preset === "low_power") {
    return {
      preset,
      w_contrast: 0.9,
      w_glare: 1.0,
      w_saturation: 1.4,
      w_uniformity: 0.6,
      w_crlb: 0.6,
      w_power: 1.4,
      w_worst_case_blend: 0.55,
      power_budget_w: 4.0,
    };
  }
  return {
    preset,
    w_contrast: 1.0,
    w_glare: 1.2,
    w_saturation: 1.5,
    w_uniformity: 0.8,
    w_crlb: 0.6,
    w_power: 0.15,
    w_worst_case_blend: 0.65,
    power_budget_w: 8.0,
  };
}

interface MetricCompareRow {
  key: string;
  metric: string;
  before: string;
  after: string;
  improved: boolean | null;
}

export function OptimizePanel() {
  const scene = useCalibLightStore((s) => s.scene);
  const activeCameraId = useCalibLightStore((s) => s.activeCameraId);
  const fleetAutoExpose = useCalibLightStore((s) => s.fleetAutoExpose);
  const buildFleetSetupItems = useCalibLightStore((s) => s.buildFleetSetupItems);
  const optResult = useCalibLightStore((s) => s.optResult);
  const loadingSystemOpt = useCalibLightStore((s) => s.loadingSystemOpt);
  const runSystemOptimize = useCalibLightStore((s) => s.runSystemOptimize);
  const applyOptimizedLighting = useCalibLightStore((s) => s.applyOptimizedLighting);
  const compareOptimizedLighting = useCalibLightStore((s) => s.compareOptimizedLighting);
  const stationEnvelope = useCalibLightStore((s) => s.stationEnvelope);
  const stationOptStatus = useCalibLightStore((s) => s.stationOptStatus);
  const stationOptResult = useCalibLightStore((s) => s.stationOptResult);
  const stationVerifyResult = useCalibLightStore((s) => s.stationVerifyResult);
  const deriveMultiRigWorkVolume = useCalibLightStore((s) => s.deriveMultiRigWorkVolume);
  const startStationOptimize = useCalibLightStore((s) => s.startStationOptimize);
  const cancelStationOptimize = useCalibLightStore((s) => s.cancelStationOptimize);
  const verifyStationFinalist = useCalibLightStore((s) => s.verifyStationFinalist);
  const applyStationDesignToStudio = useCalibLightStore((s) => s.applyStationDesignToStudio);

  const [optMode, setOptMode] = useState<"quick_ring_bar" | "annular_station">("quick_ring_bar");
  const [verifyingDetector, setVerifyingDetector] = useState(false);
  const [detectorVerify, setDetectorVerify] = useState<OptimizeVerifyDetectorResponse | null>(null);

  const [stationPrimaryRigs, setStationPrimaryRigs] = useState<string[]>([
    "tricam_compact_rig",
    "scheimpflug_hex_rig",
  ]);
  const [stationIncludeStereoSecondary, setStationIncludeStereoSecondary] = useState(true);
  const [stationRigInputs, setStationRigInputs] = useState<RigStationInput[]>([]);
  const [stationPolicyKind, setStationPolicyKind] = useState<ControlPolicy["kind"]>("multi_shot");
  const [stationDualWavelength, setStationDualWavelength] = useState(false);
  const [stationFamilies, setStationFamilies] = useState<CandidateFamilyKind[]>([
    "annular_bowl",
    "annular_cone",
    "faceted_annulus",
    "bowl_with_side_wall",
    "direct_diffuse_panels",
    "direct_ring_reference",
  ]);
  const [stationMaxEvalsPerFamily, setStationMaxEvalsPerFamily] = useState(24);
  const [stationVerifying, setStationVerifying] = useState(false);
  const [selectedFinalistIdx, setSelectedFinalistIdx] = useState(0);

  const defaultStationConstraints: ControlConstraints = useMemo(
    () => ({
      min_diffuse_well_fraction: 0.25,
      min_michelson_contrast: 0.35,
      max_glare_ratio_gamma: 0.35,
      max_well_fraction: 0.92,
      max_optical_power_w: 36,
      max_electrical_power_w: 110,
      exposure_bounds_ms: [0.2, 25],
      power_penalty_lambda: 0.002,
      pwm_bits: 10,
    }),
    [],
  );

  const [scope, setScope] = useState<"single_scene" | "device_fleet">("single_scene");
  const [autoExposeSingle, setAutoExposeSingle] = useState(false);
  const [objective, setObjective] = useState<OptimizationObjective>(() =>
    buildObjectiveFromPreset("balanced"),
  );
  const [algorithm, setAlgorithm] = useState<OptimizerAlgorithm>("hybrid_global_local");
  const [maxEvals, setMaxEvals] = useState(120);

  const [optRadius, setOptRadius] = useState(true);
  const [optZ, setOptZ] = useState(true);
  const [optFwhm, setOptFwhm] = useState(true);
  const [optRy, setOptRy] = useState(true);
  const [optRx, setOptRx] = useState(false);
  const [optRz, setOptRz] = useState(true);
  const [optPower, setOptPower] = useState(false);
  const [optGroups, setOptGroups] = useState(true);
  const [searchLayouts, setSearchLayouts] = useState(false);

  const hasDiffuser = Boolean(
    scene?.lighting.modifiers?.some((m) => m.kind === "diffuser" && m.enabled),
  );
  const [optHaze, setOptHaze] = useState(true);

  const handleRun = async () => {
    if (!scene) return;
    setDetectorVerify(null);
    const candidateKinds: LayoutKind[] = searchLayouts
      ? ["ring", "dual_bars", "four_quadrant"]
      : [];
    const variables = {
      radius_m: optRadius ? ([0.05, 0.25] as [number, number]) : null,
      z_m: optZ ? ([-0.02, 0.14] as [number, number]) : null,
      fwhm_deg: optFwhm ? ([18, 125] as [number, number]) : null,
      tilt_ry_deg: optRy ? ([-55, 65] as [number, number]) : null,
      tilt_rx_deg: optRx ? ([-45, 45] as [number, number]) : null,
      rotate_rz_deg: optRz ? ([-90, 90] as [number, number]) : null,
      total_power_w: optPower ? ([0.6, 12.0] as [number, number]) : null,
      optimize_group_scales: optGroups,
      diffuser_haze: hasDiffuser && optHaze ? ([0.15, 0.98] as [number, number]) : null,
      candidate_layout_kinds: candidateKinds,
    };

    if (scope === "device_fleet") {
      const setups = await buildFleetSetupItems();
      await runSystemOptimize({
        target: {
          kind: "device_fleet",
          setups,
          shared_lighting: scene.lighting,
          auto_expose_per_device: fleetAutoExpose,
        },
        objective,
        variables,
        algorithm,
        max_evaluations: maxEvals,
        seed: 42,
      });
    } else {
      await runSystemOptimize({
        target: {
          kind: "single_scene",
          scene,
          auto_expose: autoExposeSingle,
        },
        objective,
        variables,
        algorithm,
        max_evaluations: maxEvals,
        seed: 42,
      });
    }
  };

  const convergenceSeries: Series[] = useMemo(() => {
    if (!optResult || optResult.history.length === 0) return [];
    return [
      {
        name: "Best Score (0-100)",
        points: optResult.history.map((h) => ({ x: h.eval_index, y: h.best_score_0_100 })),
      },
    ];
  }, [optResult]);

  const metricRows: MetricCompareRow[] = useMemo(() => {
    if (!optResult) return [];
    const b = optResult.before_metrics;
    const a = optResult.after_metrics;
    return [
      {
        key: "score",
        metric: "Score (0–100)",
        before: b.score_0_100.toFixed(1),
        after: a.score_0_100.toFixed(1),
        improved: a.score_0_100 > b.score_0_100 + 0.1 ? true : a.score_0_100 < b.score_0_100 - 0.1 ? false : null,
      },
      {
        key: "contrast",
        metric: "Worst Contrast (%)",
        before: (b.worst_contrast * 100).toFixed(1),
        after: (a.worst_contrast * 100).toFixed(1),
        improved: a.worst_contrast > b.worst_contrast + 1e-3 ? true : a.worst_contrast < b.worst_contrast - 1e-3 ? false : null,
      },
      {
        key: "glare",
        metric: "Worst Glare p95 (%)",
        before: (b.worst_glare_p95 * 100).toFixed(1),
        after: (a.worst_glare_p95 * 100).toFixed(1),
        improved: a.worst_glare_p95 < b.worst_glare_p95 - 1e-3 ? true : a.worst_glare_p95 > b.worst_glare_p95 + 1e-3 ? false : null,
      },
      {
        key: "unif",
        metric: "Worst Uniformity (%)",
        before: (b.worst_uniformity * 100).toFixed(1),
        after: (a.worst_uniformity * 100).toFixed(1),
        improved: a.worst_uniformity > b.worst_uniformity + 1e-3 ? true : a.worst_uniformity < b.worst_uniformity - 1e-3 ? false : null,
      },
      {
        key: "sat",
        metric: "Worst Saturation (%)",
        before: (b.worst_saturation * 100).toFixed(1),
        after: (a.worst_saturation * 100).toFixed(1),
        improved: a.worst_saturation < b.worst_saturation - 1e-3 ? true : a.worst_saturation > b.worst_saturation + 1e-3 ? false : null,
      },
      {
        key: "crlb",
        metric: "Worst CRLB (px)",
        before: b.worst_crlb_px.toFixed(3),
        after: a.worst_crlb_px.toFixed(3),
        improved: a.worst_crlb_px < b.worst_crlb_px - 1e-4 ? true : a.worst_crlb_px > b.worst_crlb_px + 1e-4 ? false : null,
      },
      {
        key: "power",
        metric: "Total Optical Power (W)",
        before: b.total_power_w.toFixed(2),
        after: a.total_power_w.toFixed(2),
        improved: null,
      },
    ];
  }, [optResult]);

  const metricCols: Column<MetricCompareRow>[] = useMemo(
    () => [
      { key: "metric", header: "Metric", cell: (r) => r.metric },
      { key: "before", header: "Before", numeric: true, cell: (r) => r.before },
      {
        key: "after",
        header: "Optimized",
        numeric: true,
        cell: (r) => (
          <Badge tone={r.improved === true ? "normal" : r.improved === false ? "defect" : "neutral"}>
            {r.after}
          </Badge>
        ),
      },
    ],
    [],
  );

  const paramCols: Column<OptimizedParamDelta>[] = useMemo(
    () => [
      { key: "name", header: "Parameter", cell: (r) => r.name },
      { key: "before", header: "Before", numeric: true, cell: (r) => `${r.before.toFixed(1)} ${r.unit}` },
      { key: "after", header: "After", numeric: true, cell: (r) => `${r.after.toFixed(1)} ${r.unit}` },
    ],
    [],
  );

  const handleVerifyDetector = async () => {
    if (!scene || !optResult) return;
    setVerifyingDetector(true);
    try {
      const res = await api.verifyOptimizedDetector(
        scene,
        optResult.optimized_lighting,
        activeCameraId,
      );
      setDetectorVerify(res);
      toast({
        title: `Detector verified on ${res.camera_id}`,
        description: `Detection ${(res.before_detector.detection_rate * 100).toFixed(0)}% → ${(res.after_detector.detection_rate * 100).toFixed(0)}%`,
        tone: "success",
      });
    } catch (err) {
      toast({
        title: "Detector verification failed",
        description: err instanceof Error ? err.message : String(err),
        tone: "error",
      });
    } finally {
      setVerifyingDetector(false);
    }
  };

  const paretoCols: Column<ParetoPoint>[] = useMemo(
    () => [
      {
        key: "score",
        header: "Score",
        numeric: true,
        cell: (r) => <Badge tone="normal">{r.score_0_100.toFixed(1)}</Badge>,
      },
      {
        key: "glare",
        header: "Glare p95 %",
        numeric: true,
        cell: (r) => (r.worst_glare_p95 * 100).toFixed(1),
      },
      {
        key: "contrast",
        header: "Contrast %",
        numeric: true,
        cell: (r) => (r.worst_contrast * 100).toFixed(1),
      },
      {
        key: "power",
        header: "Power W",
        numeric: true,
        cell: (r) => r.total_power_w.toFixed(2),
      },
    ],
    [],
  );

  if (!scene) return null;

  const handleDeriveStationVolume = async () => {
    const secondary = stationIncludeStereoSecondary ? ["stereo_highres_cmount"] : [];
    const res = await deriveMultiRigWorkVolume(stationPrimaryRigs, secondary);
    if (res) {
      setStationRigInputs(res.rigInputs);
      toast({
        title: `Derived volume for ${res.envelope.rigs.length} rigs`,
        description: `Max station R=${(res.envelope.max_station_outer_radius_m * 1000).toFixed(1)} mm`,
        tone: "success",
      });
    }
  };

  const handleStartStationStudy = async () => {
    let rigInputs = stationRigInputs;
    let envelope = stationEnvelope;
    if (!envelope || rigInputs.length === 0) {
      const secondary = stationIncludeStereoSecondary ? ["stereo_highres_cmount"] : [];
      const res = await deriveMultiRigWorkVolume(stationPrimaryRigs, secondary);
      if (!res) return;
      rigInputs = res.rigInputs;
      envelope = res.envelope;
      setStationRigInputs(rigInputs);
    }
    const policy: ControlPolicy =
      stationPolicyKind === "multi_shot"
        ? {
            kind: "multi_shot",
            max_shots: 2,
            max_sequence_energy_j: 2.5,
            max_sequence_time_ms: 40,
            settle_time_ms: 1.5,
          }
        : { kind: stationPolicyKind };

    await startStationOptimize({
      envelope,
      rig_inputs: rigInputs,
      candidate_families: stationFamilies,
      materials: DEFAULT_STATION_MATERIALS,
      policy,
      constraints: defaultStationConstraints,
      wavelength_nm: 405,
      secondary_wavelength_nm: stationDualWavelength ? 525 : null,
      n_sectors: 8,
      max_evaluations_per_family: stationMaxEvalsPerFamily,
      seed: 42,
      radiosity: { enabled: true, max_iters: 6, tolerance: 1e-4 },
      verify_finalists: 3,
      include_secondary_rigs_in_control: false,
      require_zero_direct_pupil_sight: true,
    });
  };

  const handleVerifyStation = async () => {
    setStationVerifying(true);
    try {
      await verifyStationFinalist(selectedFinalistIdx);
    } finally {
      setStationVerifying(false);
    }
  };

  const handleDownloadReplay = async () => {
    const finalist = stationOptResult?.finalists[selectedFinalistIdx];
    if (!finalist) return;
    try {
      const table = await api.exportStationReplay(
        finalist.design,
        finalist.control_solution,
        defaultStationConstraints,
      );
      const blob = new Blob([JSON.stringify(table, null, 2)], { type: "application/json" });
      const url = URL.createObjectURL(blob);
      const a = document.createElement("a");
      a.href = url;
      a.download = `${finalist.design.id}_replay.json`;
      a.click();
      URL.revokeObjectURL(url);
    } catch (err) {
      toast({
        title: "Replay export failed",
        description: err instanceof Error ? err.message : String(err),
        tone: "error",
      });
    }
  };

  const stationFinalistCols: Column<VerifiedStationFinalist>[] = [
    { key: "rank", header: "#", width: "42px", cell: (r) => `#${r.rank}` },
    { key: "family", header: "Family", cell: (r) => r.design.name },
    {
      key: "feasible",
      header: "Status",
      width: "86px",
      cell: (r) => (
        <Badge tone={r.control_solution.feasible ? "normal" : "warning"}>
          {r.control_solution.feasible ? "Feasible" : "Violated"}
        </Badge>
      ),
    },
    {
      key: "glare",
      header: "Glare Ratio",
      numeric: true,
      cell: (r) => `${r.control_solution.heldout_validation.worst_glare_ratio.toFixed(2)}`,
    },
    {
      key: "contrast",
      header: "Min Contrast",
      numeric: true,
      cell: (r) => `${(r.control_solution.heldout_validation.min_contrast * 100).toFixed(1)}%`,
    },
    {
      key: "power",
      header: "Elec Power",
      numeric: true,
      cell: (r) => `${r.electrical_power_w.toFixed(1)} W`,
    },
    {
      key: "throughput",
      header: "Throughput",
      numeric: true,
      cell: (r) => `${(r.optical_throughput * 100).toFixed(2)}%`,
    },
  ];

  const stationParetoCols: Column<StationParetoPoint>[] = [
    { key: "id", header: "Candidate", cell: (r) => r.candidate_id },
    { key: "family", header: "Family", cell: (r) => r.family },
    { key: "material", header: "Material", cell: (r) => r.material_id },
    {
      key: "glare",
      header: "Glare",
      numeric: true,
      cell: (r) => r.worst_glare_ratio.toFixed(2),
    },
    {
      key: "contrast",
      header: "Contrast",
      numeric: true,
      cell: (r) => `${(r.min_contrast * 100).toFixed(1)}%`,
    },
    {
      key: "power",
      header: "Power",
      numeric: true,
      cell: (r) => `${r.electrical_power_w.toFixed(1)} W`,
    },
    {
      key: "clear",
      header: "Clearance",
      numeric: true,
      cell: (r) => `${r.min_mech_clearance_mm.toFixed(1)} mm`,
    },
  ];

  return (
    <div className="flex h-full flex-col gap-3 overflow-y-auto bg-ground p-4">
      <div className="flex flex-wrap items-center justify-between gap-2 rounded-panel border border-line bg-surface px-3 py-2">
        <div className="text-xs font-medium text-fg">Optimization Workspace</div>
        <ChoiceGroup
          ariaLabel="Optimization workspace mode"
          value={optMode}
          onValueChange={(v) => setOptMode(v)}
          options={[
            { value: "quick_ring_bar", label: "Quick Ring/Bar" },
            { value: "annular_station", label: "Annular Station Study" },
          ]}
        />
      </div>

      {optMode === "annular_station" ? (
        <>
          <Section
            title="Annular Illumination Station Study"
            hint="Derive 3D calibration work volume, optimize reflector + 8×2 LED array + LP control, and verify detectors + bundle adjustment"
            actions={
              <div className="flex flex-wrap items-center gap-2">
                <Button variant="secondary" onClick={() => void handleDeriveStationVolume()}>
                  Derive Work Volume
                </Button>
                {stationOptStatus === "running" || stationOptStatus === "cancelling" ? (
                  <Button variant="secondary" onClick={() => void cancelStationOptimize()}>
                    <Square className="size-3.5" />
                    Cancel ({stationOptStatus})
                  </Button>
                ) : (
                  <Button onClick={() => void handleStartStationStudy()}>
                    <Play className="size-3.5" />
                    Run Station Study
                  </Button>
                )}
              </div>
            }
          >
            <div className="grid grid-cols-1 gap-3 md:grid-cols-3">
              <div className="flex flex-col gap-2">
                <Field label="Primary Hard Rigs">
                  <div className="flex flex-wrap gap-1.5">
                    {[
                      { id: "tricam_compact_rig", label: "Tri-Cam (3)" },
                      { id: "scheimpflug_hex_rig", label: "Hex Tilt (6)" },
                    ].map((rig) => {
                      const active = stationPrimaryRigs.includes(rig.id);
                      return (
                        <Button
                          key={rig.id}
                          size="sm"
                          variant={active ? "primary" : "secondary"}
                          onClick={() =>
                            setStationPrimaryRigs((prev) =>
                              active && prev.length > 1
                                ? prev.filter((x) => x !== rig.id)
                                : active
                                  ? prev
                                  : [...prev, rig.id],
                            )
                          }
                        >
                          {rig.label}
                        </Button>
                      );
                    })}
                  </div>
                </Field>
                <div className="pt-1">
                  <Switch
                    checked={stationIncludeStereoSecondary}
                    onCheckedChange={setStationIncludeStereoSecondary}
                    label="Include Stereo (2nd priority soft eval)"
                  />
                </div>
              </div>

              <div className="flex flex-col gap-2">
                <Field label="Control Policy">
                  <ChoiceGroup
                    ariaLabel="Station control policy"
                    value={stationPolicyKind}
                    onValueChange={(v) => setStationPolicyKind(v)}
                    options={[
                      { value: "uniform", label: "Uniform" },
                      { value: "static", label: "Static" },
                      { value: "adaptive", label: "Adaptive" },
                      { value: "multi_shot", label: "Multi-Shot" },
                    ]}
                  />
                </Field>
                <div className="pt-1">
                  <Switch
                    checked={stationDualWavelength}
                    onCheckedChange={setStationDualWavelength}
                    label="Dual-Bank 405 + 525 nm"
                  />
                </div>
              </div>

              <div className="flex flex-col gap-2">
                <Field label="Candidate Families">
                  <div className="flex flex-wrap gap-1">
                    {ALL_CANDIDATE_FAMILIES.map((f) => {
                      const active = stationFamilies.includes(f.id);
                      return (
                        <Button
                          key={f.id}
                          size="sm"
                          variant={active ? "primary" : "secondary"}
                          onClick={() =>
                            setStationFamilies((prev) =>
                              active && prev.length > 1
                                ? prev.filter((x) => x !== f.id)
                                : active
                                  ? prev
                                  : [...prev, f.id],
                            )
                          }
                        >
                          {f.label}
                        </Button>
                      );
                    })}
                  </div>
                </Field>
                <Field label="Evaluations / Family">
                  <NumberInput
                    value={stationMaxEvalsPerFamily}
                    onValueChange={(v) => v !== null && setStationMaxEvalsPerFamily(Math.max(4, Math.round(v)))}
                    min={4}
                    max={120}
                  />
                </Field>
              </div>
            </div>
          </Section>

          {stationEnvelope && (
            <Section title="Derived Multi-Rig Work Volume & Clearance Envelope">
              <ReadoutStrip
                items={[
                  {
                    label: "Rigs",
                    value: `${stationEnvelope.rigs.length} (${stationEnvelope.rigs.map((r) => r.rig_id).join(", ")})`,
                  },
                  {
                    label: "Primary Work Box Z",
                    value: `${(stationEnvelope.primary_work_box_m[2][0] * 1000).toFixed(0)}..${(stationEnvelope.primary_work_box_m[2][1] * 1000).toFixed(0)} mm`,
                  },
                  {
                    label: "Station Outer R",
                    value: `${(stationEnvelope.max_station_outer_radius_m * 1000).toFixed(1)} mm`,
                  },
                  {
                    label: "Max Station Z",
                    value: `${(stationEnvelope.max_station_height_m * 1000).toFixed(1)} mm`,
                  },
                ]}
              />
            </Section>
          )}

          {stationOptResult && (
            <>
              <Section
                title="Station Finalists & Constraint Diagnostics"
                hint={`${stationOptResult.feasible_candidates_found}/${stationOptResult.evaluations_run} feasible in ${stationOptResult.elapsed_ms} ms`}
                actions={
                  <div className="flex flex-wrap items-center gap-2">
                    <Button
                      variant="secondary"
                      disabled={stationVerifying || stationOptResult.finalists.length === 0}
                      onClick={() => void handleVerifyStation()}
                    >
                      <ShieldCheck className="size-3.5" />
                      {stationVerifying ? "Verifying…" : "Verify Detectors + Calibration"}
                    </Button>
                    <Button
                      variant="secondary"
                      disabled={stationOptResult.finalists.length === 0}
                      onClick={() => void handleDownloadReplay()}
                    >
                      <Download className="size-3.5" />
                      Replay JSON
                    </Button>
                  </div>
                }
              >
                {stationOptResult.infeasibility_summary && (
                  <div className="mb-2 rounded-control border border-warn/40 bg-warn/10 px-3 py-2 text-xs text-warn">
                    {stationOptResult.infeasibility_summary}
                  </div>
                )}
                <Table
                  columns={stationFinalistCols}
                  rows={stationOptResult.finalists}
                  rowKey={(r) => `${r.rank}_${r.design.id}`}
                  caption="Click any finalist to select and apply to Studio 3D viewport"
                  onRowClick={(row) => {
                    const idx = stationOptResult.finalists.indexOf(row);
                    if (idx >= 0) setSelectedFinalistIdx(idx);
                    const drives =
                      row.control_solution.per_pose_commands[0]?.shots[0]?.quantized_drives;
                    applyStationDesignToStudio(row.design, drives);
                  }}
                />
                {stationOptResult.finalists[selectedFinalistIdx] && (
                  <div className="mt-2 grid grid-cols-1 gap-2 rounded-control border border-line bg-raised p-2.5 text-xs md:grid-cols-2">
                    <div>
                      <span className="font-medium text-fg">Selected Finalist Violations:</span>{" "}
                      {stationOptResult.finalists[selectedFinalistIdx].control_solution.heldout_validation.violations.length}
                      {stationOptResult.finalists[selectedFinalistIdx].control_solution.heldout_validation.violations
                        .slice(0, 3)
                        .map((v, idx) => (
                          <div key={idx} className="font-mono text-[10px] text-fg-subtle">
                            {v.rig_id}/{v.pose_id}/{v.camera_id}: {v.constraint_kind} (slack {v.slack_value.toFixed(3)})
                          </div>
                        ))}
                    </div>
                    <div>
                      <span className="font-medium text-fg">Secondary Rig (Stereo) Status:</span>
                      {stationOptResult.finalists[selectedFinalistIdx].secondary_rig_evals.length === 0 ? (
                        <div className="text-[11px] text-fg-subtle">No secondary rig evaluated</div>
                      ) : (
                        stationOptResult.finalists[selectedFinalistIdx].secondary_rig_evals.map((s) => (
                          <div key={s.rig_id} className="font-mono text-[10px] text-fg-muted">
                            {s.rig_id}: {s.feasible ? "FEASIBLE" : "INFEASIBLE"} · glare {s.worst_glare_ratio.toFixed(2)} · contrast {(s.min_contrast * 100).toFixed(1)}% · exp {s.required_exposure_ms.toFixed(2)} ms
                          </div>
                        ))
                      )}
                    </div>
                  </div>
                )}
              </Section>

              {stationVerifyResult && (
                <Section title="Multi-Pose Detector & Bundle-Adjustment Round-Trip Verification">
                  <ReadoutStrip
                    items={[
                      {
                        label: "Completeness",
                        value: `${(stationVerifyResult.detector_report.overall_completeness * 100).toFixed(1)}%`,
                      },
                      {
                        label: "Detector RMS / p95",
                        value: `${stationVerifyResult.detector_report.overall_rms_error_px.toFixed(3)} / ${stationVerifyResult.detector_report.overall_p95_error_px.toFixed(3)} px`,
                      },
                      {
                        label: "Held-Out BA Reproj",
                        value: stationVerifyResult.calibration_report
                          ? `${stationVerifyResult.calibration_report.heldout_reproj_rms_px.toFixed(3)} px`
                          : "—",
                      },
                      {
                        label: "Focal / Pose Drift",
                        value: stationVerifyResult.calibration_report
                          ? `${stationVerifyResult.calibration_report.max_focal_err_px.toFixed(2)} px · ${stationVerifyResult.calibration_report.max_rel_trans_err_mm.toFixed(2)} mm`
                          : "—",
                      },
                    ]}
                  />
                </Section>
              )}

              {stationOptResult.pareto_front.length > 0 && (
                <div className="rounded-panel border border-line bg-surface">
                  <Table
                    columns={stationParetoCols}
                    rows={stationOptResult.pareto_front}
                    rowKey={(r) => r.candidate_id}
                    caption="Station Pareto front (glare ratio vs contrast vs electrical power; click row to apply to Studio)"
                    onRowClick={(row) => applyStationDesignToStudio(row.design)}
                  />
                </div>
              )}
            </>
          )}
        </>
      ) : (
        <>
          <Section
            title="Lighting System Optimizer"
            hint="Global + local physics optimization over LED geometry, symmetrical orientation (Rx/Ry/Rz), beam cone, and dimmers"
            actions={
              <div className="flex flex-wrap items-center gap-2">
                <Button onClick={() => void handleRun()} disabled={loadingSystemOpt}>
                  <Play className="size-3.5" />
                  {loadingSystemOpt ? "Optimizing…" : "Run Optimization"}
                </Button>
                {optResult && (
                  <>
                    <Button variant="secondary" onClick={() => applyOptimizedLighting()}>
                      <Check className="size-3.5" />
                      Apply to Studio
                    </Button>
                    <Button variant="secondary" onClick={() => compareOptimizedLighting()}>
                      <GitCompare className="size-3.5" />
                      Compare A/B
                    </Button>
                    <Button
                      variant="secondary"
                      onClick={() => void handleVerifyDetector()}
                      disabled={verifyingDetector}
                    >
                      <ShieldCheck className="size-3.5" />
                  {verifyingDetector ? "Verifying…" : "Verify Rust Detector"}
                </Button>
              </>
            )}
          </div>
        }
      >
        <div className="grid grid-cols-1 gap-3 lg:grid-cols-3">
          <div className="flex flex-col gap-2">
            <Field label="Target Scope">
              <ChoiceGroup
                columns={2}
                ariaLabel="Optimization target scope"
                value={scope}
                onValueChange={setScope}
                options={[
                  { value: "single_scene", label: "Active Setup" },
                  { value: "device_fleet", label: "Device Fleet" },
                ]}
              />
            </Field>
            <Field label="Objective Profile">
              <ChoiceGroup
                columns={2}
                ariaLabel="Optimization objective preset"
                value={objective.preset}
                onValueChange={(p) => setObjective(buildObjectiveFromPreset(p))}
                options={[
                  { value: "balanced", label: "Balanced" },
                  { value: "minimize_glare", label: "Zero-Glare" },
                  { value: "maximize_uniformity", label: "Uniformity" },
                  { value: "low_power", label: "Low Power" },
                ]}
              />
            </Field>
          </div>

          <div className="flex flex-col gap-2">
            <Field label="Optimization Algorithm">
              <ChoiceGroup
                columns={3}
                ariaLabel="Optimizer algorithm"
                value={algorithm}
                onValueChange={setAlgorithm}
                options={[
                  { value: "hybrid_global_local", label: "Hybrid" },
                  { value: "differential_evolution", label: "Diff. Evol." },
                  { value: "coordinate_search", label: "Local" },
                ]}
              />
            </Field>
            <Field label="Evaluation Budget">
              <Slider
                value={maxEvals}
                min={30}
                max={300}
                step={15}
                readout={`${maxEvals} evals`}
                onValueChange={setMaxEvals}
                aria-label="Max evaluations"
              />
            </Field>
            <div className="flex flex-wrap items-center gap-3 pt-0.5">
              {scope === "single_scene" && (
                <Switch
                  checked={autoExposeSingle}
                  onCheckedChange={setAutoExposeSingle}
                  label="Auto-expose"
                />
              )}
              <Switch
                checked={searchLayouts}
                onCheckedChange={setSearchLayouts}
                label="Search Ring/Bars/Quad"
              />
            </div>
          </div>

          <div className="flex flex-col gap-1.5">
            <span className="text-[11px] font-semibold text-fg-muted uppercase">
              Decision Variables
            </span>
            <div className="grid grid-cols-2 gap-x-3 gap-y-1">
              <Switch checked={optRadius} onCheckedChange={setOptRadius} label="Radius / Spacing" />
              <Switch checked={optZ} onCheckedChange={setOptZ} label="Z Offset" />
              <Switch checked={optFwhm} onCheckedChange={setOptFwhm} label="Beam FWHM" />
              <Switch checked={optRy} onCheckedChange={setOptRy} label="Radial Tilt Ry" />
              <Switch checked={optRx} onCheckedChange={setOptRx} label="Tangential Rx" />
              <Switch checked={optRz} onCheckedChange={setOptRz} label="Azimuth Rz" />
              <Switch checked={optPower} onCheckedChange={setOptPower} label="Total Power" />
              <Switch checked={optGroups} onCheckedChange={setOptGroups} label="Group Dimmers" />
              {hasDiffuser && (
                <Switch checked={optHaze} onCheckedChange={setOptHaze} label="Diffuser Haze" />
              )}
            </div>
            <div className="grid grid-cols-2 gap-2 pt-1">
              <Field label="Glare Weight">
                <NumberInput
                  value={objective.w_glare}
                  min={0}
                  max={5}
                  step={0.2}
                  onValueChange={(v) =>
                    v !== null && setObjective((o) => ({ ...o, preset: "custom", w_glare: v }))
                  }
                />
              </Field>
              <Field label="Worst-Case Blend">
                <NumberInput
                  value={objective.w_worst_case_blend}
                  min={0}
                  max={1}
                  step={0.1}
                  onValueChange={(v) =>
                    v !== null &&
                    setObjective((o) => ({ ...o, preset: "custom", w_worst_case_blend: v }))
                  }
                />
              </Field>
            </div>
          </div>
        </div>
      </Section>

      {optResult && (
        <>
          <ReadoutStrip
            items={[
              {
                label: "Chosen Layout",
                value: optResult.chosen_layout_kind.replace(/_/g, " "),
              },
              {
                label: "Loss",
                value: `${optResult.before_loss.toFixed(3)} → ${optResult.after_loss.toFixed(3)}`,
              },
              {
                label: "Score",
                value: `${optResult.before_metrics.score_0_100.toFixed(1)} → ${optResult.after_metrics.score_0_100.toFixed(1)}`,
              },
              { label: "Evaluations", value: `${optResult.evaluations_run}` },
              { label: "Runtime", value: `${optResult.elapsed_ms} ms` },
            ]}
          />

          {convergenceSeries.length > 0 && (
            <div className="rounded-panel border border-line bg-surface p-3">
              <LineChart
                series={convergenceSeries}
                label="Optimization Convergence (Best Score vs Evaluation)"
                xLabel="Evaluation"
                yLabel="Score"
                yDomain={[0, 100]}
                height={150}
              />
            </div>
          )}

          <div className="grid grid-cols-1 gap-3 lg:grid-cols-2">
            <div className="rounded-panel border border-line bg-surface">
              <Table
                columns={metricCols}
                rows={metricRows}
                rowKey={(r) => r.key}
                caption="Before vs Optimized Metrics"
              />
            </div>
            <div className="rounded-panel border border-line bg-surface">
              <Table
                columns={paramCols}
                rows={optResult.parameter_summary}
                rowKey={(r) => r.name}
                caption="Optimized Lighting Parameters"
              />
            </div>
          </div>

          {detectorVerify && (
            <Section
              title={`Exact Rust Detector Verification (${detectorVerify.camera_id})`}
              hint="2× supersampled camera render + real ringgrid / PuzzleBoard detector"
            >
              <ReadoutStrip
                items={[
                  {
                    label: "Det Rate",
                    value: `${(detectorVerify.before_detector.detection_rate * 100).toFixed(0)}% → ${(detectorVerify.after_detector.detection_rate * 100).toFixed(0)}%`,
                  },
                  {
                    label: "RMS Error",
                    value: `${detectorVerify.before_detector.rms_error_px !== null ? detectorVerify.before_detector.rms_error_px.toFixed(3) : "—"} → ${detectorVerify.after_detector.rms_error_px !== null ? detectorVerify.after_detector.rms_error_px.toFixed(3) : "—"} px`,
                  },
                  {
                    label: "Glare p95",
                    value: `${(detectorVerify.before_metrics.p95_glare_fraction * 100).toFixed(1)}% → ${(detectorVerify.after_metrics.p95_glare_fraction * 100).toFixed(1)}%`,
                  },
                  {
                    label: "Contrast",
                    value: `${(detectorVerify.before_metrics.michelson_contrast * 100).toFixed(1)}% → ${(detectorVerify.after_metrics.michelson_contrast * 100).toFixed(1)}%`,
                  },
                ]}
              />
            </Section>
          )}

          {optResult.pareto_front && optResult.pareto_front.length > 1 && (
            <div className="rounded-panel border border-line bg-surface">
              <Table
                columns={paretoCols}
                rows={optResult.pareto_front}
                rowKey={(r) => String(r.eval_index)}
                caption="Non-dominated Pareto trade-offs (click any row to apply that candidate to Studio)"
                onRowClick={(row) => applyOptimizedLighting(row.lighting)}
              />
            </div>
          )}
        </>
      )}
        </>
      )}
    </div>
  );
}
