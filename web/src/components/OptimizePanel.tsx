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
import { Check, GitCompare, Play, ShieldCheck } from "lucide-react";
import { api } from "../api/client";
import { useCalibLightStore } from "../store/useCalibLightStore";
import type {
  LayoutKind,
  ObjectivePreset,
  OptimizationObjective,
  OptimizedParamDelta,
  OptimizeVerifyDetectorResponse,
  OptimizerAlgorithm,
  ParetoPoint,
} from "../types/api";
import { ChoiceGroup } from "./ChoiceGroup";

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
  const [verifyingDetector, setVerifyingDetector] = useState(false);
  const [detectorVerify, setDetectorVerify] = useState<OptimizeVerifyDetectorResponse | null>(null);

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

  return (
    <div className="flex h-full flex-col gap-3 overflow-y-auto bg-ground p-4">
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
    </div>
  );
}
