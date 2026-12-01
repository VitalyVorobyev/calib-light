import { useMemo } from "react";
import { LineChart, type Series } from "@vitavision/charts";
import {
  Badge,
  Button,
  Field,
  NumberInput,
  ReadoutStrip,
  Section,
  Switch,
  Table,
  toast,
  type Column,
} from "@vitavision/ui";
import { Download, Play } from "lucide-react";
import { api } from "../api/client";
import { useCalibLightStore } from "../store/useCalibLightStore";
import type { Pose3 } from "../types/api";

interface SweepRow {
  key: string;
  poseIndex: number;
  poseName: string;
  pose: Pose3;
  cameraId: string;
  irrMean: number;
  irrUniformity: number;
  contrast: number;
  usableDn: number;
  glareP95: number;
  satFrac: number;
  actAmb: number;
  crlbPx: number;
  detRate: number | null;
  detRmsPx: number | null;
}

function triggerDownload(filename: string, content: string, mime: string) {
  const blob = new Blob([content], { type: mime });
  const url = URL.createObjectURL(blob);
  const a = document.createElement("a");
  a.href = url;
  a.download = filename;
  a.click();
  URL.revokeObjectURL(url);
}

export function SweepPanel() {
  const scene = useCalibLightStore((s) => s.scene);
  const updateScene = useCalibLightStore((s) => s.updateScene);
  const sweepData = useCalibLightStore((s) => s.sweepData);
  const loadingSweep = useCalibLightStore((s) => s.loadingSweep);
  const runSweep = useCalibLightStore((s) => s.runSweep);
  const runDetectorOnSweep = useCalibLightStore((s) => s.runDetectorOnSweep);
  const setRunDetectorOnSweep = useCalibLightStore((s) => s.setRunDetectorOnSweep);
  const setActiveCameraId = useCalibLightStore((s) => s.setActiveCameraId);
  const setWorkspaceTab = useCalibLightStore((s) => s.setWorkspaceTab);
  const setAnalysisTab = useCalibLightStore((s) => s.setAnalysisTab);

  const rows: SweepRow[] = useMemo(() => {
    if (!sweepData) return [];
    const out: SweepRow[] = [];
    for (const p of sweepData.sweep.poses) {
      p.cameras.forEach((c, camIdx) => {
        const det = sweepData.detector_summary?.per_pose_per_camera[p.pose_index]?.[camIdx];
        out.push({
          key: `${p.pose_index}_${c.camera_id}`,
          poseIndex: p.pose_index,
          poseName: p.pose_name,
          pose: p.pose,
          cameraId: c.camera_id,
          irrMean: p.irradiance.mean_w_m2,
          irrUniformity: p.irradiance.uniformity_min_over_max,
          contrast: c.michelson_contrast,
          usableDn: c.usable_signal_dn,
          glareP95: c.p95_glare_fraction,
          satFrac: c.saturated_fraction,
          actAmb: c.active_to_ambient_ratio,
          crlbPx: c.crlb_proxy_px,
          detRate: det ? det.detection_rate : null,
          detRmsPx: det && Number.isFinite(det.rms_error_px) ? det.rms_error_px : null,
        });
      });
    }
    return out;
  }, [sweepData]);

  const chartSeries: Series[] = useMemo(() => {
    if (!sweepData) return [];
    return [
      {
        name: "Worst Contrast (%)",
        points: sweepData.sweep.poses.map((p) => ({
          x: p.pose_index,
          y: p.worst_camera_contrast * 100,
        })),
      },
      {
        name: "Uniformity Min/Max (%)",
        points: sweepData.sweep.poses.map((p) => ({
          x: p.pose_index,
          y: p.irradiance.uniformity_min_over_max * 100,
        })),
      },
      {
        name: "Worst Glare p95 (%)",
        points: sweepData.sweep.poses.map((p) => ({
          x: p.pose_index,
          y: p.worst_camera_glare_p95 * 100,
        })),
      },
    ];
  }, [sweepData]);

  const columns: Column<SweepRow>[] = useMemo(
    () => [
      {
        key: "pose",
        header: "Pose",
        cell: (r) => <span className="font-mono text-xs">{r.poseName}</span>,
        sortValue: (r) => r.poseIndex,
      },
      {
        key: "cam",
        header: "Cam",
        cell: (r) => <span className="font-mono text-xs">{r.cameraId}</span>,
        sortValue: (r) => r.cameraId,
      },
      {
        key: "unif",
        header: "Unif %",
        numeric: true,
        cell: (r) => (r.irrUniformity * 100).toFixed(1),
        sortValue: (r) => r.irrUniformity,
      },
      {
        key: "contrast",
        header: "Contrast %",
        numeric: true,
        cell: (r) => (r.contrast * 100).toFixed(1),
        sortValue: (r) => r.contrast,
      },
      {
        key: "signal",
        header: "Signal DN",
        numeric: true,
        cell: (r) => r.usableDn.toFixed(0),
        sortValue: (r) => r.usableDn,
      },
      {
        key: "glare",
        header: "Glare p95 %",
        numeric: true,
        cell: (r) => (r.glareP95 * 100).toFixed(1),
        sortValue: (r) => r.glareP95,
      },
      {
        key: "sat",
        header: "Sat %",
        numeric: true,
        cell: (r) => (r.satFrac * 100).toFixed(1),
        sortValue: (r) => r.satFrac,
      },
      {
        key: "crlb",
        header: "CRLB px",
        numeric: true,
        cell: (r) => r.crlbPx.toFixed(3),
        sortValue: (r) => r.crlbPx,
      },
      {
        key: "det",
        header: "Det %",
        numeric: true,
        cell: (r) => (r.detRate !== null ? (r.detRate * 100).toFixed(0) : "—"),
        sortValue: (r) => r.detRate ?? -1,
      },
      {
        key: "rms",
        header: "RMS px",
        numeric: true,
        cell: (r) => (r.detRmsPx !== null ? r.detRmsPx.toFixed(3) : "—"),
        sortValue: (r) => r.detRmsPx ?? 999,
      },
    ],
    [],
  );

  if (!scene) return null;

  const handleExportCsv = async () => {
    if (!sweepData) return;
    try {
      const csv = await api.exportCsv(sweepData.sweep);
      triggerDownload("calib_light_sweep.csv", csv, "text/csv;charset=utf-8");
    } catch (err) {
      toast({
        title: "CSV export failed",
        description: err instanceof Error ? err.message : String(err),
        tone: "error",
      });
    }
  };

  const handleExportJson = () => {
    if (!sweepData) return;
    triggerDownload(
      "calib_light_sweep.json",
      JSON.stringify(sweepData, null, 2),
      "application/json",
    );
  };

  const sum = sweepData?.sweep.summary;
  const detSum = sweepData?.detector_summary;

  return (
    <div className="flex h-full flex-col gap-3 overflow-y-auto bg-ground p-4">
      <Section
        title="Pose Sweep Configuration"
        hint="Fixed LEDs stay stationary across all target poses"
        actions={
          <div className="flex items-center gap-2">
            <Switch
              checked={runDetectorOnSweep}
              onCheckedChange={setRunDetectorOnSweep}
              label="Run Rust Detectors"
            />
            <Button onClick={() => void runSweep()} disabled={loadingSweep}>
              <Play className="size-3.5" />
              {loadingSweep ? "Running…" : "Run Pose Sweep"}
            </Button>
            {sweepData && (
              <>
                <Button variant="secondary" onClick={() => void handleExportCsv()}>
                  <Download className="size-3.5" />
                  CSV
                </Button>
                <Button variant="secondary" onClick={handleExportJson}>
                  <Download className="size-3.5" />
                  JSON
                </Button>
              </>
            )}
          </div>
        }
      >
        {scene.pose_sweep.kind === "grid" ? (
          <div className="grid grid-cols-2 gap-2 md:grid-cols-6">
            <Field label="Z min (mm)">
              <NumberInput
                value={Number((scene.pose_sweep.z_m.min * 1000).toFixed(1))}
                onValueChange={(v) => {
                  if (v === null) return;
                  updateScene((prev) =>
                    prev.pose_sweep.kind === "grid"
                      ? {
                          ...prev,
                          pose_sweep: {
                            ...prev.pose_sweep,
                            z_m: { ...prev.pose_sweep.z_m, min: v / 1000 },
                          },
                        }
                      : prev,
                  );
                }}
              />
            </Field>
            <Field label="Z max (mm)">
              <NumberInput
                value={Number((scene.pose_sweep.z_m.max * 1000).toFixed(1))}
                onValueChange={(v) => {
                  if (v === null) return;
                  updateScene((prev) =>
                    prev.pose_sweep.kind === "grid"
                      ? {
                          ...prev,
                          pose_sweep: {
                            ...prev.pose_sweep,
                            z_m: { ...prev.pose_sweep.z_m, max: v / 1000 },
                          },
                        }
                      : prev,
                  );
                }}
              />
            </Field>
            <Field label="Z steps">
              <NumberInput
                value={scene.pose_sweep.z_m.steps}
                min={1}
                max={9}
                onValueChange={(v) => {
                  if (v === null) return;
                  updateScene((prev) =>
                    prev.pose_sweep.kind === "grid"
                      ? {
                          ...prev,
                          pose_sweep: {
                            ...prev.pose_sweep,
                            z_m: { ...prev.pose_sweep.z_m, steps: Math.max(1, Math.round(v)) },
                          },
                        }
                      : prev,
                  );
                }}
              />
            </Field>
            <Field label="Rx min (°)">
              <NumberInput
                value={scene.pose_sweep.rx_deg.min}
                onValueChange={(v) => {
                  if (v === null) return;
                  updateScene((prev) =>
                    prev.pose_sweep.kind === "grid"
                      ? {
                          ...prev,
                          pose_sweep: {
                            ...prev.pose_sweep,
                            rx_deg: { ...prev.pose_sweep.rx_deg, min: v },
                          },
                        }
                      : prev,
                  );
                }}
              />
            </Field>
            <Field label="Rx max (°)">
              <NumberInput
                value={scene.pose_sweep.rx_deg.max}
                onValueChange={(v) => {
                  if (v === null) return;
                  updateScene((prev) =>
                    prev.pose_sweep.kind === "grid"
                      ? {
                          ...prev,
                          pose_sweep: {
                            ...prev.pose_sweep,
                            rx_deg: { ...prev.pose_sweep.rx_deg, max: v },
                          },
                        }
                      : prev,
                  );
                }}
              />
            </Field>
            <Field label="Rx steps">
              <NumberInput
                value={scene.pose_sweep.rx_deg.steps}
                min={1}
                max={9}
                onValueChange={(v) => {
                  if (v === null) return;
                  updateScene((prev) =>
                    prev.pose_sweep.kind === "grid"
                      ? {
                          ...prev,
                          pose_sweep: {
                            ...prev.pose_sweep,
                            rx_deg: { ...prev.pose_sweep.rx_deg, steps: Math.max(1, Math.round(v)) },
                          },
                        }
                      : prev,
                  );
                }}
              />
            </Field>
          </div>
        ) : (
          <Badge tone="info">
            Explicit imported pose list: {scene.pose_sweep.poses.length} views
          </Badge>
        )}
      </Section>

      {sum && (
        <Section
          title="Worst-Case Pose Sweep Summary"
          actions={
            <div className="flex items-center gap-2">
              <Badge
                tone={
                  sum.worst_contrast >= 0.4 && sum.worst_saturation < 0.02
                    ? "normal"
                    : sum.worst_contrast >= 0.2
                      ? "warning"
                      : "defect"
                }
              >
                Worst Contrast: {(sum.worst_contrast * 100).toFixed(1)}%
              </Badge>
              {detSum && (
                <Badge tone={detSum.worst_detection_rate >= 0.8 ? "normal" : "warning"}>
                  Worst Det: {(detSum.worst_detection_rate * 100).toFixed(0)}%
                </Badge>
              )}
            </div>
          }
        >
          <ReadoutStrip
            items={[
              { label: "Total Power", value: `${sum.total_optical_power_w.toFixed(2)} W` },
              { label: "Mean E", value: `${sum.mean_irradiance_w_m2.toFixed(1)} W/m²` },
              { label: "Worst Unif", value: `${(sum.worst_uniformity_min_over_max * 100).toFixed(1)}%` },
              { label: "Worst Signal", value: `${sum.worst_usable_signal_dn.toFixed(0)} DN` },
              { label: "Worst Glare p95", value: `${(sum.worst_glare_p95 * 100).toFixed(1)}%` },
              { label: "Worst Sat", value: `${(sum.worst_saturation * 100).toFixed(1)}%` },
              { label: "Worst CRLB", value: `${sum.worst_crlb_px.toFixed(3)} px` },
              {
                label: "Worst Det RMS",
                value:
                  detSum?.worst_rms_error_px != null
                    ? `${detSum.worst_rms_error_px.toFixed(3)} px`
                    : undefined,
              },
            ]}
          />
        </Section>
      )}

      {sweepData && chartSeries.length > 0 && (
        <div className="rounded-panel border border-line bg-surface p-3">
          <LineChart
            series={chartSeries}
            label="Per-pose worst-case metrics"
            xLabel="Pose index"
            yLabel="%"
            yDomain={[0, 100]}
            height={170}
          />
        </div>
      )}

      {sweepData && (
        <div className="min-h-64 flex-1 rounded-panel border border-line bg-surface">
          <Table
            columns={columns}
            rows={rows}
            rowKey={(r) => r.key}
            caption="Per-pose camera metrics (click a row to inspect in 3D & Camera view)"
            onRowClick={(row) => {
              updateScene((prev) => ({ ...prev, active_pose: row.pose }), false);
              setActiveCameraId(row.cameraId);
              setAnalysisTab("camera");
              setWorkspaceTab("studio");
            }}
          />
        </div>
      )}
    </div>
  );
}
