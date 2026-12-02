import { useMemo, useState } from "react";
import { ColormapLegend } from "@vitavision/charts";
import {
  CompareLayer,
  ImageStage,
  StageReadout,
  StageToolbar,
  type CompareMode,
  type StageView,
} from "@vitavision/stage2d";
import {
  Badge,
  Button,
  ReadoutStrip,
  Section,
  SegmentedControl,
  Switch,
  Table,
  type Column,
} from "@vitavision/ui";
import { GitCompare, Pin } from "lucide-react";
import { useCalibLightStore } from "../store/useCalibLightStore";
import { rasterizeIrradianceToDataUrl } from "../utils/math";
import { ChoiceGroup } from "./ChoiceGroup";

interface DeltaRow {
  key: string;
  metric: string;
  baseline: string;
  candidate: string;
  delta: string;
  improved: boolean | null;
}

export function ComparePanel() {
  const scene = useCalibLightStore((s) => s.scene);
  const baselineScene = useCalibLightStore((s) => s.baselineScene);
  const pinBaseline = useCalibLightStore((s) => s.pinBaseline);
  const runCompare = useCalibLightStore((s) => s.runCompare);
  const compareData = useCalibLightStore((s) => s.compareData);
  const loadingCompare = useCalibLightStore((s) => s.loadingCompare);
  const runDetectorOnSweep = useCalibLightStore((s) => s.runDetectorOnSweep);
  const setRunDetectorOnSweep = useCalibLightStore((s) => s.setRunDetectorOnSweep);
  const activeCameraId = useCalibLightStore((s) => s.activeCameraId);
  const setActiveCameraId = useCalibLightStore((s) => s.setActiveCameraId);

  const [mode, setMode] = useState<CompareMode>("wipe");
  const [layerKind, setLayerKind] = useState<"irradiance" | "camera">("camera");
  const [view, setView] = useState<StageView | null>(null);
  const [cursor, setCursor] = useState<{ x: number; y: number } | null>(null);

  const rasters = useMemo(() => {
    if (!compareData) return null;
    const maxV = Math.max(compareData.comparison.shared_irradiance_max_w_m2, 1e-3);
    const aUrl = rasterizeIrradianceToDataUrl(compareData.baseline_irradiance, 0, maxV);
    const bUrl = rasterizeIrradianceToDataUrl(compareData.candidate_irradiance, 0, maxV);
    return {
      aUrl,
      bUrl,
      width: compareData.baseline_irradiance.nx,
      height: compareData.baseline_irradiance.ny,
      maxV,
    };
  }, [compareData]);

  const rows: DeltaRow[] = useMemo(() => {
    if (!compareData) return [];
    const a = compareData.comparison.baseline.summary;
    const b = compareData.comparison.candidate.summary;
    const d = compareData.comparison.deltas;
    const out: DeltaRow[] = [
      {
        key: "power",
        metric: "Total Optical Power (W)",
        baseline: a.total_optical_power_w.toFixed(2),
        candidate: b.total_optical_power_w.toFixed(2),
        delta: (b.total_optical_power_w - a.total_optical_power_w).toFixed(2),
        improved: null,
      },
      {
        key: "unif",
        metric: "Worst Uniformity Min/Max (%)",
        baseline: (a.worst_uniformity_min_over_max * 100).toFixed(1),
        candidate: (b.worst_uniformity_min_over_max * 100).toFixed(1),
        delta: `${d.delta_worst_uniformity >= 0 ? "+" : ""}${(d.delta_worst_uniformity * 100).toFixed(1)}`,
        improved: d.delta_worst_uniformity > 1e-4 ? true : d.delta_worst_uniformity < -1e-4 ? false : null,
      },
      {
        key: "contrast",
        metric: "Worst Michelson Contrast (%)",
        baseline: (a.worst_contrast * 100).toFixed(1),
        candidate: (b.worst_contrast * 100).toFixed(1),
        delta: `${d.delta_worst_contrast >= 0 ? "+" : ""}${(d.delta_worst_contrast * 100).toFixed(1)}`,
        improved: d.delta_worst_contrast > 1e-4 ? true : d.delta_worst_contrast < -1e-4 ? false : null,
      },
      {
        key: "signal",
        metric: "Worst Usable Signal (DN)",
        baseline: a.worst_usable_signal_dn.toFixed(0),
        candidate: b.worst_usable_signal_dn.toFixed(0),
        delta: `${d.delta_worst_usable_signal_dn >= 0 ? "+" : ""}${d.delta_worst_usable_signal_dn.toFixed(0)}`,
        improved: d.delta_worst_usable_signal_dn > 1 ? true : d.delta_worst_usable_signal_dn < -1 ? false : null,
      },
      {
        key: "glare",
        metric: "Worst Glare p95 (%)",
        baseline: (a.worst_glare_p95 * 100).toFixed(1),
        candidate: (b.worst_glare_p95 * 100).toFixed(1),
        delta: `${d.delta_worst_glare_p95 >= 0 ? "+" : ""}${(d.delta_worst_glare_p95 * 100).toFixed(1)}`,
        improved: d.delta_worst_glare_p95 < -1e-4 ? true : d.delta_worst_glare_p95 > 1e-4 ? false : null,
      },
      {
        key: "sat",
        metric: "Worst Saturation (%)",
        baseline: (a.worst_saturation * 100).toFixed(1),
        candidate: (b.worst_saturation * 100).toFixed(1),
        delta: `${d.delta_worst_saturation >= 0 ? "+" : ""}${(d.delta_worst_saturation * 100).toFixed(1)}`,
        improved: d.delta_worst_saturation < -1e-4 ? true : d.delta_worst_saturation > 1e-4 ? false : null,
      },
      {
        key: "crlb",
        metric: "Worst CRLB Proxy (px)",
        baseline: a.worst_crlb_px.toFixed(3),
        candidate: b.worst_crlb_px.toFixed(3),
        delta: `${d.delta_worst_crlb_px >= 0 ? "+" : ""}${d.delta_worst_crlb_px.toFixed(3)}`,
        improved: d.delta_worst_crlb_px < -1e-4 ? true : d.delta_worst_crlb_px > 1e-4 ? false : null,
      },
    ];
    if (compareData.baseline_detector && compareData.candidate_detector) {
      const da = compareData.baseline_detector;
      const db = compareData.candidate_detector;
      const dr = db.worst_detection_rate - da.worst_detection_rate;
      out.push({
        key: "det_rate",
        metric: "Worst Detection Rate (%)",
        baseline: (da.worst_detection_rate * 100).toFixed(1),
        candidate: (db.worst_detection_rate * 100).toFixed(1),
        delta: `${dr >= 0 ? "+" : ""}${(dr * 100).toFixed(1)}`,
        improved: dr > 1e-4 ? true : dr < -1e-4 ? false : null,
      });
      if (da.worst_rms_error_px !== null && db.worst_rms_error_px !== null) {
        const drms = db.worst_rms_error_px - da.worst_rms_error_px;
        out.push({
          key: "det_rms",
          metric: "Worst Detector RMS (px)",
          baseline: da.worst_rms_error_px.toFixed(3),
          candidate: db.worst_rms_error_px.toFixed(3),
          delta: `${drms >= 0 ? "+" : ""}${drms.toFixed(3)}`,
          improved: drms < -1e-4 ? true : drms > 1e-4 ? false : null,
        });
      }
    }
    return out;
  }, [compareData]);

  const columns: Column<DeltaRow>[] = useMemo(
    () => [
      { key: "metric", header: "Metric", cell: (r) => r.metric },
      { key: "a", header: "Baseline (A)", numeric: true, cell: (r) => r.baseline },
      { key: "b", header: "Candidate (B)", numeric: true, cell: (r) => r.candidate },
      {
        key: "delta",
        header: "Δ (B − A)",
        numeric: true,
        cell: (r) => (
          <Badge tone={r.improved === true ? "normal" : r.improved === false ? "defect" : "neutral"}>
            {r.delta}
          </Badge>
        ),
      },
    ],
    [],
  );

  if (!scene) return null;

  const powerA = baselineScene
    ? baselineScene.lighting.sources.reduce(
        (acc, s) =>
          s.enabled
            ? acc + s.optical_power_w.value * (baselineScene.lighting.group_scales[s.group_id] ?? 1)
            : acc,
        0,
      )
    : 0;
  const powerB = scene.lighting.sources.reduce(
    (acc, s) =>
      s.enabled
        ? acc + s.optical_power_w.value * (scene.lighting.group_scales[s.group_id] ?? 1)
        : acc,
    0,
  );

  const canShowCamera =
    Boolean(compareData?.baseline_camera_png_base64) &&
    Boolean(compareData?.candidate_camera_png_base64);
  const activeVisualMode = layerKind === "camera" && canShowCamera ? "camera" : "irradiance";

  const stageImage =
    activeVisualMode === "camera" && compareData
      ? { width: compareData.camera_width, height: compareData.camera_height }
      : rasters
        ? { width: rasters.width, height: rasters.height }
        : null;

  const stageAUrl =
    activeVisualMode === "camera" && compareData?.baseline_camera_png_base64
      ? `data:image/png;base64,${compareData.baseline_camera_png_base64}`
      : (rasters?.aUrl ?? "");
  const stageBUrl =
    activeVisualMode === "camera" && compareData?.candidate_camera_png_base64
      ? `data:image/png;base64,${compareData.candidate_camera_png_base64}`
      : (rasters?.bUrl ?? "");

  return (
    <div className="flex h-full flex-col gap-3 overflow-y-auto bg-ground p-4">
      <Section
        title="A/B Layout Comparison"
        hint="Evaluated on identical poses & camera rig"
        actions={
          <div className="flex flex-wrap items-center gap-2">
            {scene.rig.cameras.length > 1 && (
              <ChoiceGroup
                ariaLabel="Compare camera"
                value={activeCameraId}
                onValueChange={(cid) => {
                  setActiveCameraId(cid);
                  if (compareData) void runCompare(cid);
                }}
                options={scene.rig.cameras.map((c, idx) => ({
                  value: c.id,
                  label: `C${idx}`,
                  tooltip: c.name,
                }))}
              />
            )}
            <Switch
              checked={runDetectorOnSweep}
              onCheckedChange={setRunDetectorOnSweep}
              label="Run Detectors"
            />
            <Button variant="secondary" onClick={pinBaseline}>
              <Pin className="size-3.5" />
              Pin Current as A
            </Button>
            <Button onClick={() => void runCompare()} disabled={loadingCompare || !baselineScene}>
              <GitCompare className="size-3.5" />
              {loadingCompare ? "Comparing…" : "Compare A vs B"}
            </Button>
          </div>
        }
      >
        <div className="flex flex-wrap items-center gap-3">
          <ReadoutStrip
            items={[
              { label: "Baseline (A)", value: `${powerA.toFixed(2)} W` },
              { label: "Candidate (B)", value: `${powerB.toFixed(2)} W` },
            ]}
          />
          {compareData && (
            <Badge tone={compareData.comparison.deltas.power_matched ? "normal" : "warning"}>
              {compareData.comparison.deltas.power_matched
                ? "Optical power matched (±2%)"
                : "Total optical power differs"}
            </Badge>
          )}
        </div>
      </Section>

      {rasters && compareData && stageImage && (
        <Section
          title={
            activeVisualMode === "camera"
              ? `Camera Frame Comparison (${compareData.camera_id})`
              : "Matched-Scale Irradiance Comparison (Active Pose)"
          }
          actions={
            <div className="flex flex-wrap items-center gap-2">
              {activeVisualMode === "irradiance" && (
                <ColormapLegend
                  map="inferno"
                  domain={[0, rasters.maxV]}
                  unit="W/m²"
                  label="Shared E"
                />
              )}
              <SegmentedControl
                value={activeVisualMode}
                onValueChange={(v) => {
                  if (v === "camera" || v === "irradiance") setLayerKind(v);
                }}
                options={[
                  { value: "camera", label: "Camera Frame" },
                  { value: "irradiance", label: "Irradiance" },
                ]}
                aria-label="Comparison view source"
              />
              <SegmentedControl
                value={mode}
                onValueChange={(m) => {
                  if (m === "wipe" || m === "checker" || m === "difference") setMode(m);
                }}
                options={[
                  { value: "wipe", label: "Wipe" },
                  { value: "checker", label: "Checker" },
                  { value: "difference", label: "Diff" },
                ]}
                aria-label="Compare mode"
              />
            </div>
          }
        >
          <div className="relative h-72 w-full overflow-hidden rounded-panel border border-line bg-ground">
            <ImageStage
              image={stageImage}
              view={view}
              onView={setView}
              onHover={setCursor}
              initialView="fit"
              toolbar={<StageToolbar />}
              readout={<StageReadout cursor={cursor} />}
              className="h-full w-full"
            >
              <CompareLayer
                a={stageAUrl}
                b={stageBUrl}
                mode={mode}
                labels={["A", "B"]}
                alt="Baseline vs Candidate comparison"
              />
            </ImageStage>
          </div>
        </Section>
      )}

      {compareData && (
        <div className="rounded-panel border border-line bg-surface">
          <Table
            columns={columns}
            rows={rows}
            rowKey={(r) => r.key}
            caption="Baseline (A) vs Candidate (B) worst-case performance across pose sweep"
          />
        </div>
      )}
    </div>
  );
}
