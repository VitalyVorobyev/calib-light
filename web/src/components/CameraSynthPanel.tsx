import { useMemo, useState } from "react";
import { colormapRgb } from "@vitavision/charts";
import { TargetOverlay, type TargetDetection } from "@vitavision/overlays";
import {
  HeatmapLayer,
  ImageLayer,
  ImageStage,
  PointSet,
  PolylineSet,
  StageLayersMenu,
  StageReadout,
  StageToolbar,
  StageToolbarDivider,
  valueAt,
  type PointSetItem,
  type PolylineSetItem,
  type StageView,
} from "@vitavision/stage2d";
import { Badge, Button, ReadoutStrip, Switch } from "@vitavision/ui";
import { RefreshCw } from "lucide-react";
import { useCalibLightStore } from "../store/useCalibLightStore";
import { makeValuePlane } from "../utils/math";
import { ChoiceGroup } from "./ChoiceGroup";

const glareColormap = (_t: number): readonly [number, number, number] => [245, 158, 11];
const satColormap = (_t: number): readonly [number, number, number] => [239, 68, 68];
const cocColormap = (t: number): readonly [number, number, number] => colormapRgb("viridis", t);

export function CameraSynthPanel() {
  const scene = useCalibLightStore((s) => s.scene);
  const activeCameraId = useCalibLightStore((s) => s.activeCameraId);
  const setActiveCameraId = useCalibLightStore((s) => s.setActiveCameraId);
  const renderData = useCalibLightStore((s) => s.renderData);
  const loadingRender = useCalibLightStore((s) => s.loadingRender);
  const refreshRender = useCalibLightStore((s) => s.refreshRender);
  const runDetectorOnRender = useCalibLightStore((s) => s.runDetectorOnRender);
  const setRunDetectorOnRender = useCalibLightStore((s) => s.setRunDetectorOnRender);

  const [view, setView] = useState<StageView | null>(null);
  const [cursor, setCursor] = useState<{ x: number; y: number } | null>(null);
  const [showGlare, setShowGlare] = useState(false);
  const [showCoc, setShowCoc] = useState(false);
  const [showSat, setShowSat] = useState(true);
  const [showGt, setShowGt] = useState(true);
  const [showDetector, setShowDetector] = useState(true);
  const [showLabels, setShowLabels] = useState(false);
  const [showErrorVecs, setShowErrorVecs] = useState(true);

  const cameraOptions = useMemo(
    () =>
      (scene?.rig.cameras ?? []).map((c, idx) => ({
        value: c.id,
        label: `C${idx}`,
        tooltip: `${c.name} (${c.width_px}×${c.height_px})`,
      })),
    [scene],
  );

  const glarePlane = useMemo(() => {
    if (!renderData) return null;
    return makeValuePlane(
      renderData.width,
      renderData.height,
      renderData.glare_fraction_map.map((v) => (v > 0.08 ? v : Number.NaN)),
    );
  }, [renderData]);

  const satPlane = useMemo(() => {
    if (!renderData) return null;
    return makeValuePlane(
      renderData.width,
      renderData.height,
      renderData.saturated_mask.map((v) => (v > 0 ? 1 : Number.NaN)),
    );
  }, [renderData]);

  const cocPlane = useMemo(() => {
    if (!renderData?.coc_px_map || renderData.coc_px_map.length === 0) return null;
    return makeValuePlane(
      renderData.width,
      renderData.height,
      renderData.coc_px_map.map((v) => (v > 0.05 ? v : Number.NaN)),
    );
  }, [renderData]);

  const cursorCoc =
    cursor && cocPlane ? valueAt(cocPlane, Math.round(cursor.x), Math.round(cursor.y), 0) : undefined;

  const gtPoints: PointSetItem[] = useMemo(() => {
    if (!renderData) return [];
    return renderData.ground_truth_features.map((f) => ({
      id: f.id,
      x: f.pixel_uv[0],
      y: f.pixel_uv[1],
      kind: "cross",
      color: "#22c55e",
    }));
  }, [renderData]);

  const detection: TargetDetection | null = useMemo(() => {
    const rep = renderData?.detector_eval;
    if (!rep) return null;
    if (rep.rings.length > 0) {
      return {
        kind: "ringgrid",
        rings: rep.rings.map((r) => {
          const cleanLabel = (r.label ?? r.id).replace(/^ring_(?:det_)?/, "");
          return {
            id: r.id,
            x: r.x,
            y: r.y,
            outer: r.outer,
            ...(r.inner ? { inner: r.inner } : {}),
            label: cleanLabel,
          };
        }),
      };
    }
    return {
      kind: "puzzleboard",
      corners: rep.corners.map((c) => ({
        id: c.id,
        x: c.x,
        y: c.y,
        ...(c.i !== undefined ? { i: c.i } : {}),
        ...(c.j !== undefined ? { j: c.j } : {}),
        ...(c.score !== undefined ? { score: c.score } : {}),
      })),
    };
  }, [renderData]);

  const errorVectors: PolylineSetItem[] = useMemo(() => {
    const rep = renderData?.detector_eval;
    if (!rep) return [];
    const scale = 25;
    return rep.matches.map((m) => ({
      id: `err_${m.id}`,
      points: [
        m.gt_px[0],
        m.gt_px[1],
        m.gt_px[0] + m.error_px[0] * scale,
        m.gt_px[1] + m.error_px[1] * scale,
      ],
      stroke: "#f43f5e",
    }));
  }, [renderData]);

  const m = renderData?.metrics;
  const rep = renderData?.detector_eval;

  return (
    <div className="flex h-full flex-col gap-2 overflow-hidden p-2.5">
      <div className="flex shrink-0 flex-col gap-1.5">
        <div className="flex flex-wrap items-center justify-between gap-2">
          {cameraOptions.length > 1 ? (
            <ChoiceGroup
              ariaLabel="Active camera"
              value={activeCameraId}
              onValueChange={setActiveCameraId}
              options={cameraOptions}
            />
          ) : (
            <span className="text-xs font-medium text-fg">
              {scene?.rig.cameras[0]?.name ?? "Camera"}
            </span>
          )}
          <div className="flex items-center gap-2">
            <Switch
              checked={runDetectorOnRender}
              onCheckedChange={setRunDetectorOnRender}
              label="Detector"
            />
            <Button
              size="sm"
              variant="secondary"
              onClick={() => void refreshRender()}
              disabled={loadingRender}
            >
              <RefreshCw className={`size-3.5 ${loadingRender ? "animate-spin" : ""}`} />
              Render
            </Button>
          </div>
        </div>

        {m && (
          <ReadoutStrip
            items={[
              { label: "White", value: `${m.white_mean_dn.toFixed(0)} DN` },
              { label: "Black", value: `${m.black_mean_dn.toFixed(0)} DN` },
              { label: "Contrast", value: `${(m.michelson_contrast * 100).toFixed(1)}%` },
              { label: "Act/Amb", value: `${m.active_to_ambient_ratio.toFixed(1)}×` },
              { label: "Glare p95", value: `${(m.p95_glare_fraction * 100).toFixed(1)}%` },
              { label: "Sat", value: `${(m.saturated_fraction * 100).toFixed(1)}%` },
              { label: "PSF σ", value: `${(m.mean_psf_sigma_px ?? 0).toFixed(2)} px` },
              ...(m.max_coc_px !== undefined
                ? [
                    { label: "CoC max", value: `${m.max_coc_px.toFixed(1)} px` },
                    {
                      label: "In-Focus",
                      value: `${((m.in_focus_fraction ?? 1) * 100).toFixed(0)}%`,
                    },
                  ]
                : []),
              ...((m.mean_cover_parallax_px ?? 0) > 0.01
                ? [{ label: "Parallax", value: `${(m.mean_cover_parallax_px ?? 0).toFixed(2)} px` }]
                : []),
              { label: "CRLB", value: `${m.crlb_proxy_px.toFixed(3)} px` },
            ]}
          />
        )}

        {rep && (
          <div className="flex flex-wrap items-center gap-2">
            <Badge
              tone={
                rep.detection_rate >= 0.8
                  ? "normal"
                  : rep.detection_rate > 0.4
                    ? "warning"
                    : "defect"
              }
            >
              {rep.detector_name}: {rep.matched_count}/{rep.expected_visible_count} (
              {(rep.detection_rate * 100).toFixed(0)}%)
            </Badge>
            {rep.photometric_refined_count !== undefined && rep.photometric_refined_count > 0 && (
              <Badge tone="info">
                Photometric {rep.photometric_refined_count}/{rep.matched_count}
              </Badge>
            )}
            <ReadoutStrip
              items={[
                {
                  label: "RMS",
                  value:
                    rep.rms_error_px !== null && Number.isFinite(rep.rms_error_px)
                      ? `${rep.rms_error_px.toFixed(3)} px`
                      : "—",
                },
                {
                  label: "p95",
                  value:
                    rep.p95_error_px !== null && Number.isFinite(rep.p95_error_px)
                      ? `${rep.p95_error_px.toFixed(3)} px`
                      : "—",
                },
                {
                  label: "Bias",
                  value:
                    rep.rms_error_px !== null && Number.isFinite(rep.rms_error_px)
                      ? `(${rep.mean_bias_px[0].toFixed(2)}, ${rep.mean_bias_px[1].toFixed(2)}) px`
                      : "—",
                },
              ]}
            />
          </div>
        )}
      </div>

      <div className="relative min-h-0 flex-1 overflow-hidden rounded-panel border border-line bg-ground">
        {renderData ? (
          <ImageStage
            image={{ width: renderData.width, height: renderData.height }}
            view={view}
            onView={setView}
            onHover={setCursor}
            initialView="fit"
            toolbar={
              <StageToolbar>
                <StageToolbarDivider />
                <StageLayersMenu
                  layers={[
                    { id: "sat", label: "Saturation mask", swatch: "#ef4444", visible: showSat },
                    { id: "glare", label: "Specular glare", swatch: "#f59e0b", visible: showGlare },
                    {
                      id: "coc",
                      label: "Defocus / CoC blur",
                      swatch: "#a855f7",
                      visible: showCoc,
                      disabled: !cocPlane,
                    },
                    { id: "gt", label: "Ground truth", swatch: "#22c55e", visible: showGt },
                    {
                      id: "det",
                      label: "Detected features",
                      swatch: "#06b6d4",
                      visible: showDetector,
                      disabled: !detection,
                    },
                    {
                      id: "labels",
                      label: "Feature IDs",
                      swatch: "#94a3b8",
                      visible: showLabels,
                      disabled: !detection || !showDetector,
                    },
                    {
                      id: "err",
                      label: "Error vectors (25×)",
                      swatch: "#f43f5e",
                      visible: showErrorVecs,
                      disabled: errorVectors.length === 0,
                    },
                  ]}
                  onVisibleChange={(id, vis) => {
                    if (id === "sat") setShowSat(vis);
                    if (id === "glare") setShowGlare(vis);
                    if (id === "coc") setShowCoc(vis);
                    if (id === "gt") setShowGt(vis);
                    if (id === "det") setShowDetector(vis);
                    if (id === "labels") setShowLabels(vis);
                    if (id === "err") setShowErrorVecs(vis);
                  }}
                />
              </StageToolbar>
            }
            readout={
              <StageReadout
                cursor={cursor}
                extra={`${renderData.bit_depth}-bit${
                  cursorCoc !== null && cursorCoc !== undefined && Number.isFinite(cursorCoc)
                    ? ` · CoC ${cursorCoc.toFixed(2)} px`
                    : ""
                }`}
              />
            }
            className="h-full w-full"
          >
            <ImageLayer
              src={`data:image/png;base64,${renderData.png_base64}`}
              alt="Predicted camera image"
            />
            {cocPlane && (
              <HeatmapLayer
                plane={cocPlane}
                colormap={cocColormap}
                range={{ low: 0, high: Math.max(4, m?.max_coc_px ?? 4) }}
                opacity={0.55}
                visible={showCoc}
              />
            )}
            {glarePlane && (
              <HeatmapLayer
                plane={glarePlane}
                colormap={glareColormap}
                range={{ low: 0, high: 1 }}
                opacity={0.7}
                visible={showGlare}
              />
            )}
            {satPlane && (
              <HeatmapLayer
                plane={satPlane}
                colormap={satColormap}
                range={{ low: 0, high: 1 }}
                opacity={0.85}
                visible={showSat}
              />
            )}
            {showGt && <PointSet items={gtPoints} />}
            {showDetector && detection && (
              <TargetOverlay detection={detection} showLabels={showLabels} />
            )}
            {showErrorVecs && errorVectors.length > 0 && <PolylineSet items={errorVectors} />}
          </ImageStage>
        ) : (
          <div className="grid h-full place-items-center text-xs text-fg-muted">
            Rendering camera frame…
          </div>
        )}
      </div>
    </div>
  );
}
