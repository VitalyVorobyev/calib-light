import { useMemo } from "react";
import {
  Badge,
  Button,
  Callout,
  NumberInput,
  ReadoutStrip,
  Section,
  Switch,
  Table,
  type Column,
} from "@vitavision/ui";
import { Play, Sparkles, Zap } from "lucide-react";
import { api } from "../api/client";
import { useCalibLightStore } from "../store/useCalibLightStore";
import type { SetupEvalSummary } from "../types/api";

export function FleetPanel() {
  const scene = useCalibLightStore((s) => s.scene);
  const presets = useCalibLightStore((s) => s.presets);
  const customPresets = useCalibLightStore((s) => s.customPresets);
  const fleetSetupIds = useCalibLightStore((s) => s.fleetSetupIds);
  const fleetWeights = useCalibLightStore((s) => s.fleetWeights);
  const fleetAutoExpose = useCalibLightStore((s) => s.fleetAutoExpose);
  const fleetUseExact = useCalibLightStore((s) => s.fleetUseExact);
  const fleetResult = useCalibLightStore((s) => s.fleetResult);
  const loadingFleet = useCalibLightStore((s) => s.loadingFleet);
  const toggleFleetSetup = useCalibLightStore((s) => s.toggleFleetSetup);
  const setFleetWeight = useCalibLightStore((s) => s.setFleetWeight);
  const setFleetAutoExpose = useCalibLightStore((s) => s.setFleetAutoExpose);
  const setFleetUseExact = useCalibLightStore((s) => s.setFleetUseExact);
  const runFleetEval = useCalibLightStore((s) => s.runFleetEval);
  const updateScene = useCalibLightStore((s) => s.updateScene);
  const loadSetupWithCurrentLight = useCalibLightStore((s) => s.loadSetupWithCurrentLight);
  const setWorkspaceTab = useCalibLightStore((s) => s.setWorkspaceTab);

  const hasFilterMismatch = Boolean(fleetResult?.setups.some((s) => s.filter_warning));

  const applyDualBank405And525 = async () => {
    if (!scene) return;
    const lp = {
      kind: "ring" as const,
      count: 12,
      radius_or_spacing_m: scene.lighting.layout_params?.radius_or_spacing_m ?? 0.11,
      bar_length_m: 0.16,
      z_m: scene.lighting.layout_params?.z_m ?? 0.02,
      aim_point_m: scene.active_pose.translation,
      total_optical_power_w: Math.max(3.2, fleetResult?.total_optical_power_w ?? 4.8),
      wavelength_nm: 525,
      secondary_wavelength_nm: 405,
      secondary_power_fraction: 0.5,
      fwhm_deg: scene.lighting.layout_params?.fwhm_deg ?? 60,
      mount: { frame: "rig" as const },
      polarization: "unpolarized" as const,
      aim_mode: scene.lighting.layout_params?.aim_mode ?? ("target_point" as const),
      tilt_rx_deg: scene.lighting.layout_params?.tilt_rx_deg ?? 0,
      tilt_ry_deg: scene.lighting.layout_params?.tilt_ry_deg ?? 0,
      rotate_rz_deg: scene.lighting.layout_params?.rotate_rz_deg ?? 0,
      emitter_radius_mm: scene.lighting.layout_params?.emitter_radius_mm ?? 1.5,
    };
    const { sources } = await api.generateLayout(lp);
    updateScene(
      (prev) => ({
        ...prev,
        lighting: { ...prev.lighting, sources, group_scales: {}, layout_params: lp },
      }),
      true,
    );
    await runFleetEval();
  };

  const allSetups = useMemo(
    () => [
      ...presets.map((p) => ({
        id: p.id,
        name: p.name,
        meta: `${p.camera_count}c · ${p.wavelength_nm.toFixed(0)}nm`,
      })),
      ...customPresets.map((c) => ({
        id: c.id,
        name: c.name,
        meta: `${c.scene.rig.cameras.length}c · custom`,
      })),
    ],
    [presets, customPresets],
  );

  const columns: Column<SetupEvalSummary>[] = useMemo(
    () => [
      {
        key: "name",
        header: "Device Setup",
        cell: (r) => (
          <div className="flex flex-col">
            <span className="text-xs font-medium text-fg">{r.name}</span>
            {r.failure_reasons.length > 0 && (
              <span className="text-[10px] text-defect">{r.failure_reasons[0]}</span>
            )}
          </div>
        ),
        sortValue: (r) => r.name,
      },
      {
        key: "score",
        header: "Score",
        numeric: true,
        cell: (r) => (
          <Badge tone={r.passed ? "normal" : r.score_0_100 >= 55 ? "warning" : "defect"}>
            {r.score_0_100.toFixed(0)}
          </Badge>
        ),
        sortValue: (r) => r.score_0_100,
      },
      {
        key: "exp",
        header: "Exp ms",
        numeric: true,
        cell: (r) => r.used_exposure_ms.toFixed(2),
        sortValue: (r) => r.used_exposure_ms,
      },
      {
        key: "unif",
        header: "Worst Unif %",
        numeric: true,
        cell: (r) => (r.worst_uniformity * 100).toFixed(1),
        sortValue: (r) => r.worst_uniformity,
      },
      {
        key: "contrast",
        header: "Worst Contr %",
        numeric: true,
        cell: (r) => (r.worst_contrast * 100).toFixed(1),
        sortValue: (r) => r.worst_contrast,
      },
      {
        key: "glare",
        header: "Glare p95 %",
        numeric: true,
        cell: (r) => (r.worst_glare_p95 * 100).toFixed(1),
        sortValue: (r) => r.worst_glare_p95,
      },
      {
        key: "sat",
        header: "Sat %",
        numeric: true,
        cell: (r) => (r.worst_saturation * 100).toFixed(1),
        sortValue: (r) => r.worst_saturation,
      },
      {
        key: "crlb",
        header: "CRLB px",
        numeric: true,
        cell: (r) => r.worst_crlb_px.toFixed(3),
        sortValue: (r) => r.worst_crlb_px,
      },
      {
        key: "coc",
        header: "Max CoC px",
        numeric: true,
        cell: (r) => r.max_coc_px.toFixed(1),
        sortValue: (r) => r.max_coc_px,
      },
    ],
    [],
  );

  if (!scene) return null;

  return (
    <div className="flex h-full flex-col gap-3 overflow-y-auto bg-ground p-4">
      <Section
        title="Multi-Device Shared Light Evaluation"
        hint="Evaluate Studio's active illumination layout across all selected device rigs & pose envelopes"
        actions={
          <div className="flex flex-wrap items-center gap-2">
            <Switch
              checked={fleetAutoExpose}
              onCheckedChange={setFleetAutoExpose}
              label="Auto-expose per device"
            />
            <Switch
              checked={fleetUseExact}
              onCheckedChange={setFleetUseExact}
              label="Exact Render"
            />
            <Button
              onClick={() => void runFleetEval()}
              disabled={loadingFleet || fleetSetupIds.length === 0}
            >
              <Play className="size-3.5" />
              {loadingFleet ? "Evaluating…" : "Evaluate Fleet"}
            </Button>
            <Button variant="secondary" onClick={() => setWorkspaceTab("optimize")}>
              <Sparkles className="size-3.5" />
              Optimize for Fleet →
            </Button>
          </div>
        }
      >
        <div className="grid grid-cols-1 gap-2 sm:grid-cols-2 lg:grid-cols-4">
          {allSetups.map((st) => {
            const checked = fleetSetupIds.includes(st.id);
            const weight = fleetWeights[st.id] ?? 1.0;
            return (
              <div
                key={st.id}
                className={`flex items-center justify-between gap-2 rounded-control border p-2 transition-colors ${
                  checked ? "border-signal bg-signal/10" : "border-line bg-surface/60 opacity-70"
                }`}
              >
                <div className="min-w-0 flex-1">
                  <Switch
                    checked={checked}
                    onCheckedChange={() => toggleFleetSetup(st.id)}
                    label={st.name}
                  />
                  <div className="mt-0.5 font-mono text-[10px] text-fg-muted">{st.meta}</div>
                </div>
                {checked && (
                  <div className="w-14 shrink-0">
                    <NumberInput
                      value={weight}
                      min={0.1}
                      max={5}
                      step={0.5}
                      aria-label={`${st.name} weight`}
                      onValueChange={(v) => v !== null && setFleetWeight(st.id, v)}
                    />
                  </div>
                )}
              </div>
            );
          })}
        </div>
      </Section>

      {fleetResult && (
        <>
          <Section
            title="Integral Fleet Summary"
            actions={
              <div className="flex items-center gap-2">
                <Badge
                  tone={
                    fleetResult.passing_setups === fleetResult.total_setups
                      ? "normal"
                      : fleetResult.fleet_score_0_100 >= 55
                        ? "warning"
                        : "defect"
                  }
                >
                  Fleet Score: {fleetResult.fleet_score_0_100.toFixed(1)} / 100
                </Badge>
                <Badge tone="neutral">
                  {fleetResult.passing_setups} / {fleetResult.total_setups} Passing
                </Badge>
                <Badge tone="info">
                  {fleetResult.evaluated_exact ? "Exact" : "Fast Proxy"} · {fleetResult.elapsed_ms} ms
                </Badge>
              </div>
            }
          >
            <div className="flex flex-col gap-2">
              {fleetResult.passing_setups < fleetResult.total_setups && (
                <Callout
                  tone="warning"
                  title={`Bottleneck: ${fleetResult.worst_setup_name}`}
                  actions={
                    hasFilterMismatch ? (
                      <Button
                        size="sm"
                        variant="secondary"
                        onClick={() => void applyDualBank405And525()}
                      >
                        <Zap className="size-3.5" />
                        Apply 405+525 nm Dual-Bank
                      </Button>
                    ) : undefined
                  }
                >
                  One or more devices fail thresholds under the current shared light (check bandpass
                  wavelength alignment or glare/exposure limits below).
                </Callout>
              )}
              <ReadoutStrip
                items={[
                  { label: "Power", value: `${fleetResult.total_optical_power_w.toFixed(2)} W` },
                  {
                    label: "Worst Contrast",
                    value: `${(fleetResult.worst_contrast * 100).toFixed(1)}%`,
                  },
                  {
                    label: "Weighted Contrast",
                    value: `${(fleetResult.weighted_contrast * 100).toFixed(1)}%`,
                  },
                  {
                    label: "Worst Unif",
                    value: `${(fleetResult.worst_uniformity * 100).toFixed(1)}%`,
                  },
                  {
                    label: "Worst Glare p95",
                    value: `${(fleetResult.worst_glare_p95 * 100).toFixed(1)}%`,
                  },
                  {
                    label: "Worst Sat",
                    value: `${(fleetResult.worst_saturation * 100).toFixed(1)}%`,
                  },
                  { label: "Worst CRLB", value: `${fleetResult.worst_crlb_px.toFixed(3)} px` },
                  { label: "Max Exp", value: `${fleetResult.worst_exposure_ms.toFixed(2)} ms` },
                ]}
              />
            </div>
          </Section>

          <div className="min-h-56 flex-1 rounded-panel border border-line bg-surface">
            <Table
              columns={columns}
              rows={fleetResult.setups}
              rowKey={(r) => r.id}
              caption="Per-device metrics under shared lighting (click any row to inspect that setup in Studio)"
              onRowClick={(row) => void loadSetupWithCurrentLight(row.id)}
            />
          </div>
        </>
      )}
    </div>
  );
}
