import { useMemo, useState } from "react";
import { LineChart, type Marker, type Series } from "@vitavision/charts";
import { Badge, ReadoutStrip, Table, Tabs, type Column } from "@vitavision/ui";
import { useCalibLightStore } from "../store/useCalibLightStore";
import type { PolarizationComparisonRow } from "../types/api";

type SurfaceChartTab = "angular" | "spectral";

export function SurfaceChartsPanel() {
  const surfaceEval = useCalibLightStore((s) => s.surfaceEval);
  const surfaceParams = useCalibLightStore((s) => s.surfaceParams);
  const setSurfaceParams = useCalibLightStore((s) => s.setSurfaceParams);
  const [tab, setTab] = useState<SurfaceChartTab>("angular");

  const brdfSeries: Series[] = useMemo(() => {
    if (!surfaceEval) return [];
    const floor = surfaceParams.logScale ? 1e-4 : 0;
    return [
      {
        name: "White Total",
        points: surfaceEval.angular_slice.map((s) => ({
          x: s.theta_o_deg,
          y: Math.max(floor, s.total_white),
        })),
      },
      {
        name: "Black Total",
        points: surfaceEval.angular_slice.map((s) => ({
          x: s.theta_o_deg,
          y: Math.max(floor, s.total_black),
        })),
      },
      {
        name: "Specular Glare",
        points: surfaceEval.angular_slice.map((s) => ({
          x: s.theta_o_deg,
          y: Math.max(floor, s.specular),
        })),
      },
    ];
  }, [surfaceEval, surfaceParams.logScale]);

  const contrastSeries: Series[] = useMemo(() => {
    if (!surfaceEval) return [];
    return [
      {
        name: "Contrast (%)",
        points: surfaceEval.angular_slice.map((s) => ({
          x: s.theta_o_deg,
          y: s.michelson_contrast * 100,
        })),
      },
      {
        name: "White Glare (%)",
        points: surfaceEval.angular_slice.map((s) => ({
          x: s.theta_o_deg,
          y: s.glare_fraction_white * 100,
        })),
      },
    ];
  }, [surfaceEval]);

  const spectralSeries: Series[] = useMemo(() => {
    if (!surfaceEval) return [];
    return [
      {
        name: "White Diffuse (%)",
        points: surfaceEval.spectral_curve.map((s) => ({
          x: s.wavelength_nm,
          y: s.white_diffuse * 100,
        })),
      },
      {
        name: "Black Diffuse (%)",
        points: surfaceEval.spectral_curve.map((s) => ({
          x: s.wavelength_nm,
          y: s.black_diffuse * 100,
        })),
      },
      {
        name: "Diffuse Contrast (%)",
        points: surfaceEval.spectral_curve.map((s) => ({
          x: s.wavelength_nm,
          y: s.diffuse_contrast * 100,
        })),
      },
    ];
  }, [surfaceEval]);

  const angularMarkers: Marker[] = useMemo(
    () => [
      { position: -surfaceParams.incidentDeg, tone: "warn", label: "Spec" },
      { position: surfaceParams.viewDeg, tone: "signal", label: "View" },
    ],
    [surfaceParams.incidentDeg, surfaceParams.viewDeg],
  );

  const polColumns: Column<PolarizationComparisonRow>[] = useMemo(
    () => [
      { key: "mode", header: "Polarization", cell: (r) => <span className="text-xs font-medium">{r.mode}</span> },
      {
        key: "diff",
        header: "Diff W",
        numeric: true,
        cell: (r) => r.diffuse_white.toFixed(3),
      },
      {
        key: "spec",
        header: "Spec",
        numeric: true,
        cell: (r) => r.specular.toFixed(3),
      },
      {
        key: "glare",
        header: "Glare %",
        numeric: true,
        cell: (r) => `${(r.glare_fraction_white * 100).toFixed(1)}%`,
      },
      {
        key: "contrast",
        header: "Contrast",
        numeric: true,
        cell: (r) => (
          <Badge
            tone={
              r.michelson_contrast >= 0.65
                ? "normal"
                : r.michelson_contrast >= 0.35
                  ? "warning"
                  : "defect"
            }
          >
            {(r.michelson_contrast * 100).toFixed(1)}%
          </Badge>
        ),
      },
    ],
    [],
  );

  if (!surfaceEval) {
    return (
      <div className="grid h-full place-items-center p-4 text-xs text-fg-muted">
        Evaluating BRDF model…
      </div>
    );
  }

  const pt = surfaceEval.current_point;

  return (
    <div className="flex h-full flex-col overflow-hidden">
      <div className="shrink-0 border-b border-line px-3 py-2">
        <Tabs
          label="Surface BRDF views"
          active={tab}
          onSelect={setTab}
          items={[
            { id: "angular", label: "Angular BRDF" },
            { id: "spectral", label: "Spectral & Polarization" },
          ]}
        />
      </div>

      <div className="flex min-h-0 flex-1 flex-col gap-2.5 overflow-hidden p-2.5">
        <ReadoutStrip
          items={[
            { label: "White f_r", value: `${pt.total_white.toFixed(3)} sr⁻¹` },
            { label: "Black f_r", value: `${pt.total_black.toFixed(3)} sr⁻¹` },
            { label: "Contrast", value: `${(pt.michelson_contrast * 100).toFixed(1)}%` },
            { label: "Glare", value: `${(pt.glare_fraction_white * 100).toFixed(1)}%` },
            { label: "Parallax", value: `${pt.parallax_shift_um.toFixed(0)} µm` },
          ]}
        />

        {tab === "angular" ? (
          <div className="flex min-h-0 flex-1 flex-col gap-2">
            <div className="rounded-panel border border-line bg-surface p-2">
              <LineChart
                series={brdfSeries}
                label="In-plane BRDF vs view angle"
                xLabel="View angle θo (°) — click chart to move observer"
                yLabel="f_r (sr⁻¹)"
                logY={surfaceParams.logScale}
                xDomain={[-84, 84]}
                markers={angularMarkers}
                onPick={(x) => setSurfaceParams({ viewDeg: Math.round(x) })}
                height={185}
              />
            </div>

            <div className="rounded-panel border border-line bg-surface p-2">
              <LineChart
                series={contrastSeries}
                label="Michelson contrast and glare fraction vs view angle"
                xLabel="View angle θo (°)"
                yLabel="%"
                xDomain={[-84, 84]}
                yDomain={[0, 100]}
                markers={angularMarkers}
                onPick={(x) => setSurfaceParams({ viewDeg: Math.round(x) })}
                height={155}
              />
            </div>
          </div>
        ) : (
          <div className="flex min-h-0 flex-1 flex-col gap-2.5">
            <div className="rounded-panel border border-line bg-surface p-2">
              <LineChart
                series={spectralSeries}
                label="Spectral diffuse reflectance and contrast"
                xLabel="Wavelength λ (nm)"
                yLabel="%"
                xDomain={[380, 940]}
                yDomain={[0, 100]}
                markers={[
                  {
                    position: surfaceParams.wavelengthNm,
                    tone: "signal",
                    label: `${surfaceParams.wavelengthNm}nm`,
                  },
                ]}
                height={185}
              />
            </div>

            <div className="rounded-panel border border-line bg-surface">
              <Table
                columns={polColumns}
                rows={surfaceEval.polarization_comparison}
                rowKey={(r) => r.mode}
                caption={`Polarization impact at θi=${surfaceEval.incident_deg}°, θo=${surfaceEval.view_deg}°, λ=${surfaceEval.wavelength_nm} nm`}
              />
            </div>
          </div>
        )}
      </div>
    </div>
  );
}
