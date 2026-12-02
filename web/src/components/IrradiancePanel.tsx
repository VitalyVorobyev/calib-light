import { useMemo, useState } from "react";
import { colormapRgb, ColormapLegend } from "@vitavision/charts";
import {
  ImageStage,
  HeatmapLayer,
  StageReadout,
  StageToolbar,
  valueAt,
  type StageView,
} from "@vitavision/stage2d";
import { Badge, NumberInput, ReadoutStrip, Switch } from "@vitavision/ui";
import { useCalibLightStore } from "../store/useCalibLightStore";
import { makeValuePlane } from "../utils/math";

const infernoMap = (t: number) => colormapRgb("inferno", t);

export function IrradiancePanel() {
  const irr = useCalibLightStore((s) => s.irradianceData?.irradiance);
  const [view, setView] = useState<StageView | null>(null);
  const [cursor, setCursor] = useState<{ x: number; y: number } | null>(null);
  const [lockScale, setLockScale] = useState(false);
  const [fixedMax, setFixedMax] = useState(80);

  const plane = useMemo(() => {
    if (!irr) return null;
    return makeValuePlane(irr.nx, irr.ny, irr.values_w_m2);
  }, [irr]);

  if (!irr || !plane) {
    return (
      <div className="grid h-full place-items-center p-4 text-xs text-fg-muted">
        Computing irradiance field…
      </div>
    );
  }

  const domainMin = lockScale ? 0 : irr.summary.min_w_m2;
  const domainMax = lockScale ? Math.max(fixedMax, 1) : Math.max(irr.summary.max_w_m2, 1e-3);

  const cursorVal = cursor
    ? valueAt(plane, Math.round(cursor.x), Math.round(cursor.y), 0)
    : undefined;

  return (
    <div className="flex h-full flex-col gap-2 overflow-hidden p-2.5">
      <div className="flex shrink-0 flex-col gap-1.5">
        <div className="flex items-center justify-between gap-2">
          <span className="text-xs font-medium text-fg">
            Target Irradiance ({(irr.target_width_m * 1000).toFixed(0)} ×{" "}
            {(irr.target_height_m * 1000).toFixed(0)} mm)
          </span>
          <Badge tone={irr.is_calibrated_absolute ? "normal" : "warning"}>
            {irr.is_calibrated_absolute ? "Calibrated W/m²" : "Nominal / Assumed"}
          </Badge>
        </div>
        <ReadoutStrip
          items={[
            { label: "Mean", value: `${irr.summary.mean_w_m2.toFixed(1)} W/m²` },
            { label: "Min/Max", value: `${(irr.summary.uniformity_min_over_max * 100).toFixed(1)}%` },
            { label: "CV", value: `${(irr.summary.cv * 100).toFixed(1)}%` },
            { label: "LED Power", value: `${irr.total_optical_power_w.toFixed(2)} W` },
            { label: "Ambient", value: `${irr.ambient_w_m2.toFixed(2)} W/m²` },
          ]}
        />
      </div>

      <div className="flex shrink-0 flex-wrap items-center justify-between gap-2">
        <ColormapLegend
          map="inferno"
          domain={[domainMin, domainMax]}
          unit="W/m²"
          label="E"
        />
        <div className="flex items-center gap-2 text-xs">
          <Switch checked={lockScale} onCheckedChange={setLockScale} label="Lock max" />
          {lockScale && (
            <NumberInput
              value={fixedMax}
              onValueChange={(v) => v !== null && setFixedMax(v)}
              min={1}
              step={10}
              className="w-20"
              aria-label="Locked irradiance max"
            />
          )}
        </div>
      </div>

      <div className="relative min-h-0 flex-1 overflow-hidden rounded-panel border border-line bg-ground">
        <ImageStage
          image={{ width: irr.nx, height: irr.ny }}
          view={view}
          onView={setView}
          onHover={setCursor}
          initialView="fit"
          toolbar={<StageToolbar />}
          readout={
            <StageReadout
              cursor={cursor}
              extra={cursorVal !== null && cursorVal !== undefined && Number.isFinite(cursorVal) ? `${cursorVal.toFixed(2)} W/m²` : undefined}
            />
          }
          className="h-full w-full"
        >
          <HeatmapLayer
            plane={plane}
            colormap={infernoMap}
            range={{ low: domainMin, high: domainMax }}
          />
        </ImageStage>
      </div>
    </div>
  );
}
