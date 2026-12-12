import { useMemo, useState } from "react";
import { ColormapLegend, symmetricDomain } from "@vitavision/charts";
import { SegmentedControl, ToggleChip } from "@vitavision/ui";
import { useStationExplorerStore } from "../../../store/useStationExplorerStore";
import { ChoiceGroup } from "../../ChoiceGroup";
import { cameraShort, compact } from "../model/format";
import {
  DIFF_COLORMAP,
  MAPS,
  differenceField,
  fieldDomain,
  mapCameraId,
  mapField,
  mapMeta,
  type MapField,
} from "../model/maps";
import { cameraStyle } from "../model/palette";
import type { MapKind, MapRender } from "../model/types";
import { MapStage, type MapHover } from "./MapStage";

const WORST = "__worst";

function valueText(v: number | null | undefined, unit: string): string {
  if (v === undefined) return "—";
  if (v === null) return "not visible";
  if (!Number.isFinite(v)) return "unbounded (no diffuse signal)";
  return `${compact(v)}${unit ? ` ${unit}` : ""}`;
}

/** Camera picker for per-camera maps: the limiting camera by default, or one camera. */
function CameraPicker() {
  const resp = useStationExplorerStore((s) => s.evals.current.response);
  const selected = useStationExplorerStore((s) => s.selectedCameraId);
  const select = useStationExplorerStore((s) => s.selectCamera);
  if (!resp) return null;
  const limiting = mapCameraId(resp, null);
  const ids = resp.maps.cameras.map((c) => c.camera_id);
  return (
    <ChoiceGroup<string>
      ariaLabel="Camera of the map"
      columns={5}
      value={selected ?? WORST}
      onValueChange={(v) => select(v === WORST ? null : v)}
      options={[
        { value: WORST, label: "Limiting", tooltip: `The pose's limiting camera (${limiting ?? "—"}). [ and ] cycle.` },
        ...ids.map((id, i) => ({
          value: id,
          label: cameraShort(id),
          colorDot: cameraStyle(i).colour,
          tooltip: `${id}. [ and ] cycle cameras.`,
        })),
      ]}
    />
  );
}

/** Target maps of the viewed pose: one, A and B side by side on a shared scale, or A − B. */
export function TargetMaps() {
  const kind = useStationExplorerStore((s) => s.mapKind);
  const setKind = useStationExplorerStore((s) => s.setMapKind);
  const compare = useStationExplorerStore((s) => s.compare);
  const selected = useStationExplorerStore((s) => s.selectedCameraId);
  const cur = useStationExplorerStore((s) => s.evals.current.response);
  const a = useStationExplorerStore((s) => s.evals.A.response);
  const b = useStationExplorerStore((s) => s.evals.B.response);
  const render = useStationExplorerStore((s) => s.mapRender);
  const setRender = useStationExplorerStore((s) => s.setMapRender);
  const dots = useStationExplorerStore((s) => s.mapDots);
  const toggleDots = useStationExplorerStore((s) => s.toggleMapDots);
  const [abView, setAbView] = useState<"side" | "diff">("side");
  const [hover, setHover] = useState<MapHover | null>(null);
  const target = useStationExplorerStore((s) => s.defaults?.targets.find((t) => t.id === s.targetId));
  const aspect = target ? target.width_m / target.height_m : 4 / 3;
  const meta = mapMeta(kind);

  const panes = useMemo(() => {
    const one = (r: typeof cur, cam: string | null) => (r ? mapField(r, kind, cam) : null);
    if (compare === "AB") {
      const fa = one(a, selected);
      const fb = one(b, fa?.cameraId ?? selected);
      return [
        { key: "A", field: fa },
        { key: "B", field: fb },
      ];
    }
    const r = compare === "A" ? a : compare === "B" ? b : cur;
    return [{ key: compare === "current" ? "" : compare, field: one(r, selected) }];
  }, [compare, cur, a, b, kind, selected]);

  const ready = panes.filter((p): p is { key: string; field: MapField } => p.field !== null);
  const diff = compare === "AB" && abView === "diff" && ready.length === 2 ? differenceField(ready[0]!.field, ready[1]!.field) : null;
  const domain = diff ? fieldDomain([diff]) : fieldDomain(ready.map((p) => p.field));
  const shown = diff ? [{ key: "A − B", field: diff }] : ready;
  const anyUnbounded = ready.some((p) => p.field.unbounded.some((u) => u === 1));
  const unseen = ready.reduce((n, p) => n + p.field.nUnseen, 0);
  const camera = ready[0]?.field.cameraId ?? null;

  return (
    <div className="flex flex-col gap-2">
      <SegmentedControl
        size="sm"
        value={kind}
        onValueChange={(v) => setKind(v as MapKind)}
        options={MAPS.map((m) => ({ value: m.kind, label: m.label }))}
        aria-label="Target map"
      />
      {meta.perCamera && <CameraPicker />}
      <div className="flex flex-wrap items-center gap-2">
        <SegmentedControl
          size="sm"
          value={render}
          onValueChange={(v) => setRender(v as MapRender)}
          options={[
            { value: "smooth", label: "Smooth" },
            { value: "blocks", label: "Samples" },
          ]}
          aria-label="Map rendering: interpolated between seen samples, or one block per sample"
        />
        <ToggleChip checked={dots} onCheckedChange={toggleDots}>
          Sample dots
        </ToggleChip>
        {compare === "AB" && (
          <SegmentedControl
            size="sm"
            value={abView}
            onValueChange={(v) => setAbView(v as "side" | "diff")}
            options={[
              { value: "side", label: "A and B" },
              { value: "diff", label: "A − B" },
            ]}
            aria-label="Comparison view"
            className="ml-auto"
          />
        )}
      </div>
      {!domain || shown.length === 0 ? (
        <div className="station-unseen grid h-40 place-items-center rounded-control border border-line text-xs text-fg-muted">
          {ready.length === 0 ? "Waiting for the evaluation…" : `${camera ? cameraShort(camera) : "This camera"} does not see the target at this pose.`}
        </div>
      ) : (
        <>
          <div className={`grid gap-2 ${shown.length === 2 ? "grid-cols-2" : "grid-cols-1"}`}>
            {shown.map((p) => (
              <div key={p.key} className="flex min-w-0 flex-col gap-1">
                {p.key && <span className="text-[11px] font-medium text-fg">{p.key}</span>}
                <MapStage
                  field={p.field}
                  colormap={diff ? DIFF_COLORMAP : meta.colormap}
                  domain={diff ? symmetricDomain(domain) : domain}
                  label={`${meta.label} map ${p.key}`}
                  onHover={setHover}
                  aspect={aspect}
                  render={render}
                  dots={dots}
                />
              </div>
            ))}
          </div>
          <ColormapLegend
            map={diff ? DIFF_COLORMAP : meta.colormap}
            domain={diff ? symmetricDomain(domain) : domain}
            label={diff ? `Δ ${meta.quantity}` : meta.quantity}
            unit={meta.unit}
            symmetric={!!diff}
            clipped={anyUnbounded && !diff ? "high" : undefined}
            format={compact}
          />
        </>
      )}
      <p className="min-h-4 font-mono text-[10px] text-fg-muted" aria-live="polite">
        {hover
          ? `sample (${hover.ix}, ${hover.iy}) · ` +
            (compare === "AB"
              ? ready
                  .map((p) => {
                    const i = hover.iy * p.field.nx + hover.ix;
                    const v = p.field.unbounded[i] ? Infinity : Number.isFinite(p.field.values[i]!) ? p.field.values[i]! : null;
                    return `${p.key} ${valueText(v, meta.unit)}`;
                  })
                  .join(" · ")
              : valueText(hover.value, meta.unit))
          : [
              meta.perCamera && camera ? `camera ${cameraShort(camera)}` : "camera-independent",
              unseen > 0 ? `${unseen} samples not visible (hatched)` : null,
              anyUnbounded ? "∞ ratios drawn at the top of the scale" : null,
            ]
              .filter(Boolean)
              .join(" · ")}
      </p>
    </div>
  );
}
