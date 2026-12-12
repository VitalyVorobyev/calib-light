import { useMemo, useState } from "react";
import { colormapRgb, type ColormapName } from "@vitavision/charts";
import {
  HeatmapLayer,
  ImageStage,
  PointSet,
  type PointSetItem,
  type StageView,
  type ValuePlane,
} from "@vitavision/stage2d";
import type { MapField } from "../model/maps";
import { withUnboundedAt } from "../model/maps";
import { smoothFactor, smoothRaster } from "../model/raster";
import type { MapRender } from "../model/types";

/** Colour functions must be stable (a new one re-rasterises the map), so cache one per map. */
const COLOURS = new Map<ColormapName, (t: number) => [number, number, number]>();
function colourOf(name: ColormapName) {
  let f = COLOURS.get(name);
  if (!f) {
    f = (t: number) => colormapRgb(name, t);
    COLOURS.set(name, f);
  }
  return f;
}

export interface MapHover {
  ix: number;
  iy: number;
  /** `null` = not visible; `Infinity` = unbounded. */
  value: number | null;
}

interface MapStageProps {
  field: MapField;
  colormap: ColormapName;
  domain: [number, number];
  label: string;
  onHover: (h: MapHover | null) => void;
  /** Target width over height: the stage takes the target's proportions at its full width. */
  aspect: number;
  /** Interpolated between seen samples, or one block per sample. */
  render: MapRender;
  /** Mark every sample: a dot where it is seen, a ring where it is not. */
  dots: boolean;
  banner?: React.ReactNode;
}

/** Image-space width of a map; its height follows the target's aspect ratio. */
const IMAGE_W = 600;

/** Tallest a map stage grows (CSS px), for narrow, tall targets. */
const MAX_H = 360;

/**
 * One target map in the target frame (+X right, +Y down), as wide as its column and as tall as
 * the target's proportions ask: unseen samples hatched (transparent over a hatched ground),
 * unbounded ratios at the top of the scale.
 */
export function MapStage({ field, colormap, domain, label, onHover, aspect, render, dots, banner }: MapStageProps) {
  const image = { width: IMAGE_W, height: Math.round(IMAGE_W / Math.max(aspect, 0.05)) };
  const [view, setView] = useState<StageView | null>(null);
  const plane = useMemo<ValuePlane>(() => {
    const values = withUnboundedAt(field, domain[1]);
    if (render === "blocks") return { width: field.nx, height: field.ny, stride: 1, channels: 1, values };
    const r = smoothRaster(values, field.nx, field.ny, smoothFactor(field.nx));
    return { width: r.width, height: r.height, stride: 1, channels: 1, values: r.values };
  }, [field, domain, render]);
  const dotItems = useMemo<PointSetItem[]>(() => {
    if (!dots) return [];
    const items: PointSetItem[] = [];
    for (let iy = 0; iy < field.ny; iy++) {
      for (let ix = 0; ix < field.nx; ix++) {
        const seen = Number.isFinite(field.values[iy * field.nx + ix]!) || field.unbounded[iy * field.nx + ix] === 1;
        items.push({
          id: iy * field.nx + ix,
          x: ((ix + 0.5) / field.nx) * image.width - 0.5,
          y: ((iy + 0.5) / field.ny) * image.height - 0.5,
          kind: seen ? "dot" : "hollow",
          // The colour maps are the same in both themes: white with the dark halo reads on all.
          color: "#ffffff",
        });
      }
    }
    return items;
  }, [dots, field, image.width, image.height]);
  return (
    <div
      className="w-full overflow-hidden rounded-control border border-line"
      style={{ aspectRatio: aspect, maxHeight: MAX_H }}
      role="group"
      aria-label={label}
      title="Scroll to zoom, drag to pan, double-click to fit"
    >
      <ImageStage
        image={image}
        view={view}
        onView={setView}
        initialView="fit"
        banner={banner}
        className="h-full"
        onHover={(p) => {
          if (!p) return onHover(null);
          // Image coordinates put pixel centres on integers: the image spans [−½, size − ½].
          const ix = Math.floor(((p.x + 0.5) / image.width) * field.nx);
          const iy = Math.floor(((p.y + 0.5) / image.height) * field.ny);
          if (ix < 0 || iy < 0 || ix >= field.nx || iy >= field.ny) return onHover(null);
          const i = iy * field.nx + ix;
          const v = field.values[i]!;
          onHover({ ix, iy, value: field.unbounded[i] ? Infinity : Number.isFinite(v) ? v : null });
        }}
      >
        <div className="station-unseen absolute inset-0" aria-hidden />
        <HeatmapLayer
          plane={plane}
          colormap={colourOf(colormap)}
          range={{ low: domain[0], high: domain[1] }}
          // Blocks stay crisp at any zoom; the smooth raster is already fine, let it filter.
          pixelatedAbove={render === "blocks" ? 1 : 64}
        />
        {dots && <PointSet items={dotItems} labels={false} pickable={false} label="Map samples" />}
      </ImageStage>
    </div>
  );
}
