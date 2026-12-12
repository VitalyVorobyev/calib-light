import { memo } from "react";
import { annularSectorPath, svgPoints } from "../../model/geometry";
import type { CellInfo, TopViewModel } from "./useTopViewModel";

export const HATCH_ID = "station-off-hatch";

/** Pattern definitions shared by the top view (an OFF cell is dark and hatched). */
export function TableDefs({ px }: { px: number }) {
  const w = 6 * px;
  return (
    <defs>
      <pattern id={HATCH_ID} patternUnits="userSpaceOnUse" width={w} height={w} patternTransform="rotate(45)">
        <rect width={w} height={w} fill="var(--cell-off)" />
        <line x1={0} y1={0} x2={0} y2={w} stroke="var(--cell-off-hatch)" strokeWidth={2 * px} />
      </pattern>
    </defs>
  );
}

function cellPath(c: CellInfo): string | null {
  const g = c.geom;
  if (g.kind === "table_cell") {
    const e = g.extent;
    return annularSectorPath(e.r_inner_m, e.r_outer_m, e.phi_start_rad, e.phi_end_rad);
  }
  if (g.kind === "rim_cell") {
    return annularSectorPath(
      Math.min(g.base_radius_m, g.top_radius_m),
      Math.max(g.base_radius_m, g.top_radius_m),
      g.phi_start_rad,
      g.phi_end_rad,
    );
  }
  return null;
}

/** Centroid of a sector cell (station frame), where the fallback mark sits. */
function centroid(c: CellInfo): [number, number] | null {
  const g = c.geom;
  if (g.kind === "table_cell") {
    const r = (g.extent.r_inner_m + g.extent.r_outer_m) / 2;
    const a = (g.extent.phi_start_rad + g.extent.phi_end_rad) / 2;
    return [r * Math.cos(a), r * Math.sin(a)];
  }
  if (g.kind === "rim_cell") {
    const r = (g.base_radius_m + g.top_radius_m) / 2;
    const a = (g.phi_start_rad + g.phi_end_rad) / 2;
    return [r * Math.cos(a), r * Math.sin(a)];
  }
  return null;
}

/** A hollow diamond: the mask's minimum-ON fallback switched the cell back ON. */
export function FallbackMark({ cell, px }: { cell: CellInfo; px: number }) {
  const p = centroid(cell);
  if (!p) return null;
  const s = 4.5 * px;
  const [x, y] = [p[0], -p[1]];
  return (
    <path
      d={`M ${x} ${y - s} L ${x + s} ${y} L ${x} ${y + s} L ${x - s} ${y} Z`}
      fill="var(--surface)"
      stroke="var(--fg)"
      strokeWidth={1.25}
      vectorEffect="non-scaling-stroke"
      pointerEvents="none"
    />
  );
}

const fillOf = (c: CellInfo) => (c.state === "off" ? `url(#${HATCH_ID})` : "var(--cell-on)");

interface TableLayerProps {
  model: TopViewModel;
  hovered: number | null;
  onHover: (index: number | null) => void;
  px: number;
}

/** Table cells, rim cells, reflector patches and LEDs, filled by their ON/OFF state. */
export const TableLayer = memo(function TableLayer({ model, hovered, onHover, px }: TableLayerProps) {
  return (
    <g>
      {model.patches.map(({ patch, on }) => (
        <polygon
          key={patch.patch_id}
          points={svgPoints(patch.vertices_m.map(([x, y]) => [x, y]))}
          fill={on ? "var(--cell-on)" : `url(#${HATCH_ID})`}
          fillOpacity={0.55}
          stroke="var(--line-strong)"
          strokeOpacity={0.35}
          strokeWidth={0.75}
          vectorEffect="non-scaling-stroke"
        />
      ))}
      {model.cells.map((c) => {
        const d = cellPath(c);
        const isHover = hovered === c.index;
        const common = {
          onPointerEnter: () => onHover(c.index),
          onPointerLeave: () => onHover(null),
          "data-cell": c.geom.channel_id,
          "data-state": c.state,
        };
        if (d) {
          return (
            <g key={c.geom.channel_id} {...common}>
              <path
                d={d}
                fill={fillOf(c)}
                fillRule="evenodd"
                stroke={isHover ? "var(--fg)" : c.state === "off" ? "var(--line-strong)" : "var(--cell-on-edge)"}
                strokeWidth={isHover ? 1.75 : 0.75}
                vectorEffect="non-scaling-stroke"
              />
              {c.state === "on_fallback" && <FallbackMark cell={c} px={px} />}
            </g>
          );
        }
        if (c.geom.kind === "led") {
          const [x, y] = c.geom.position_m;
          return (
            <circle
              key={c.geom.channel_id}
              {...common}
              cx={x}
              cy={-y}
              r={5 * px}
              fill={fillOf(c)}
              stroke={isHover ? "var(--fg)" : "var(--line-strong)"}
              strokeWidth={isHover ? 1.75 : 1}
              vectorEffect="non-scaling-stroke"
            />
          );
        }
        return null;
      })}
    </g>
  );
});
