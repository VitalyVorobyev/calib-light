import { memo } from "react";
import { cameraShort } from "../../model/format";
import { svgPoints } from "../../model/geometry";
import { cameraStyle } from "../../model/palette";
import type { TopViewModel } from "./useTopViewModel";

interface FootprintProps {
  model: TopViewModel;
  selected: string | null;
  showOutlines: boolean;
  showHits: boolean;
  /** Metres per CSS pixel. */
  px: number;
}

/** Per camera, the footprint whose target point is nearest the target centre. */
/**
 * Specular footprints on the table plane: where each camera sees the table mirrored in the
 * target, one outline per target sample. Each is cased in the surface colour so its hue reads
 * over lit and switched-off cells alike. With a camera isolated, only its footprints are drawn.
 */
export const FootprintLayer = memo(function FootprintLayer({
  model,
  selected,
  showOutlines,
  showHits,
  px,
}: FootprintProps) {
  // The request asks for the target-centre footprint of every camera, or with one camera
  // isolated the outline grid (corners, edge midpoints, centre); a response still in flight
  // after a selection change is narrowed to the isolated camera here.
  const fps = model.resp.mask.geometric?.footprints ?? [];
  const visible = selected ? fps.filter((f) => f.camera_id === selected) : fps;
  const indexOf = (id: string) => model.cameras.indexOf(id);
  return (
    <g pointerEvents="none">
      {showOutlines &&
        visible.map((f) => {
          if (f.outline_m.length < 3) return null;
          const st = cameraStyle(indexOf(f.camera_id));
          const pts = svgPoints(f.outline_m);
          return (
            <g key={`${f.camera_id}-${f.sample_index}`}>
              <polygon points={pts} fill="none" stroke="var(--surface)" strokeWidth={3.5} vectorEffect="non-scaling-stroke" />
              <polygon
                points={pts}
                fill={st.colour}
                fillOpacity={selected ? 0.14 : 0.06}
                stroke={st.colour}
                strokeWidth={selected ? 2 : 1.5}
                strokeDasharray={st.dash}
                vectorEffect="non-scaling-stroke"
              />
            </g>
          );
        })}
      {showHits &&
        visible.map((f) =>
          f.table_hit_m ? (
            <circle
              key={`hit-${f.camera_id}-${f.sample_index}`}
              cx={f.table_hit_m[0]}
              cy={-f.table_hit_m[1]}
              r={3 * px}
              fill={cameraStyle(indexOf(f.camera_id)).colour}
              stroke="var(--surface)"
              strokeWidth={1.25}
              vectorEffect="non-scaling-stroke"
            />
          ) : null,
        )}
    </g>
  );
});

/** The target outline and its sample grid, projected straight down onto the table plane. */
export function TargetProjection({ model, showGrid, px }: { model: TopViewModel; showGrid: boolean; px: number }) {
  return (
    <g pointerEvents="none">
      <polygon
        points={svgPoints(model.targetOutline)}
        fill="var(--fg)"
        fillOpacity={0.04}
        stroke="var(--fg)"
        strokeOpacity={0.75}
        strokeWidth={1.25}
        strokeDasharray="6 3"
        vectorEffect="non-scaling-stroke"
      />
      {showGrid &&
        model.samplePoints.map(([x, y], i) => (
          <circle key={i} cx={x} cy={-y} r={1.75 * px} fill="var(--fg)" fillOpacity={0.7} />
        ))}
    </g>
  );
}

interface SensorProps {
  model: TopViewModel;
  selected: string | null;
  onSelect: (id: string | null) => void;
  px: number;
}

/** The sensor head and its pupils; clicking a pupil isolates that camera. */
export function SensorLayer({ model, selected, onSelect, px }: SensorProps) {
  return (
    <g>
      <circle
        r={model.housingRadiusM}
        fill="var(--raised)"
        stroke="var(--line-strong)"
        strokeWidth={1}
        vectorEffect="non-scaling-stroke"
      />
      {model.pupils.map((cam) => {
        const id = cam.camera_id;
        const [px0, py0] = cam.position_m;
        const st = cameraStyle(model.cameras.indexOf(id));
        const isSel = id === selected;
        const dim = selected !== null && !isSel;
        return (
          <g
            key={id}
            role="button"
            tabIndex={-1}
            aria-label={`Camera ${id}${isSel ? ", isolated" : ""}`}
            onClick={() => onSelect(isSel ? null : id)}
            className="cursor-pointer"
            opacity={dim ? 0.4 : 1}
          >
            <title>
              {id} — click to {isSel ? "show all cameras" : "isolate"}; [ and ] cycle cameras
            </title>
            <circle cx={px0} cy={-py0} r={11 * px} fill="transparent" />
            {isSel && (
              <circle
                cx={px0}
                cy={-py0}
                r={9 * px}
                fill="none"
                stroke="var(--fg)"
                strokeWidth={1.5}
                vectorEffect="non-scaling-stroke"
              />
            )}
            <circle
              cx={px0}
              cy={-py0}
              r={5.5 * px}
              fill={st.colour}
              stroke="var(--surface)"
              strokeWidth={1.5}
              vectorEffect="non-scaling-stroke"
            />
            <text
              x={px0}
              y={-py0 + 17 * px}
              textAnchor="middle"
              fontSize={10 * px}
              className="fill-fg-muted font-mono"
              pointerEvents="none"
            >
              {cameraShort(id)}
            </text>
          </g>
        );
      })}
    </g>
  );
}
