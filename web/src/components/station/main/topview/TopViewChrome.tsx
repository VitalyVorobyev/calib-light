import { useStationExplorerStore } from "../../../../store/useStationExplorerStore";
import type { CellInfo, TopViewModel } from "./useTopViewModel";

const deg = (rad: number) => `${((rad * 180) / Math.PI).toFixed(1)}°`;
const mm = (m: number) => (m * 1000).toFixed(0);

function stateWord(c: CellInfo): string {
  if (c.state === "off") return "OFF";
  if (c.state === "on") return "ON";
  return "ON — re-enabled by the minimum-ON fallback";
}

/** Hover readout of one channel: id, state, extent and angular clearance to the specular rays. */
export function CellReadout({
  cell,
  model,
  x,
  y,
  width,
}: {
  cell: CellInfo;
  model: TopViewModel;
  x: number;
  y: number;
  width: number;
}) {
  const g = cell.geom;
  const extent =
    g.kind === "table_cell"
      ? `r ${mm(g.extent.r_inner_m)}–${mm(g.extent.r_outer_m)} mm · φ ${deg(g.extent.phi_start_rad)}–${deg(g.extent.phi_end_rad)}`
      : g.kind === "rim_cell"
        ? `rim · z ${mm(g.z_bottom_m)}–${mm(g.z_top_m)} mm · φ ${deg(g.phi_start_rad)}–${deg(g.phi_end_rad)}`
        : `LED at r ${mm(Math.hypot(g.position_m[0], g.position_m[1]))} mm, z ${mm(g.position_m[2])} mm`;
  const flip = x > width - 240;
  return (
    <div
      role="status"
      className="pointer-events-none absolute z-10 w-56 rounded-control border border-line bg-overlay px-2 py-1.5 text-[11px] shadow-sm"
      style={{ left: flip ? x - 236 : x + 14, top: y + 14 }}
    >
      <div className="flex items-baseline justify-between gap-2">
        <span className="font-mono font-medium text-fg">{g.channel_id}</span>
        <span className="text-fg-muted">
          sector {g.sector_idx} · ring {g.ring_idx}
        </span>
      </div>
      <div className="mt-0.5 text-fg">{stateWord(cell)}</div>
      <div className="mt-0.5 font-mono text-[10px] text-fg-muted">{extent}</div>
      <div className="mt-0.5 text-fg-muted">
        {cell.clearanceDeg !== null ? (
          <>
            <span className="font-mono text-fg">{cell.clearanceDeg.toFixed(1)}°</span> to the nearest specular ray
            {model.marginDeg !== null && ` (margin ${model.marginDeg.toFixed(0)}°)`}
          </>
        ) : (
          "No clearance: masks need a flat table"
        )}
      </div>
      {model.maskCameraId && (
        <div className="mt-0.5 text-fg-muted">State of {model.maskCameraId}'s own shot</div>
      )}
    </div>
  );
}

function Swatch({ kind }: { kind: "on" | "off" | "fallback" | "target" | "volume" }) {
  return (
    <svg width="16" height="12" viewBox="0 0 16 12" aria-hidden className="shrink-0">
      {kind === "on" && <rect x="1" y="1" width="14" height="10" rx="1" fill="var(--cell-on)" stroke="var(--cell-on-edge)" />}
      {kind === "off" && (
        <>
          <defs>
            <pattern id="legend-hatch" width="4" height="4" patternUnits="userSpaceOnUse" patternTransform="rotate(45)">
              <rect width="4" height="4" fill="var(--cell-off)" />
              <line x1="0" y1="0" x2="0" y2="4" stroke="var(--cell-off-hatch)" strokeWidth="1.5" />
            </pattern>
          </defs>
          <rect x="1" y="1" width="14" height="10" rx="1" fill="url(#legend-hatch)" stroke="var(--line-strong)" />
        </>
      )}
      {kind === "fallback" && (
        <>
          <rect x="1" y="1" width="14" height="10" rx="1" fill="var(--cell-on)" stroke="var(--cell-on-edge)" />
          <path d="M 8 2.5 L 11.5 6 L 8 9.5 L 4.5 6 Z" fill="var(--surface)" stroke="var(--fg)" />
        </>
      )}
      {kind === "target" && <rect x="1.5" y="1.5" width="13" height="9" fill="none" stroke="var(--fg)" strokeDasharray="3 1.5" />}
      {kind === "volume" && <path d="M 1 10 Q 8 0 15 10" fill="none" stroke="var(--fg-subtle)" strokeWidth="1.25" strokeDasharray="4 2" />}
    </svg>
  );
}

/** What the marks of the top view mean; camera identities live in the camera legend. */
export function TopViewLegend({ model }: { model: TopViewModel }) {
  const showVolume = useStationExplorerStore((s) => s.layers.volume);
  const hasFallback = model.cells.some((c) => c.state === "on_fallback");
  const items: [Parameters<typeof Swatch>[0]["kind"], string][] = [
    ["on", "ON"],
    ["off", "OFF"],
    ...(hasFallback ? [["fallback", "Re-enabled by fallback"] as ["fallback", string]] : []),
    ["target", "Target, projected"],
    ...(showVolume ? [["volume", "Volume at target z"] as ["volume", string]] : []),
  ];
  return (
    <div className="pointer-events-none absolute top-2 left-2 flex flex-col gap-1 rounded-control border border-line bg-surface/90 px-2 py-1.5 text-[11px] text-fg-muted backdrop-blur-xs">
      {items.map(([k, label]) => (
        <span key={k} className="flex items-center gap-1.5">
          <Swatch kind={k} />
          {label}
        </span>
      ))}
      {model.maskCameraId && <span className="text-fg">Mask of {model.maskCameraId}</span>}
      {model.marginDeg !== null && <span className="font-mono text-[10px]">footprint margin {model.marginDeg.toFixed(0)}°</span>}
    </div>
  );
}
