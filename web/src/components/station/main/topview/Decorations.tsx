import type { VolumeSpec } from "../../model/types";

/** A round scale-bar length (m) near a third of `span`. */
function niceLength(span: number): number {
  const target = span / 3;
  const steps = [0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 1];
  return steps.reduce((best, s) => (Math.abs(s - target) < Math.abs(best - target) ? s : best), steps[0]!);
}

interface DecorProps {
  /** Radius of the drawn content (m). */
  radiusM: number;
  /** Metres per CSS pixel. */
  px: number;
}

/** Azimuth ticks every 30° outside the content; the station axes are named at the quarters. */
export function AzimuthTicks({ radiusM, px }: DecorProps) {
  const r0 = radiusM + 6 * px;
  const ticks = Array.from({ length: 12 }, (_, k) => k * 30);
  // Azimuth runs counter-clockwise from +X, as φ does in the cell readout.
  const AXIS: Record<number, string> = { 0: "+X", 90: "+Y", 180: "−X", 270: "−Y" };
  const label = (deg: number) => AXIS[deg] ?? `${deg}°`;
  return (
    <g pointerEvents="none" className="fill-fg-muted font-mono" fontSize={10 * px}>
      <circle r={r0} fill="none" stroke="var(--line)" strokeWidth={1} vectorEffect="non-scaling-stroke" />
      {ticks.map((deg) => {
        const a = (deg * Math.PI) / 180;
        const major = deg % 90 === 0;
        const r1 = r0 + (major ? 7 : 4) * px;
        const [c, s] = [Math.cos(a), -Math.sin(a)];
        const rl = r1 + 10 * px;
        return (
          <g key={deg}>
            <line
              x1={r0 * c}
              y1={r0 * s}
              x2={r1 * c}
              y2={r1 * s}
              stroke="var(--line-strong)"
              strokeWidth={major ? 1.25 : 0.75}
              vectorEffect="non-scaling-stroke"
            />
            {major && (
              <text
                x={rl * c}
                y={rl * s}
                textAnchor={Math.abs(c) < 0.1 ? "middle" : c > 0 ? "start" : "end"}
                dominantBaseline="middle"
              >
                {label(deg)}
              </text>
            )}
          </g>
        );
      })}
    </g>
  );
}

/** The working volume's radius at the target height (solid) and at its ends (faint). */
export function VolumeRings({ volume, radiusAtPoseM }: { volume: VolumeSpec; radiusAtPoseM: number }) {
  const stroke = { fill: "none", vectorEffect: "non-scaling-stroke" as const, pointerEvents: "none" as const };
  return (
    <g>
      {volume.shape === "frustum" && (
        <>
          <circle r={volume.radiusM} stroke="var(--fg-subtle)" strokeOpacity={0.6} strokeWidth={1} strokeDasharray="2 4" {...stroke} />
          <circle r={volume.radiusTopM} stroke="var(--fg-subtle)" strokeOpacity={0.6} strokeWidth={1} strokeDasharray="2 4" {...stroke} />
        </>
      )}
      <circle r={radiusAtPoseM} stroke="var(--fg-subtle)" strokeWidth={1.25} strokeDasharray="10 5" {...stroke}>
        <title>Working-volume radius at the target height</title>
      </circle>
    </g>
  );
}

/** A scale bar in the bottom-left corner of the view box. */
export function ScaleBar({ viewR, px }: { viewR: number; px: number }) {
  const len = niceLength(viewR);
  const x0 = -viewR + 14 * px;
  const y0 = viewR - 16 * px;
  const tick = 4 * px;
  return (
    <g pointerEvents="none">
      <path
        d={`M ${x0} ${y0 - tick} V ${y0} H ${x0 + len} V ${y0 - tick}`}
        fill="none"
        stroke="var(--fg-muted)"
        strokeWidth={1.25}
        vectorEffect="non-scaling-stroke"
      />
      <text x={x0 + len / 2} y={y0 - 5 * px} textAnchor="middle" fontSize={10 * px} className="fill-fg-muted font-mono">
        {(len * 1000).toFixed(0)} mm
      </text>
    </g>
  );
}
