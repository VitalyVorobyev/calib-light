import type { PoseLevels, RigLevels } from "../../../../types/stationDoc";
import { pct } from "../model/labels";

/** Thresholds the cells are flagged at: clipping and a weak contrast. */
const CLIP = 1.0;
const LOW_CONTRAST = 0.3;

function tiltLabel(t: number) {
  return t === 0 ? "level" : `${t.toFixed(0)}°`;
}

/**
 * The light's levels over the rig's working range, one row per pose: what the station-design
 * study's light map gives at the document's exposure. Selecting a row shows that pose.
 */
export function LevelsTable({
  levels,
  selected,
  onSelect,
}: {
  levels: RigLevels;
  selected: string | null;
  onSelect: (p: PoseLevels) => void;
}) {
  return (
    <table className="w-full text-[11px]">
      <thead>
        <tr className="text-fg-muted">
          <th className="py-1 text-left font-normal">Pose</th>
          <th className="py-1 text-right font-normal" title="Cameras that see the target">
            cams
          </th>
          <th className="py-1 text-right font-normal" title="Median white ink, share of the full well">
            white
          </th>
          <th className="py-1 text-right font-normal" title="Michelson contrast of white and black ink with the veil">
            contrast
          </th>
          <th className="py-1 text-right font-normal" title="95th percentile of the cover's mirror image over the white level (worst camera)">
            veil p95
          </th>
          <th className="py-1 text-right font-normal" title="Share of the seen area where the veil steps across a marker (worst camera)">
            mirror edge
          </th>
          <th className="py-1 text-right font-normal" title="Brightest 0.5 % of the view (white plus veil), share of the full well">
            peak
          </th>
        </tr>
      </thead>
      <tbody>
        {levels.poses.map((p) => {
          const active = p.pose_id === selected;
          return (
            <tr
              key={p.pose_id}
              onClick={() => onSelect(p)}
              aria-selected={active}
              className={`cursor-pointer border-t border-line font-mono tabular-nums ${
                active ? "bg-signal/10 text-fg" : "text-fg-muted hover:bg-ground"
              }`}
            >
              <td className="py-1 font-sans text-fg">
                {Math.round(p.z_m * 1000)} mm, {tiltLabel(p.tilt_deg)}
              </td>
              <td className="py-1 text-right">{p.cameras_seeing}</td>
              <td className="py-1 text-right">{pct(p.white_well)}</td>
              <td className={`py-1 text-right ${p.michelson < LOW_CONTRAST ? "text-warn" : ""}`}>
                {p.michelson.toFixed(2)}
              </td>
              <td className="py-1 text-right">{pct(p.veil_ratio_p95)}</td>
              <td className="py-1 text-right">
                {pct(p.mirror_edge_share, 1)}
              </td>
              <td className={`py-1 text-right ${p.peak_well >= CLIP ? "text-defect" : ""}`}>{pct(p.peak_well)}</td>
            </tr>
          );
        })}
      </tbody>
    </table>
  );
}
