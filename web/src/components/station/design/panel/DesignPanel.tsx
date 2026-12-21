import { Callout, Disclosure, Section, SkeletonRows } from "@vitavision/ui";
import { useShownDoc, useShownPose, useShownRig, useStationDocStore } from "../../../../store/useStationDocStore";
import { SOFT_TABLE_ID } from "../model/evidence";
import { rigLabel } from "../model/labels";
import { EvidenceSections } from "./EvidenceSections";
import { LevelsTable } from "./LevelsTable";

/** The design's verdict in four lines, from the measurement records. */
function Verdict() {
  return (
    <div className="flex flex-col gap-1.5">
      <div className="text-xs font-semibold text-fg">Why this is the current design</div>
      <ul className="list-disc space-y-1 pl-4 text-[11px] leading-snug text-fg-muted">
        <li>
          <span className="text-fg">At the illumination ceiling.</span> Rendered at 2.5 × the light, it found the same
          share where nothing clipped (87 % → 86 %): more light buys no markers.
        </li>
        <li>
          <span className="text-fg">Its mirror image costs little:</span> 1–3 points in the 24° views, under 1.5 overall.
        </li>
        <li>
          <span className="text-fg">Best centre error of the four rendered lights</span> (0.048 px after the per-view
          affine part) with the least power.
        </li>
        <li>
          <span className="text-fg">The yield lever is the pattern, not the light:</span> blur relative to the marker
          sets the share found; a 6 mm pitch raised it from 69 % to 80 %.
        </li>
      </ul>
    </div>
  );
}

/** The right panel in design mode: rendered evidence for the design and the levels its light gives. */
export function DesignPanel() {
  const doc = useShownDoc();
  const rig = useShownRig();
  const pose = useShownPose();
  const setPose = useStationDocStore((s) => s.setPose);
  const status = useStationDocStore((s) => s.softTable.status);

  if (!doc) {
    return <div className="p-3">{status === "error" ? null : <SkeletonRows rows={6} />}</div>;
  }
  const isSoftTable = doc.station_id === SOFT_TABLE_ID;

  return (
    <div className="flex h-full min-h-0 flex-col overflow-y-auto p-3">
      <div className="flex flex-col gap-3">
        {isSoftTable ? (
          <Verdict />
        ) : (
          <Callout tone="info" title="No rendered evidence for this design">
            <p className="text-xs">
              The renders and the yield model's validation are for the soft light table r 90–350 mm. The levels below are
              computed for this document now.
            </p>
          </Callout>
        )}
        {isSoftTable && <EvidenceSections />}

        <Section
          title="Light levels, computed now"
          hint="Select a row to show the pose"
        >
          {rig?.levels ? (
            <>
              <p className="mb-1.5 text-[11px] text-fg-muted">
                {`${rigLabel(rig)}: the station-design study's light map of every camera at the document's exposure, ${rig.levels.exposure_ms.toFixed(1)} ms (computed in ${doc.levels_ms.toFixed(0)} ms).`}
              </p>
              <LevelsTable levels={rig.levels} selected={pose?.pose_id ?? null} onSelect={(p) => setPose(p.pose_id)} />
              <p className="mt-1.5 text-[10px] leading-snug text-fg-muted">
                White and peak are shares of the full well; peak at 100 % clips. The veil is the light the glossy cover
                mirrors into the camera, over the white level; a mirror edge is where it steps by more than a quarter of the
                ink's modulation across one marker (worst camera).
                {isSoftTable &&
                  " In the tilted views the table's soft-edged mirror image crosses the pattern; the renders put its cost at 1–3 points of the share found."}{" "}
                These are the light's levels, not the share of markers found: that needs the cell predictor, below.
              </p>
            </>
          ) : (
            <p className="text-[11px] text-fg-muted">
              This rig has no target-frame exposure in the document or no known working range, so no levels.
            </p>
          )}
        </Section>

        <Disclosure summary="Why the cell score is not run here">
          <p className="text-[11px] leading-snug text-fg-muted">
            <code>POST /api/cell/score</code> predicts the share of markers found per view, but it reads an etendue station
            (scene, scenario and photometric document: the measured sensor and the fitted lenses), which are private and
            not part of a station document. The figures above are the committed aggregates of those runs; to score a new
            light, run <code>calib-light cell validate</code> or <code>cell markers</code> on the etendue files.
          </p>
        </Disclosure>

        <Disclosure summary="What the document assumes" count={doc.assumptions.length}>
          <ul className="list-disc space-y-1 pl-4 text-[11px] leading-snug text-fg-muted">
            {doc.assumptions.map((a) => (
              <li key={a}>{a}</li>
            ))}
          </ul>
        </Disclosure>
      </div>
    </div>
  );
}
