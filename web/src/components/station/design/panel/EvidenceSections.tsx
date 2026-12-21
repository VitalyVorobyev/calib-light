import { Section } from "@vitavision/ui";
import {
  ARMS,
  CAPTURES,
  CAPTURES_ALL,
  PLAN_ALL,
  PLAN_BY_HEIGHT,
  REPROJECTION_PX,
  RIG3_FOUND,
  SOURCES,
} from "../model/evidence";
import { pct } from "../model/labels";

function Stat({ value, label, detail }: { value: string; label: string; detail: string }) {
  return (
    <div className="flex flex-col rounded-control border border-line bg-surface px-2.5 py-2">
      <span className="font-mono text-xl font-semibold text-fg tabular-nums">{value}</span>
      <span className="text-[11px] font-medium text-fg">{label}</span>
      <span className="text-[10px] leading-snug text-fg-muted">{detail}</span>
    </div>
  );
}

/** A share as a number and a thin bar. */
function Share({ v, strong = false }: { v: number; strong?: boolean }) {
  return (
    <span className="flex items-center justify-end gap-1.5">
      <span className={`font-mono tabular-nums ${strong ? "text-fg" : "text-fg-muted"}`}>{pct(v)}</span>
      <span className="h-1.5 w-10 overflow-hidden rounded-full bg-line" aria-hidden>
        <span className={`block h-full ${strong ? "bg-signal" : "bg-fg-subtle"}`} style={{ width: `${v * 100}%` }} />
      </span>
    </span>
  );
}

function Source({ children }: { children: string }) {
  return <p className="mt-1.5 font-mono text-[10px] text-fg-subtle">Source: {children}</p>;
}

/** What etendue's renders of this design measured, and what the predictor says over the full plan. */
export function EvidenceSections() {
  return (
    <>
      <Section title="Markers found, rendered" hint="etendue renders, ringgrid">
        <div className="grid grid-cols-2 gap-2">
          <Stat
            value={pct(CAPTURES_ALL.measured4)}
            label="4 mm pitch (today's pattern)"
            detail={`six-camera rig, 36 views; predicted ${pct(CAPTURES_ALL.predicted4)}`}
          />
          <Stat
            value={pct(CAPTURES_ALL.measured6)}
            label="6 mm pitch, same display"
            detail={`same light and exposure; predicted ${pct(CAPTURES_ALL.predicted6)}`}
          />
        </div>
        <table className="mt-2 w-full text-[11px]">
          <thead>
            <tr className="text-fg-muted">
              <th className="py-1 text-left font-normal">Capture</th>
              <th className="py-1 text-right font-normal">4 mm found</th>
              <th className="py-1 text-right font-normal">pred.</th>
              <th className="py-1 text-right font-normal">6 mm found</th>
              <th className="py-1 text-right font-normal">pred.</th>
            </tr>
          </thead>
          <tbody>
            {CAPTURES.map((c) => (
              <tr key={c.label} className="border-t border-line" title={c.note}>
                <td className="py-1 text-fg">
                  {c.label}
                  {c.note && <span className="ml-1 text-warn">*</span>}
                </td>
                <td className="py-1">
                  <Share v={c.measured4} strong />
                </td>
                <td className="py-1 text-right font-mono text-fg-muted">{pct(c.predicted4)}</td>
                <td className="py-1">
                  <Share v={c.measured6} strong />
                </td>
                <td className="py-1 text-right font-mono text-fg-muted">{pct(c.predicted6)}</td>
              </tr>
            ))}
          </tbody>
        </table>
        <p className="mt-1.5 text-[10px] leading-snug text-fg-muted">
          <span className="text-warn">*</span> {CAPTURES.find((c) => c.note)?.note} Reprojection after the per-view
          affine part: {REPROJECTION_PX} px at both pitches. Three-camera rig under the same table: {pct(RIG3_FOUND, 1)}{" "}
          found.
        </p>
        <Source>{SOURCES.pitch}</Source>
      </Section>

      <Section title="Predicted by height" hint="six-camera rig, 114 poses">
        <table className="w-full text-[11px]">
          <thead>
            <tr className="text-fg-muted">
              <th className="py-1 text-left font-normal">Height, tilt</th>
              <th className="py-1 text-right font-normal">4 mm</th>
              <th className="py-1 text-right font-normal">6 mm</th>
            </tr>
          </thead>
          <tbody>
            {PLAN_BY_HEIGHT.map((r) => (
              <tr key={r.label} className="border-t border-line">
                <td className="py-1 text-fg">{r.label}</td>
                <td className="py-1">
                  <Share v={r.p4} />
                </td>
                <td className="py-1">
                  <Share v={r.p6} />
                </td>
              </tr>
            ))}
            <tr className="border-t border-line-strong">
              <td className="py-1 font-medium text-fg">All views (markers per view)</td>
              <td className="py-1 text-right font-mono text-fg">
                {pct(PLAN_ALL.p4)} ({PLAN_ALL.perView4})
              </td>
              <td className="py-1 text-right font-mono text-fg">
                {pct(PLAN_ALL.p6)} ({PLAN_ALL.perView6})
              </td>
            </tr>
          </tbody>
        </table>
        <p className="mt-1.5 text-[10px] leading-snug text-fg-muted">
          The model behind these numbers: the chance a marker is found falls with its blur relative to its size, plus
          clipping, a step in the veil and obliquity. It was refitted on this table's renders at 4 mm (9974 markers) and
          predicts every one of the eight rendered arms (two rigs, four lights) within 3.3 points, by height within about 5.
          It holds for veil steps up to 0.37 of a marker's contrast (this table's) and ring grids like the one fitted; 6 mm
          is an extrapolation the 6 mm render confirmed (80 % against 79.9 %). Synthetic renders say nothing about the
          detector on real images.
        </p>
        <Source>{SOURCES.refit}</Source>
      </Section>

      <Section title="Against the white cell" hint="rendered, six-camera rig">
        <table className="w-full text-[11px]">
          <thead>
            <tr className="text-fg-muted">
              <th className="py-1 text-left font-normal">Light</th>
              <th className="py-1 text-right font-normal">found</th>
              <th className="py-1 text-right font-normal">centre error</th>
              <th className="py-1 text-right font-normal">radiant</th>
            </tr>
          </thead>
          <tbody>
            {ARMS.map((a) => (
              <tr key={a.id} className={`border-t border-line ${a.id === "A" ? "font-medium text-fg" : "text-fg-muted"}`}>
                <td className="py-1">{a.label}</td>
                <td className="py-1 text-right font-mono">{pct(a.found)}</td>
                <td className="py-1 text-right font-mono">{a.errorPx.toFixed(3)} px</td>
                <td className="py-1 text-right font-mono">{a.radiantW.toFixed(1)} W</td>
              </tr>
            ))}
          </tbody>
        </table>
        <p className="mt-1.5 text-[10px] leading-snug text-fg-muted">
          The white cells find as many markers (67–71 %) but leave more centre error after the per-view affine part
          (0.065–0.086 px against 0.048 px) and need 2–6 × the radiant power. The predictor puts their extra error on
          the edges of the bright walls mirrored in the cover; the white kit's part is not explained. Against the truth
          they calibrate as well as the table: the light moves the centre error, not the calibrated model.
        </p>
        <Source>{SOURCES.arms}</Source>
      </Section>
    </>
  );
}
