import { useRef, useState, type DragEvent } from "react";
import { Button, Section } from "@vitavision/ui";
import { FileUp, Lightbulb } from "lucide-react";
import { ChoiceGroup } from "../../../ChoiceGroup";
import {
  defaultPose,
  useShownDoc,
  useShownPose,
  useShownRig,
  useStationDocStore,
} from "../../../../store/useStationDocStore";
import type { StationDocView } from "../../../../types/stationDoc";
import { luminousSpan } from "../model/sceneGeometry";
import { rigLabel } from "../model/labels";

const mm = (m: number) => Math.round(m * 1000);

/** The name the soft table is offered under. */
export const SOFT_TABLE_LABEL = "Soft light table r 90–350 mm";

function SourceButton({
  active,
  title,
  detail,
  onClick,
}: {
  active: boolean;
  title: string;
  detail: string;
  onClick: () => void;
}) {
  return (
    <button
      type="button"
      onClick={onClick}
      aria-pressed={active}
      className={`flex w-full flex-col items-start gap-0.5 rounded-control border px-2 py-1.5 text-left transition-colors ${
        active ? "border-signal bg-signal/10" : "border-line bg-surface hover:border-line-strong"
      }`}
    >
      <span className="text-xs font-medium text-fg">{title}</span>
      <span className="text-[10px] leading-snug text-fg-muted">{detail}</span>
    </button>
  );
}

function Facts({ doc }: { doc: StationDocView }) {
  const span = luminousSpan(doc.emitters);
  const rev = doc.emitters.find((e) => e.kind === "revolved");
  const rows: [string, string][] = [
    ...(span ? ([["Luminous", `r ${mm(span.inner)}–${mm(span.outer)} mm, in the pupils' plane`]] as [string, string][]) : []),
    ...(rev?.kind === "revolved"
      ? ([
          [
            "Edges",
            rev.edge_taper_m[0] > 0 || rev.edge_taper_m[1] > 0
              ? `raised-cosine tapers ${mm(rev.edge_taper_m[0])} / ${mm(rev.edge_taper_m[1])} mm`
              : "hard",
          ],
        ] as [string, string][])
      : []),
    ["Wavelength", `${doc.wavelength_nm.toFixed(0)} nm`],
    ["Radiant flux", `${doc.power.emitted_flux_w.toFixed(1)} W from ${doc.power.emitting_area_m2.toFixed(2)} m²`],
    ["Electrical", `${doc.power.electrical_power_w.toFixed(0)} W (assumed efficiencies)`],
    ["Target", `${doc.panel.name}, active ${mm(doc.panel.active_m[0])} × ${mm(doc.panel.active_m[1])} mm`],
    ["Cover", `${(doc.panel.cover.thickness_m.value * 1000).toFixed(1)} mm clear, glossy`],
  ];
  return (
    <dl className="grid grid-cols-[auto_1fr] gap-x-3 gap-y-1 text-[11px]">
      {rows.map(([k, v]) => (
        <div key={k} className="contents">
          <dt className="text-fg-muted">{k}</dt>
          <dd className="text-fg">{v}</dd>
        </div>
      ))}
    </dl>
  );
}

/** The design mode's rail: which design, its facts, the rig and the target pose shown. */
export function DesignRail() {
  const source = useStationDocStore((s) => s.source);
  const setSource = useStationDocStore((s) => s.setSource);
  const opened = useStationDocStore((s) => s.opened);
  const openFile = useStationDocStore((s) => s.openFile);
  const opening = useStationDocStore((s) => s.opening);
  const openError = useStationDocStore((s) => s.openError);
  const setRig = useStationDocStore((s) => s.setRig);
  const setPose = useStationDocStore((s) => s.setPose);
  const setMode = useStationDocStore((s) => s.setMode);
  const doc = useShownDoc();
  const rig = useShownRig();
  const pose = useShownPose();
  const input = useRef<HTMLInputElement>(null);
  const [dragging, setDragging] = useState(false);

  const onDrop = (e: DragEvent) => {
    e.preventDefault();
    setDragging(false);
    const file = e.dataTransfer.files[0];
    if (file) void openFile(file);
  };

  const poses = rig?.levels?.poses ?? [];
  const heights = [...new Set(poses.map((p) => p.z_m))].sort((a, b) => a - b);
  const tilts = [...new Set(poses.map((p) => p.tilt_deg))].sort((a, b) => a - b);
  const pick = (z: number, t: number) => {
    const p = poses.find((q) => q.z_m === z && q.tilt_deg === t);
    if (p) setPose(p.pose_id);
  };

  return (
    <div
      className={`flex flex-col gap-3 ${dragging ? "rounded-control outline-2 outline-signal outline-dashed" : ""}`}
      onDragOver={(e) => {
        e.preventDefault();
        setDragging(true);
      }}
      onDragLeave={() => setDragging(false)}
      onDrop={onDrop}
    >
      <Section title="Station design">
        <div className="flex flex-col gap-1.5">
          <SourceButton
            active={source === "soft_table"}
            title={SOFT_TABLE_LABEL}
            detail="Current design: flat diffuser annulus with 100 mm soft edges, 405 nm, dark surroundings."
            onClick={() => setSource("soft_table")}
          />
          {opened && (
            <SourceButton
              active={source === "file"}
              title={opened.view.station_name}
              detail={`Opened from ${opened.name}`}
              onClick={() => setSource("file")}
            />
          )}
          <input
            ref={input}
            type="file"
            accept=".json,application/json"
            className="hidden"
            onChange={(e) => {
              const f = e.target.files?.[0];
              if (f) void openFile(f);
              e.target.value = "";
            }}
          />
          <Button size="sm" variant="secondary" onClick={() => input.current?.click()} disabled={opening}>
            <FileUp className="size-3.5" />
            {opening ? "Reading…" : "Open station document…"}
          </Button>
          <p className="text-[10px] leading-snug text-fg-subtle">
            Or drop a JSON file here: a station document as <code>calib-light station-design --export</code> writes it.
          </p>
          {openError && <p className="text-[11px] text-defect">{openError}</p>}
        </div>
      </Section>

      {doc && (
        <Section title="What it is">
          <Facts doc={doc} />
        </Section>
      )}

      {doc && doc.rigs.length > 0 && (
        <Section title="Sensor rig">
          <ChoiceGroup
            ariaLabel="Sensor rig"
            className="flex-col"
            value={rig?.id ?? ""}
            onValueChange={setRig}
            options={doc.rigs.map((r) => ({ value: r.id, label: rigLabel(r), tooltip: r.name }))}
          />
        </Section>
      )}

      {rig && heights.length > 0 && pose && (
        <Section title="Target pose" hint="Centred, tilted toward +X">
          <div className="flex flex-col gap-2">
            <span className="text-[11px] text-fg-muted">Height above the pupils</span>
            <ChoiceGroup
              ariaLabel="Target height"
              value={String(pose.z_m)}
              onValueChange={(v) => pick(Number(v), pose.tilt_deg)}
              options={heights.map((z) => ({ value: String(z), label: `${mm(z)} mm` }))}
            />
            <span className="text-[11px] text-fg-muted">Tilt</span>
            <ChoiceGroup
              ariaLabel="Target tilt"
              columns={3}
              value={String(pose.tilt_deg)}
              onValueChange={(v) => pick(pose.z_m, Number(v))}
              options={tilts.map((t) => ({ value: String(t), label: t === 0 ? "level" : `${t.toFixed(0)}°` }))}
            />
            <Button
              size="sm"
              variant="ghost"
              onClick={() => {
                const d = defaultPose(rig);
                if (d) setPose(d.pose_id);
              }}
            >
              Reset to the focus height
            </Button>
          </div>
        </Section>
      )}

      <button
        type="button"
        onClick={() => setMode("study")}
        className="flex items-start gap-2 rounded-control border border-line bg-ground/60 px-2 py-1.5 text-left text-[11px] leading-snug text-fg-muted hover:border-line-strong"
      >
        <Lightbulb className="mt-0.5 size-3.5 shrink-0" />
        <span>
          The volume study's sector tables, reflectors and LED ring are under <span className="text-fg">Earlier studies</span>.
        </span>
      </button>
    </div>
  );
}
