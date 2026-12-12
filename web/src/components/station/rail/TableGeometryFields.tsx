import { Field, Switch } from "@vitavision/ui";
import { ChoiceGroup } from "../../ChoiceGroup";
import { useCalibLightStore } from "../../../store/useCalibLightStore";
import { useStationExplorerStore } from "../../../store/useStationExplorerStore";
import { SliderField } from "../common/SliderField";
import { availablePolarizer, equalAreaSplits } from "../model/design";
import type { TableOverrides } from "../model/types";

const mmFmt = (m: number) => `${(m * 1000).toFixed(0)} mm`;
const QUAD_RADIAL = [2, 4, 6, 8];
const QUAD_AZIMUTH = [8, 16, 32];

/** Union of the search's discrete choices and the current value, ascending. */
const choices = (list: readonly number[], current: number) => [...new Set([...list, current])].sort((a, b) => a - b);

export function TableGeometryFields() {
  const defaults = useStationExplorerStore((s) => s.defaults)!;
  const spec = useStationExplorerStore((s) => s.design);
  const setDesign = useStationExplorerStore((s) => s.setDesign);
  const expert = useCalibLightStore((s) => s.uiMode) === "expert";
  const t = spec.table;
  if (!t) return null;

  const search = defaults.flat_table_search;
  const sensorRadius = defaults.spec.generic_sensor?.max_radius_m ?? 0.12;
  const [outerMin, outerMax] = search.outer_radius_bounds_m;

  const patch = (p: Partial<TableOverrides>) => setDesign({ ...spec, table: { ...t, ...p } });

  /** Radii moved: keep each ring boundary at the same fraction of the annulus. */
  const setRadii = (inner: number, outer: number) => {
    const splits = t.ringSplitsM?.map(
      (r) => inner + ((r - t.innerRadiusM) / (t.outerRadiusM - t.innerRadiusM)) * (outer - inner),
    );
    const next: TableOverrides = { ...t, innerRadiusM: inner, outerRadiusM: outer };
    if (splits) next.ringSplitsM = splits;
    setDesign({ ...spec, table: next });
  };

  /** Sector or ring count moved: back to equal-area rings and untrimmed drive. */
  const setCounts = (p: Pick<TableOverrides, "nSectors"> | Pick<TableOverrides, "nRings">) => {
    const next: TableOverrides = { ...t, ...p };
    delete next.ringSplitsM;
    delete next.ringTrim;
    setDesign({ ...spec, table: next });
  };

  const splits = t.ringSplitsM ?? equalAreaSplits(t.innerRadiusM, t.outerRadiusM, t.nRings);
  const trim = t.ringTrim ?? Array.from({ length: t.nRings }, () => 1);
  const polarizer = availablePolarizer(defaults);
  const quad = spec.quadrature ?? defaults.pose_eval.quadrature;

  return (
    <div className="flex flex-col gap-2">
      <Field label="Sectors N">
        <ChoiceGroup
          columns={choices(search.n_sectors, t.nSectors).length > 5 ? 6 : 5}
          ariaLabel="Sector count"
          value={String(t.nSectors)}
          onValueChange={(v) => setCounts({ nSectors: Number(v) })}
          options={choices(search.n_sectors, t.nSectors).map((n) => ({ value: String(n), label: String(n) }))}
        />
      </Field>
      <Field label="Rings M">
        <ChoiceGroup
          columns={4}
          ariaLabel="Ring count"
          value={String(t.nRings)}
          onValueChange={(v) => setCounts({ nRings: Number(v) })}
          options={choices(search.n_rings, t.nRings).map((n) => ({ value: String(n), label: String(n) }))}
        />
      </Field>
      <SliderField
        label="Outer radius"
        value={t.outerRadiusM}
        min={outerMin}
        max={outerMax}
        step={0.005}
        format={mmFmt}
        onChange={(v) => setRadii(Math.min(t.innerRadiusM, v - 0.04), v)}
      />
      <SliderField
        label="Inner radius"
        value={t.innerRadiusM}
        min={sensorRadius}
        max={Math.max(sensorRadius + 0.01, t.outerRadiusM - 0.04)}
        step={0.0025}
        format={mmFmt}
        description="Clears the sensor head (its radius is the lower bound)."
        onChange={(v) => setRadii(v, t.outerRadiusM)}
      />
      <SliderField
        label="Sector rotation"
        value={t.rotateDeg}
        min={0}
        max={360 / t.nSectors}
        step={0.5}
        format={(v) => `${v.toFixed(1)}°`}
        onChange={(v) => patch({ rotateDeg: v })}
      />

      {expert && (
        <>
          {t.nRings > 1 &&
            splits.map((r, k) => (
              <SliderField
                key={`split-${k}`}
                label={`Ring boundary ${k + 1}`}
                value={r}
                min={(k === 0 ? t.innerRadiusM : splits[k - 1]!) + 0.005}
                max={(k === splits.length - 1 ? t.outerRadiusM : splits[k + 1]!) - 0.005}
                step={0.0025}
                format={mmFmt}
                onChange={(v) => patch({ ringSplitsM: splits.map((x, i) => (i === k ? v : x)) })}
              />
            ))}
          {trim.map((v, k) => (
            <SliderField
              key={`trim-${k}`}
              label={`Ring ${k + 1} drive trim`}
              value={v}
              min={0.05}
              max={1}
              step={0.01}
              format={(x) => x.toFixed(2)}
              onChange={(x) => patch({ ringTrim: trim.map((y, i) => (i === k ? x : y)) })}
            />
          ))}
          <SliderField
            label="Rim height"
            value={t.rimHeightM}
            min={0}
            max={0.12}
            step={0.005}
            format={mmFmt}
            description="0 removes the rim."
            onChange={(v) => patch({ rimHeightM: v })}
          />
          <SliderField
            label="Rim tilt"
            value={t.rimTiltDeg}
            min={0}
            max={80}
            step={1}
            format={(v) => `${v.toFixed(0)}°`}
            disabled={t.rimHeightM <= 0}
            onChange={(v) => patch({ rimTiltDeg: v })}
          />
          <Switch
            checked={spec.crossPolarizer}
            onCheckedChange={(on) => setDesign({ ...spec, crossPolarizer: on })}
            disabled={!polarizer}
            label="Cross-polariser"
            description={
              polarizer
                ? "Source film on the table, analyser on every camera (the study's x-pol pair)."
                : "No polariser pair in the server defaults."
            }
          />
          <Field label="Quadrature (radial × azimuthal per cell)">
            <div className="flex flex-col gap-1">
              <ChoiceGroup
                columns={4}
                ariaLabel="Radial quadrature nodes"
                value={String(quad.n_radial)}
                onValueChange={(v) => setDesign({ ...spec, quadrature: { ...quad, n_radial: Number(v) } })}
                options={QUAD_RADIAL.map((n) => ({ value: String(n), label: `${n} radial` }))}
              />
              <ChoiceGroup
                columns={3}
                ariaLabel="Azimuthal quadrature nodes"
                value={String(quad.n_azimuth)}
                onValueChange={(v) => setDesign({ ...spec, quadrature: { ...quad, n_azimuth: Number(v) } })}
                options={QUAD_AZIMUTH.map((n) => ({ value: String(n), label: `${n} az.` }))}
              />
            </div>
          </Field>
        </>
      )}
    </div>
  );
}
