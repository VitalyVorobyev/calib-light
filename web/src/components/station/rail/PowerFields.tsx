import { Button, Switch } from "@vitavision/ui";
import { RotateCcw } from "lucide-react";
import { useStationExplorerStore } from "../../../store/useStationExplorerStore";
import { SliderField } from "../common/SliderField";
import { defaultCellLoadWm2, wCm2, wM2 } from "../model/power";

/** Slider range (W/cm²): natural convection sits near 0.03–0.05, forced air near 0.1–0.2. */
const MIN = 0.01;
const MAX = 0.5;

/**
 * The rated cell load of the power model: the continuous electrical load a table cell may draw
 * per emitting area. Where it binds, the pose runs at the cap and the darkest cameras stay below
 * the well fill. Sent with every pose evaluation, study and search.
 */
export function PowerFields() {
  const defaults = useStationExplorerStore((s) => s.defaults)!;
  const o = useStationExplorerStore((s) => s.powerOverride);
  const setOverride = useStationExplorerStore((s) => s.setPowerOverride);
  const fallback = defaultCellLoadWm2(defaults);
  const value = o ? o.cellLoadWm2 : fallback;
  const note = defaults.spec.power.rated_cell_load_w_m2?.note;
  const defaultText = fallback === null ? "uncapped" : `${wCm2(fallback).toFixed(2)} W/cm²`;

  return (
    <div className="flex flex-col gap-2">
      <Switch
        checked={value !== null}
        onCheckedChange={(on) => setOverride({ cellLoadWm2: on ? (fallback ?? wM2(0.1)) : null })}
        label="Cap the cell load"
        description="Off: cells may draw whatever the well fill needs."
      />
      {value !== null && (
        <SliderField
          label="Rated cell load, W/cm²"
          value={wCm2(value)}
          min={MIN}
          max={MAX}
          step={0.01}
          format={(v) => v.toFixed(2)}
          annotation={<span title="Provenance of the value: an assumption, not a measurement">assumed</span>}
          description={`Continuous electrical load per emitting area of a cell. Server default ${defaultText}${
            note ? ` (${note})` : ""
          }.`}
          // Back on the server's value: drop the override, so requests carry its provenance note.
          onChange={(v) =>
            setOverride(fallback !== null && Math.abs(wM2(v) - fallback) < 1e-6 ? null : { cellLoadWm2: wM2(v) })
          }
        />
      )}
      {o && (
        <div>
          <Button size="sm" variant="ghost" onClick={() => setOverride(null)}>
            <RotateCcw className="size-3" />
            Server default ({defaultText})
          </Button>
        </div>
      )}
    </div>
  );
}
