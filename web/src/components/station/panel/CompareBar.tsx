import { Button, SegmentedControl, Tooltip } from "@vitavision/ui";
import { Pin, PinOff } from "lucide-react";
import { useStationExplorerStore } from "../../../store/useStationExplorerStore";
import type { StudyDefaultsResponse } from "../../../types/api";
import { designSpecLabel } from "../model/design";
import { policySpecLabel } from "../model/policy";
import type { CompareMode, Pin as PinSpec, PinSlot } from "../model/types";

function pinTitle(defaults: StudyDefaultsResponse | null, pin: PinSpec): string {
  const d = defaults ? designSpecLabel(defaults, pin.design) : null;
  const design = d ? `${d.label}${d.edited ? " (edited)" : ""}` : pin.design.candidateId;
  return `${design} · ${policySpecLabel(pin.policy)}`;
}

/**
 * Pin the current design and policy as A or B, then view the current design, either pin, or A
 * against B. Pins are evaluated at the same pose as the current design.
 */
export function CompareBar() {
  const defaults = useStationExplorerStore((s) => s.defaults);
  const pins = useStationExplorerStore((s) => s.pins);
  const compare = useStationExplorerStore((s) => s.compare);
  const setCompare = useStationExplorerStore((s) => s.setCompare);
  const pin = useStationExplorerStore((s) => s.pin);
  const unpin = useStationExplorerStore((s) => s.unpin);
  const loadPin = useStationExplorerStore((s) => s.loadPin);

  const slot = (k: PinSlot) => {
    const p = pins[k];
    return (
      <div key={k} className="flex min-w-0 items-center gap-1">
        <span className="w-4 shrink-0 text-center font-mono text-[11px] font-semibold text-fg">{k}</span>
        {p ? (
          <>
            <Tooltip content="Load this pin into the Design tab">
              <button
                type="button"
                onClick={() => loadPin(p)}
                className="min-w-0 flex-1 truncate rounded-control px-1 text-left text-[11px] text-fg-muted hover:bg-raised hover:text-fg focus-visible:outline-2 focus-visible:outline-signal"
              >
                {pinTitle(defaults, p)}
              </button>
            </Tooltip>
            <Button size="sm" variant="ghost" onClick={() => pin(k)} title={`Replace ${k} with the current design`}>
              <Pin className="size-3" />
            </Button>
            <Button size="sm" variant="ghost" onClick={() => unpin(k)} title={`Unpin ${k}`}>
              <PinOff className="size-3" />
            </Button>
          </>
        ) : (
          <Button size="sm" variant="secondary" onClick={() => pin(k)} className="flex-1 justify-start">
            <Pin className="size-3" />
            Pin current as {k}
          </Button>
        )}
      </div>
    );
  };

  return (
    <div className="flex flex-col gap-1.5">
      {slot("A")}
      {slot("B")}
      {(pins.A || pins.B) && (
        <SegmentedControl
          size="sm"
          value={compare}
          onValueChange={(v) => setCompare(v as CompareMode)}
          options={[
            { value: "current", label: "Current" },
            ...(pins.A ? [{ value: "A", label: "A" }] : []),
            ...(pins.B ? [{ value: "B", label: "B" }] : []),
            ...(pins.A && pins.B ? [{ value: "AB", label: "A vs B" }] : []),
          ]}
          aria-label="Shown design"
        />
      )}
    </div>
  );
}
