import { Badge } from "@vitavision/ui";
import { CircleCheck, OctagonX, TriangleExclamationPoint } from "lucide-react";
import type { Severity } from "../../../types/api";
import { SEVERITY_LABEL } from "../model/format";

const TONE = { ok: "normal", degraded: "warning", severe: "defect" } as const;
const ICON = { ok: CircleCheck, degraded: TriangleExclamationPoint, severe: OctagonX } as const;

/** A severity verdict: a shape *and* a word in the verdict tone, never colour alone. */
export function SeverityBadge({ severity, className }: { severity: Severity; className?: string }) {
  const Icon = ICON[severity];
  return (
    <Badge tone={TONE[severity]} className={className}>
      <span className="inline-flex items-center gap-1">
        <Icon className="size-3 shrink-0" aria-hidden />
        {SEVERITY_LABEL[severity]}
      </span>
    </Badge>
  );
}

/** The bare icon in the verdict colour, for dense cells that carry the word elsewhere. */
export function SeverityIcon({ severity, className = "size-3.5" }: { severity: Severity; className?: string }) {
  const Icon = ICON[severity];
  const colour = severity === "ok" ? "text-normal" : severity === "degraded" ? "text-warn" : "text-defect";
  return <Icon className={`${className} shrink-0 ${colour}`} aria-label={SEVERITY_LABEL[severity]} />;
}
