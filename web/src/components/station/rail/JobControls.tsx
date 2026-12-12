import { Button, Progress } from "@vitavision/ui";
import { Play, Square } from "lucide-react";
import type { JobStatus } from "../../../types/api";
import { isJobActive } from "../model/jobs";

interface JobControlsProps {
  name: string;
  status: JobStatus | null;
  error: string | null;
  disabled?: boolean;
  disabledReason?: string;
  onStart: () => void;
  onCancel: () => void;
  onOpenResults?: (() => void) | undefined;
  hasResult: boolean;
}

const STATE_TEXT: Record<JobStatus["state"], string> = {
  running: "Running",
  cancelling: "Cancelling",
  completed: "Finished",
  cancelled: "Cancelled — partial results kept",
  failed: "Failed",
};

/** Run / cancel a background job, with its progress and outcome in one place. */
export function JobControls({
  name,
  status,
  error,
  disabled,
  disabledReason,
  onStart,
  onCancel,
  onOpenResults,
  hasResult,
}: JobControlsProps) {
  const active = !!status && isJobActive(status);
  const total = status?.progress.total ?? 0;
  return (
    <div className="flex flex-col gap-1.5">
      <div className="flex items-center gap-1.5">
        {active ? (
          <Button size="sm" variant="secondary" onClick={onCancel} disabled={status?.state === "cancelling"}>
            <Square className="size-3" />
            Cancel
          </Button>
        ) : (
          <Button size="sm" variant="primary" onClick={onStart} disabled={disabled}>
            <Play className="size-3" />
            Run {name}
          </Button>
        )}
        {hasResult && onOpenResults && !active && (
          <Button size="sm" variant="ghost" onClick={onOpenResults}>
            Show results
          </Button>
        )}
      </div>
      {disabled && disabledReason && <p className="text-[11px] text-fg-muted">{disabledReason}</p>}
      {status && (
        <div className="flex flex-col gap-1">
          {active && (
            <Progress
              value={total > 0 ? status.progress.completed : null}
              max={total > 0 ? total : 100}
              aria-label={`${name} progress`}
            />
          )}
          <p className="truncate font-mono text-[10px] text-fg-muted" title={status.progress.label}>
            {STATE_TEXT[status.state]}
            {total > 0 && ` · ${status.progress.completed}/${total} jobs`}
            {active && status.progress.label && ` · ${status.progress.label}`}
          </p>
        </div>
      )}
      {error && <p className="text-[11px] text-defect">{error}</p>}
    </div>
  );
}
