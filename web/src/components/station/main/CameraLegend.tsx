import { Tooltip } from "@vitavision/ui";
import { useStationExplorerStore } from "../../../store/useStationExplorerStore";
import { CameraSwatch } from "../common/CameraSwatch";
import { SeverityIcon } from "../common/SeverityBadge";
import { cameraShort, proxyWords } from "../model/format";

/**
 * The camera list shared by every view: hue, dash, short id and verdict per camera. A click
 * isolates the camera everywhere (top view, 3D rays, maps, table); `[` / `]` cycle.
 */
export function CameraLegend() {
  const cameras = useStationExplorerStore((s) => s.evals.current.response?.kpi.cameras);
  const selected = useStationExplorerStore((s) => s.selectedCameraId);
  const select = useStationExplorerStore((s) => s.selectCamera);
  if (!cameras?.length) return null;

  const chip = "inline-flex items-center gap-1.5 rounded-control border px-1.5 py-0.5 text-[11px] transition-colors focus-visible:outline-2 focus-visible:outline-signal";
  const on = "border-fg bg-raised font-medium text-fg";
  const off = "border-transparent text-fg-muted hover:text-fg";

  return (
    <div role="toolbar" aria-label="Cameras" className="flex flex-wrap items-center gap-1">
      <Tooltip content="Show every camera. Keys [ and ] cycle through the cameras.">
        <button
          type="button"
          aria-pressed={selected === null}
          onClick={() => select(null)}
          className={`${chip} ${selected === null ? on : off}`}
        >
          All
        </button>
      </Tooltip>
      {cameras.map((c, i) => (
        <Tooltip
          key={c.camera_id}
          content={`${c.camera_id}: ${c.severity}, limited by ${proxyWords(c.limiting)}. Click to isolate; [ and ] cycle.`}
        >
          <button
            type="button"
            aria-pressed={selected === c.camera_id}
            onClick={() => select(selected === c.camera_id ? null : c.camera_id)}
            className={`${chip} ${selected === c.camera_id ? on : off}`}
          >
            <CameraSwatch index={i} />
            <span className="font-mono">{cameraShort(c.camera_id)}</span>
            <SeverityIcon severity={c.severity} className="size-3" />
          </button>
        </Tooltip>
      ))}
    </div>
  );
}
