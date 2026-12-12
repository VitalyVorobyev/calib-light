import { DensityProvider, Table } from "@vitavision/ui";
import type { CameraKpi } from "../../../types/api";
import { useStationExplorerStore } from "../../../store/useStationExplorerStore";
import { CameraSwatch } from "../common/CameraSwatch";
import { SeverityIcon } from "../common/SeverityBadge";
import { cameraShort, compact, fmt, isUnbounded, pct, PROXIES, SEVERITY_LABEL, SEVERITY_ORDER } from "../model/format";

/** A proxy cell: the value, bold when it is the camera's limiting criterion. */
function proxyCell(row: CameraKpi, proxy: string, text: string) {
  const limiting = row.limiting === proxy;
  return <span className={limiting ? "font-semibold text-fg underline decoration-dotted underline-offset-2" : undefined}>{text}</span>;
}

/** Per-camera verdicts at the viewed pose; a row click isolates the camera in every view. */
export function CamerasTable() {
  const cameras = useStationExplorerStore((s) => s.evals.current.response?.kpi.cameras);
  const selected = useStationExplorerStore((s) => s.selectedCameraId);
  const select = useStationExplorerStore((s) => s.selectCamera);
  if (!cameras) return null;
  const order = new Map(cameras.map((c, i) => [c.camera_id, i]));

  // Compact density and no pinned first column: the table fits the panel without scrolling.
  return (
    <DensityProvider value="compact">
      <Table<CameraKpi>
        caption="Camera verdicts at this pose"
        // The last header's sort button reaches 4 px past its cell: keep it inside the scroller.
        className="pr-1"
        rows={cameras}
        rowKey={(r) => r.camera_id}
        onRowClick={(r) => select(selected === r.camera_id ? null : r.camera_id)}
        isRowActive={(r) => r.camera_id === selected}
        defaultSort={{ key: "verdict", direction: "descending" }}
        columns={[
          {
            // Camera and verdict in one column; it sorts by verdict, worst first.
            key: "verdict",
            header: <abbr title="Camera and its verdict; sorts worst first">Camera</abbr>,
            cell: (r) => (
              <span
                className="inline-flex items-center gap-1"
                title={`${r.camera_id}: ${SEVERITY_LABEL[r.severity]}; limited by ${PROXIES[r.limiting ?? ""]?.words ?? "—"}`}
              >
                <CameraSwatch index={order.get(r.camera_id) ?? 0} />
                <span className="font-mono">{cameraShort(r.camera_id)}</span>
                <SeverityIcon severity={r.severity} className="size-3" />
                <span className="sr-only">{SEVERITY_LABEL[r.severity]}</span>
              </span>
            ),
            // Severity, then the smaller severe margin.
            compare: (a, b) => SEVERITY_ORDER[a.severity] - SEVERITY_ORDER[b.severity] || b.severe_margin - a.severe_margin,
            firstSort: "descending",
          },
          {
            key: "cnr",
            header: <abbr title="Minimum contrast-to-noise ratio (higher is better)">CNR</abbr>,
            numeric: true,
            cell: (r) => proxyCell(r, "cnr", fmt(r.min_cnr, 0)),
            sortValue: (r) => r.min_cnr,
          },
          {
            key: "glare",
            header: <abbr title="Glare gradient across the target (lower is better)">Grad.</abbr>,
            numeric: true,
            cell: (r) => proxyCell(r, "glare_gradient", fmt(r.glare_gradient, r.glare_gradient < 0.1 ? 3 : 2)),
            sortValue: (r) => r.glare_gradient,
          },
          {
            key: "gdr",
            header: <abbr title="Maximum glare-to-diffuse ratio (lower is better)">GDR</abbr>,
            numeric: true,
            cell: (r) => proxyCell(r, "gdr", isUnbounded(r.max_gdr) ? "∞" : fmt(r.max_gdr, 2)),
            sortValue: (r) => r.max_gdr ?? Infinity,
          },
          {
            key: "mich",
            header: <abbr title="Minimum Michelson contrast (higher is better)">Mich.</abbr>,
            numeric: true,
            cell: (r) => proxyCell(r, "michelson", fmt(r.min_michelson, 2)),
            sortValue: (r) => r.min_michelson,
          },
          {
            key: "u",
            header: <abbr title="Per-camera diffuse uniformity (higher is better)">U</abbr>,
            numeric: true,
            cell: (r) => proxyCell(r, "camera_uniformity", fmt(r.uniformity, 2)),
            sortValue: (r) => r.uniformity,
          },
          {
            key: "vis",
            header: <abbr title="Share of target samples the camera sees">Seen</abbr>,
            numeric: true,
            cell: (r) => pct(r.visible_fraction),
            sortValue: (r) => r.visible_fraction,
          },
          {
            key: "white",
            header: <abbr title="Darkest white diffuse signal (electrons)">e⁻</abbr>,
            numeric: true,
            cell: (r) => compact(r.darkest_white_e),
            sortValue: (r) => r.darkest_white_e,
          },
        ]}
      />
    </DensityProvider>
  );
}
