import { Button, Callout, Empty, SkeletonRows } from "@vitavision/ui";
import { RotateCw } from "lucide-react";
import { useStationExplorerStore } from "../../../store/useStationExplorerStore";

const START_COMMAND = "cargo run --release -p calib-light-server";

/** The server cannot be reached: say so, give the command that fixes it, and offer a retry. */
export function ServerDown({ compact = false }: { compact?: boolean }) {
  const loadError = useStationExplorerStore((s) => s.loadError);
  const retry = () => {
    useStationExplorerStore.setState({ status: "idle" });
    void useStationExplorerStore.getState().init();
  };
  return (
    <Callout
      tone="error"
      title="The CalibLight server is not responding"
      actions={
        <Button size="sm" variant="secondary" onClick={retry}>
          <RotateCw className="size-3.5" />
          Retry
        </Button>
      }
    >
      <p className="text-xs">
        Start it from the repository root, then retry:
      </p>
      <code className="mt-1 block rounded-control border border-line bg-ground px-2 py-1 font-mono text-[11px] select-all">
        {START_COMMAND}
      </code>
      {!compact && loadError && <p className="mt-1 font-mono text-[10px] text-fg-subtle">{loadError}</p>}
    </Callout>
  );
}

/**
 * Loading, offline, or ready: the shell every station panel renders inside. The main view
 * carries the one "server down" message; the rail and the panel only point to it.
 */
export function StationGate({
  children,
  rows = 4,
  offline = "note",
}: {
  children: React.ReactNode;
  rows?: number;
  offline?: "note" | "none";
}) {
  const status = useStationExplorerStore((s) => s.status);
  if (status === "offline") {
    return offline === "none" ? null : (
      <p className="p-3 text-xs text-fg-muted">Waiting for the CalibLight server; see the message in the view.</p>
    );
  }
  if (status !== "ready") {
    return (
      <div className="p-3">
        <SkeletonRows rows={rows} />
      </div>
    );
  }
  return <>{children}</>;
}

export function EmptyNote({ children, action }: { children: React.ReactNode; action?: React.ReactNode }) {
  return (
    <Empty action={action} className="py-6 text-xs">
      {children}
    </Empty>
  );
}
