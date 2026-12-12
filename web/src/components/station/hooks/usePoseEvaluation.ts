import { useEffect, useMemo, useRef } from "react";
import { api } from "../../../api/client";
import { useStationExplorerStore } from "../../../store/useStationExplorerStore";
import type { PoseEvalRequest, PoseEvalResponse } from "../../../types/api";
import { drawingKeyOf, setupKeyOf } from "../model/request";
import { LatestWinsScheduler } from "../model/scheduler";
import type { EvalSlot } from "../model/types";
import { usePoseRequest } from "./useStationDerived";

/**
 * Keeps one evaluation slot (`current`, `A` or `B`) in step with its request: every change of
 * design, policy, target, sensor, volume or pose re-evaluates through `/api/station/pose-eval`
 * with abort and latest-wins ordering (see `LatestWinsScheduler`). The previous result
 * stays on screen while a new one is computed; `pending` drives a thin progress affordance.
 */
export function usePoseEvaluation(slot: EvalSlot, enabled: boolean): void {
  const request = usePoseRequest(slot);
  const patchEval = useStationExplorerStore((s) => s.patchEval);
  const putDrawing = useStationExplorerStore((s) => s.putDrawing);

  const scheduler = useMemo(
    () =>
      new LatestWinsScheduler<PoseEvalRequest, PoseEvalResponse>({
        run: (req, signal) => api.evalStationPose(req, signal),
        onStart: () => patchEval(slot, { pending: true }),
        onResult: (res, req, elapsedMs) => {
          const key = drawingKeyOf(req);
          if (res.drawing) putDrawing(key, res.drawing);
          patchEval(slot, { response: res, drawingKey: key, error: null, latencyMs: elapsedMs });
        },
        onError: (message) => patchEval(slot, { error: message }),
        onIdle: () => patchEval(slot, { pending: false }),
      }),
    [slot, patchEval, putDrawing],
  );
  // Requests are keyed by content: an equal request (a re-render, a no-op edit) is not re-sent.
  const lastKey = useRef<string | null>(null);
  useEffect(
    () => () => {
      scheduler.dispose();
      lastKey.current = null;
    },
    [scheduler],
  );
  useEffect(() => {
    if (!enabled || !request) {
      lastKey.current = null;
      return;
    }
    const key = JSON.stringify(request);
    if (key === lastKey.current) return;
    lastKey.current = key;
    const haveDrawing = drawingKeyOf(request) in useStationExplorerStore.getState().drawings;
    scheduler.submit({ ...request, include_drawing: !haveDrawing }, setupKeyOf(request));
  }, [enabled, request, scheduler]);
}
