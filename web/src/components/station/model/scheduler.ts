/**
 * Latest-wins request scheduling for live slider scrubbing.
 *
 * - Submissions dispatch at once (a warm pose evaluation takes ~10 ms, so the one-in-flight queue
 *   below already coalesces a drag); `debounceMs > 0` re-enables a debounce.
 * - At most one request is in flight. A newer submission with the same *setup key* (only the pose
 *   or the policy moved) is queued behind it rather than aborting it, so a continuous drag still
 *   lands results at the server's pace instead of aborting every request before it completes.
 * - A submission with a different setup key (design, target or sensor changed), or one arriving
 *   after the in-flight request has run longer than `staleAfterMs`, aborts it.
 * - Every request carries a sequence number; a response older than the last applied one is
 *   discarded, so the view never steps backwards.
 */
export interface SchedulerHandlers<Req, Res> {
  run: (req: Req, signal: AbortSignal) => Promise<Res>;
  onStart: () => void;
  onResult: (res: Res, req: Req, elapsedMs: number) => void;
  onError: (message: string) => void;
  /** Nothing in flight or queued any more. */
  onIdle: () => void;
}

interface Job<Req> {
  seq: number;
  req: Req;
  setupKey: string;
}

export class LatestWinsScheduler<Req, Res> {
  private seq = 0;
  private applied = 0;
  private timer: ReturnType<typeof setTimeout> | null = null;
  private inFlight: (Job<Req> & { ctrl: AbortController; started: number }) | null = null;
  private queued: Job<Req> | null = null;

  constructor(
    private readonly handlers: SchedulerHandlers<Req, Res>,
    private readonly debounceMs = 0,
    private readonly staleAfterMs = 400,
  ) {}

  submit(req: Req, setupKey: string): void {
    if (this.timer) clearTimeout(this.timer);
    this.timer = null;
    if (this.debounceMs <= 0) {
      this.dispatch({ seq: ++this.seq, req, setupKey });
      return;
    }
    this.timer = setTimeout(() => {
      this.timer = null;
      this.dispatch({ seq: ++this.seq, req, setupKey });
    }, this.debounceMs);
  }

  dispose(): void {
    if (this.timer) clearTimeout(this.timer);
    this.timer = null;
    this.queued = null;
    this.inFlight?.ctrl.abort();
    this.inFlight = null;
  }

  private dispatch(job: Job<Req>): void {
    const cur = this.inFlight;
    if (cur) {
      const sameSetup = cur.setupKey === job.setupKey;
      if (sameSetup && performance.now() - cur.started < this.staleAfterMs) {
        this.queued = job;
        return;
      }
      cur.ctrl.abort();
      this.inFlight = null;
    }
    this.start(job);
  }

  private start(job: Job<Req>): void {
    const ctrl = new AbortController();
    const started = performance.now();
    this.inFlight = { ...job, ctrl, started };
    this.handlers.onStart();
    this.handlers.run(job.req, ctrl.signal).then(
      (res) => {
        if (job.seq > this.applied) {
          this.applied = job.seq;
          this.handlers.onResult(res, job.req, performance.now() - started);
        }
        this.finish(job.seq);
      },
      (err: unknown) => {
        if (ctrl.signal.aborted) return;
        if (job.seq > this.applied) {
          this.handlers.onError(err instanceof Error ? err.message : String(err));
        }
        this.finish(job.seq);
      },
    );
  }

  private finish(seq: number): void {
    if (this.inFlight?.seq !== seq) return;
    this.inFlight = null;
    const next = this.queued;
    this.queued = null;
    if (next) this.start(next);
    else if (!this.timer) this.handlers.onIdle();
  }
}
