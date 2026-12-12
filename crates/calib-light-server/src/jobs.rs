//! Bounded store of long-running background jobs (start → poll → cancel).
//!
//! A job runs on the blocking thread pool; its entry records the state, a progress snapshot the
//! job updates while it runs, and the result or error when it finishes. The store keeps at most
//! `capacity` jobs: starting a job evicts the oldest finished ones, and is refused while
//! `capacity` jobs are still running. The store's mutex is held only to read or update entries.

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};

use axum::http::StatusCode;
use serde::Serialize;

use crate::ApiError;

/// Lifecycle state of a job.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum JobState {
    Running,
    /// Cancellation requested; the job stops at its next check.
    Cancelling,
    Completed,
    /// Stopped early on request; a partial result may be available.
    Cancelled,
    Failed,
}

impl JobState {
    /// Whether the job has stopped (its result, if any, is final).
    pub fn is_finished(self) -> bool {
        matches!(
            self,
            JobState::Completed | JobState::Cancelled | JobState::Failed
        )
    }
}

/// Progress snapshot of a running job (`total = 0` when the job reports no progress).
#[derive(Debug, Clone, Default, PartialEq, Serialize)]
pub struct JobProgress {
    pub completed: usize,
    pub total: usize,
    pub label: String,
}

/// Status of one job as returned by the status endpoints.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct JobStatus {
    pub job_id: String,
    pub state: JobState,
    pub progress: JobProgress,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub error: Option<String>,
}

/// Handles a running job uses to observe cancellation and report progress.
#[derive(Clone)]
pub struct JobContext {
    cancel: Arc<AtomicBool>,
    progress: Arc<Mutex<JobProgress>>,
}

impl JobContext {
    /// Cancellation flag to pass to the core routines.
    pub fn cancel_flag(&self) -> &AtomicBool {
        &self.cancel
    }

    /// Replace the progress snapshot.
    pub fn report(&self, progress: JobProgress) {
        *lock(&self.progress) = progress;
    }
}

/// Final output of a job: its result and whether it stopped early on request.
pub struct JobOutcome<R> {
    pub result: R,
    pub cancelled: bool,
}

struct JobEntry<R> {
    seq: u64,
    state: JobState,
    context: JobContext,
    result: Option<Arc<R>>,
    error: Option<String>,
}

impl<R> JobEntry<R> {
    fn status(&self, job_id: &str) -> JobStatus {
        JobStatus {
            job_id: job_id.to_string(),
            state: self.state,
            progress: lock(&self.context.progress).clone(),
            error: self.error.clone(),
        }
    }
}

/// Bounded job store; cheap to clone (shared state).
pub struct JobStore<R> {
    prefix: &'static str,
    capacity: usize,
    next_seq: Arc<AtomicU64>,
    jobs: Arc<Mutex<HashMap<String, JobEntry<R>>>>,
}

impl<R> Clone for JobStore<R> {
    fn clone(&self) -> Self {
        Self {
            prefix: self.prefix,
            capacity: self.capacity,
            next_seq: Arc::clone(&self.next_seq),
            jobs: Arc::clone(&self.jobs),
        }
    }
}

/// Lock `m`, recovering the data of a poisoned mutex (a panicking job must not wedge the store).
pub(crate) fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(PoisonError::into_inner)
}

impl<R: Send + Sync + 'static> JobStore<R> {
    /// Empty store of at most `capacity` jobs with ids `"{prefix}_{n}"`.
    pub fn new(prefix: &'static str, capacity: usize) -> Self {
        Self {
            prefix,
            capacity: capacity.max(1),
            next_seq: Arc::new(AtomicU64::new(0)),
            jobs: Arc::new(Mutex::new(HashMap::new())),
        }
    }

    /// Start `run` on the blocking pool and return the new job's status.
    ///
    /// # Errors
    /// `503 Service Unavailable` when `capacity` jobs are still running.
    pub fn start<F>(&self, run: F) -> Result<JobStatus, ApiError>
    where
        F: FnOnce(&JobContext) -> Result<JobOutcome<R>, String> + Send + 'static,
    {
        let seq = self.next_seq.fetch_add(1, Ordering::Relaxed) + 1;
        let job_id = format!("{}_{seq}", self.prefix);
        let context = JobContext {
            cancel: Arc::new(AtomicBool::new(false)),
            progress: Arc::new(Mutex::new(JobProgress::default())),
        };
        let status = {
            let mut jobs = lock(&self.jobs);
            self.evict_finished(&mut jobs)?;
            let entry = JobEntry {
                seq,
                state: JobState::Running,
                context: context.clone(),
                result: None,
                error: None,
            };
            let status = entry.status(&job_id);
            jobs.insert(job_id.clone(), entry);
            status
        };
        let jobs = Arc::clone(&self.jobs);
        tokio::spawn(async move {
            let outcome = tokio::task::spawn_blocking(move || run(&context)).await;
            let mut jobs = lock(&jobs);
            let Some(entry) = jobs.get_mut(&job_id) else {
                return;
            };
            match outcome {
                Ok(Ok(JobOutcome { result, cancelled })) => {
                    entry.state = if cancelled {
                        JobState::Cancelled
                    } else {
                        JobState::Completed
                    };
                    entry.result = Some(Arc::new(result));
                }
                Ok(Err(message)) => {
                    entry.state = JobState::Failed;
                    entry.error = Some(message);
                }
                Err(join) => {
                    entry.state = JobState::Failed;
                    entry.error = Some(format!("job aborted: {join}"));
                }
            }
        });
        Ok(status)
    }

    /// Remove the oldest finished jobs until one more fits.
    fn evict_finished(&self, jobs: &mut HashMap<String, JobEntry<R>>) -> Result<(), ApiError> {
        while jobs.len() >= self.capacity {
            let oldest = jobs
                .iter()
                .filter(|(_, e)| e.state.is_finished())
                .min_by_key(|(_, e)| e.seq)
                .map(|(id, _)| id.clone());
            match oldest {
                Some(id) => {
                    jobs.remove(&id);
                }
                None => {
                    return Err(ApiError::with_status(
                        StatusCode::SERVICE_UNAVAILABLE,
                        format!("{} jobs are already running", jobs.len()),
                    ));
                }
            }
        }
        Ok(())
    }

    /// Status and (when finished) result of job `job_id`.
    ///
    /// # Errors
    /// `404 Not Found` for an unknown (or evicted) job.
    pub fn get(&self, job_id: &str) -> Result<(JobStatus, Option<Arc<R>>), ApiError> {
        let jobs = lock(&self.jobs);
        let entry = jobs.get(job_id).ok_or_else(|| unknown(job_id))?;
        Ok((entry.status(job_id), entry.result.clone()))
    }

    /// Result of the finished job `job_id`.
    ///
    /// # Errors
    /// `404` for an unknown job, `409 Conflict` while it runs or when it failed.
    pub fn result(&self, job_id: &str) -> Result<Arc<R>, ApiError> {
        let (status, result) = self.get(job_id)?;
        result.ok_or_else(|| {
            ApiError::with_status(
                StatusCode::CONFLICT,
                format!("job '{job_id}' has no result (state {:?})", status.state),
            )
        })
    }

    /// Request cancellation of job `job_id` (a no-op for finished jobs).
    ///
    /// # Errors
    /// `404 Not Found` for an unknown job.
    pub fn cancel(&self, job_id: &str) -> Result<JobStatus, ApiError> {
        let mut jobs = lock(&self.jobs);
        let entry = jobs.get_mut(job_id).ok_or_else(|| unknown(job_id))?;
        if entry.state == JobState::Running {
            entry.context.cancel.store(true, Ordering::Relaxed);
            entry.state = JobState::Cancelling;
        }
        Ok(entry.status(job_id))
    }
}

fn unknown(job_id: &str) -> ApiError {
    ApiError::with_status(StatusCode::NOT_FOUND, format!("unknown job '{job_id}'"))
}

#[cfg(test)]
mod tests {
    use super::*;

    async fn wait_finished<R: Send + Sync + 'static>(store: &JobStore<R>, id: &str) -> JobStatus {
        for _ in 0..500 {
            let (status, _) = store.get(id).expect("known job");
            if status.state.is_finished() {
                return status;
            }
            tokio::time::sleep(std::time::Duration::from_millis(10)).await;
        }
        panic!("job {id} did not finish");
    }

    #[tokio::test]
    async fn jobs_complete_cancel_and_evict_oldest_finished() {
        let store: JobStore<usize> = JobStore::new("t", 2);
        let a = store
            .start(|ctx| {
                ctx.report(JobProgress {
                    completed: 1,
                    total: 1,
                    label: "done".into(),
                });
                Ok(JobOutcome {
                    result: 7,
                    cancelled: false,
                })
            })
            .expect("started");
        let status = wait_finished(&store, &a.job_id).await;
        assert_eq!(status.state, JobState::Completed);
        assert_eq!(status.progress.label, "done");
        assert_eq!(*store.result(&a.job_id).expect("result"), 7);

        let b = store
            .start(|ctx| {
                while !ctx.cancel_flag().load(Ordering::Relaxed) {
                    std::thread::sleep(std::time::Duration::from_millis(2));
                }
                Ok(JobOutcome {
                    result: 0,
                    cancelled: true,
                })
            })
            .expect("started");
        assert_eq!(
            store.cancel(&b.job_id).expect("known").state,
            JobState::Cancelling
        );
        assert_eq!(
            wait_finished(&store, &b.job_id).await.state,
            JobState::Cancelled
        );

        let c = store
            .start(|_| Err("boom".into()))
            .expect("evicts the oldest finished job");
        assert!(store.get(&a.job_id).is_err(), "oldest finished job evicted");
        let failed = wait_finished(&store, &c.job_id).await;
        assert_eq!(
            (failed.state, failed.error.as_deref()),
            (JobState::Failed, Some("boom"))
        );
        assert_eq!(
            store.result(&c.job_id).expect_err("no result").status,
            StatusCode::CONFLICT
        );
    }
}
