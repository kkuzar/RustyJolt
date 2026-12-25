// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Jobs with dependency counts, and barriers that help to execute them.
//!
//! One lock per barrier guards the states of its jobs. The owner of the barrier searches for a job and, when there is
//! none, stores its thread in `State::sleeper` in one critical section. Every change that it waits for is made under
//! the same lock: before the search, which then sees it, or after, and then the thread that makes it unparks the
//! sleeper. Locks of `std` can consume an `unpark`, but the owner takes no lock between the search and `park`, and it
//! searches again after every wake-up. The worker threads of the pool sleep in the same way.
//! User code (jobs, drops of closures, `JobSystem::queue_jobs`) never runs under the lock.

#[cfg(not(loom))]
use crate::sync::SPINS;
use crate::sync::{AtomicBool, Mutex, Ordering, RwLock, RwLockWriteGuard, thread, thread::Thread};
use std::any::Any;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::slice;
#[cfg(not(loom))]
use std::sync::TryLockError;
// `Arc` only counts references. The one of loom cannot hold a `dyn JobSystem`.
use std::sync::{Arc, PoisonError};

/// How often a thread without work looks again before it sleeps. Most phases of a step end within some microseconds,
/// and to sleep and wake up takes longer. For loom one more look is enough: each further one starts in the same state.
pub(crate) const NUM_TRIES: u32 = if cfg!(loom) { 1 } else { 3 };

/// The time between two tries: about a microsecond.
pub(crate) fn pause() {
    (0..64).for_each(|_| std::hint::spin_loop());
}

/// Runs jobs. Implement this to run them on the threads of another job system.
pub trait JobSystem: Send + Sync {
    /// The number of jobs that can run at the same time, the thread that waits on the barrier included.
    fn max_concurrency(&self) -> usize;

    /// Takes jobs that are ready: call [`JobHandle::execute`] on a clone of each, on any thread, now or later.
    /// It is also correct to do nothing, then the thread that waits on the barrier executes them.
    fn queue_jobs(&self, jobs: &[JobHandle]);
}

/// Runs every job on the calling thread, as soon as it is ready.
#[derive(Clone, Copy, Debug, Default)]
pub struct JobSystemSingleThreaded;

impl JobSystem for JobSystemSingleThreaded {
    fn max_concurrency(&self) -> usize {
        1
    }

    fn queue_jobs(&self, jobs: &[JobHandle]) {
        jobs.iter().for_each(JobHandle::execute);
    }
}

/// The first panic of a job. The jobs of the barrier that had not started were dropped and did not run.
pub struct JobPanic {
    /// Name of the job.
    pub job: &'static str,
    /// For [`std::panic::resume_unwind`].
    pub payload: Box<dyn Any + Send>,
}

impl std::fmt::Debug for JobPanic {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "job `{}` panicked", self.job)
    }
}

impl std::fmt::Display for JobPanic {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        std::fmt::Debug::fmt(self, f)
    }
}

impl std::error::Error for JobPanic {}

/// An `RwLock` wants values that are `Sync`, which closures and panics often are not. This `Mutex` makes them so.
/// It is never locked, so it costs nothing.
type NeverLocked<T> = Mutex<T>;

type Function = Box<dyn FnOnce(&JobScope) + Send>;

enum Job {
    Waiting { name: &'static str, num_dependencies: u32, function: NeverLocked<Function> },
    Executing,
    Done,
}

impl Job {
    fn is_ready(&self) -> bool {
        matches!(self, Job::Waiting { num_dependencies: 0, .. })
    }
}

#[derive(Default)]
struct State {
    jobs: Vec<Job>,
    /// No job before this index is `Waiting`.
    first_waiting: usize,
    /// Number of jobs that wait or execute.
    num_open: usize,
    /// The owner of the barrier when it sleeps or is about to. Who takes this must unpark it.
    sleeper: Option<Thread>,
    /// Then no job is `Waiting`.
    cancelled: bool,
    panic: NeverLocked<Option<JobPanic>>,
}

impl State {
    /// Index of the first job that is ready.
    fn find_ready(&mut self) -> Option<usize> {
        let is_waiting = |j: &Job| matches!(j, Job::Waiting { .. });
        self.first_waiting += self.jobs[self.first_waiting..].iter().take_while(|j| !is_waiting(j)).count();
        Some(self.first_waiting + self.jobs[self.first_waiting..].iter().position(Job::is_ready)?)
    }

    /// Changes the number of dependencies. Returns true when none is left, and `None` when the change is wrong.
    fn update(&mut self, index: usize, change: impl Fn(u32) -> Option<u32>) -> Option<bool> {
        if self.cancelled {
            return Some(false);
        }
        let Job::Waiting { num_dependencies, .. } = &mut self.jobs[index] else { return None };
        *num_dependencies = change(*num_dependencies)?;
        Some(*num_dependencies == 0)
    }
}

struct Shared {
    system: Arc<dyn JobSystem>,
    state: RwLock<State>,
    /// Copy of `State::cancelled` for long jobs, which read it often.
    cancelled: AtomicBool,
}

/// Locks for write. `RwLock` and not `Mutex`, because on macOS a contended `Mutex` is about 1.5 times slower.
/// Every critical section leaves the data consistent when it panics, so poison has no meaning.
pub(crate) fn lock<T>(lock: &RwLock<T>) -> RwLockWriteGuard<'_, T> {
    // These locks are held for less than a microsecond, and to sleep and wake up takes much longer
    #[cfg(not(loom))]
    for _ in 0..SPINS {
        match lock.try_write() {
            Ok(guard) => return guard,
            Err(TryLockError::Poisoned(error)) => return error.into_inner(),
            Err(TryLockError::WouldBlock) => std::hint::spin_loop(),
        }
    }
    lock.write().unwrap_or_else(PoisonError::into_inner)
}

/// Drops a value of the user. If that panics, the panic value is leaked, because its drop can panic too.
fn drop_guarded<T>(value: T) {
    if let Err(payload) = catch_unwind(AssertUnwindSafe(|| drop(value))) {
        std::mem::forget(payload);
    }
}

/// Creates jobs in a [`Barrier`]. Every job gets it as argument, so a job can add jobs.
/// It cannot be cloned: only the owner of the barrier and running jobs can add jobs.
pub struct JobScope(Arc<Shared>);

impl JobScope {
    /// Creates a job that starts when `num_dependencies` dependencies were removed.
    /// For many jobs that are ready at once, `create_jobs` is much faster: it locks the queue and wakes threads once.
    pub fn create_job(
        &self,
        name: &'static str,
        num_dependencies: u32,
        function: impl FnOnce(&JobScope) + Send + 'static,
    ) -> JobHandle {
        let (job, sleeping) = self.add_job(name, num_dependencies, Box::new(function));
        if num_dependencies == 0 {
            self.queue(slice::from_ref(&job), sleeping);
        }
        job
    }

    /// Creates similar jobs and queues them together.
    pub fn create_jobs(
        &self,
        name: &'static str,
        num_jobs: usize,
        num_dependencies: u32,
        function: impl FnOnce(&JobScope) + Clone + Send + 'static,
    ) -> Vec<JobHandle> {
        let mut any_sleeping = false;
        let add_job = |_| {
            let (job, sleeping) = self.add_job(name, num_dependencies, Box::new(function.clone()));
            any_sleeping |= sleeping;
            job
        };
        let jobs: Vec<JobHandle> = (0..num_jobs).map(add_job).collect();
        if num_dependencies == 0 {
            self.queue(&jobs, any_sleeping);
        }
        jobs
    }

    /// True after a panic, or when the barrier was dropped without `wait`. A job that waits for the work of another job must stop then.
    pub fn is_cancelled(&self) -> bool {
        self.0.cancelled.load(Ordering::Relaxed)
    }

    /// Also returns whether the owner of the barrier sleeps.
    fn add_job(&self, name: &'static str, num_dependencies: u32, function: Function) -> (JobHandle, bool) {
        let mut state = lock(&self.0.state);
        let job = JobHandle { scope: JobScope(self.0.clone()), index: state.jobs.len(), name };
        let sleeping = state.sleeper.is_some();
        if state.cancelled {
            state.jobs.push(Job::Done);
            drop(state);
            drop(function);
        } else {
            state.jobs.push(Job::Waiting { name, num_dependencies, function: Mutex::new(function) });
            state.num_open += 1;
        }
        (job, sleeping)
    }

    /// `sleeping` is from the critical section that made the jobs ready. An owner that did not sleep then finds them.
    fn queue(&self, jobs: &[JobHandle], sleeping: bool) {
        // First, because `queue_jobs` can panic.
        if sleeping {
            let sleeper = lock(&self.0.state).sleeper.take();
            sleeper.iter().for_each(Thread::unpark);
        }
        self.0.system.queue_jobs(jobs);
    }

    /// Executes a job that is ready.
    fn execute<'a>(&'a self, index: usize, mut state: RwLockWriteGuard<'a, State>) -> RwLockWriteGuard<'a, State> {
        let job = std::mem::replace(&mut state.jobs[index], Job::Executing);
        drop(state);
        if let Job::Waiting { name, function, .. } = job
            && let Ok(function) = function.into_inner()
            && let Err(payload) = catch_unwind(AssertUnwindSafe(|| {
                crate::profile!(name);
                function(self)
            }))
        {
            self.cancel(Some(JobPanic { job: name, payload }));
        }
        let mut state = lock(&self.0.state);
        state.jobs[index] = Job::Done;
        state.num_open -= 1;
        if state.num_open == 0 {
            state.sleeper.take().iter().for_each(Thread::unpark);
        }
        state
    }

    /// Drops all jobs that did not start. The caller is the owner of the barrier or a job that is still open, so
    /// `wait` cannot return before the closures are gone.
    fn cancel(&self, panic: Option<JobPanic>) {
        let mut state = lock(&self.0.state);
        state.cancelled = true;
        self.0.cancelled.store(true, Ordering::Relaxed);
        let unused = match state.panic.get_mut() {
            Ok(first) if first.is_none() => std::mem::replace(first, panic),
            _ => panic,
        };
        let waiting = state.jobs.iter_mut().filter(|j| matches!(j, Job::Waiting { .. }));
        let dropped: Vec<Job> = waiting.map(|j| std::mem::replace(j, Job::Done)).collect();
        state.num_open -= dropped.len();
        drop(state);
        dropped.into_iter().for_each(drop_guarded);
        drop_guarded(unused);
    }

    /// Executes jobs until all are done. Returns the first panic.
    fn wait(&self) -> Option<JobPanic> {
        let mut state = lock(&self.0.state);
        let mut tries = 0;
        while state.num_open > 0 {
            if let Some(index) = state.find_ready() {
                state = self.execute(index, state);
                tries = 0;
            } else if tries != NUM_TRIES {
                tries += 1;
                drop(state);
                pause();
                state = lock(&self.0.state);
            } else {
                tries = 0;
                state.sleeper = Some(thread::current());
                drop(state);
                thread::park();
                state = lock(&self.0.state);
            }
        }
        state.panic.get_mut().ok()?.take()
    }
}

/// Reference to a job. It does not keep the closure of the job alive.
pub struct JobHandle {
    scope: JobScope,
    index: usize,
    name: &'static str,
}

impl Clone for JobHandle {
    fn clone(&self) -> Self {
        Self { scope: JobScope(self.scope.0.clone()), index: self.index, name: self.name }
    }
}

impl JobHandle {
    /// The name that the job was created with, for example for a profiler.
    pub fn name(&self) -> &'static str {
        self.name
    }

    /// True when the job ran, or was dropped because of a panic.
    pub fn is_done(&self) -> bool {
        matches!(lock(&self.scope.0.state).jobs[self.index], Job::Done)
    }

    /// Adds dependencies. The job must still have one.
    pub fn add_dependency(&self, count: u32) {
        let change = |n: u32| if n == 0 { None } else { n.checked_add(count) };
        let updated = lock(&self.scope.0.state).update(self.index, change);
        assert!(updated.is_some(), "wrong number of dependencies of job `{}`", self.name);
    }

    /// Removes one dependency. The job starts when none is left.
    pub fn remove_dependency(&self) {
        Self::remove_dependencies(slice::from_ref(self));
    }

    /// Removes one dependency of each job and queues the ready ones together. All must belong to one barrier.
    pub fn remove_dependencies(jobs: &[JobHandle]) {
        let Some(JobHandle { scope, .. }) = jobs.first() else { return };
        assert!(jobs.iter().all(|j| Arc::ptr_eq(&j.scope.0, &scope.0)), "jobs of different barriers");
        let mut state = lock(&scope.0.state);
        let mut wrong = None;
        let mut remove = |j: &&JobHandle| {
            state.update(j.index, |n| n.checked_sub(1)).unwrap_or_else(|| {
                wrong = Some(j.name);
                false
            })
        };
        let num_ready = jobs.iter().filter(&mut remove).count();
        let sleeping = state.sleeper.is_some();
        if num_ready == jobs.len() {
            drop(state);
            scope.queue(jobs, sleeping);
        } else if num_ready > 0 {
            let ready: Vec<JobHandle> = jobs.iter().filter(|j| state.jobs[j.index].is_ready()).cloned().collect();
            drop(state);
            scope.queue(&ready, sleeping);
        }
        // Not earlier: the ready jobs must be queued, or `wait` never returns.
        if let Some(name) = wrong {
            panic!("job `{name}` has no dependency to remove");
        }
    }

    /// Executes the job if it is ready and nobody else took it. Only a [`JobSystem`] calls this. It never panics.
    pub fn execute(&self) {
        let state = lock(&self.scope.0.state);
        if state.jobs[self.index].is_ready() {
            drop(self.scope.execute(self.index, state));
        }
    }
}

/// Owns jobs and waits for them. Create the jobs with the functions of [`JobScope`].
///
/// A job drops its closure before the barrier knows that it is done. So a world in an `Arc` that the closures share
/// has one owner again after `wait`, also when a job panicked.
/// A barrier that is dropped without `wait` drops the jobs that did not start and waits for the others.
pub struct Barrier(JobScope);

impl Barrier {
    /// Makes an empty barrier. (C++: `JobSystem::CreateBarrier`)
    pub fn new(system: &Arc<dyn JobSystem>) -> Self {
        Self(JobScope(Arc::new(Shared {
            system: system.clone(),
            state: RwLock::default(),
            cancelled: AtomicBool::new(false),
        })))
    }

    /// Executes jobs of this barrier until all are done. (C++: `JobSystem::WaitForJobs`)
    pub fn wait(self) -> Result<(), JobPanic> {
        crate::profile!("JobSystemWithBarrier::WaitForJobs");
        self.0.wait().map_or(Ok(()), Err)
    }
}

impl std::ops::Deref for Barrier {
    type Target = JobScope;

    fn deref(&self) -> &JobScope {
        &self.0
    }
}

impl Drop for Barrier {
    fn drop(&mut self) {
        self.0.cancel(None);
        drop_guarded(self.0.wait());
    }
}
