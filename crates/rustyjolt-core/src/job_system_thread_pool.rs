// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Worker threads that take jobs from one queue.

use crate::job_system::{JobHandle, JobSystem, NUM_TRIES, lock, pause};
use crate::sync::{RwLock, thread, thread::Thread};
use std::collections::VecDeque;
use std::sync::Arc;

#[derive(Default)]
struct Queue {
    jobs: VecDeque<JobHandle>,
    /// Workers that sleep or are about to. Who takes one from this must unpark it.
    sleepers: Vec<Thread>,
    quit: bool,
}

/// The part that the jobs refer to. It does not own the threads: a worker can drop the last job, and it cannot join
/// itself.
struct Pool {
    queue: RwLock<Queue>,
    num_threads: usize,
}

impl JobSystem for Pool {
    fn max_concurrency(&self) -> usize {
        self.num_threads + 1
    }

    fn queue_jobs(&self, jobs: &[JobHandle]) {
        if self.num_threads == 0 {
            return;
        }
        let mut queue = lock(&self.queue);
        if queue.quit {
            return;
        }
        // The barrier executes jobs too, and those stay in the queue. Free them, or it grows while the workers are busy.
        while queue.jobs.front().is_some_and(JobHandle::is_done) {
            queue.jobs.pop_front();
        }
        queue.jobs.extend(jobs.iter().cloned());
        let num_sleepers = queue.sleepers.len();
        let sleepers = queue.sleepers.split_off(num_sleepers - jobs.len().min(num_sleepers));
        drop(queue);
        sleepers.iter().for_each(Thread::unpark);
    }
}

impl Pool {
    fn execute_jobs(&self) {
        let me = thread::current();
        let mut queue = lock(&self.queue);
        let mut tries = 0;
        while !queue.quit {
            if let Some(job) = queue.jobs.pop_front() {
                drop(queue);
                job.execute();
                drop(job);
                queue = lock(&self.queue);
                tries = 0;
            } else if tries != NUM_TRIES {
                tries += 1;
                drop(queue);
                pause();
                queue = lock(&self.queue);
            } else {
                tries = 0;
                queue.sleepers.push(me.clone());
                drop(queue);
                thread::park();
                queue = lock(&self.queue);
                // It is still there after a false wake-up.
                queue.sleepers.retain(|t| t.id() != me.id());
            }
        }
    }
}

/// Persistent worker threads. The thread that waits on a barrier executes jobs too.
pub struct JobSystemThreadPool {
    pool: Arc<Pool>,
    threads: Vec<thread::JoinHandle<()>>,
}

impl JobSystemThreadPool {
    /// Starts the worker threads. `None` is one less than the number of CPUs, 0 is valid.
    pub fn new(num_threads: Option<usize>) -> std::io::Result<Self> {
        Self::with_hooks(num_threads, |_| (), |_| ())
    }

    /// As `new`. Each thread calls `init` first and `exit` last, with its index.
    /// (C++: `SetThreadInitFunction`, `SetThreadExitFunction`)
    ///
    /// On macOS, C++ gives the workers the quality of service of the thread that makes the pool. Rust cannot do that
    /// without `unsafe`: an app that needs it sets it in `init`.
    pub fn with_hooks(
        num_threads: Option<usize>,
        init: impl Fn(usize) + Send + Sync + 'static,
        exit: impl Fn(usize) + Send + Sync + 'static,
    ) -> std::io::Result<Self> {
        let num_threads =
            num_threads.unwrap_or_else(|| std::thread::available_parallelism().map_or(0, |n| n.get() - 1));
        let pool = Arc::new(Pool { queue: RwLock::default(), num_threads });
        let hooks = Arc::new((init, exit));
        let mut system = Self { pool, threads: Vec::new() };
        for i in 0..num_threads {
            let (pool, hooks) = (system.pool.clone(), hooks.clone());
            let main = move || {
                hooks.0(i);
                pool.execute_jobs();
                hooks.1(i);
            };
            system.threads.push(thread::Builder::new().name(format!("Worker {}", i + 1)).spawn(main)?);
        }
        Ok(system)
    }

    /// The job system for barriers. It stays valid after the pool is dropped, then the barriers execute all jobs.
    pub fn job_system(&self) -> Arc<dyn JobSystem> {
        self.pool.clone()
    }
}

impl Drop for JobSystemThreadPool {
    fn drop(&mut self) {
        lock(&self.pool.queue).quit = true;
        // A worker that does not sleep sees `quit`, the others wake up.
        self.threads.iter().for_each(|t| t.thread().unpark());
        for thread in self.threads.drain(..) {
            // Only the hooks can panic, and Rust has printed that.
            let _ = thread.join();
        }
        // These jobs refer to the pool.
        let jobs = std::mem::take(&mut lock(&self.pool.queue).jobs);
        drop(jobs);
    }
}
