// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The sleep and wake-up of the job system. A lost wake-up is a deadlock, which loom reports.
//! `RUSTFLAGS="--cfg loom" cargo test --profile loom -p rustyjolt-core --test loom_jobs`
#![cfg(loom)]

use loom::model;
use rustyjolt_core::sync::{AtomicU32, Ordering::Relaxed, thread};
use rustyjolt_core::{Barrier, JobHandle, JobSystem, JobSystemThreadPool};
use std::panic::resume_unwind;
use std::sync::{Arc, Mutex};

/// Gives the jobs to the test, which executes them where it wants.
#[derive(Default)]
struct Manual(Mutex<Vec<JobHandle>>);

impl JobSystem for Manual {
    fn max_concurrency(&self) -> usize {
        2
    }
    fn queue_jobs(&self, jobs: &[JobHandle]) {
        self.0.lock().unwrap().extend(jobs.iter().cloned());
    }
}

/// The owner of the barrier must find a job that becomes ready at any moment, also when nobody else executes it.
#[test]
fn a_ready_job_wakes_the_owner() {
    model(|| {
        let world = Arc::new(AtomicU32::new(0));
        let barrier = Barrier::new(&(Arc::new(Manual::default()) as Arc<dyn JobSystem>));
        let w = world.clone();
        let job = barrier.create_job("Job", 1, move |_| {
            w.fetch_add(1, Relaxed);
        });
        let starter = thread::spawn(move || job.remove_dependency());
        barrier.wait().unwrap();
        assert_eq!(Arc::try_unwrap(world).unwrap().load(Relaxed), 1);
        starter.join().unwrap();
    });
}

/// Another thread and the owner want the same jobs. The first adds the second.
#[test]
fn the_last_job_wakes_the_owner() {
    model(|| {
        let system = Arc::new(Manual::default());
        let world = Arc::new(AtomicU32::new(0));
        let barrier = Barrier::new(&(system.clone() as Arc<dyn JobSystem>));
        let w = world.clone();
        barrier.create_job("First", 0, move |s| {
            let w2 = w.clone();
            s.create_job("Second", 0, move |_| {
                w2.fetch_add(1, Relaxed);
            });
            w.fetch_add(1, Relaxed);
        });
        let worker = thread::spawn(move || {
            for _ in 0..2 {
                let job = system.0.lock().unwrap().pop();
                job.iter().for_each(JobHandle::execute);
            }
        });
        barrier.wait().unwrap();
        // Has one owner, and both additions are visible.
        assert_eq!(Arc::try_unwrap(world).unwrap().load(Relaxed), 2);
        worker.join().unwrap();
    });
}

/// Only the owner can execute the added job, and the job that added it stays open until then.
#[test]
fn an_added_job_wakes_the_owner() {
    model(|| {
        let system = Arc::new(Manual::default());
        let barrier = Barrier::new(&(system.clone() as Arc<dyn JobSystem>));
        let owner = thread::current().id();
        barrier.create_job("First", 0, move |s| {
            let this = thread::current();
            let is_worker = this.id() != owner;
            s.create_job("Second", 0, move |_| this.unpark());
            if is_worker {
                thread::park();
            }
        });
        let worker = thread::spawn(move || {
            let job = system.0.lock().unwrap().pop();
            job.iter().for_each(JobHandle::execute);
        });
        barrier.wait().unwrap();
        worker.join().unwrap();
    });
}

/// The panic comes while the owner searches, goes to sleep or sleeps. "Never" must be dropped before `wait` returns.
#[test]
fn a_panic_wakes_the_owner() {
    model(|| {
        let system = Arc::new(Manual::default());
        let world = Arc::new(());
        let barrier = Barrier::new(&(system.clone() as Arc<dyn JobSystem>));
        let w = world.clone();
        let never = barrier.create_job("Never", 1, move |_| drop(w));
        barrier.create_job("Bad", 0, |_| resume_unwind(Box::new(7)));
        let worker = thread::spawn(move || {
            let job = system.0.lock().unwrap().pop();
            job.iter().for_each(JobHandle::execute);
            never.remove_dependency();
        });
        match barrier.wait() {
            Err(error) => assert_eq!(error.job, "Bad"),
            Ok(()) => unreachable!(),
        }
        assert!(Arc::try_unwrap(world).is_ok());
        worker.join().unwrap();
    });
}

/// The real pool: the worker sleeps, gets jobs and stops.
#[test]
fn pool_with_one_worker() {
    model(|| {
        let pool = JobSystemThreadPool::new(Some(1)).unwrap();
        let world = Arc::new(AtomicU32::new(0));
        let barrier = Barrier::new(&pool.job_system());
        let w = world.clone();
        let last = barrier.create_job("Last", 1, move |_| {
            assert_eq!(w.fetch_add(1, Relaxed), 1);
        });
        let w = world.clone();
        barrier.create_job("First", 0, move |_| {
            assert_eq!(w.fetch_add(1, Relaxed), 0);
            last.remove_dependency();
        });
        barrier.wait().unwrap();
        assert_eq!(Arc::try_unwrap(world).unwrap().load(Relaxed), 2);
        drop(pool);
    });
}

/// Nobody but the worker executes the jobs, so the pool may not lose its wake-up.
#[test]
fn queued_jobs_wake_the_worker() {
    model(|| {
        let pool = JobSystemThreadPool::new(Some(1)).unwrap();
        let barrier = Barrier::new(&pool.job_system());
        let main = thread::current();
        barrier.create_job("Job", 0, move |_| main.unpark());
        thread::park();
        barrier.wait().unwrap();
    });
}
