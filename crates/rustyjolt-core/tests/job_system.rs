// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `third_party/JoltPhysics/UnitTests/Core/JobSystemTest.cpp`, panics, shutdown and a small copy of the jobs of a physics step.
//!
//! wasm32-wasip1 has no threads and no panic that comes back: tests that need one of these are ignored there, and the
//! pool has no workers.

use rustyjolt_core::{Barrier, JobHandle, JobPanic, JobScope, JobSystem, JobSystemSingleThreaded, JobSystemThreadPool};
use std::panic::{AssertUnwindSafe, catch_unwind, resume_unwind};
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering::*};
use std::sync::{Arc, OnceLock, mpsc};
use std::thread::{scope, sleep};
use std::time::{Duration, Instant};

fn pool(num_threads: usize) -> JobSystemThreadPool {
    JobSystemThreadPool::new(Some(num_threads)).unwrap()
}

/// Leaves all jobs to the barrier. Not a pool without threads, to show what a user can do.
struct NoThreads;

impl JobSystem for NoThreads {
    fn max_concurrency(&self) -> usize {
        1
    }
    fn queue_jobs(&self, _: &[JobHandle]) {}
}

fn for_each_system(test: impl Fn(&Arc<dyn JobSystem>)) {
    test(&(Arc::new(NoThreads) as _));
    test(&(Arc::new(JobSystemSingleThreaded) as _));
    let workers: &[usize] = if cfg!(target_family = "wasm") { &[0] } else { &[0, 1, 3, 9] };
    for &num_threads in workers {
        let pool = pool(num_threads);
        let system = pool.job_system();
        assert_eq!(system.max_concurrency(), num_threads + 1);
        test(&system);
        drop(pool);
        assert_eq!(Arc::strong_count(&system), 1);
    }
}

fn zeros(n: usize) -> Arc<[AtomicU32]> {
    (0..n).map(|_| AtomicU32::new(0)).collect()
}

fn values(atomics: &[AtomicU32]) -> Vec<u32> {
    atomics.iter().map(|v| v.load(Relaxed)).collect()
}

const MAX_JOBS: usize = 127;

// CPP: JobSystemTest::TestJobSystemRunJobs
#[test]
fn run_jobs() {
    for_each_system(|system| {
        let values = zeros(MAX_JOBS);
        let barrier = Barrier::new(system);
        for i in 0..MAX_JOBS {
            let values = values.clone();
            barrier.create_job("JobTest", 0, move |_| {
                values[i].fetch_add(1, Relaxed);
            });
        }
        barrier.wait().unwrap();
        assert_eq!(self::values(&values), [1; MAX_JOBS]);
    });
}

fn run_chain_on(system: &Arc<dyn JobSystem>) {
    let barrier = Barrier::new(system);
    let counter = Arc::new(AtomicU32::new(1));
    let values = zeros(MAX_JOBS);
    let handles: Arc<[OnceLock<JobHandle>]> = (0..MAX_JOBS).map(|_| OnceLock::new()).collect();
    for i in 0..MAX_JOBS {
        let (values, counter, jobs) = (values.clone(), counter.clone(), handles.clone());
        let job = barrier.create_job("JobTestChain", 1, move |_| {
            values[i].store(counter.fetch_add(1, SeqCst), Relaxed);
            if i > 0 {
                jobs[i - 1].get().unwrap().remove_dependency();
            }
        });
        assert!(handles[i].set(job).is_ok());
    }
    handles[MAX_JOBS - 1].get().unwrap().remove_dependency();
    barrier.wait().unwrap();
    for i in (0..MAX_JOBS).rev() {
        assert_eq!(values[i].load(Relaxed) as usize, MAX_JOBS - i);
    }
    assert!(handles.iter().all(|h| h.get().unwrap().is_done()));
}

// CPP: JobSystemTest::TestJobSystemRunChain
#[test]
fn run_chain() {
    run_chain_on(&JobSystemThreadPool::new(None).unwrap().job_system());
    for_each_system(run_chain_on);
}

#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
// CPP: JobSystemTest::TestJobSystemCheckBarrierDoesNotReleaseWaitEarly
#[test]
fn check_barrier_does_not_release_wait_early() {
    const NUM_ADDED_JOBS: u32 = 4;
    let pool = pool(4);
    for system in [pool.job_system(), Arc::new(JobSystemSingleThreaded)] {
        for _ in 0..50 {
            let barrier = Barrier::new(&system);
            let adder_done = Arc::new(AtomicBool::new(false));
            let added_jobs_done = Arc::new(AtomicU32::new(0));
            let (done, added_done) = (adder_done.clone(), added_jobs_done.clone());
            let adder = barrier.create_job("Adder", 1, move |s| {
                s.create_jobs("Added", NUM_ADDED_JOBS as usize, 0, move |_| {
                    added_done.fetch_add(1, Relaxed);
                });
                done.store(true, Relaxed);
            });
            scope(|threads| {
                // Start the job after this thread has had time to go to sleep in `wait`.
                threads.spawn(|| {
                    sleep(Duration::from_millis(1));
                    adder.remove_dependency();
                });
                barrier.wait().unwrap();
                assert!(adder_done.load(Relaxed));
                assert_eq!(added_jobs_done.load(Relaxed), NUM_ADDED_JOBS);
            });
        }
    }
}

#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
// CPP: JobSystemTest::TestJobSystemBarrierFreesJobsWhenWorkersAreStalled
#[test]
fn barrier_frees_jobs_when_workers_are_stalled() {
    const NUM_ITERATIONS: usize = 10;
    let release_worker = Arc::new(AtomicBool::new(false));
    let release = release_worker.clone();
    let stall = move |_| {
        while !release.load(Acquire) {
            sleep(Duration::from_millis(1));
        }
    };
    let pool = JobSystemThreadPool::with_hooks(Some(1), stall, |_| ()).unwrap();
    let system = pool.job_system();
    // Also when an assert fails: the drop of the pool waits for the worker.
    let _release = OnDrop(|| release_worker.store(true, Release));
    let num_references = Arc::strong_count(&system);
    let counter = Arc::new(AtomicU32::new(0));
    for _ in 0..NUM_ITERATIONS {
        let barrier = Barrier::new(&system);
        let c = counter.clone();
        barrier.create_jobs("Job", MAX_JOBS, 0, move |_| {
            c.fetch_add(1, Relaxed);
        });
        // The worker is stalled, so this thread executes all jobs.
        barrier.wait().unwrap();
        // C++ would run out of jobs here. In Rust: the closures are gone, and the queue keeps the jobs of one barrier
        // at most.
        assert_eq!(Arc::strong_count(&counter), 1);
        assert!(Arc::strong_count(&system) <= num_references + 1);
    }
    assert_eq!(counter.load(Relaxed) as usize, NUM_ITERATIONS * MAX_JOBS);
}

#[test]
fn nothing_to_do() {
    for_each_system(|system| {
        Barrier::new(system).wait().unwrap();
        let barrier = Barrier::new(system);
        assert!(barrier.create_jobs("None", 0, 0, |_| ()).is_empty());
        JobHandle::remove_dependencies(&[]);
        barrier.wait().unwrap();
        drop(Barrier::new(system));
    });
}

#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
#[test]
fn hooks_run_on_every_worker() {
    let calls = zeros(6);
    let (init, exit) = (calls.clone(), calls.clone());
    let pool = JobSystemThreadPool::with_hooks(
        Some(3),
        move |i| assert_eq!(init[i].fetch_add(1, Relaxed), 0),
        move |i| assert_eq!(exit[i + 3].fetch_add(1, Relaxed), 0),
    );
    drop(pool);
    assert_eq!(values(&calls), [1; 6]);
}

#[cfg_attr(panic = "abort", ignore = "catches a panic")]
#[test]
fn panic_drops_what_did_not_start_and_the_system_stays_usable() {
    for_each_system(|system| {
        for _ in 0..20 {
            let world = Arc::new(AtomicU32::new(0));
            let barrier = Barrier::new(system);
            let w = world.clone();
            let never = barrier.create_job("Never", 1, move |_| w.store(1, Relaxed));
            let (w, job) = (world.clone(), never.clone());
            barrier.create_job("Bad", 0, move |s| {
                let _w = w;
                // Runs also if the panic comes first.
                let guard = OnDrop(|| {
                    job.add_dependency(1);
                    job.remove_dependency();
                });
                s.create_job("Second", 2, |_| ());
                drop(guard);
                resume_unwind(Box::new(7));
            });
            let error = barrier.wait().unwrap_err();
            assert_eq!((error.job, error.payload.downcast_ref()), ("Bad", Some(&7)));
            assert!(never.is_done());
            never.remove_dependency();
            assert_eq!(Arc::try_unwrap(world).unwrap().into_inner(), 0);
        }
        run_chain_on(system);
    });
}

struct OnDrop<F: FnMut()>(F);

impl<F: FnMut()> Drop for OnDrop<F> {
    fn drop(&mut self) {
        self.0();
    }
}

#[cfg_attr(panic = "abort", ignore = "catches a panic")]
#[test]
fn panic_in_drop_of_a_closure() {
    for_each_system(|system| {
        let world = Arc::new(());
        let barrier = Barrier::new(system);
        let w = world.clone();
        let bomb = OnDrop(move || {
            let _ = &w;
            resume_unwind(Box::new("drop"))
        });
        barrier.create_job("Never", 1, move |_| drop(bomb));
        barrier.create_job("Bad", 0, |_| resume_unwind(Box::new("job")));
        assert_eq!(barrier.wait().unwrap_err().payload.downcast_ref(), Some(&"job"));
        assert!(Arc::try_unwrap(world).is_ok());
    });
}

#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
#[test]
fn a_job_that_waits_for_another_sees_the_panic() {
    let pool = pool(1);
    let barrier = Barrier::new(&pool.job_system());
    barrier.create_job("Waits", 0, |s| {
        while !s.is_cancelled() {
            std::thread::yield_now();
        }
        let job = s.create_job("Late", 0, |_| panic!("runs after the panic"));
        assert!(job.is_done());
    });
    barrier.create_job("Bad", 0, |_| resume_unwind(Box::new(())));
    assert_eq!(barrier.wait().unwrap_err().job, "Bad");
}

#[cfg_attr(panic = "abort", ignore = "catches a panic")]
#[test]
fn wrong_number_of_dependencies_is_reported() {
    for_each_system(|system| {
        for add in [false, true] {
            let barrier = Barrier::new(system);
            let done = barrier.create_job("Done", 0, |_| ());
            barrier.create_job(
                "Wrong",
                0,
                move |_| if add { done.add_dependency(1) } else { done.remove_dependency() },
            );
            assert_eq!(barrier.wait().unwrap_err().job, "Wrong");
        }
    });
}

/// Waits on another thread until it sleeps, then calls `wake_up`. A lost wake-up fails the test and does not hang it.
fn wake_up_sleeping_owner(barrier: Barrier, wake_up: impl FnOnce()) -> Result<(), JobPanic> {
    let (sender, receiver) = mpsc::channel();
    std::thread::spawn(move || sender.send(barrier.wait()));
    sleep(Duration::from_millis(50));
    assert!(catch_unwind(AssertUnwindSafe(wake_up)).is_err());
    receiver.recv_timeout(Duration::from_secs(20)).expect("the owner of the barrier still sleeps")
}

#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
#[test]
fn a_wrong_job_in_a_batch_does_not_stop_the_others() {
    let barrier = Barrier::new(&(Arc::new(NoThreads) as _));
    let started = barrier.create_job("Started", 0, |_| ());
    started.execute();
    let good = barrier.create_job("Good", 1, |_| ());
    // `good` twice: the second time it has no dependency any more.
    let batch = [good.clone(), good.clone(), started];
    wake_up_sleeping_owner(barrier, || JobHandle::remove_dependencies(&batch)).unwrap();
    assert!(good.is_done());
    assert_eq!(good.name(), "Good");
}

#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
#[test]
fn a_panic_in_queue_jobs_does_not_stop_the_owner() {
    struct Panics;
    impl JobSystem for Panics {
        fn max_concurrency(&self) -> usize {
            1
        }
        fn queue_jobs(&self, _: &[JobHandle]) {
            resume_unwind(Box::new(()));
        }
    }
    let barrier = Barrier::new(&(Arc::new(Panics) as _));
    let job = barrier.create_job("Job", 1, |_| ());
    wake_up_sleeping_owner(barrier, || job.remove_dependency()).unwrap();
    assert!(job.is_done());
}

#[cfg_attr(panic = "abort", ignore = "catches a panic")]
#[test]
fn drop_of_a_barrier_does_not_start_jobs() {
    for_each_system(|system| {
        let world = Arc::new(());
        let w = world.clone();
        let result = catch_unwind(AssertUnwindSafe(|| {
            let barrier = Barrier::new(system);
            barrier.create_job("Free", 0, |_| ());
            barrier.create_job("Never", 1, move |_| drop(w));
            resume_unwind(Box::new(()));
        }));
        assert!(result.is_err());
        assert!(Arc::try_unwrap(world).is_ok());
    });
}

#[test]
fn a_job_can_wait_on_its_own_barrier() {
    for_each_system(|system| {
        let barrier = Barrier::new(system);
        let inner_system = system.clone();
        barrier.create_jobs("Outer", 9, 0, move |_| {
            let counter = Arc::new(AtomicU32::new(0));
            let c = counter.clone();
            let inner = Barrier::new(&inner_system);
            inner.create_jobs("Inner", 9, 0, move |_| {
                c.fetch_add(1, Relaxed);
            });
            inner.wait().unwrap();
            assert_eq!(counter.load(Relaxed), 9);
        });
        barrier.wait().unwrap();
    });
}

#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
#[test]
fn drop_of_the_pool_with_queued_jobs() {
    for _ in 0..20 {
        let stalled = Arc::new(AtomicBool::new(true));
        let s = stalled.clone();
        let stall = move |_| {
            while s.load(Acquire) {
                std::thread::yield_now();
            }
        };
        let pool = JobSystemThreadPool::with_hooks(Some(2), stall, |_| ()).unwrap();
        let system = pool.job_system();
        let counter = Arc::new(AtomicU32::new(0));
        let barrier = Barrier::new(&system);
        let c = counter.clone();
        let count = move |_: &JobScope| {
            c.fetch_add(1, Relaxed);
        };
        barrier.create_jobs("Queued", 10, 0, count.clone());
        scope(|threads| {
            threads.spawn(|| drop(pool));
            sleep(Duration::from_millis(1));
            stalled.store(false, Release);
        });
        // The pool is gone, the barrier still works.
        barrier.create_jobs("Later", 10, 0, count);
        barrier.wait().unwrap();
        assert_eq!(counter.load(Relaxed), 20);
        assert_eq!(Arc::strong_count(&system), 1);
    }
}

const NUM_GRAVITY: usize = 3;
const NUM_FIND: usize = 4;
const NUM_INTEGRATE: usize = 5;
const NUM_STEPS: usize = 2;

/// A small `PhysicsUpdateContext::Step`: the handles are in the world that the jobs share.
#[derive(Default)]
struct Step {
    apply_gravity: OnceLock<Vec<JobHandle>>,
    find_collisions: OnceLock<Vec<JobHandle>>,
    finalize: OnceLock<JobHandle>,
    integrate: OnceLock<Vec<JobHandle>>,
    start_next_step: OnceLock<JobHandle>,
    /// How many jobs of each stage are complete.
    done: [AtomicU32; 4],
}

#[derive(Default)]
struct World {
    steps: [Step; NUM_STEPS],
    num_started: AtomicU32,
    /// The job that panics.
    bad: u32,
}

impl World {
    fn work(&self, step: usize, stage: usize) {
        const NUM_JOBS: [u32; 4] = [NUM_GRAVITY as u32, 2 * NUM_FIND as u32, 1, NUM_INTEGRATE as u32];
        let before = if stage > 0 { Some((step, stage - 1)) } else { step.checked_sub(1).map(|s| (s, 3)) };
        if let Some((step, stage)) = before {
            assert_eq!(self.steps[step].done[stage].load(Relaxed), NUM_JOBS[stage], "wrong order");
        }
        if self.num_started.fetch_add(1, Relaxed) == self.bad {
            resume_unwind(Box::new(self.bad));
        }
        self.steps[step].done[stage].fetch_add(1, Relaxed);
    }
}

/// Makes the jobs in the order of `PhysicsSystem::Update`: a job whose handle is not stored yet keeps a dependency.
fn build(barrier: &JobScope, world: &Arc<World>) {
    for i in 0..NUM_STEPS {
        let step = &world.steps[i];
        let w = world.clone();
        let finalize = move |_: &JobScope| {
            w.work(i, 2);
            JobHandle::remove_dependencies(w.steps[i].integrate.get().unwrap());
        };
        assert!(step.finalize.set(barrier.create_job("Finalize", NUM_FIND as u32 + 1, finalize)).is_ok());

        let w = world.clone();
        let find_collisions = move |s: &JobScope| {
            w.work(i, 1);
            // As `TrySpawnJobFindCollisions`.
            let finalize = w.steps[i].finalize.get().unwrap();
            finalize.add_dependency(1);
            let w2 = w.clone();
            s.create_job("FindCollisions2", 0, move |_| {
                w2.work(i, 1);
                w2.steps[i].finalize.get().unwrap().remove_dependency();
            });
            finalize.remove_dependency();
        };
        let jobs = barrier.create_jobs("FindCollisions", NUM_FIND, NUM_GRAVITY as u32, find_collisions);
        assert!(step.find_collisions.set(jobs).is_ok());

        let w = world.clone();
        let jobs = barrier.create_jobs("ApplyGravity", NUM_GRAVITY, (i > 0) as u32, move |_| {
            w.work(i, 0);
            JobHandle::remove_dependencies(w.steps[i].find_collisions.get().unwrap());
        });
        assert!(step.apply_gravity.set(jobs).is_ok());

        let w = world.clone();
        let jobs = barrier.create_jobs("Integrate", NUM_INTEGRATE, 1, move |_| {
            w.work(i, 3);
            if i + 1 < NUM_STEPS {
                w.steps[i].start_next_step.get().unwrap().remove_dependency();
            }
        });
        assert!(step.integrate.set(jobs).is_ok());

        if i + 1 < NUM_STEPS {
            let w = world.clone();
            let start = move |_: &JobScope| JobHandle::remove_dependencies(w.steps[i + 1].apply_gravity.get().unwrap());
            let job = barrier.create_job("StartNextStep", NUM_INTEGRATE as u32 + 1, start);
            assert!(step.start_next_step.set(job).is_ok());
        }
        step.finalize.get().unwrap().remove_dependency();
        if i > 0 {
            world.steps[i - 1].start_next_step.get().unwrap().remove_dependency();
        }
    }
}

#[cfg_attr(panic = "abort", ignore = "catches a panic")]
#[test]
fn stress_of_physics_steps_with_panics() {
    const NUM_JOBS: u32 = (NUM_STEPS * (NUM_GRAVITY + 2 * NUM_FIND + 1 + NUM_INTEGRATE)) as u32;
    for_each_system(|system| {
        let mut world = World::default();
        let mut random = 1u32;
        let start = Instant::now();
        while start.elapsed() < Duration::from_millis(500) {
            random = random.wrapping_mul(1664525).wrapping_add(1013904223);
            // Half of the steps panic.
            let bad = (random >> 16) % (2 * NUM_JOBS);
            world = World { bad, ..World::default() };
            // Move the world in and out as `PhysicsSystem::Update`.
            let shared = Arc::new(world);
            let barrier = Barrier::new(system);
            build(&barrier, &shared);
            let result = barrier.wait();
            world = Arc::try_unwrap(shared).unwrap_or_else(|_| panic!("a job still has the world"));
            let num_started = world.num_started.load(Relaxed);
            match result {
                Ok(()) => assert!(bad >= NUM_JOBS && num_started == NUM_JOBS),
                Err(error) => {
                    assert_eq!(error.payload.downcast_ref(), Some(&bad), "{error:?}");
                    assert!(num_started > bad && num_started <= NUM_JOBS);
                }
            }
        }
        assert!(world.steps[1].integrate.get().unwrap().iter().all(JobHandle::is_done));
    });
}
