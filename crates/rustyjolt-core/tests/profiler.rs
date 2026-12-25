// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The profiler. It is one for the whole process, so the tests run one after the other.
#![cfg(all(feature = "profile", not(loom), not(target_family = "wasm")))]

use rustyjolt_core::profiler::*;
use rustyjolt_core::sync::{Mutex, MutexGuard, lock, thread};
use rustyjolt_core::{Barrier, JobSystemThreadPool, profile};
use std::panic::catch_unwind;
use std::time::Duration;

fn begin() -> MutexGuard<'static, ()> {
    static ONE_TEST: Mutex<()> = Mutex::new(());
    let guard = lock(&ONE_TEST);
    start();
    guard
}

/// The name and depth of the samples of this thread.
fn mine(frame: &ProfileFrame) -> Vec<(&'static str, u32)> {
    let name = thread::current().name().unwrap().to_string();
    let samples = frame.threads.iter().filter(|thread| thread.name == name).flat_map(|thread| &thread.samples);
    samples.map(|sample| (sample.name, sample.depth)).collect()
}

#[test]
fn scopes_are_nested() {
    let _test = begin();
    {
        profile!("a");
        {
            profile!("b");
            profile!("c");
        }
        profile!("d");
    }
    profile!("e");
    let frame = next_frame();
    assert_eq!(mine(&frame), [("a", 0), ("b", 1), ("c", 2), ("d", 1), ("e", 0)]);
    let s = &frame.threads[0].samples;
    assert!(s.is_sorted_by_key(|sample| sample.start) && s.iter().all(|sample| sample.start <= sample.end));
    assert!(s[2].end <= s[1].end && s[1].end <= s[3].start && s[3].end <= s[0].end && s[0].end <= s[4].start);
}

#[test]
fn start_stop_and_panics_keep_the_depth() {
    let _test = begin();
    stop();
    {
        profile!("off");
        start();
        profile!("on");
        stop();
        profile!("off again");
    }
    assert_eq!(mine(&next_frame()), [("on", 0)]);

    start();
    let result = catch_unwind(|| {
        profile!("outer");
        profile!("inner");
        panic!("a panic of the test");
    });
    assert!(result.is_err());
    assert_eq!(mine(&next_frame()), [("outer", 0), ("inner", 1)]);

    let next;
    {
        profile!("open");
        let open = next_frame().threads[0].samples[0];
        assert!(open.name == "open" && open.start <= open.end && open.end < u64::MAX);
        next = ProfileMeasurement::new("next");
    }
    // `open` ended with its frame. Its real end must not end `next`, which now has its place
    thread::sleep(Duration::from_millis(20));
    drop(next);
    profile!("last");
    let frame = next_frame();
    assert_eq!(mine(&frame), [("next", 1), ("last", 0)]);
    let next = frame.threads[0].samples[0];
    assert!(next.end - next.start >= 20_000_000);

    profile!("old");
    start();
    assert_eq!(next_frame(), ProfileFrame::default());
    stop();
    profile!("off");
    assert_eq!(next_frame(), ProfileFrame::default());
}

#[test]
fn only_the_first_samples_are_kept() {
    let _test = begin();
    profile!("all");
    for _ in 0..MAX_SAMPLES + 9 {
        profile!("one");
    }
    let frame = next_frame();
    assert_eq!((frame.threads[0].samples.len(), frame.threads[0].num_lost), (MAX_SAMPLES, 10));
    assert!(frame.to_json().contains(" (10 samples lost)\""));
    profile!("next");
    let frame = next_frame();
    assert_eq!((mine(&frame), frame.threads[0].num_lost), (vec![("next", 1)], 0));
}

#[test]
fn jobs_are_measured_in_their_threads() {
    let _test = begin();
    let pool = JobSystemThreadPool::new(Some(3)).unwrap();
    let together = std::sync::Arc::new(std::sync::Barrier::new(4));
    let barrier = Barrier::new(&pool.job_system());
    // Each waits for the others, so each has its own thread
    barrier.create_jobs("a job", 4, 0, move |_| {
        profile!("in the job");
        together.wait();
    });
    barrier.wait().unwrap();
    drop(pool);
    let frame = next_frame();
    let of_worker = |i| frame.threads.iter().find(|thread| thread.name == format!("Worker {i}")).unwrap();
    for i in 1..=3 {
        let samples: Vec<_> = of_worker(i).samples.iter().map(|sample| (sample.name, sample.depth)).collect();
        assert_eq!(samples, [("a job", 0), ("in the job", 1)]);
    }
    assert_eq!(mine(&frame), [("JobSystemWithBarrier::WaitForJobs", 0), ("a job", 1), ("in the job", 2)]);
}

#[test]
fn json() {
    let sample = |name, start, end| ProfileSample { name, start, end, depth: 0 };
    let samples = vec![sample("A::B", 1_002_003, 1_003_053), sample("<\"é\">", 5, 5)];
    let frame = ProfileFrame {
        threads: vec![
            ProfileThread { name: "main".into(), samples, num_lost: 0 },
            ProfileThread { name: "\\ \"\n\u{1}".into(), samples: vec![], num_lost: 2 },
        ],
    };
    let expected = r#"{"traceEvents":[
{"name":"thread_name","ph":"M","pid":1,"tid":1,"args":{"name":"main"}},
{"name":"A::B","ph":"X","pid":1,"tid":1,"ts":1002.003,"dur":1.050},
{"name":"<\"é\">","ph":"X","pid":1,"tid":1,"ts":0.005,"dur":0.000},
{"name":"thread_name","ph":"M","pid":1,"tid":2,"args":{"name":"\\ \"\u000a\u0001 (2 samples lost)"}}
]}
"#;
    assert_eq!(frame.to_json(), expected);
    assert_eq!(ProfileFrame::default().to_json(), "{\"traceEvents\":[\n]}\n");
}
