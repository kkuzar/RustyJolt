// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Measures how long the parts of a step take, and in which thread they run. Only with the feature `profile`.
//!
//! ```
//! use rustyjolt_core::{profile, profiler};
//!
//! profiler::start();
//! {
//!     profile!("My function"); // To the end of the scope
//! }
//! let frame = profiler::next_frame();
//! assert_eq!(frame.threads[0].samples[0].name, "My function");
//! let json = frame.to_json(); // For https://ui.perfetto.dev or chrome://tracing
//! # assert!(json.contains("My function"));
//! ```
//!
//! C++ writes a web page of its own, and each thread must call `JPH_PROFILE_THREAD_START`. Here a thread is known from its
//! first sample. `wasm32-unknown-unknown` has no clock, so there [`start`] does nothing.

use crate::sync::{Arc, AtomicBool, Mutex, Ordering::Relaxed, lock, thread};
use std::fmt::Write;
use std::marker::PhantomData;
use std::sync::OnceLock;
use std::time::Instant;

/// The number of samples of a thread in a frame. What comes later is only counted. C++: `cMaxSamples`.
pub const MAX_SAMPLES: usize = 65536;

/// The end of a sample whose scope is still open.
const OPEN: u64 = u64::MAX;

static IS_ON: AtomicBool = AtomicBool::new(false);
static THREADS: Mutex<Vec<Arc<Thread>>> = Mutex::new(Vec::new());

thread_local! {
    static THREAD: Arc<Thread> = {
        let me = thread::current();
        let name = me.name().map_or_else(|| format!("{:?}", me.id()), String::from);
        let thread = Arc::new(Thread { name, state: Mutex::default() });
        lock(&THREADS).push(thread.clone());
        thread
    };
}

/// Only its own thread and [`next_frame`] lock it.
struct Thread {
    name: String,
    state: Mutex<State>,
}

#[derive(Default)]
struct State {
    samples: Vec<ProfileSample>,
    num_lost: usize,
    /// The number of open scopes.
    depth: u32,
    /// The number of calls of [`next_frame`].
    frame: u64,
}

/// A part of the program that ran once.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ProfileSample {
    /// The argument of [`profile!`](crate::profile!).
    pub name: &'static str,
    /// Nanoseconds since the first sample of the program.
    pub start: u64,
    /// Like `start`. A scope that was still open ends here at the end of the frame.
    pub end: u64,
    /// The number of measured scopes around this one in the thread, also of those that an earlier frame has.
    pub depth: u32,
}

/// The samples of a thread in a frame.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ProfileThread {
    /// The name of the thread, or its id.
    pub name: String,
    /// In the order of their start.
    pub samples: Vec<ProfileSample>,
    /// The number of samples after the first [`MAX_SAMPLES`].
    pub num_lost: usize,
}

/// What [`next_frame`] gives.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ProfileFrame {
    /// The threads that have samples.
    pub threads: Vec<ProfileThread>,
}

/// Begins to measure, in all threads. Forgets older samples.
pub fn start() {
    next_frame();
    IS_ON.store(!cfg!(all(target_family = "wasm", target_os = "unknown")), Relaxed);
}

/// Measures no new scopes. [`next_frame`] still gives the samples until now.
pub fn stop() {
    IS_ON.store(false, Relaxed);
}

/// Takes the samples since the last call, or since [`start`]. Call it once for each frame, or the threads soon have
/// [`MAX_SAMPLES`]. A thread that ended stays in the memory until this is called.
pub fn next_frame() -> ProfileFrame {
    let mut threads = Vec::new();
    lock(&THREADS).retain_mut(|thread| {
        // Before the samples are read. No thread can end between the two and leave samples behind
        let has_ended = Arc::get_mut(thread).is_some();
        let mut state = lock(&thread.state);
        state.frame += 1;
        let (mut samples, num_lost) = (std::mem::take(&mut state.samples), std::mem::take(&mut state.num_lost));
        state.samples = Vec::with_capacity(samples.len()); // The next frame is probably like this one
        if !samples.is_empty() {
            let end = now();
            samples.iter_mut().filter(|sample| sample.end == OPEN).for_each(|sample| sample.end = end);
            threads.push(ProfileThread { name: thread.name.clone(), samples, num_lost });
        }
        !has_ended
    });
    ProfileFrame { threads }
}

fn now() -> u64 {
    static ORIGIN: OnceLock<Instant> = OnceLock::new();
    ORIGIN.get_or_init(Instant::now).elapsed().as_nanos() as u64
}

/// Measures until it is dropped. Use [`profile!`](crate::profile!), which is nothing without the feature.
#[must_use]
pub struct ProfileMeasurement {
    /// The frame and the index of the sample, if this measures.
    sample: Option<(u64, usize)>,
    /// It must stay in its thread.
    _not_send: PhantomData<*const ()>,
}

impl ProfileMeasurement {
    /// Starts a sample.
    #[inline]
    pub fn new(name: &'static str) -> Self {
        let sample = if IS_ON.load(Relaxed) { Self::start(name) } else { None };
        Self { sample, _not_send: PhantomData }
    }

    fn start(name: &'static str) -> Option<(u64, usize)> {
        // There is no `THREAD` when the thread already drops its variables
        let start = |thread: &Arc<Thread>| {
            let state = &mut *lock(&thread.state);
            let index = state.samples.len();
            if index < MAX_SAMPLES {
                state.samples.push(ProfileSample { name, start: now(), end: OPEN, depth: state.depth });
            } else {
                state.num_lost += 1;
            }
            state.depth += 1;
            (state.frame, index)
        };
        THREAD.try_with(start).ok()
    }
}

impl Drop for ProfileMeasurement {
    #[inline]
    fn drop(&mut self) {
        if let Some((frame, index)) = self.sample {
            let _ = THREAD.try_with(|thread| {
                let end = now();
                let state = &mut *lock(&thread.state);
                state.depth -= 1;
                // A sample of an earlier frame has its end already
                if state.frame == frame
                    && let Some(sample) = state.samples.get_mut(index)
                {
                    sample.end = end;
                }
            });
        }
    }
}

impl ProfileFrame {
    /// Trace events: open the text with <https://ui.perfetto.dev> or `chrome://tracing`.
    pub fn to_json(&self) -> String {
        let mut json = String::from("{\"traceEvents\":[");
        for (thread, id) in self.threads.iter().zip(1..) {
            let mut name = thread.name.clone();
            if thread.num_lost > 0 {
                name += &format!(" ({} samples lost)", thread.num_lost);
            }
            let name = escape(&name);
            let comma = if id == 1 { "" } else { "," };
            json += &format!(
                "{comma}\n{{\"name\":\"thread_name\",\"ph\":\"M\",\"pid\":1,\"tid\":{id},\"args\":{{\"name\":\"{name}\"}}}}"
            );
            for sample in &thread.samples {
                let (name, start, time) = (escape(sample.name), sample.start, sample.end.saturating_sub(sample.start));
                // Microseconds
                json += &format!(
                    ",\n{{\"name\":\"{name}\",\"ph\":\"X\",\"pid\":1,\"tid\":{id},\"ts\":{}.{:03},\"dur\":{}.{:03}}}",
                    start / 1000,
                    start % 1000,
                    time / 1000,
                    time % 1000
                );
            }
        }
        json + "\n]}\n"
    }
}

/// The inside of a string in JSON.
fn escape(text: &str) -> String {
    let mut result = String::with_capacity(text.len());
    for c in text.chars() {
        match c {
            '"' | '\\' => result.extend(['\\', c]),
            '\0'..='\x1f' => write!(result, "\\u{:04x}", c as u32).expect("a string takes all text"),
            _ => result.push(c),
        }
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The other tests are in `tests/profiler.rs`, in a process of their own.
    #[test]
    #[cfg_attr(target_family = "wasm", ignore = "needs threads")]
    fn a_thread_that_ended_is_forgotten() {
        let is_known = || lock(&THREADS).iter().any(|thread| thread.name == "short");
        start();
        let run = || {
            crate::profile!("work");
        };
        thread::Builder::new().name("short".into()).spawn(run).unwrap().join().unwrap();
        stop();
        assert!(is_known());
        assert!(next_frame().threads.iter().any(|thread| thread.name == "short" && thread.samples[0].name == "work"));
        assert!(!is_known());
    }
}
