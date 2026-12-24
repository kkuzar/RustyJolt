// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Damaged copies of valid data, to test what reads bytes.
//!
//! Without settings, each data gets a few hundred copies of a fixed seed. For long runs:
//! `RUSTYJOLT_DAMAGE_SEED`, `RUSTYJOLT_DAMAGE_CASES` (copies of each data), `RUSTYJOLT_DAMAGE_ONLY` (one case number,
//! to repeat a failure) and `RUSTYJOLT_DAMAGE_DIR`: the data of the case that runs is written there, so that it is
//! still there after an abort.

use crate::Random;
use std::cell::{Cell, RefCell};
use std::collections::BTreeMap;
use std::io::Write;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::Once;
use std::sync::atomic::{AtomicU64, Ordering::Relaxed};
use std::time::{Duration, Instant};

/// Longer than this is a failure.
const SLOW: Duration = Duration::from_secs(5);
/// Longer than this and the process stops, because the case can run without end.
const HUNG: u64 = 60;
/// Growth of the address space of the process (Linux) in one case, in kB, that is a failure.
const MEMORY_KB: u64 = 1 << 20;

thread_local! {
    static INSIDE: Cell<bool> = const { Cell::new(false) };
    static PANIC: RefCell<String> = const { RefCell::new(String::new()) };
}

fn setting(name: &str) -> Option<u64> {
    std::env::var(name).ok().and_then(|value| value.parse().ok())
}

/// Calls `read` with damaged copies of `data`. It fails when `read` panics, is slow or takes much more memory. `read`
/// gets the copy, and must use what it accepts.
///
/// # Panics
///
/// With a list of the failures, one for each place of a panic.
pub fn damaged(name: &str, data: &[u8], mut read: impl FnMut(&[u8])) {
    static HOOK: Once = Once::new();
    HOOK.call_once(|| {
        let previous = std::panic::take_hook();
        std::panic::set_hook(Box::new(move |info| {
            if INSIDE.get() {
                PANIC.with_borrow_mut(|panic| *panic = info.to_string());
                // A second panic while the first one unwinds stops the process: with one case, show each
                if setting("RUSTYJOLT_DAMAGE_ONLY").is_none() {
                    return;
                }
            }
            previous(info);
        }));
    });
    let seed = setting("RUSTYJOLT_DAMAGE_SEED").unwrap_or(1) as u32;
    let cases = setting("RUSTYJOLT_DAMAGE_CASES").unwrap_or(200);
    let only = setting("RUSTYJOLT_DAMAGE_ONLY");
    let dir = std::env::var("RUSTYJOLT_DAMAGE_DIR").ok();
    let hash = name.bytes().fold(seed, |hash, byte| hash.wrapping_mul(0x0100_0193) ^ u32::from(byte));

    // The data itself must be good, or the test tests nothing
    read(data);

    let started = watchdog(name);
    let mut failures = BTreeMap::new();
    for case in 0..cases {
        if only.is_some_and(|only| only != case) {
            continue;
        }
        let mut random = Random::new(hash.wrapping_add((case as u32).wrapping_mul(0x9e37_79b9)));
        let copy = damage(&mut random, data);
        if let Some(dir) = &dir {
            let _ = std::fs::write(format!("{dir}/{name}.bin"), &copy);
            let _ = std::fs::write(format!("{dir}/{name}.case"), format!("seed {seed} case {case}\n"));
        }
        let memory = address_space();
        let time = Instant::now();
        started.store(case + 1, Relaxed);
        INSIDE.set(true);
        let result = catch_unwind(AssertUnwindSafe(|| read(&copy)));
        INSIDE.set(false);
        started.store(0, Relaxed);
        let grown = address_space().saturating_sub(memory);
        let failure = if result.is_err() {
            Some(PANIC.take())
        } else if time.elapsed() > SLOW {
            Some("slow".into())
        } else if grown > MEMORY_KB {
            Some("much memory".into())
        } else {
            None
        };
        if let Some(failure) = failure {
            // The first line has the place of a panic
            let place = failure.lines().next().unwrap_or_default().to_string();
            let entry = failures.entry(place).or_insert_with(|| (0, case, failure, copy.len()));
            entry.0 += 1;
        }
    }
    started.store(u64::MAX, Relaxed);
    let report: Vec<String> = failures
        .into_values()
        .map(|(count, case, failure, length)| {
            format!("{name}: seed {seed} case {case} ({length} bytes, {count} cases): {failure}")
        })
        .collect();
    assert!(report.is_empty(), "{}", report.join("\n"));
}

/// Stops the process when one case takes too long. The number is the case plus 1, 0 between cases, `MAX` at the end.
fn watchdog(name: &str) -> std::sync::Arc<AtomicU64> {
    let started = std::sync::Arc::new(AtomicU64::new(0));
    let (watched, name) = (started.clone(), name.to_string());
    // wasm32-wasip1 has no threads: the test then runs without the watchdog
    let _ = std::thread::Builder::new().spawn(move || {
        let (mut last, mut seconds) = (0, 0);
        loop {
            std::thread::sleep(Duration::from_secs(1));
            let now = watched.load(Relaxed);
            if now == u64::MAX {
                return;
            }
            seconds = if now == last && now != 0 { seconds + 1 } else { 0 };
            last = now;
            if seconds >= HUNG {
                // Not `eprintln!`: the test harness keeps that text, and the abort loses it
                let _ = writeln!(std::io::stderr(), "{name}: case {} does not end", now - 1);
                std::process::abort();
            }
        }
    });
    started
}

/// The largest address space that the process had, in kB. 0 where this is not known.
fn address_space() -> u64 {
    let status = std::fs::read_to_string("/proc/self/status").unwrap_or_default();
    let line = status.lines().find_map(|line| line.strip_prefix("VmPeak:"));
    line.and_then(|line| line.split_whitespace().next()?.parse().ok()).unwrap_or(0)
}

/// A copy with 1 to 4 changes.
fn damage(random: &mut Random, data: &[u8]) -> Vec<u8> {
    let mut copy = data.to_vec();
    for _ in 0..=random.bits() % 4 {
        change(random, &mut copy);
    }
    copy
}

fn below(random: &mut Random, n: usize) -> usize {
    if n == 0 { 0 } else { random.bits() as usize % n }
}

fn change(random: &mut Random, data: &mut Vec<u8>) {
    if data.is_empty() {
        data.push(random.bits() as u8);
        return;
    }
    let length = data.len();
    // Half of the changes are near the start, where the counts and types of small objects are
    let at = if random.bits().is_multiple_of(2) { below(random, length) } else { below(random, length.min(64)) };
    let most = [4, 16, 256, length][below(random, 4)];
    let part = 1 + below(random, most);
    let end = length.min(at + part);
    match random.bits() % 10 {
        0 => data[at] ^= 1 << (random.bits() % 8),
        1 => {
            let values = [0, 1, 2, 3, 0x7f, 0x80, 0xff, random.bits() as u8];
            data[at] = values[below(random, 8)];
        }
        // A count, a number or a float
        2 | 3 => {
            let n = length as u32;
            let words = [
                0,
                1,
                2,
                4,
                100,
                101,
                n,
                n / 4,
                1 << 16,
                1 << 24,
                0x7fff_ffff,
                0x8000_0000,
                u32::MAX - 1,
                u32::MAX,
                f32::NAN.to_bits(),
                f32::INFINITY.to_bits(),
                0x8000_0000,
                f32::MAX.to_bits(),
                1.0e-40_f32.to_bits(),
                (-1.0_f32).to_bits(),
            ];
            let which = below(random, words.len());
            let word = words[which];
            let at = if random.bits().is_multiple_of(4) { at } else { at & !3 };
            let end = length.min(at + 4);
            data[at..end].copy_from_slice(&word.to_le_bytes()[..end - at]);
        }
        4 => {
            let end = length.min(at + 4);
            let mut word = [0; 4];
            word[..end - at].copy_from_slice(&data[at..end]);
            let step = if random.bits().is_multiple_of(2) { 1 } else { u32::MAX };
            data[at..end].copy_from_slice(&u32::from_le_bytes(word).wrapping_add(step).to_le_bytes()[..end - at]);
        }
        5 => data.truncate(at),
        6 => drop(data.drain(at..end)),
        // Repeat a part
        7 => {
            let repeated = data[at..end].to_vec();
            let to = below(random, data.len());
            drop(data.splice(to..to, repeated));
        }
        // Join: a part over another one
        8 => {
            let repeated = data[at..end].to_vec();
            let to = below(random, data.len());
            let end = data.len().min(to + repeated.len());
            data[to..end].copy_from_slice(&repeated[..end - to]);
        }
        // A number of a text
        _ => {
            let Some(start) = data[at..].iter().position(u8::is_ascii_digit).map(|i| at + i) else {
                data.extend((0..part.min(64)).map(|_| random.bits() as u8));
                return;
            };
            let end = start + data[start..].iter().take_while(|b| b.is_ascii_digit()).count();
            let numbers =
                ["0", "-1", "4294967295", "4294967296", "18446744073709551616", "1e39", "nan", "inf", "100000000", ""];
            let which = below(random, numbers.len());
            drop(data.splice(start..end, numbers[which].bytes()));
        }
    }
}
