// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `PerformanceTest` of Jolt, with the scenes that are ported: the same options, output and hashes. Without the debug
//! renderer (`-r`). The option `-p` needs the feature `profile` and writes trace events, not a web page.

#[path = "../../rustyjolt-physics/tests/common/scene.rs"]
#[allow(dead_code)] // Only the scenes, without the traces
mod scene;
mod scenes;

use rustyjolt_core::hash_bytes;
use rustyjolt_physics::{EMotionQuality, EPhysicsUpdateError, EStateRecorderState, PhysicsSystem, StateRecorder};
use std::fs::File;
use std::io::{Read, Write};
use std::process::ExitCode;
use std::time::{Duration, Instant};

const USAGE: &str = "Usage:
-s=<scene>: Select scene (Ragdoll, ConvexVsMesh, ConvexHullPile, Pyramid, LargeMesh, MaxBodies, HighSpeed,
            CharacterVirtual), or <name>.scene for a file of oracle/scenes
-i=<num physics steps>: Number of physics steps to simulate (default 500)
-q=<quality>: Test only with specified quality (Discrete, LinearCast)
-t=<num threads>: Test only with N threads (default is to iterate over 1 .. num hardware threads)
-t=max: Test with the number of threads available on the system
-p: Write a profile of each 100th step (needs the feature `profile`), for https://ui.perfetto.dev
-f: Record per frame timings
-no_sleep: Disable sleeping
-rs: Record state
-vs: Validate state
-validate_hash=<hash>: Validate hash (return 0 if successful, 1 if failed)
-repeat=<num>: Repeat all tests <num> times";

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(message) => {
            println!("{message}");
            ExitCode::FAILURE
        }
    }
}

fn run() -> Result<(), String> {
    let (mut selected, mut file) = (None, None);
    let max_threads = std::thread::available_parallelism().map_or(1, |n| n.get());
    let (mut qualities, mut threads) = (vec!["Discrete", "LinearCast"], (1..=max_threads).collect());
    let (mut num_steps, mut repeat, mut validate_hash) = (500, 1, None);
    let mut profile = false;
    let (mut no_sleep, mut per_frame, mut record, mut validate) = (false, false, false, false);
    for arg in std::env::args().skip(1) {
        let (name, value) = arg.split_once('=').unwrap_or((&arg, ""));
        let number = || value.parse::<usize>().map_err(|e| format!("{arg}: {e}"));
        match name {
            "-s" if value.ends_with(".scene") => file = value.strip_suffix(".scene").map(String::from),
            "-s" => selected = Some(*scenes::SCENES.iter().find(|(name, _)| *name == value).ok_or("Invalid scene")?),
            "-i" => num_steps = number()?,
            "-q" => qualities.retain(|quality| *quality == value),
            "-t" if value == "max" => threads = vec![max_threads],
            "-t" if value == "0" => {} // All numbers, as in C++
            "-t" => threads = vec![number()?],
            "-no_sleep" => no_sleep = true,
            "-p" if cfg!(feature = "profile") => profile = true,
            "-p" => return Err("-p needs a build with `--features profile`".into()),
            "-f" => per_frame = true,
            "-rs" => record = true,
            "-vs" => validate = true,
            "-validate_hash" => validate_hash = Some(value.to_string()),
            "-repeat" => repeat = number()?,
            "-h" => {
                println!("{USAGE}");
                return Ok(());
            }
            _ => return Err(format!("Invalid option {arg}\n{USAGE}")),
        }
    }
    if qualities.is_empty() {
        return Err("Invalid quality".into());
    }

    let precision = if cfg!(feature = "double-precision") { "Double" } else { "Single" };
    println!("{precision} precision {} (Cross Platform Deterministic)", std::env::consts::ARCH);
    // Without `-s`, C++ runs Ragdoll
    let (name, load) = selected.unwrap_or(scenes::SCENES[0]);
    let title = if name == "LargeMesh" { "LargeMeshScene" } else { name };
    println!("Running scene: {}", file.as_deref().unwrap_or(title));
    let start_scene = file.map_or_else(load, scenes::file);
    println!("Motion Quality, Thread Count, Steps / Second, Hash");
    for _ in 0..repeat {
        for quality in &qualities {
            for &num_threads in &threads {
                let motion_quality = match *quality {
                    "Discrete" => EMotionQuality::Discrete,
                    _ => EMotionQuality::LinearCast,
                };
                let scenes::World { mut scene, mut characters } = start_scene(motion_quality);
                let jobs = scene::jobs(num_threads.min(scene.max_threads));
                if no_sleep {
                    disable_sleep(&scene.system);
                }
                scene.system.optimize_broad_phase().map_err(|e| format!("{e:?}"))?;

                let quality_lower = quality.to_lowercase();
                let open = |write, name: String| {
                    let file = if write { File::create(&name) } else { File::open(&name) };
                    file.map_err(|e| format!("{name}: {e}"))
                };
                let state_name = format!("state_{quality_lower}.bin");
                let mut state_file = if record || validate { Some(open(record, state_name)?) } else { None };
                let mut times = Vec::with_capacity(num_steps);
                for step in 0..num_steps {
                    let profile = profile && step % 100 == 0;
                    if profile {
                        start_profile();
                    }
                    let start = Instant::now();
                    if let Some(characters) = &mut characters {
                        characters.update(&scene.system, 1.0 / 60.0);
                    }
                    let error = scene.update(step, &jobs);
                    times.push(start.elapsed());
                    if profile {
                        let mut file = open(true, format!("profile_{quality_lower}_th{num_threads}_it{step}.json"))?;
                        file.write_all(end_profile().as_bytes()).map_err(|e| e.to_string())?;
                    }
                    assert_eq!(error, EPhysicsUpdateError::NONE);
                    if let Some(file) = &mut state_file {
                        let check = if record { record_state } else { validate_state };
                        check(&scene.system, file).map_err(|e| format!("State of step {step}: {e}"))?;
                    }
                }
                if per_frame {
                    let lines = times.iter().enumerate().map(|(i, t)| format!("{i}, {}\n", 1.0e3 * t.as_secs_f64()));
                    let text = "Frame, Time (ms)\n".to_string() + &lines.collect::<String>();
                    let mut file = open(true, format!("per_frame_{quality_lower}_th{num_threads}.csv"))?;
                    file.write_all(text.as_bytes()).map_err(|e| e.to_string())?;
                }

                let mut hash = hash(&scene.system);
                if let Some(characters) = &characters {
                    characters.update_hash(&mut hash);
                }
                let hash = format!("0x{hash:x}");
                let speed = num_steps as f64 / times.iter().sum::<Duration>().as_secs_f64();
                println!("{quality}, {num_threads}, {speed:.6}, {hash}");
                if let Some(expected) = validate_hash.as_ref().filter(|expected| **expected != hash) {
                    return Err(format!("Fail hash validation. Was: {hash}, expected: {expected}"));
                }
            }
        }
    }
    Ok(())
}

#[cfg(feature = "profile")]
fn start_profile() {
    rustyjolt_core::profiler::start();
}

/// The profile since [`start_profile`].
#[cfg(feature = "profile")]
fn end_profile() -> String {
    rustyjolt_core::profiler::stop();
    rustyjolt_core::profiler::next_frame().to_json()
}

#[cfg(not(feature = "profile"))]
fn start_profile() {}

#[cfg(not(feature = "profile"))]
fn end_profile() -> String {
    String::new()
}

fn disable_sleep(system: &PhysicsSystem) {
    for id in system.get_bodies() {
        let mut lock = system.get_body_lock_interface().write(id).unwrap();
        let body = lock.body();
        if !body.as_ref().is_static() {
            body.as_step().set_allow_sleeping(false);
        }
    }
}

/// The hash of the positions and rotations of all bodies.
fn hash(system: &PhysicsSystem) -> u64 {
    let interface = system.get_body_interface();
    system.get_bodies().into_iter().fold(hash_bytes(&[], 0xcbf2_9ce4_8422_2325), |hash, id| {
        let (position, rotation) = (interface.get_position(id), interface.get_rotation(id));
        let hash = (0..3).fold(hash, |hash, i| hash_bytes(&position[i].to_le_bytes(), hash));
        [rotation.get_x(), rotation.get_y(), rotation.get_z(), rotation.get_w()]
            .iter()
            .fold(hash, |hash, value| hash_bytes(&value.to_le_bytes(), hash))
    })
}

/// Writes the size of the state and the state.
fn record_state(system: &PhysicsSystem, file: &mut File) -> std::io::Result<()> {
    let mut recorder = StateRecorder::default();
    system.save_state(&mut recorder, EStateRecorderState::ALL, None)?;
    file.write_all(&(recorder.get_data().len() as u32).to_le_bytes())?;
    file.write_all(recorder.get_data())
}

/// Compares the state with what [`record_state`] or C++ wrote.
fn validate_state(system: &PhysicsSystem, file: &mut File) -> std::io::Result<()> {
    let mut size = [0; 4];
    file.read_exact(&mut size)?;
    let mut data = vec![0; u32::from_le_bytes(size) as usize];
    file.read_exact(&mut data)?;
    let mut validator = StateRecorder::default();
    validator.write_all(&data)?;
    validator.is_validating = true;
    system.restore_state(&mut validator, None)
}
