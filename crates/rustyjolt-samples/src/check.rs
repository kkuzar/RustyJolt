// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Compares a sample with the golden file of C++, `oracle/samples/golden/{f,d}/<class>.jsh`.

use crate::{Create, Entry, KeyScript, Port, Runner, SampleContext, find};
use rustyjolt_core::{HASH_SEED, JobSystemThreadPool, hash_bytes};
use rustyjolt_debug::{Command, DebugRenderer, DebugRendererRecorder};
use rustyjolt_math::Vec3;
use rustyjolt_physics::{BodyDrawSettings, EPhysicsUpdateError, PhysicsScene, PhysicsSystem, StateRecorder};
use rustyjolt_stream::BinaryState;
use std::path::{Path, PathBuf};
use std::sync::Arc;

/// The frames of a golden file.
pub const NUM_FRAMES: u32 = 600;
/// The frames that run with 4 threads.
const NUM_FRAMES_THREADS: u32 = 120;
/// The frames that share one hash of the picture.
const PICTURE_FRAMES: u32 = 10;

fn oracle_folder() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../oracle/samples")
}

/// The folder with the golden files of this precision.
pub fn golden_folder() -> PathBuf {
    oracle_folder().join("golden").join(if cfg!(feature = "double-precision") { "d" } else { "f" })
}

fn keys() -> Result<KeyScript, String> {
    let path = oracle_folder().join("keys.txt");
    let keys = std::fs::read_to_string(&path).map_err(|e| format!("{}: {e}", path.display()))?;
    KeyScript::parse(&keys)
}

/// Runs a sample from its start and gives the state and the drawing of each frame to `frame`, until it fails.
pub fn run(
    create: Create,
    num_frames: u32,
    num_threads: usize,
    with_world: bool,
    mut frame: impl FnMut(u32, &[u8], &[u8]) -> Result<(), String>,
) -> Result<(), String> {
    let keys = keys()?;
    let pool = JobSystemThreadPool::new(Some(num_threads.saturating_sub(1))).map_err(|e| e.to_string())?;
    let renderer = Arc::new(DebugRendererRecorder::new());
    let mut runner = Runner::new(create, pool.job_system(), renderer.clone()).map_err(|e| e.to_string())?;
    for index in 0..num_frames {
        let error = runner.step(keys.at(index), |context| {
            if with_world {
                draw_world(context);
            }
        });
        renderer.end_frame();
        (&*renderer as &dyn DebugRenderer).next_frame();
        let state = state(&runner, error).map_err(|e| format!("Cannot save the state: {e}"))?;
        let drawing =
            without_negative_zeros(&renderer.take_bytes()).map_err(|e| format!("Cannot read the drawing: {e}"))?;
        frame(index, &state, &drawing)?;
    }
    Ok(())
}

/// The bodies and constraints, as `SamplesApp` draws them with its default settings.
fn draw_world(context: &SampleContext) {
    let renderer = &*context.renderer;
    context.system.draw_bodies(&BodyDrawSettings::default(), renderer, None);
    context.system.draw_constraints(renderer);
    context.system.draw_constraint_limits(renderer);
}

/// Removes the sign of zeros in the bounds of the meshes, because in C++ it is not the same on arm64 and x86.
fn without_negative_zeros(mut drawing: &[u8]) -> std::io::Result<Vec<u8>> {
    let mut result = Vec::with_capacity(drawing.len());
    while let Some(mut command) = Command::read(&mut drawing)? {
        if let Command::Geometry { bounds, .. } = &mut command {
            bounds.min += Vec3::zero();
            bounds.max += Vec3::zero();
        }
        command.write(&mut result);
    }
    Ok(result)
}

/// What a frame draws, without the meshes that are new in it.
fn last_frame(mut drawing: &[u8]) -> std::io::Result<Vec<u8>> {
    let mut result = Vec::new();
    while let Some(command) = Command::read(&mut drawing)? {
        if matches!(command, Command::EndFrame(_)) {
            command.write(&mut result);
        }
    }
    Ok(result)
}

/// Writes `snapshot.bin` in the current folder for `LoadSnapshotTest`: the world of `SimpleTest` after all frames, as the
/// program of C++ does.
pub fn write_snapshot() -> Result<(), String> {
    let create = find("SimpleTest").and_then(Entry::create).ok_or("SimpleTest is not ported")?;
    let pool = JobSystemThreadPool::new(Some(0)).map_err(|e| e.to_string())?;
    let renderer = Arc::new(DebugRendererRecorder::new());
    let mut runner = Runner::new(create, pool.job_system(), renderer).map_err(|e| e.to_string())?;
    for _ in 0..NUM_FRAMES {
        runner.step(Default::default(), |_| ());
    }
    save_snapshot(&runner.context().system)
}

/// Writes a world to `snapshot.bin` in the current folder. C++: `SamplesApp::TakeSnapshot`.
pub fn save_snapshot(system: &PhysicsSystem) -> Result<(), String> {
    let mut scene = PhysicsScene::default();
    scene.from_physics_system(system).map_err(|e| format!("{e:?}"))?;
    let mut data = Vec::new();
    scene.save_binary_state(&mut data, true, true).map_err(|e| e.to_string())?;
    std::fs::write("snapshot.bin", data).map_err(|e| format!("snapshot.bin: {e}"))
}

/// The bytes of a step of `jolt-oracle trace` without callbacks, then what the sample saves.
fn state(runner: &Runner, error: EPhysicsUpdateError) -> std::io::Result<Vec<u8>> {
    let system = &runner.context().system;
    let (mut num_bodies, mut bodies) = (0_u32, Vec::new());
    for id in system.get_bodies() {
        let lock = system.get_body_lock_interface().read(id);
        let Some(body) = lock.as_ref().map(|lock| lock.body()).filter(|body| body.is_in_broad_phase()) else {
            continue;
        };
        num_bodies += 1;
        id.save_binary_state(&mut bodies)?;
        u32::from(body.can_be_kinematic_or_dynamic()).save_binary_state(&mut bodies)?;
        let bounds = body.get_world_space_bounds();
        [bounds.min, bounds.max].save_binary_state(&mut bodies)?;
    }
    let mut stream = StateRecorder::default();
    [error.0, num_bodies].save_binary_state(&mut stream)?;
    u8::save_elements(&bodies, &mut stream)?;
    0_u32.save_binary_state(&mut stream)?;
    HASH_SEED.save_binary_state(&mut stream)?;
    runner.save_state(&mut stream)?;
    runner.sample().record_state(&mut stream)?;
    Ok(stream.get_data().to_vec())
}

/// Makes what a sample needs in the current folder: the world of `SimpleTest` for `LoadSnapshotTest`, and for `HairTest`
/// the grooms that `jolt-samples` makes too.
pub fn prepare(class: &str) -> Result<(), String> {
    match class {
        "LoadSnapshotTest" => write_snapshot(),
        "HairTest" => std::env::current_dir()
            .and_then(|folder| crate::hair::use_test_grooms(&folder))
            .map_err(|e| format!("Cannot write the test grooms: {e}")),
        _ => Ok(()),
    }
}

/// Compares a sample with its golden file: 600 frames with 1 thread, the same with the bodies and constraints drawn
/// too, then the state of 120 frames with 4 threads. The error has the first frame that differs. A sample without code
/// or without a golden file is an error too.
pub fn check(entry: &Entry) -> Result<(), String> {
    let (create, with_drawing) = match entry.port {
        Port::Equal(create) => (create, true),
        Port::State(create, _) => (create, false),
        Port::Missing => return Err("not ported".into()),
        Port::NoGolden(_, reason) => return Err(format!("no golden file: {reason}")),
    };
    let path = golden_folder().join(entry.class).with_extension("jsh");
    let bytes = std::fs::read(&path).map_err(|e| format!("{}: {e}", path.display()))?;
    let (hashes, rest) = bytes.strip_prefix(b"JSH1").unwrap_or_default().as_chunks::<4>();
    if hashes.len() != (2 * NUM_FRAMES + NUM_FRAMES / PICTURE_FRAMES) as usize || !rest.is_empty() {
        return Err(format!("{}: not a golden file", path.display()));
    }
    let compare = |what, index: u32, golden: u32, data: &[u8]| {
        let hash = hash_bytes(data, HASH_SEED) as u32;
        let golden = u32::from_le_bytes(hashes[golden as usize]);
        if hash == golden { Ok(()) } else { Err(format!("the {what} of frame {index} differs from C++")) }
    };
    run(create, NUM_FRAMES, 1, false, |index, state, drawing| {
        compare("state", index, index, state)?;
        if with_drawing { compare("drawing", index, NUM_FRAMES + index, drawing) } else { Ok(()) }
    })?;
    if with_drawing {
        // One hash for each ten frames, of their 8 byte hashes
        let mut frames = Vec::new();
        run(create, NUM_FRAMES, 1, true, |index, state, drawing| {
            compare("state with the world drawn", index, index, state)?;
            frames.extend(hash_bytes(drawing, HASH_SEED).to_le_bytes());
            if frames.len() < 8 * PICTURE_FRAMES as usize {
                return Ok(());
            }
            let first = index + 1 - PICTURE_FRAMES;
            let golden = 2 * NUM_FRAMES + first / PICTURE_FRAMES;
            let result = compare("picture of the world", first, golden, &frames);
            frames.clear();
            result
        })?;
    }
    run(create, NUM_FRAMES_THREADS, 4, false, |index, state, _| compare("state with 4 threads", index, index, state))?;
    if NOT_REPEATABLE.contains(&entry.class) || !create().is_deterministic() {
        return Ok(());
    }
    check_restore(create, !DRAWING_NOT_REPEATABLE.contains(&entry.class))
}

/// Samples that C++ calls deterministic, but whose run after a restore differs from the run before it in C++ too. The
/// states of both were compared byte for byte.
const NOT_REPEATABLE: [&str; 5] = [
    "CharacterGatheringTest",
    "ConstraintVsCOMChangeTest",
    "MutableCompoundShapeTest",
    "SoftBodyCosseratRodConstraintTest",
    "TankTest",
];

/// Samples whose states repeat after a restore, but whose drawing does not, in C++ too: they draw what they do not save.
const DRAWING_NOT_REPEATABLE: [&str; 14] = [
    "BroadPhaseInsertionTest",
    "ConvexHullShrinkTest",
    "ConvexHullTest",
    "HairCollisionTest",
    "HairGravityPreloadTest",
    "HairTest",
    "InteractivePairsTest",
    "ModifyMassTest",
    "MotorcycleTest",
    "ShapeFilterTest",
    "SimCollideBodyVsBodyTest",
    "SoftBodyCustomUpdateTest",
    "VehicleConstraintTest",
    "VehicleStressTest",
];

/// Why [`check`] does not compare a restore of this sample, if it does not.
pub fn restore_note(entry: &Entry) -> Option<&'static str> {
    let create = entry.create()?;
    if NOT_REPEATABLE.contains(&entry.class) {
        Some("restore not compared: C++ differs too")
    } else {
        let drawing = DRAWING_NOT_REPEATABLE.contains(&entry.class);
        let drawing = drawing.then_some("drawing after a restore not compared: C++ differs too");
        if create().is_deterministic() { drawing } else { Some("restore not compared: not deterministic") }
    }
}

/// Saves the state, runs on, restores it and runs the same frames again, which must give the same states and draw the same.
/// No golden file sees `restore_state` of a sample. C++ has "Check Determinism" for the states, and skips the same samples.
fn check_restore(create: Create, with_drawing: bool) -> Result<(), String> {
    /// The frames at which the state is saved, and how many run before it is restored.
    const SAVES: [u32; 3] = [100, 250, 400];
    const FRAMES: u32 = 70;

    let keys = keys()?;
    let pool = JobSystemThreadPool::new(Some(0)).map_err(|e| e.to_string())?;
    let renderer = Arc::new(DebugRendererRecorder::new());
    let mut runner = Runner::new(create, pool.job_system(), renderer.clone()).map_err(|e| e.to_string())?;
    let step = |runner: &mut Runner, index| {
        runner.step(keys.at(index), |_| ());
        renderer.end_frame();
        (&*renderer as &dyn DebugRenderer).next_frame();
        let drawing = last_frame(&renderer.take_bytes()).map_err(|e| format!("Cannot read the drawing: {e}"))?;
        let mut state = StateRecorder::default();
        runner.save_state(&mut state).map_err(|e| format!("Cannot save the state: {e}"))?;
        Ok::<_, String>((state, drawing))
    };
    let mut index = 0;
    for save in SAVES {
        while index < save {
            step(&mut runner, index)?;
            index += 1;
        }
        let mut saved = StateRecorder::default();
        runner.save_state(&mut saved).map_err(|e| format!("Cannot save the state: {e}"))?;
        let frames = save..save + FRAMES;
        let first = frames.clone().map(|i| step(&mut runner, i)).collect::<Result<Vec<_>, _>>()?;
        runner.restore_state(&mut saved).map_err(|e| format!("Cannot restore the state of frame {save}: {e}"))?;
        for (i, first) in frames.zip(first) {
            let (state, drawing) = step(&mut runner, i)?;
            let what = if !state.is_equal(&first.0) {
                "state"
            } else if with_drawing && drawing != first.1 {
                "drawing"
            } else {
                continue;
            };
            return Err(format!("the {what} of frame {i} differs after the state of frame {save} is restored"));
        }
        index = save + FRAMES;
    }
    Ok(())
}
