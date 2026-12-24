// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `check` must find each difference, and the state has all bodies that C++ writes.

use rustyjolt_core::JobSystemThreadPool;
use rustyjolt_debug::*;
use rustyjolt_geometry::AABox;
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_samples::*;
use rustyjolt_stream::BinaryState;
use std::sync::Arc;

/// SimpleTest with a mistake.
struct Wrong {
    sample: Box<dyn Sample>,
    draws: bool,
    needs_one_thread: bool,
    has_threads: bool,
    /// Draws the constraints larger: only the picture of the world has that.
    large_constraints: bool,
}

fn wrong(draws: bool, needs_one_thread: bool) -> Box<dyn Sample> {
    let sample = find("SimpleTest").unwrap().create().unwrap()();
    Box::new(Wrong { sample, draws, needs_one_thread, has_threads: false, large_constraints: false })
}

impl Sample for Wrong {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        self.has_threads = context.jobs.max_concurrency() > 1;
        self.sample.initialize(context)?;
        if self.large_constraints {
            for id in context.system.get_constraints() {
                context.system.with_constraint(id, |constraint| constraint.base_mut().draw_constraint_size = 2.0);
            }
        }
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        self.sample.pre_physics_update(context, params);
        if self.draws {
            context.renderer.draw_line(RVec3::zero(), RVec3::zero(), Color::WHITE);
        }
    }

    fn save_state(&self, _: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        if self.needs_one_thread && self.has_threads { 1_u32.save_binary_state(stream) } else { Ok(()) }
    }
}

#[test]
fn check_finds_a_wrong_drawing_and_a_wrong_state() {
    let check = |port| check::check(&Entry { port, ..*find("SimpleTest").unwrap() });
    assert_eq!(check(Port::Equal(|| wrong(false, false))), Ok(()));
    assert_eq!(check(Port::State(|| wrong(true, false), "draws a line")), Ok(()));
    assert_eq!(check(Port::Equal(|| wrong(true, false))), Err("the drawing of frame 0 differs from C++".into()));
    let error = "the state with 4 threads of frame 0 differs from C++";
    assert_eq!(check(Port::Equal(|| wrong(false, true))), Err(error.into()));
}

#[test]
fn check_finds_a_wrong_picture_of_the_world() {
    fn large() -> Box<dyn Sample> {
        let sample = find("HingeConstraintTest").unwrap().create().unwrap()();
        let (draws, needs_one_thread, has_threads) = (false, false, false);
        Box::new(Wrong { sample, draws, needs_one_thread, has_threads, large_constraints: true })
    }
    let check = check::check(&Entry { port: Port::Equal(large), ..*find("HingeConstraintTest").unwrap() });
    assert_eq!(check, Err("the picture of the world of frame 0 differs from C++".into()));
}

/// `Main.cpp` writes the bodies in the broad phase, with a flag for those that have motion properties.
#[test]
fn the_state_has_the_bodies_of_the_broad_phase() {
    struct Bodies;
    impl Sample for Bodies {
        fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
            let motion = EMotionType::Static;
            let (position, rotation) = (RVec3::zero(), Quat::identity());
            let shape = SphereShape::new(1.0, None)?;
            let mut settings = BodyCreationSettings::new(shape, position, rotation, motion, layers::NON_MOVING);
            let bodies = context.body_interface();
            bodies.create_and_add_body(&settings, EActivation::DontActivate)?;
            bodies.create_body(&settings)?;
            settings.allow_dynamic_or_kinematic = true;
            bodies.create_and_add_body(&settings, EActivation::DontActivate)?;
            Ok(())
        }
    }
    let run = check::run(
        || Box::new(Bodies),
        1,
        1,
        false,
        |_, state, _| {
            let numbers = state.as_chunks::<4>().0.iter().map(|bytes| u32::from_le_bytes(*bytes)).collect::<Vec<_>>();
            // The error and the number of bodies, then for each body its ID, the flag and the bounds
            assert_eq!(numbers[..2], [0, 2]);
            assert_eq!([numbers[2] & 0xffff, numbers[3], numbers[10] & 0xffff, numbers[11]], [0, 0, 2, 1]);
            Ok(())
        },
    );
    assert_eq!(run, Ok(()));
}

/// As `Recorder` of `Main.cpp`.
#[test]
fn the_bounds_of_a_mesh_have_no_negative_zero() {
    struct Mesh;
    impl Sample for Mesh {
        fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
            let batch = context.renderer.create_triangle_batch(&[]);
            let zero = Vec3::replicate(-0.0);
            let geometry = Arc::new(Geometry::with_batch(batch, AABox::new(zero, zero)));
            let instance = GeometryInstance {
                model_matrix: RMat44::identity(),
                world_space_bounds: geometry.bounds,
                lod_scale_sq: 1.0,
                model_color: Color::WHITE,
                cull_mode: CullMode::Off,
                cast_shadow: CastShadow::Off,
                draw_mode: DrawMode::Solid,
            };
            context.renderer.draw_geometry_with_bounds(&instance, &geometry);
            Ok(())
        }
    }
    let run = check::run(
        || Box::new(Mesh),
        1,
        1,
        false,
        |_, _, mut drawing| {
            let mut last = None;
            while let Some(command) = Command::read(&mut drawing).unwrap() {
                if let Command::Geometry { bounds, .. } = command {
                    last = Some([bounds.min, bounds.max]);
                }
            }
            assert_eq!(last.unwrap().map(|v| v.get_x().to_bits()), [0, 0]);
            Ok(())
        },
    );
    assert_eq!(run, Ok(()));
}

/// The switches of the menu "Draw Character Virtual" reach each character, also after `restart`.
#[test]
fn the_characters_draw_their_supporting_volumes() {
    // The bytes of the first frame, and of the start after it
    let drawn = |class, supporting_volume| {
        let create = find(class).unwrap().create().unwrap();
        let pool = JobSystemThreadPool::new(Some(0)).unwrap();
        let renderer = Arc::new(DebugRendererRecorder::new());
        let mut runner = Runner::new(create, pool.job_system(), renderer.clone()).map_err(|e| e.to_string()).unwrap();
        runner.draw_switches.supporting_volume = supporting_volume;
        runner.step(Keyboard::default(), |_| ());
        renderer.end_frame();
        let runner = runner.restart().map_err(|e| e.to_string()).unwrap();
        assert_eq!(runner.draw_switches.supporting_volume, supporting_volume);
        renderer.take_bytes().len()
    };
    let growth = |class| drawn(class, true) - drawn(class, false);
    let one = growth("CharacterPlanetTest");
    assert!(one > 0);
    for (class, count) in [("CharacterSpaceShipTest", 1), ("CharacterTest", 2), ("CharacterVirtualTest", 3)] {
        assert_eq!(growth(class), count * one, "{class}");
    }
}
