// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Paths of the user, paths with few points, and saved paths that are wrong.

#[path = "common/physics_test_context.rs"]
mod physics_test_context;
#[path = "cpp/test_layers.rs"]
#[allow(dead_code)]
mod test_layers;

use physics_test_context::PhysicsTestContext;
use rustyjolt_math::{Quat, RVec3, Vec3};
use rustyjolt_physics::*;
use rustyjolt_stream::*;
use std::io::{ErrorKind, Result, Write};
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::Arc;

/// The X axis from 0 to 10, or a panic.
#[derive(Default)]
struct Line {
    panics: bool,
}

rtti!(Line, "Line": dyn PathConstraintPath {});

impl BinaryState for Line {
    fn save_binary_state(&self, _: &mut dyn Write) -> Result<()> {
        Ok(())
    }

    fn restore_binary_state(&mut self, _: &mut StreamIn) -> Result<()> {
        Ok(())
    }
}

impl PathConstraintPath for Line {
    fn get_path_max_fraction(&self) -> f32 {
        10.0
    }

    fn get_closest_point(&self, position: Vec3, hint: f32) -> f32 {
        assert!(!self.panics, "a panic of the test");
        // The hint is the fraction of the last step
        assert!((hint - rustyjolt_math::clamp(position.get_x(), 0.0, 10.0)).abs() < 1.0, "{hint} {position:?}");
        rustyjolt_math::clamp(position.get_x(), 0.0, 10.0)
    }

    fn get_point_on_path(&self, fraction: f32) -> PathPoint {
        let [tangent, normal, binormal] = [Vec3::axis_x(), Vec3::axis_y(), -Vec3::axis_z()];
        PathPoint { position: fraction * tangent, tangent, normal, binormal }
    }

    fn is_looping(&self) -> bool {
        false
    }
}

fn hermite(is_looping: bool, points: usize) -> PathConstraintPathHermite {
    let mut path = PathConstraintPathHermite { is_looping, ..Default::default() };
    for n in 0..points {
        let position = Vec3::new(4.0 * n as f32, 0.0, 0.0);
        path.add_point(position, Vec3::new(4.0, 0.0, 0.0), Vec3::axis_y());
    }
    path
}

/// A sphere on a path that is fixed to the world.
fn world(path: Arc<dyn PathConstraintPath>) -> (PhysicsTestContext, BodyID, ConstraintId) {
    let c = PhysicsTestContext::new(1.0 / 60.0, 1);
    c.zero_gravity();
    let position = RVec3::zero();
    let body = c.create_sphere(
        position,
        0.5,
        EMotionType::Dynamic,
        EMotionQuality::Discrete,
        test_layers::layers::MOVING,
        EActivation::Activate,
    );
    let settings = PathConstraintSettings { path: Some(path), ..Default::default() };
    let constraint = c.create_constraint(BodyID::INVALID, body, &settings);
    (c, body, constraint)
}

fn fraction(c: &PhysicsTestContext, id: ConstraintId) -> f32 {
    c.system.with_constraint_as(id, |c: &mut PathConstraint| c.get_path_fraction()).unwrap()
}

#[test]
fn a_path_of_the_user() {
    let (c, body, id) = world(Arc::new(Line { panics: false }));
    c.system.get_body_interface().set_linear_velocity(body, Vec3::new(20.0, 0.0, 0.0));
    c.simulate(1.0, || {});
    let position = c.system.get_body_interface().get_center_of_mass_position(body);
    // The end of the path stops the sphere
    assert!((position.get_x() - 10.0).abs() < 0.1, "{position:?}");
    assert!((fraction(&c, id) - 10.0).abs() < 0.1);
    assert!(c.system.with_constraint_as(id, |c: &mut PathConstraint| c.get_path().is_some()).unwrap());
}

#[test]
fn a_path_that_panics_ends_the_update() {
    let (c, _, id) = world(Arc::new(Line { panics: false }));
    c.simulate_single_step();
    let replace = |panics| {
        let path: Arc<dyn PathConstraintPath> = Arc::new(Line { panics });
        c.system.with_constraint_and_bodies(id, |c: &mut PathConstraint, a, b| c.set_path(Some(path), 0.0, a, b))
    };
    replace(true).unwrap();
    assert!(catch_unwind(AssertUnwindSafe(|| c.simulate_single_step())).is_err());
    replace(false).unwrap();
    assert_eq!(c.simulate_single_step(), EPhysicsUpdateError::NONE);
}

#[test]
fn without_a_path_nothing_happens() {
    let (c, body, id) = world(Arc::new(Line { panics: false }));
    c.system.with_constraint_and_bodies(id, |c: &mut PathConstraint, a, b| c.set_path(None, 2.0, a, b)).unwrap();
    c.system.get_body_interface().set_linear_velocity(body, Vec3::new(0.0, 1.0, 0.0));
    c.simulate_single_step();
    assert_eq!(c.system.get_body_interface().get_linear_velocity(body).get_x(), 0.0);
    assert!(c.system.get_body_interface().get_center_of_mass_position(body).get_y() > 0.0);
    assert_eq!(fraction(&c, id), 2.0);

    // The constraint does not wake up the other body
    let sleeping = c.create_sphere(
        RVec3::new(0.0, 0.0, 5.0),
        0.5,
        EMotionType::Dynamic,
        EMotionQuality::Discrete,
        test_layers::layers::MOVING,
        EActivation::DontActivate,
    );
    let settings = PathConstraintSettings::default();
    c.create_constraint(body, sleeping, &settings);
    c.simulate_single_step();
    assert!(!c.system.get_body_interface().is_active(sleeping));
}

/// C++ reads outside of the array with these. A loop of 1 point goes to and from it, so it has places without a tangent.
#[test]
fn paths_with_few_points() {
    for (is_looping, points) in [(false, 0), (true, 0), (false, 1)] {
        let path = hermite(is_looping, points);
        assert_eq!(path.get_path_max_fraction(), 0.0);
        assert_eq!(path.get_closest_point(Vec3::new(1.0, 1.0, 0.0), 0.0), 0.0);
        for fraction in [-1.5e9, -1.5, 0.0, 0.5, 7.0] {
            path.get_point_on_path(fraction);
        }
        let (c, _, _) = world(Arc::new(path));
        assert_eq!(c.simulate_single_step(), EPhysicsUpdateError::NONE);
    }
    let path = hermite(true, 1);
    assert_eq!(path.get_path_max_fraction(), 1.0);
    assert_eq!(path.get_point_on_path(-7.0).position, Vec3::zero());
}

#[test]
fn state_and_settings() {
    let (c, _, id) = world(Arc::new(hermite(false, 3)));
    c.simulate_single_step();
    c.system.with_constraint(id, |constraint| {
        assert!(constraint.get_constraint_settings().is_none());
        let mut state = StateRecorder::default();
        constraint.save_state(&mut state).unwrap();
        // The motor settings are after `enabled`, 8 impulses and the friction. 3 bytes of padding follow the mode
        let at = 1 + 4 * (2 + 1 + 1 + 2 + 3) + 4;
        assert_eq!(state.get_data()[at..at + 4], [0, 0, 0, 0]);
        for (offset, value, ok) in [(1, 0xff, true), (0, 3, false)] {
            let mut data = state.get_data().to_vec();
            data[at + offset] = value;
            let mut other = StateRecorder::default();
            other.write_all(&data).unwrap();
            assert_eq!(constraint.restore_state(&mut other).is_ok(), ok, "{offset}");
        }
    });
}

fn restore(mut data: &[u8]) -> Result<Arc<dyn ConstraintSettings>> {
    let mut factory = Factory::default();
    assert!(factory.register(PathConstraintSettings::RTTI) && factory.register(PathConstraintPathHermite::RTTI));
    restore_constraint_settings(&mut StreamIn::new(&mut data, &factory))
}

fn save(settings: &dyn ConstraintSettings) -> Result<Vec<u8>> {
    let mut data = Vec::new();
    settings.save_binary_state(&mut data)?;
    Ok(data)
}

fn saved(path: PathConstraintPathHermite) -> Vec<u8> {
    let settings = PathConstraintSettings {
        path: Some(Arc::new(path)),
        path_rotation: Quat::rotation(Vec3::axis_y(), 0.5),
        ..Default::default()
    };
    save(&settings).unwrap()
}

#[test]
fn saved_settings() {
    assert_eq!(save(&PathConstraintSettings::default()).unwrap_err().kind(), ErrorKind::InvalidInput);
    for (is_looping, points, ok) in [(false, 1, false), (false, 2, true), (true, 0, false), (true, 1, true)] {
        let data = saved(hermite(is_looping, points));
        let restored = restore(&data);
        assert_eq!(restored.is_ok(), ok, "{is_looping} {points}");
        if let Ok(settings) = restored {
            assert_eq!(save(&*settings).unwrap(), data);
        }
    }

    let data = saved(hermite(false, 2));
    for length in 0..data.len() {
        assert_eq!(restore(&data[..length]).err().unwrap().kind(), ErrorKind::UnexpectedEof, "{length}");
    }
    for at in 0..data.len() {
        for value in 0..=255 {
            let mut data = data.clone();
            data[at] = value;
            if let Ok(settings) = restore(&data) {
                save(&*settings).unwrap();
            }
        }
    }
}

/// The names of C++ in an ObjectStream file.
#[test]
fn object_stream() {
    let mut factory = Factory::default();
    for class in [PathConstraintSettings::RTTI, PathConstraintPathHermite::RTTI, PathConstraintPathHermitePoint::RTTI] {
        assert!(factory.register(class));
    }
    let settings = PathConstraintSettings { path: Some(Arc::new(hermite(false, 2))), ..Default::default() };
    for stream_type in [EStreamType::Text, EStreamType::Binary] {
        let mut data = Vec::new();
        write_object(&settings, stream_type, &mut data).unwrap();
        let restored = read_object::<PathConstraintSettings>(data.as_slice(), &factory).unwrap();
        assert_eq!(save(&*restored).unwrap(), save(&settings).unwrap());
    }
}
