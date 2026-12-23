// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `PhysicsScene` with constraints, and its errors. C++ has no tests of the class; see `golden/scene.rs`.

#[path = "common/pin.rs"]
mod pin;

use pin::{PinSettings, factory, pin, restore, save, scene, system};
use rustyjolt_math::Vec3;
use rustyjolt_physics::*;
use rustyjolt_stream::*;
use std::io::ErrorKind;
use std::sync::Arc;

/// The bodies of the constraints of a system, as indices into its bodies.
fn constraints(system: &PhysicsSystem) -> Vec<[Option<usize>; 2]> {
    let bodies = system.get_bodies();
    let index = |id| bodies.iter().position(|&body| body == id);
    let ids = |c: &mut dyn Constraint| c.as_two_body_constraint().map(|c| [c.get_body1(), c.get_body2()]);
    let all = system.get_constraints().into_iter();
    all.map(|id| system.with_constraint(id, ids).unwrap().unwrap().map(index)).collect()
}

fn indices(scene: &PhysicsScene) -> Vec<(u32, u32, u32)> {
    let priority = |c: &ConnectedConstraint| c.settings.as_ref().unwrap().base().constraint_priority;
    scene.constraints.iter().map(|c| (c.body1, c.body2, priority(c))).collect()
}

#[test]
fn constraints_to_system_and_back() {
    let data = save(&scene());
    let restored = restore(&data).unwrap();
    assert_eq!(save(&restored), data);
    let world = PhysicsScene::FIXED_TO_WORLD;
    assert_eq!(indices(&restored), [(0, 1, 1), (1, world, 2)]);

    let system = system(8);
    restored.create_bodies(&system).unwrap();
    assert_eq!(constraints(&system), [[Some(0), Some(1)], [Some(1), None]]);
    assert_eq!(system.get_num_active_bodies(EBodyType::RigidBody), 2);

    // It adds to what the scene has
    let mut copy = scene();
    copy.constraints.clear();
    copy.from_physics_system(&system).unwrap();
    assert_eq!(copy.bodies.len(), 6);
    assert_eq!(indices(&copy), [(3, 4, 1), (4, world, 2)]);

    // A constraint that is not between two bodies is left out
    let mut other = scene();
    other.constraints[0].settings = Some(Arc::new(PinSettings::default()));
    let other_system = pin::system(8);
    other.create_bodies(&other_system).unwrap();
    let mut copy = PhysicsScene::default();
    copy.from_physics_system(&other_system).unwrap();
    assert_eq!(indices(&copy), [(1, world, 2)]);

    // A constraint of a body that was destroyed
    let id = system.get_bodies()[0];
    system.get_body_interface().remove_body(id);
    system.get_body_interface().destroy_body(id);
    let mut copy = PhysicsScene::default();
    assert_eq!(copy.from_physics_system(&system), Err(PhysicsSceneError::Constraint(0)));
    assert_eq!((copy.bodies.len(), copy.constraints.len()), (2, 0));
}

#[test]
fn empty() {
    let data = save(&PhysicsScene::default());
    assert_eq!(data, [0; 12]);
    let system = system(1);
    restore(&data).unwrap().create_bodies(&system).unwrap();
    assert_eq!(system.get_num_bodies(), 0);
}

#[test]
fn create_errors() {
    let full = system(2);
    assert_eq!(scene().create_bodies(&full), Err(PhysicsSceneError::Body(CreateBodyError::Full)));
    assert_eq!((full.get_num_bodies(), full.get_num_active_bodies(EBodyType::RigidBody)), (2, 2));
    assert!(full.get_bodies().iter().all(|&id| full.get_body_interface().is_added(id)));
    assert!(full.get_constraints().is_empty());

    for (body1, body2) in [(3, 0), (0, 3), (1, 1), (PhysicsScene::FIXED_TO_WORLD, PhysicsScene::FIXED_TO_WORLD)] {
        let mut wrong = scene();
        wrong.add_constraint(pin(3), body1, body2);
        wrong.add_constraint(pin(4), 0, 1);
        let system = system(8);
        assert_eq!(wrong.create_bodies(&system), Err(PhysicsSceneError::Constraint(2)));
        assert_eq!(system.get_constraints().len(), 2);
    }

    let mut wrong = scene();
    wrong.constraints[0].settings = None;
    assert_eq!(wrong.create_bodies(&system(8)), Err(PhysicsSceneError::Constraint(0)));
    let error = wrong.save_binary_state(&mut Vec::new(), true, true).unwrap_err();
    assert_eq!(error.kind(), ErrorKind::InvalidInput);
}

#[test]
fn invalid_shape() {
    let mut wrong = scene();
    wrong.bodies[1].set_shape_settings(Arc::new(SphereShapeSettings::new(-1.0, None)));
    let system = system(8);
    let error = wrong.create_bodies(&system).unwrap_err();
    assert!(matches!(error, PhysicsSceneError::Body(CreateBodyError::Shape(_))), "{error:?}");
    assert_eq!(system.get_num_bodies(), 1);

    wrong = scene();
    let sphere = SphereShape::new(1.0, None).unwrap();
    wrong.bodies[1].set_shape(ScaledShape::new(sphere.into(), Vec3::new(1.0, 2.0, 3.0)).unwrap());
    let other = pin::system(8);
    let error = wrong.create_bodies(&other).unwrap_err();
    assert!(matches!(error, PhysicsSceneError::Body(CreateBodyError::Shape(_))), "{error:?}");
    assert_eq!(other.get_num_bodies(), 1);
    assert!(wrong.fix_invalid_scales());
    wrong.create_bodies(&pin::system(8)).unwrap();

    // The bodies after the wrong one are fixed too
    wrong.bodies[1].set_shape_settings(Arc::new(SphereShapeSettings::new(-1.0, None)));
    let sphere = SphereShape::new(1.0, None).unwrap();
    wrong.bodies[2].set_shape(ScaledShape::new(sphere.into(), Vec3::new(1.0, 2.0, 3.0)).unwrap());
    let is_valid = |b: &BodyCreationSettings| b.get_shape().unwrap().is_valid_scale(Vec3::one());
    assert!(!is_valid(&wrong.bodies[2]));
    assert!(!wrong.fix_invalid_scales());
    assert!(is_valid(&wrong.bodies[2]));
    assert!(wrong.bodies[0].get_shape_settings().is_some(), "a valid shape does not change");
    assert!(wrong.save_binary_state(&mut Vec::new(), true, true).is_err());
    // Without the shapes they are not needed
    wrong.save_binary_state(&mut Vec::new(), false, true).unwrap();
}

#[test]
fn binary_errors() {
    let mut data = save(&scene());
    let at = data.len() - 4;
    data[at] = 1;
    let error = restore(&data).err().unwrap();
    assert_eq!(error.to_string(), "SoftBodyCreationSettings is not ported yet");
}

#[test]
fn object_stream() {
    for stream_type in [EStreamType::Binary, EStreamType::Text] {
        let mut file = Vec::new();
        write_object(&scene(), stream_type, &mut file).unwrap();
        let read: Arc<PhysicsScene> = read_object_complete(&file, &factory()).unwrap();
        assert_eq!(save(&read), save(&scene()));

        let all = factory();
        let mut without = Factory::new();
        for name in
            ["PhysicsScene", "BodyCreationSettings", "SphereShapeSettings", "BoxShapeSettings", "GroupFilterTable"]
        {
            assert!(without.register(all.find(name).unwrap()));
        }
        let error = read_object_complete::<PhysicsScene>(&file, &without).err().unwrap();
        assert_eq!(error.to_string(), "Class PinSettings is not ported yet");
        // As C++
        let read: Arc<PhysicsScene> = read_object(&file, &without).unwrap();
        assert!(read.constraints.iter().all(|c| c.settings.is_none()));
    }
}

#[derive(Default)]
struct SoftBodyCreationSettings {
    pressure: f32,
}

rtti!(SoftBodyCreationSettings, "SoftBodyCreationSettings" { "mPressure": pressure });

/// The scene of C++ with soft bodies.
#[derive(Default)]
struct SoftScene {
    soft_bodies: Vec<SoftBodyCreationSettings>,
}

rtti!(SoftScene, "PhysicsScene" { "mSoftBodies": soft_bodies });

/// An element of an array is an instance. A class that is only declared is not an error.
#[test]
fn soft_bodies() {
    let read = |count| {
        let mut file = Vec::new();
        let scene = SoftScene { soft_bodies: (0..count).map(|_| Default::default()).collect() };
        write_object(&scene, EStreamType::Binary, &mut file).unwrap();
        read_object_complete::<PhysicsScene>(&file, &factory()).map(|scene| scene.bodies.len())
    };
    assert_eq!(read(0).unwrap(), 0);
    assert_eq!(read(1).unwrap_err().to_string(), "Class SoftBodyCreationSettings is not ported yet");
}

/// The names of C++ for the members of a connected constraint.
#[test]
fn attribute_names() {
    #[derive(Default)]
    struct Connected {
        body1: u32,
        body2: u32,
    }
    rtti!(Connected, "PhysicsScene::ConnectedConstraint" { "mBody1": body1, "mBody2": body2 });
    #[derive(Default)]
    struct Scene {
        constraints: Vec<Connected>,
    }
    rtti!(Scene, "PhysicsScene" { "mConstraints": constraints });

    let mut file = Vec::new();
    write_object(&Scene { constraints: vec![Connected { body1: 1, body2: 2 }] }, EStreamType::Text, &mut file).unwrap();
    let scene: Arc<PhysicsScene> = read_object_complete(&file, &factory()).unwrap();
    assert_eq!((scene.constraints[0].body1, scene.constraints[0].body2), (1, 2));
}

/// It loads, but its height field is not ported yet, so its bodies cannot be created. The golden file of `golden/scene.rs`
/// has terrain1.bof without its height field, and needs both files complete when this test fails.
#[test]
fn terrain2() {
    let mut factory = factory();
    for rtti in [MeshShapeSettings::RTTI, HeightFieldShapeSettings::RTTI, ScaledShapeSettings::RTTI] {
        assert!(factory.register(rtti));
    }
    for rtti in [StaticCompoundShapeSettings::RTTI, ConvexHullShapeSettings::RTTI] {
        assert!(factory.register(rtti));
    }
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../legacy/Assets/terrain2.bof");
    let scene: Arc<PhysicsScene> = read_object_complete(&std::fs::read(path).unwrap(), &factory).unwrap();
    assert!(!scene.bodies.is_empty());
    let system = system(scene.bodies.len() as u32);
    let error = scene.create_bodies(&system).unwrap_err();
    assert_eq!(error, PhysicsSceneError::Body(CreateBodyError::Shape(ShapeError("not ported yet".into()))));
}
