// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `PhysicsScene` with constraints and soft bodies, and its errors. C++ has no tests of the class; see `golden/scene.rs`.

#[path = "common/pin.rs"]
mod pin;

use pin::{PinSettings, factory, pin, restore, save, scene, system};
use rustyjolt_math::{Quat, RVec3, Vec3};
use rustyjolt_physics::soft_body::{SoftBodyCreationSettings, SoftBodySharedSettings};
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

    for (body1, body2) in
        [(3, 0), (0, 3), (4, 0), (0, 4), (1, 1), (PhysicsScene::FIXED_TO_WORLD, PhysicsScene::FIXED_TO_WORLD)]
    {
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

/// A clamped velocity can be above its maximum by one bit, and C++ takes any velocity.
#[test]
fn velocity_above_maximum() {
    let mut fast = scene();
    fast.bodies[0].linear_velocity = Vec3::new(3.0, 0.0, 0.0);
    fast.bodies[0].angular_velocity = Vec3::new(0.0, 3.0, 0.0);
    (fast.bodies[0].max_linear_velocity, fast.bodies[0].max_angular_velocity) = (1.0, 2.0);
    let first = system(8);
    fast.create_bodies(&first).unwrap();
    let mut copy = PhysicsScene::default();
    copy.from_physics_system(&first).unwrap();
    assert_eq!(copy.bodies[0].linear_velocity, fast.bodies[0].linear_velocity);
    assert_eq!(copy.bodies[0].angular_velocity, fast.bodies[0].angular_velocity);
    copy.create_bodies(&system(8)).unwrap();
}

/// A compound with a child that has an invalid scale: it is created, so that the scale can be fixed. C++ creates the
/// body also without the fix.
#[test]
fn invalid_scale_in_a_compound() {
    let (material, scale) = (None, Vec3::new(1.0, 2.0, 1.5));
    let sphere: Arc<dyn ShapeSettings> = Arc::new(SphereShapeSettings::new(1.0, material.clone()));
    let capsule: Arc<dyn ShapeSettings> = Arc::new(CapsuleShapeSettings::new(1.0, 0.5, material.clone()));
    let cylinder: Arc<dyn ShapeSettings> = Arc::new(CylinderShapeSettings::new(1.0, 0.5, 0.05, material.clone()));
    let tapered_capsule: Arc<dyn ShapeSettings> =
        Arc::new(TaperedCapsuleShapeSettings::new(1.0, 0.5, 0.3, material.clone()));
    let tapered_cylinder: Arc<dyn ShapeSettings> =
        Arc::new(TaperedCylinderShapeSettings::new(1.0, 0.5, 0.3, 0.05, material.clone()));
    let triangle: Arc<dyn ShapeSettings> =
        Arc::new(TriangleShapeSettings::new(Vec3::axis_x(), Vec3::axis_y(), Vec3::axis_z(), 0.05, material));
    for child in [sphere, capsule, cylinder, tapered_capsule, tapered_cylinder, triangle] {
        let name = child.get_rtti().name;
        let scaled: Arc<dyn ShapeSettings> = Arc::new(ScaledShapeSettings::new(child, scale));
        let mut alone = PhysicsScene::default();
        alone.add_body(BodyCreationSettings::with_shape_settings(
            scaled.clone(),
            RVec3::zero(),
            Quat::identity(),
            // A triangle has no mass
            if name == "TriangleShapeSettings" { EMotionType::Static } else { EMotionType::Dynamic },
            ObjectLayer(1),
        ));
        alone.create_bodies(&system(1)).unwrap_or_else(|e| panic!("{name}: {e:?}"));
        let mut inner = StaticCompoundShapeSettings::default();
        inner.base.add_shape(Vec3::zero(), Quat::identity(), scaled, 0);
        inner.base.add_shape(
            Vec3::axis_x(),
            Quat::identity(),
            Arc::new(SphereShapeSettings::new(1.0, None)) as Arc<dyn ShapeSettings>,
            0,
        );
        let mut scene = PhysicsScene::default();
        scene.add_body(BodyCreationSettings::with_shape_settings(
            Arc::new(inner),
            RVec3::zero(),
            Quat::identity(),
            EMotionType::Dynamic,
            ObjectLayer(1),
        ));
        scene.create_bodies(&system(1)).unwrap_or_else(|e| panic!("{name}: {e:?}"));
        assert!(scene.fix_invalid_scales(), "{name}");
        assert!(scene.bodies[0].get_shape().unwrap().is_valid_scale(Vec3::one()), "{name}");
        scene.create_bodies(&system(1)).unwrap();
    }
}

/// A soft body that the number of soft bodies announces and that is not there.
#[test]
fn binary_errors() {
    let mut data = save(&scene());
    let at = data.len() - 4;
    data[at] = 1;
    assert_eq!(restore(&data).err().unwrap().kind(), ErrorKind::UnexpectedEof);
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
        assert_eq!(error.to_string(), "Class PinSettings is not in the factory");
        // As C++
        let read: Arc<PhysicsScene> = read_object(&file, &without).unwrap();
        assert!(read.constraints.iter().all(|c| c.settings.is_none()));
    }
}

/// The scene of `pin` with two soft bodies that share their settings.
fn soft_scene() -> PhysicsScene {
    let mut scene = scene();
    let shared = Arc::new(SoftBodySharedSettings::create_cube(2, 0.5).unwrap());
    for x in [4.0, 7.0] {
        let position = RVec3::new(x, 0.0, 0.0);
        let soft_body = SoftBodyCreationSettings::new(shared.clone(), position, Quat::identity(), ObjectLayer(1));
        scene.add_soft_body(soft_body);
    }
    scene
}

fn shared(scene: &PhysicsScene, index: usize) -> &Arc<SoftBodySharedSettings> {
    scene.soft_bodies[index].settings.as_ref().unwrap()
}

#[test]
fn soft_bodies_to_system_and_back() {
    let data = save(&soft_scene());
    let restored = restore(&data).unwrap();
    assert_eq!(save(&restored), data);
    assert!(Arc::ptr_eq(shared(&restored, 0), shared(&restored, 1)));

    let system = system(8);
    restored.create_bodies(&system).unwrap();
    assert_eq!(system.get_num_active_bodies(EBodyType::RigidBody), 2);
    assert_eq!(system.get_num_active_bodies(EBodyType::SoftBody), 2);
    assert_eq!(constraints(&system), [[Some(0), Some(1)], [Some(1), None]]);

    let mut copy = PhysicsScene::default();
    copy.from_physics_system(&system).unwrap();
    assert_eq!((copy.bodies.len(), copy.soft_bodies.len()), (3, 2));
    assert_eq!(indices(&copy), [(0, 1, 1), (1, PhysicsScene::FIXED_TO_WORLD, 2)]);
    assert!(Arc::ptr_eq(shared(&copy, 0), shared(&restored, 0)));
    assert_eq!(copy.soft_bodies[1].position, RVec3::new(7.0, 0.0, 0.0));
}

#[test]
fn soft_bodies_in_an_object_stream() {
    for stream_type in [EStreamType::Binary, EStreamType::Text] {
        let mut file = Vec::new();
        write_object(&soft_scene(), stream_type, &mut file).unwrap();
        let read: Arc<PhysicsScene> = read_object_complete(&file, &factory()).unwrap();
        let mut again = Vec::new();
        write_object(&*read, stream_type, &mut again).unwrap();
        assert_eq!(again, file);

        // As C++, the stream has no update groups: `optimize` makes them
        let mut read = Arc::unwrap_or_clone(read);
        for soft_body in &mut read.soft_bodies {
            Arc::make_mut(soft_body.settings.as_mut().unwrap()).optimize().unwrap();
        }
        read.create_bodies(&system(8)).unwrap();
    }
}

#[test]
fn soft_body_errors() {
    // The soft bodies are created also when a rigid body is not
    let full = system(2);
    assert_eq!(soft_scene().create_bodies(&full), Err(PhysicsSceneError::Body(CreateBodyError::Full)));
    assert_eq!(full.get_num_bodies(), 2);
    let mut wrong = soft_scene();
    wrong.bodies[0].set_shape_settings(Arc::new(SphereShapeSettings::new(-1.0, None)));
    let system_of_soft = system(8);
    let error = wrong.create_bodies(&system_of_soft).unwrap_err();
    assert!(matches!(error, PhysicsSceneError::Body(CreateBodyError::Shape(_))), "{error:?}");
    assert_eq!(system_of_soft.get_num_bodies(), 2);

    let mut wrong = soft_scene();
    wrong.soft_bodies[0].settings = None;
    let first = system(8);
    let error = wrong.create_bodies(&first).unwrap_err();
    assert!(matches!(error, PhysicsSceneError::Body(CreateBodyError::SoftBody(_))), "{error:?}");
    assert_eq!(first.get_num_bodies(), 3);

    // Index 3 is the first soft body
    let mut wrong = soft_scene();
    wrong.add_constraint(pin(3), 3, 0);
    assert_eq!(wrong.create_bodies(&system(8)), Err(PhysicsSceneError::Constraint(2)));
}

#[test]
fn constraint_on_a_soft_body() {
    let system = system(8);
    soft_scene().create_bodies(&system).unwrap();
    // C++ and the scene do not support it, but a system takes it
    let bodies = system.get_bodies();
    let constraint = system.get_body_interface().create_constraint(&*pin(3), bodies[0], bodies[3]).unwrap();
    system.add_constraint(constraint);
    let mut copy = PhysicsScene::default();
    assert_eq!(copy.from_physics_system(&system), Err(PhysicsSceneError::Constraint(2)));
    assert_eq!(indices(&copy), [(0, 1, 1), (1, PhysicsScene::FIXED_TO_WORLD, 2)]);
}

/// All classes with settings. A constraint of a path has none when it is read back from a system.
fn every_constraint() -> PhysicsScene {
    let mut path = PathConstraintPathHermite::default();
    path.add_point(Vec3::zero(), Vec3::axis_x(), Vec3::axis_y());
    path.add_point(Vec3::axis_x(), Vec3::axis_x(), Vec3::axis_y());
    let path_settings = PathConstraintSettings { path: Some(Arc::new(path)), ..Default::default() };
    let all: [Arc<dyn TwoBodyConstraintSettings>; 12] = [
        Arc::new(PointConstraintSettings::default()),
        Arc::new(FixedConstraintSettings::default()),
        Arc::new(DistanceConstraintSettings::default()),
        Arc::new(HingeConstraintSettings::default()),
        Arc::new(SliderConstraintSettings::default()),
        Arc::new(ConeConstraintSettings::default()),
        Arc::new(SwingTwistConstraintSettings::default()),
        Arc::new(SixDOFConstraintSettings::default()),
        Arc::new(PulleyConstraintSettings::default()),
        Arc::new(GearConstraintSettings::default()),
        Arc::new(RackAndPinionConstraintSettings::default()),
        Arc::new(path_settings),
    ];
    let mut scene = scene();
    scene.constraints.clear();
    all.into_iter().for_each(|settings| scene.add_constraint(settings, 0, 1));
    // The path between two others
    scene.constraints.swap(10, 11);
    scene
}

fn classes(scene: &PhysicsScene) -> Vec<&'static str> {
    scene.constraints.iter().map(|c| c.settings.as_ref().unwrap().get_rtti().name).collect()
}

#[test]
fn every_class_of_constraint() {
    let mut factory = factory();
    for rtti in [
        PointConstraintSettings::RTTI,
        FixedConstraintSettings::RTTI,
        DistanceConstraintSettings::RTTI,
        HingeConstraintSettings::RTTI,
        SliderConstraintSettings::RTTI,
        ConeConstraintSettings::RTTI,
        SwingTwistConstraintSettings::RTTI,
        SixDOFConstraintSettings::RTTI,
        PulleyConstraintSettings::RTTI,
        GearConstraintSettings::RTTI,
        RackAndPinionConstraintSettings::RTTI,
        PathConstraintSettings::RTTI,
        PathConstraintPathHermite::RTTI,
    ] {
        assert!(factory.register(rtti));
    }
    let scene = every_constraint();
    let data = save(&scene);
    let restored = PhysicsScene::restore_from_binary_state(&mut StreamIn::new(&mut &data[..], &factory)).unwrap();
    assert_eq!(classes(&restored), classes(&scene));
    assert_eq!(save(&restored), data);
    for stream_type in [EStreamType::Binary, EStreamType::Text] {
        let mut file = Vec::new();
        write_object(&scene, stream_type, &mut file).unwrap();
        let read: Arc<PhysicsScene> = read_object_complete(&file, &factory).unwrap();
        assert_eq!(save(&read), data);
    }

    let system = system(8);
    scene.create_bodies(&system).unwrap();
    let mut copy = PhysicsScene::default();
    assert_eq!(copy.from_physics_system(&system), Err(PhysicsSceneError::Constraint(10)));
    let mut with_settings = classes(&scene);
    assert_eq!(with_settings.remove(10), "PathConstraintSettings");
    assert_eq!(classes(&copy), with_settings);
}

/// The names of C++ for the members of a connected constraint.
#[test]
fn attribute_names() {
    #[derive(Default)]
    struct Connected {
        settings: Option<Arc<dyn TwoBodyConstraintSettings>>,
        body1: u32,
        body2: u32,
    }
    rtti!(Connected, "PhysicsScene::ConnectedConstraint" { "mSettings": settings, "mBody1": body1, "mBody2": body2 });
    #[derive(Default)]
    struct Scene {
        constraints: Vec<Connected>,
    }
    rtti!(Scene, "PhysicsScene" { "mConstraints": constraints });

    let mut file = Vec::new();
    let constraints = vec![Connected { settings: Some(pin(7)), body1: 1, body2: 2 }];
    write_object(&Scene { constraints }, EStreamType::Text, &mut file).unwrap();
    let read: Arc<PhysicsScene> = read_object_complete(&file, &factory()).unwrap();
    assert_eq!(indices(&read), [(1, 2, 7)]);
}

/// The order of the members in both streams is that of C++.
#[test]
fn member_order() {
    let data = save(&scene());
    // The last constraint and the number of soft bodies
    let words = [1, PhysicsScene::FIXED_TO_WORLD, 0].map(u32::to_le_bytes).concat();
    assert!(data.ends_with(&words));

    let mut file = Vec::new();
    write_object(&scene(), EStreamType::Text, &mut file).unwrap();
    let file = String::from_utf8(file).unwrap();
    let at = |name| file.find(name).unwrap_or_else(|| panic!("no {name}"));
    assert!(at("mBodies") < at("mConstraints") && at("mConstraints") < at("mSoftBodies"));
    assert!(at("mSettings") < at("mBody1") && at("mBody1") < at("mBody2"));
}

/// It has a height field, and all its bodies are created. `golden/scene.rs` compares both terrains with C++.
#[test]
fn terrain2() {
    let mut factory = factory();
    for rtti in [MeshShapeSettings::RTTI, HeightFieldShapeSettings::RTTI, ScaledShapeSettings::RTTI] {
        assert!(factory.register(rtti));
    }
    for rtti in [StaticCompoundShapeSettings::RTTI, ConvexHullShapeSettings::RTTI] {
        assert!(factory.register(rtti));
    }
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../third_party/JoltPhysics/Assets/terrain2.bof");
    let scene: Arc<PhysicsScene> = read_object_complete(&std::fs::read(path).unwrap(), &factory).unwrap();
    assert!(!scene.bodies.is_empty());
    let system = system(scene.bodies.len() as u32);
    scene.create_bodies(&system).unwrap();
    assert_eq!(system.get_num_bodies() as usize, scene.bodies.len());
}
