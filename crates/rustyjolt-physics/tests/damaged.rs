// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Damaged copies of saved data: a read gives an error, or a thing that can be used and saved again.

// The steps of the worlds need threads
#![cfg(not(target_family = "wasm"))]

#[path = "common/scene.rs"]
#[allow(dead_code)]
mod scene;

use rustyjolt_compute::cpu::ComputeSystemCPU;
use rustyjolt_compute::*;
use rustyjolt_geometry::{IndexedTriangle, IndexedTriangleNoMaterial, Plane};
use rustyjolt_math::{Float3, Mat44, Quat, RVec3, UVec4, Vec3};
use rustyjolt_physics::hair::SkinWeight;
use rustyjolt_physics::hair::*;
use rustyjolt_physics::soft_body::*;
use rustyjolt_physics::*;
use rustyjolt_stream::*;
use rustyjolt_testkit::damaged;
use std::io::Write;
use std::sync::Arc;

const NON_MOVING: ObjectLayer = ObjectLayer(0);
const MOVING: ObjectLayer = ObjectLayer(1);
const DT: f32 = 1.0 / 60.0;

/// Accepted data is used only without debug assertions. A number of damaged data can be anything, and the assertions on
/// numbers then stop the step or the query, as `JPH_ASSERT` does in C++. What reads the data must not stop.
const USE: bool = !cfg!(debug_assertions);

/// Scenes with each kind of body, constraint and vehicle, each small enough to be restored many times.
const SCENES: &[&str] = &[
    "Stack",
    "HelloWorld",
    "Compounds",
    "MutableCompound",
    "Bullets",
    "Sensor",
    "SleepWake",
    "Kinematic",
    "LockedDofs",
    "PointChain",
    "HingeLimits",
    "HingeMotor",
    "SliderMotor",
    "SixDofMotors",
    "SixDofSprings",
    "SwingTwistMotor",
    "DistanceSpring",
    "Cone",
    "FixedBeam",
    "PathLoop",
    "Gear",
    "RackAndPinion",
    "Pulley",
    "SoftCube",
    "SoftPressure",
    "SoftRods",
    "SoftSkinned",
    "SoftLra",
    "RagdollMotors",
    "CarDrive",
    "CarClutch",
    "TankDrive",
    "MotorcycleLean",
];

fn factory() -> Factory {
    let mut factory = Factory::default();
    for rtti in [
        PhysicsScene::RTTI,
        ConnectedConstraint::RTTI,
        BodyCreationSettings::RTTI,
        PhysicsMaterialSimple::RTTI,
        GroupFilterTable::RTTI,
        CollisionGroup::RTTI,
        RagdollSettings::RTTI,
        Part::RTTI,
        AdditionalConstraint::RTTI,
        Skeleton::RTTI,
        Joint::RTTI,
        SkeletalAnimation::RTTI,
        AnimatedJoint::RTTI,
        Keyframe::RTTI,
        JointState::RTTI,
        MassProperties::RTTI,
        MotorSettings::RTTI,
        SpringSettings::RTTI,
        SubShapeSettings::RTTI,
        SphereShapeSettings::RTTI,
        BoxShapeSettings::RTTI,
        CapsuleShapeSettings::RTTI,
        TaperedCapsuleShapeSettings::RTTI,
        CylinderShapeSettings::RTTI,
        TaperedCylinderShapeSettings::RTTI,
        ConvexHullShapeSettings::RTTI,
        TriangleShapeSettings::RTTI,
        PlaneShapeSettings::RTTI,
        MeshShapeSettings::RTTI,
        HeightFieldShapeSettings::RTTI,
        EmptyShapeSettings::RTTI,
        ScaledShapeSettings::RTTI,
        RotatedTranslatedShapeSettings::RTTI,
        OffsetCenterOfMassShapeSettings::RTTI,
        StaticCompoundShapeSettings::RTTI,
        MutableCompoundShapeSettings::RTTI,
        DistanceConstraintSettings::RTTI,
        PointConstraintSettings::RTTI,
        HingeConstraintSettings::RTTI,
        SliderConstraintSettings::RTTI,
        ConeConstraintSettings::RTTI,
        FixedConstraintSettings::RTTI,
        SwingTwistConstraintSettings::RTTI,
        SixDOFConstraintSettings::RTTI,
        GearConstraintSettings::RTTI,
        RackAndPinionConstraintSettings::RTTI,
        PulleyConstraintSettings::RTTI,
        PathConstraintSettings::RTTI,
        PathConstraintPathHermite::RTTI,
        PathConstraintPathHermitePoint::RTTI,
        VehicleConstraintSettings::RTTI,
        VehicleAntiRollBar::RTTI,
        VehicleEngineSettings::RTTI,
        VehicleTransmissionSettings::RTTI,
        VehicleDifferentialSettings::RTTI,
        WheelSettingsWV::RTTI,
        WheelSettingsTV::RTTI,
        WheeledVehicleControllerSettings::RTTI,
        TrackedVehicleControllerSettings::RTTI,
        MotorcycleControllerSettings::RTTI,
        VehicleTrackSettings::RTTI,
    ] {
        assert!(factory.register(rtti));
    }
    factory
}

fn world() -> PhysicsSystem {
    scene::system([256, 256, 256])
}

/// A world after some steps of a scene.
fn run(name: &str) -> PhysicsSystem {
    let mut scene = scene::SceneFile::load(name);
    scene.execute(None);
    scene.system.optimize_broad_phase().unwrap();
    let jobs = scene::jobs(1);
    for step in 0..20 {
        scene.update(step, &jobs);
    }
    scene.system
}

fn steps(system: &PhysicsSystem, n: usize) {
    let jobs = scene::jobs(1);
    for _ in 0..n {
        let _ = system.update(DT, 1, &jobs);
    }
}

fn save_state(system: &PhysicsSystem) -> Vec<u8> {
    let mut state = StateRecorder::default();
    system.save_state(&mut state, EStateRecorderState::ALL, None).unwrap();
    state.get_data().to_vec()
}

fn recorder(data: &[u8]) -> StateRecorder {
    let mut state = StateRecorder::default();
    state.write_all(data).unwrap();
    state
}

#[test]
fn state_of_a_system() {
    for name in SCENES {
        let system = run(name);
        let good = save_state(&system);
        let body = system.get_bodies().first().copied();
        damaged(&format!("state_{name}"), &good, |data| {
            system.restore_state(&mut recorder(&good), None).unwrap();
            if system.restore_state(&mut recorder(data), None).is_ok() && USE {
                steps(&system, 2);
                save_state(&system);
            }
            if let Some(body) = body.filter(|_| USE) {
                let _ = system.restore_body_state(body, &mut recorder(data));
            }
        });
    }
}

fn use_scene(scene: &PhysicsScene) {
    let system = world();
    let _ = scene.save_binary_state(&mut Vec::new(), true, true);
    // The layer is a value of the application: the layer interface of the world knows only these two
    let layers = scene.bodies.iter().map(|body| body.object_layer);
    if layers.chain(scene.soft_bodies.iter().map(|body| body.object_layer)).any(|layer| layer > MOVING) {
        return;
    }
    // Any number of iterations is a legal setting, and the step then takes that long
    if scene.soft_bodies.iter().any(|body| body.num_iterations > 1000) {
        return;
    }
    if USE && scene.create_bodies(&system).is_ok() {
        steps(&system, 3);
        let mut copy = PhysicsScene::default();
        let _ = copy.from_physics_system(&system);
        let _ = copy.save_binary_state(&mut Vec::new(), true, true);
    }
}

fn physics_scene(name: &str) -> PhysicsScene {
    let mut scene = PhysicsScene::default();
    // A path constraint has no settings and is left out
    let _ = scene.from_physics_system(&run(name));
    scene
}

#[test]
fn binary_physics_scene() {
    let factory = factory();
    for name in SCENES {
        let mut good = Vec::new();
        if physics_scene(name).save_binary_state(&mut good, true, true).is_err() {
            continue;
        }
        damaged(&format!("scene_{name}"), &good, |mut data| {
            if let Ok(scene) = PhysicsScene::restore_from_binary_state(&mut StreamIn::new(&mut data, &factory)) {
                use_scene(&scene);
            }
        });
    }
}

#[test]
fn object_stream_physics_scene() {
    let factory = factory();
    for name in ["Compounds", "HingeMotor", "SixDofMotors", "PathLoop", "SoftCube", "SoftRods"] {
        let scene = physics_scene(name);
        for (kind, stream_type) in [("text", EStreamType::Text), ("binary", EStreamType::Binary)] {
            let mut good = Vec::new();
            if write_object(&scene, stream_type, &mut good).is_err() {
                continue;
            }
            damaged(&format!("object_{kind}_{name}"), &good, |data| {
                if let Ok(scene) = read_object_complete::<PhysicsScene>(data, &factory) {
                    use_scene(&scene);
                    let _ = write_object(&*scene, stream_type, &mut Vec::new());
                }
            });
        }
    }
}

/// A scene with the shapes that the scenes above do not have.
fn shape_scene() -> PhysicsScene {
    let vertices = vec![
        Float3::new(-4.0, 0.0, -4.0),
        Float3::new(-4.0, 0.0, 4.0),
        Float3::new(4.0, 0.5, 4.0),
        Float3::new(4.0, 0.0, -4.0),
    ];
    let triangles = vec![IndexedTriangle::new(0, 1, 2, 0, 0), IndexedTriangle::new(0, 2, 3, 0, 0)];
    let samples = (0..16).map(|i| (i % 3) as f32 * 0.25).collect();
    let offset = Vec3::new(-6.0, -1.0, -6.0);
    let fixed: [Arc<dyn ShapeSettings>; 3] = [
        Arc::new(MeshShapeSettings::from_indexed(vertices, triangles, Vec::new())),
        Arc::new(HeightFieldShapeSettings::new(samples, offset, Vec3::replicate(4.0), 4, Vec::new(), Vec::new())),
        Arc::new(PlaneShapeSettings::new(Plane::new(Vec3::axis_y(), 2.0), None, 10.0)),
    ];
    let [a, b, c] = [Vec3::new(-0.5, 0.0, -0.5), Vec3::new(0.0, 0.0, 0.5), Vec3::new(0.5, 0.0, -0.5)];
    let moving: [Arc<dyn ShapeSettings>; 5] = [
        Arc::new(CapsuleShapeSettings::new(0.5, 0.25, None)),
        Arc::new(TaperedCapsuleShapeSettings::new(0.5, 0.2, 0.3, None)),
        Arc::new(CylinderShapeSettings::new(0.5, 0.3, 0.05, None)),
        Arc::new(TaperedCylinderShapeSettings::new(0.5, 0.2, 0.4, 0.05, None)),
        Arc::new(TriangleShapeSettings::new(a, b, c, 0.05, None)),
    ];
    let mut scene = PhysicsScene::default();
    for (i, shape) in fixed.into_iter().enumerate() {
        let settings = BodyCreationSettings::with_shape_settings(
            shape,
            RVec3::zero(),
            Quat::identity(),
            EMotionType::Static,
            NON_MOVING,
        );
        assert!(settings.get_shape().is_ok(), "fixed shape {i}");
        scene.bodies.push(settings);
    }
    for (i, shape) in moving.into_iter().enumerate() {
        let settings = BodyCreationSettings::with_shape_settings(
            shape,
            RVec3::zero() + Vec3::new(i as f32 - 2.0, 1.0, 0.0),
            Quat::identity(),
            EMotionType::Dynamic,
            MOVING,
        );
        assert!(settings.get_shape().is_ok(), "moving shape {i}");
        scene.bodies.push(settings);
    }
    scene
}

#[test]
fn scene_of_shapes() {
    let factory = factory();
    let mut good = Vec::new();
    shape_scene().save_binary_state(&mut good, true, true).unwrap();
    damaged("shapes_binary", &good, |mut data| {
        if let Ok(scene) = PhysicsScene::restore_from_binary_state(&mut StreamIn::new(&mut data, &factory)) {
            use_scene(&scene);
        }
    });
    for (name, stream_type) in [("shapes_text", EStreamType::Text), ("shapes_object", EStreamType::Binary)] {
        let mut good = Vec::new();
        write_object(&shape_scene(), stream_type, &mut good).unwrap();
        damaged(name, &good, |data| {
            if let Ok(scene) = read_object_complete::<PhysicsScene>(data, &factory) {
                use_scene(&scene);
                let _ = write_object(&*scene, stream_type, &mut Vec::new());
            }
        });
    }
}

fn asset(name: &str) -> Vec<u8> {
    std::fs::read(format!("{}/../../third_party/JoltPhysics/Assets/{name}", env!("CARGO_MANIFEST_DIR"))).unwrap()
}

fn use_ragdoll(settings: RagdollSettings) {
    let settings = Arc::new(settings);
    let system = world();
    let _ = settings.save_binary_state(&mut Vec::new(), true, true);
    // As for a scene, the layer is a value of the application
    if USE
        && settings.parts.iter().all(|part| part.body.object_layer <= MOVING)
        && let Ok(mut ragdoll) = settings.create_ragdoll(1, 0, &system)
        && ragdoll.add_to_physics_system(&system, EActivation::Activate).is_ok()
    {
        steps(&system, 3);
    }
}

#[test]
fn ragdolls_and_animations() {
    let factory = factory();
    let good = asset("Human.tof");
    let human = read_object_complete::<RagdollSettings>(&good, &factory).unwrap();
    damaged("ragdoll_text", &good, |data| {
        if let Ok(settings) = read_object_complete::<RagdollSettings>(data, &factory) {
            use_ragdoll(Arc::unwrap_or_clone(settings));
        }
    });

    let mut binary = Vec::new();
    human.save_binary_state(&mut binary, true, true).unwrap();
    damaged("ragdoll_binary", &binary, |mut data| {
        if let Ok(settings) = RagdollSettings::restore_from_binary_state(&mut StreamIn::new(&mut data, &factory)) {
            use_ragdoll(settings);
        }
    });

    let skeleton = human.skeleton.clone().unwrap();
    let use_animation = |animation: &SkeletalAnimation| {
        animation.save_binary_state(&mut Vec::new()).unwrap();
        if !USE {
            return;
        }
        let mut pose = SkeletonPose::default();
        pose.set_skeleton(skeleton.clone());
        for time in [0.0, 0.1, 100.0] {
            animation.sample(time, &mut pose);
        }
        pose.calculate_joint_matrices();
    };
    let good = asset("Human/dead_pose1.tof");
    damaged("animation_text", &good, |data| {
        if let Ok(animation) = read_object_complete::<SkeletalAnimation>(data, &factory) {
            use_animation(&animation);
        }
    });
    let mut binary = Vec::new();
    read_object_complete::<SkeletalAnimation>(&good, &factory).unwrap().save_binary_state(&mut binary).unwrap();
    damaged("animation_binary", &binary, |mut data| {
        let mut animation = SkeletalAnimation::default();
        if animation.restore_binary_state(&mut StreamIn::without_factory(&mut data)).is_ok() {
            use_animation(&animation);
        }
    });
}

#[test]
fn constraint_and_vehicle_settings() {
    let factory = factory();
    let mut number = 0;
    for name in ["HingeMotor", "SixDofMotors", "PathLoop", "Pulley", "CarDrive", "TankDrive", "MotorcycleLean"] {
        let system = run(name);
        for id in system.get_constraints().into_iter().take(2) {
            let settings = system.with_constraint(id, |c| c.get_constraint_settings()).flatten();
            let mut good = Vec::new();
            if settings.is_none_or(|s| s.save_binary_state(&mut good).is_err()) {
                continue;
            }
            number += 1;
            damaged(&format!("constraint_{name}_{number}"), &good, |mut data| {
                let restored = restore_constraint_settings(&mut StreamIn::new(&mut data, &factory));
                if let Ok(settings) = restored {
                    settings.save_binary_state(&mut Vec::new()).ok();
                    if USE {
                        use_constraint(settings);
                    }
                }
            });
        }
    }
    assert!(number >= 10, "{number}");
}

fn use_constraint(settings: Arc<dyn ConstraintSettings>) {
    let system = world();
    let interface = system.get_body_interface();
    let bodies = [0.0, 2.0].map(|x| {
        let shape = BoxShape::new(Vec3::one(), 0.05, None).unwrap();
        let settings = BodyCreationSettings::new(
            Shape::from(shape),
            RVec3::new(x, 0.0, 0.0),
            Quat::identity(),
            EMotionType::Dynamic,
            MOVING,
        );
        interface.create_and_add_body(&settings, EActivation::Activate).unwrap()
    });
    let object = settings.clone().as_object();
    if let Some(vehicle) = dynamic_cast::<VehicleConstraintSettings>(object.clone()) {
        let lock = system.get_body_lock_interface().read(bodies[0]).unwrap();
        let constraint = VehicleConstraint::new(lock.body(), &vehicle);
        drop(lock);
        if let Ok(mut constraint) = constraint {
            let tester = VehicleCollisionTesterRay::new(MOVING, Vec3::axis_y(), 1.4);
            constraint.set_vehicle_collision_tester(Arc::new(tester));
            let id = system.add_constraint(Box::new(constraint));
            system.add_step_listener(Arc::new(VehicleStepListener(id)));
            steps(&system, 3);
        }
    } else if let Some(two) = dynamic_cast::<dyn TwoBodyConstraintSettings>(object) {
        let scene = PhysicsScene {
            bodies: bodies
                .iter()
                .map(|&id| system.get_body_lock_interface().read(id).unwrap().body().get_body_creation_settings())
                .collect(),
            constraints: vec![ConnectedConstraint { settings: Some(two), body1: 0, body2: 1 }],
            soft_bodies: Vec::new(),
        };
        use_scene(&scene);
    }
}

#[test]
fn state_of_characters() {
    let system = world();
    let interface = system.get_body_interface();
    let floor = BodyCreationSettings::new(
        Shape::from(BoxShape::new(Vec3::new(10.0, 1.0, 10.0), 0.05, None).unwrap()),
        RVec3::new(0.0, -1.0, 0.0),
        Quat::identity(),
        EMotionType::Static,
        NON_MOVING,
    );
    interface.create_and_add_body(&floor, EActivation::DontActivate).unwrap();
    let capsule: Shape = CapsuleShape::new(0.6, 0.3, None).unwrap().into();
    let position = RVec3::new(0.0, 0.9, 0.0);

    let mut settings = CharacterVirtualSettings::default();
    settings.base.shape = Some(capsule.clone());
    let mut virtual_character = CharacterVirtual::new(&settings, position, Quat::identity(), 0, &system).unwrap();
    let mut settings = CharacterSettings { layer: MOVING, ..Default::default() };
    settings.base.shape = Some(capsule);
    let mut character = Character::new(&settings, position, Quat::identity(), 0, &system).unwrap();
    character.add_to_physics_system(&system, EActivation::Activate).unwrap();

    let walk = |c: &mut CharacterVirtual| {
        c.set_linear_velocity(Vec3::new(1.0, -1.0, 0.0));
        c.update(&system, DT, Vec3::new(0.0, -9.81, 0.0), &CharacterFilters::default());
    };
    (0..5).for_each(|_| walk(&mut virtual_character));
    steps(&system, 5);
    character.post_simulation(&system, 0.05);

    let mut state = StateRecorder::default();
    virtual_character.save_state(&mut state).unwrap();
    let good = state.get_data().to_vec();
    damaged("character_virtual", &good, |data| {
        virtual_character.restore_state(&mut recorder(&good)).unwrap();
        if virtual_character.restore_state(&mut recorder(data)).is_ok() && USE {
            walk(&mut virtual_character);
            virtual_character.save_state(&mut StateRecorder::default()).unwrap();
        }
    });

    let mut state = StateRecorder::default();
    character.save_state(&mut state).unwrap();
    let good = state.get_data().to_vec();
    damaged("character", &good, |data| {
        character.restore_state(&mut recorder(&good)).unwrap();
        if character.restore_state(&mut recorder(data)).is_ok() && USE {
            character.post_simulation(&system, 0.05);
            character.save_state(&mut StateRecorder::default()).unwrap();
        }
    });
}

fn hair_settings() -> HairSettings {
    let mut settings = HairSettings { materials: vec![Material::default()], ..Default::default() };
    settings.grid_size = UVec4::new(2, 2, 2, 0);
    for s in 0..2 {
        for v in 0..4 {
            let position = Float3::new(0.1 * v as f32, 0.0, 0.1 * s as f32);
            settings.sim_vertices.push(SVertex::new(position, if v == 0 { 0.0 } else { 1.0 }));
        }
        settings.sim_strands.push(SStrand::new(4 * s, 4 * s + 4, 0));
    }
    let mut vertex = RVertex { position: Float3::new(0.3, 0.1, 0.0), ..Default::default() };
    vertex.influences[0].vertex_index = 3;
    settings.render_vertices = vec![vertex];
    settings.render_strands = vec![RStrand::new(0, 1)];
    settings.scalp_vertices =
        vec![Float3::new(-1.0, 0.0, -1.0), Float3::new(-1.0, 0.0, 1.0), Float3::new(1.0, 0.0, 0.0)];
    settings.scalp_triangles = vec![IndexedTriangleNoMaterial::new(0, 1, 2)];
    settings.scalp_inverse_bind_pose = vec![Mat44::identity()];
    settings.scalp_skin_weights = vec![SkinWeight { joint_idx: 0, weight: 1.0 }; 3];
    settings.scalp_num_skin_weights_per_vertex = 1;
    settings.init().unwrap();
    settings
}

#[test]
fn hair() {
    let mut good = Vec::new();
    hair_settings().save_binary_state(&mut good).unwrap();
    let mut compute = ComputeSystemCPU::default();
    hair_register_shaders(&mut compute);
    let compute = Arc::new(compute);
    let shaders = HairShaders::new(&*compute).unwrap();
    let system = world();
    damaged("hair", &good, |mut data| {
        let mut settings = HairSettings::default();
        if settings.restore_binary_state(&mut StreamIn::without_factory(&mut data)).is_err() {
            return;
        }
        if !USE {
            return;
        }
        let Ok(groom) = Arc::new(settings).init_compute(&*compute) else { return };
        let mut hair = Hair::new(groom, RVec3::zero(), Quat::identity(), MOVING);
        if hair.init(&*compute).is_ok() {
            let mut queue = compute.create_compute_queue().unwrap();
            for _ in 0..2 {
                let _ = hair.update(DT, Mat44::identity(), None, &system, &shaders, &*compute, &mut *queue);
            }
        }
    });
}

#[test]
fn soft_body_shared_settings() {
    let system = run("SoftSkinned");
    let settings = system.get_bodies().into_iter().find_map(|id| {
        let lock = system.get_body_lock_interface().read(id)?;
        lock.body().get_soft_body_creation_settings()?.settings
    });
    let mut good = Vec::new();
    settings.unwrap().save_with_materials(&mut good, &mut Default::default(), &mut Default::default()).unwrap();
    let factory = factory();
    damaged("soft_settings", &good, |mut data| {
        let mut stream = StreamIn::new(&mut data, &factory);
        let restored = SoftBodySharedSettings::restore_with_materials(&mut stream, &mut Vec::new(), &mut Vec::new());
        if let Ok(Some(settings)) = restored
            && USE
        {
            let body = SoftBodyCreationSettings::new(settings, RVec3::zero(), Quat::identity(), MOVING);
            let system = world();
            if system.get_body_interface().create_and_add_soft_body(&body, EActivation::Activate).is_ok() {
                steps(&system, 2);
            }
        }
    });
}
