// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The body interface with wrong IDs, errors, callbacks and several threads. The golden test has the results of C++.
#![cfg(not(loom))]

#[path = "common/test_shape.rs"]
mod test_shape;

use rustyjolt_core::JobSystemThreadPool;
use rustyjolt_geometry::AABox;
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_stream::rtti;
use rustyjolt_testkit::Random;
use std::io::{Result, Write};
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::{Arc, Mutex, RwLock, Weak};
use std::thread;
use test_shape::TestShape;

const ACTIVATE: EActivation = EActivation::Activate;
const ALL: AABox = AABox::new(Vec3::replicate(-1.0e6), Vec3::replicate(1.0e6));

type Hits = AllHitCollisionCollector<BodyID, CollisionCollectorTraitsCollideShape>;

struct Layers;

impl BroadPhaseLayerInterface for Layers {
    fn get_num_broad_phase_layers(&self) -> u32 {
        2
    }

    fn get_broad_phase_layer(&self, layer: ObjectLayer) -> BroadPhaseLayer {
        BroadPhaseLayer(layer.0 as u8 & 1)
    }
}

struct World {
    bodies: BodyManager,
    broad_phase: BroadPhaseQuadTree,
}

impl World {
    fn new(max_bodies: u32) -> Self {
        let bodies = BodyManager::new(max_bodies, 0, Arc::new(Layers));
        let broad_phase = BroadPhaseQuadTree::new(&bodies);
        Self { bodies, broad_phase }
    }

    fn interface(&self) -> BodyInterface<'_> {
        BodyInterface::new(&self.bodies, &self.broad_phase)
    }

    fn add(&self) -> BodyID {
        self.interface().create_and_add_body(&settings(), EActivation::DontActivate).unwrap()
    }

    fn find(&self, bounds: &AABox) -> Vec<BodyID> {
        let mut hits = Hits::default();
        self.broad_phase.collide_aabox(bounds, &mut hits, &(), &());
        hits.hits
    }

    /// All bytes of the bodies and the list of the active bodies.
    fn state(&self) -> (Vec<u8>, Vec<BodyID>) {
        let mut stream = StateRecorder::default();
        let lock = self.bodies.lock_all_bodies();
        self.bodies.save_state(lock.bodies(), &mut stream, None).unwrap();
        (stream.get_data().to_vec(), self.bodies.active_bodies().get_active_bodies(EBodyType::RigidBody))
    }

    fn is_cache_invalid(&self, id: BodyID) -> bool {
        self.bodies.body_lock_interface().read(id).unwrap().body().is_collision_cache_invalid()
    }
}

fn sphere() -> Shape {
    SphereShape::new(1.0, None).unwrap().into()
}

fn settings() -> BodyCreationSettings {
    BodyCreationSettings::new(sphere(), RVec3::zero(), Quat::identity(), EMotionType::Dynamic, ObjectLayer(0))
}

/// A constraint that does nothing.
struct Joint {
    base: ConstraintBase,
    bodies: [BodyID; 2],
}

#[derive(Clone, Default)]
struct JointSettings(TwoBodyConstraintSettingsBase);

rtti!(JointSettings, "JointSettings": dyn ConstraintSettings, dyn TwoBodyConstraintSettings {});

impl ConstraintSettings for JointSettings {
    fn base(&self) -> &ConstraintSettingsBase {
        &self.0.base
    }

    fn base_mut(&mut self) -> &mut ConstraintSettingsBase {
        &mut self.0.base
    }

    fn save_binary_state(&self, _: &mut dyn Write) -> Result<()> {
        Ok(())
    }

    fn restore_binary_state(&mut self, _: &mut rustyjolt_stream::StreamIn) -> Result<()> {
        Ok(())
    }
}

impl TwoBodyConstraintSettings for JointSettings {
    fn create(&self, body1: BodyRef, body2: BodyRef) -> Box<dyn TwoBodyConstraint> {
        Box::new(Joint { base: ConstraintBase::new(&self.0.base), bodies: [body1.get_id(), body2.get_id()] })
    }

    fn clone_settings(&self) -> Arc<dyn TwoBodyConstraintSettings> {
        Arc::new(self.clone())
    }
}

impl Constraint for Joint {
    fn base(&self) -> &ConstraintBase {
        &self.base
    }

    fn base_mut(&mut self) -> &mut ConstraintBase {
        &mut self.base
    }

    fn get_type(&self) -> EConstraintType {
        EConstraintType::TwoBodyConstraint
    }

    fn get_sub_type(&self) -> EConstraintSubType {
        EConstraintSubType::User1
    }

    fn as_two_body_constraint(&self) -> Option<&dyn TwoBodyConstraint> {
        Some(self)
    }

    fn notify_shape_changed(&mut self, _: BodyID, _: Vec3) {}

    fn reset_warm_start(&mut self) {}

    fn is_active(&self, bodies: Bodies) -> bool {
        (self as &dyn TwoBodyConstraint).two_bodies_active(bodies)
    }

    fn setup_velocity_constraint(&mut self, _: Bodies, _: f32) {}

    fn warm_start_velocity_constraint(&mut self, _: Bodies, _: f32) {}

    fn solve_velocity_constraint(&mut self, _: Bodies, _: f32) -> bool {
        false
    }

    fn solve_position_constraint(&mut self, _: Bodies, _: f32, _: f32) -> bool {
        false
    }

    fn build_islands(&self, builder: &IslandBuilder, bodies: Bodies, active_bodies: &ActiveBodies) -> u32 {
        (self as &dyn TwoBodyConstraint).build_islands_two_bodies(builder, bodies, active_bodies)
    }

    fn build_island_splits(&self, bodies: Bodies, masks: &SplitMasks) -> u32 {
        (self as &dyn TwoBodyConstraint).build_island_splits_two_bodies(bodies, masks)
    }

    fn save_state(&self, _: &mut StateRecorder) -> Result<()> {
        Ok(())
    }

    fn restore_state(&mut self, _: &mut StateRecorder) -> Result<()> {
        Ok(())
    }

    fn get_constraint_settings(&self) -> Option<Arc<dyn ConstraintSettings>> {
        Some(Arc::new(JointSettings::default()))
    }
}

impl TwoBodyConstraint for Joint {
    fn get_body1(&self) -> BodyID {
        self.bodies[0]
    }

    fn get_body2(&self) -> BodyID {
        self.bodies[1]
    }

    fn get_constraint_to_body1_matrix(&self) -> Mat44 {
        Mat44::identity()
    }

    fn get_constraint_to_body2_matrix(&self) -> Mat44 {
        Mat44::identity()
    }
}

type Calls<'a> = Vec<(&'static str, Box<dyn Fn() + 'a>)>;

macro_rules! calls {
    ($interface:ident: $($name:ident($($arg:expr),*);)*) => {
        vec![$((stringify!($name), Box::new(move || _ = $interface.$name($($arg),*)) as Box<dyn Fn()>)),*]
    };
}

/// The functions that create a body.
fn creating_calls(world: &World) -> Calls<'_> {
    let bi = world.interface();
    let body = || Body::new(&settings(), &Layers).unwrap();
    calls! { bi:
        create_body(&settings());
        create_body_with_id(BodyID::new(3), &settings());
        create_and_add_body(&settings(), ACTIVATE);
        assign_body_id(body());
        assign_custom_body_id(body(), BodyID::new(4));
        // They check the lock before they look at the settings
        create_soft_body(&Default::default());
        create_soft_body_with_id(BodyID::new(3), &Default::default());
        create_and_add_soft_body(&Default::default(), ACTIVATE);
    }
}

/// All other functions that lock.
fn calls(world: &World, id: BodyID) -> Calls<'_> {
    let bi = world.interface();
    let (v, p, q) = (Vec3::one(), RVec3::one(), Quat::rotation(Vec3::axis_x(), 1.0));
    calls! { bi:
        unassign_body_id(id);
        unassign_body_ids(&[id]);
        destroy_body(id);
        destroy_bodies(&[id]);
        add_body(id, ACTIVATE);
        remove_body(id);
        is_added(id);
        remove_bodies(&mut [id]);
        activate_body(id);
        activate_bodies(&[id]);
        activate_bodies_in_aabox(&AABox::new(Vec3::replicate(100.0), Vec3::replicate(101.0)), &(), &());
        deactivate_body(id);
        deactivate_bodies(&[id]);
        is_active(id);
        reset_sleep_timer(id);
        create_constraint(&JointSettings::default(), id, BodyID::INVALID);
        activate_constraint(id, BodyID::INVALID);
        get_shape(id);
        set_shape(id, sphere(), true, ACTIVATE);
        notify_shape_changed(id, v, true, ACTIVATE);
        set_object_layer(id, ObjectLayer(1));
        get_object_layer(id);
        set_position_and_rotation(id, p, q, ACTIVATE);
        set_position_and_rotation_when_changed(id, p, q, ACTIVATE);
        get_position_and_rotation(id);
        set_position(id, p, ACTIVATE);
        get_position(id);
        get_center_of_mass_position(id);
        set_rotation(id, q, ACTIVATE);
        get_rotation(id);
        get_world_transform(id);
        get_center_of_mass_transform(id);
        move_kinematic(id, p, q, 1.0);
        set_linear_and_angular_velocity(id, v, v);
        get_linear_and_angular_velocity(id);
        set_linear_velocity(id, v);
        get_linear_velocity(id);
        add_linear_velocity(id, v);
        add_linear_and_angular_velocity(id, v, v);
        set_angular_velocity(id, v);
        get_angular_velocity(id);
        get_point_velocity(id, p);
        set_position_rotation_and_velocity(id, p, q, v, v);
        add_force(id, v, ACTIVATE);
        add_force_at(id, v, p, ACTIVATE);
        add_torque(id, v, ACTIVATE);
        add_force_and_torque(id, v, v, ACTIVATE);
        add_impulse(id, v);
        add_impulse_at(id, v, p);
        add_angular_impulse(id, v);
        apply_buoyancy_impulse(id, p, Vec3::axis_y(), 1.0, 1.0, 1.0, v, v, 0.1);
        get_body_type(id);
        set_motion_type(id, EMotionType::Static, ACTIVATE);
        get_motion_type(id);
        set_motion_quality(id, EMotionQuality::LinearCast);
        get_motion_quality(id);
        get_inverse_inertia(id);
        set_restitution(id, 0.1);
        get_restitution(id);
        set_friction(id, 0.1);
        get_friction(id);
        set_gravity_factor(id, 0.1);
        get_gravity_factor(id);
        set_max_linear_velocity(id, 0.1);
        get_max_linear_velocity(id);
        set_max_angular_velocity(id, 0.1);
        get_max_angular_velocity(id);
        set_use_manifold_reduction(id, false);
        get_use_manifold_reduction(id);
        set_is_sensor(id, true);
        is_sensor(id);
        set_collision_group(id, CollisionGroup::default());
        get_collision_group(id);
        get_transformed_shape(id);
        get_user_data(id);
        set_user_data(id, 1);
        get_material(id, SubShapeID::default());
        invalidate_contact_cache(id);
    }
}

/// The message of the panic.
fn message<R>(f: impl FnOnce() -> R) -> String {
    let error = catch_unwind(AssertUnwindSafe(f)).err().expect("no panic");
    error.downcast_ref::<String>().cloned().unwrap_or_else(|| (*error.downcast_ref::<&str>().unwrap()).into())
}

/// Each public function is in the lists above, or here.
#[test]
fn the_lists_have_all_functions() {
    let world = World::new(5);
    let source = include_str!("../src/body_interface.rs");
    let tested: Vec<_> =
        calls(&world, BodyID::INVALID).into_iter().chain(creating_calls(&world)).map(|(name, _)| name).collect();
    let others = [
        "new",
        "create_body_without_id",
        "create_soft_body_without_id",
        "add_bodies_prepare",
        "add_bodies_abort",
        "add_bodies_finalize",
    ];
    for line in source.lines().filter_map(|line| line.trim_start().strip_prefix("pub fn ")) {
        let name = line.split(['(', '<']).next().unwrap();
        assert!(tested.contains(&name) || others.contains(&name), "{name}");
    }
}

#[test]
fn ids_without_a_body_are_ignored() {
    let world = World::new(5);
    let old = world.add();
    world.interface().remove_body(old);
    world.interface().destroy_body(old);
    let new = world.add();
    assert_eq!(old.get_index(), new.get_index());
    world.interface().activate_body(new);
    let state = world.state();
    for id in [old, BodyID::new(1), BodyID::new(1000), BodyID::INVALID] {
        for (name, call) in calls(&world, id) {
            call();
            assert!(world.state() == state && !world.is_cache_invalid(new), "{name}");
        }
    }
    assert_eq!(world.find(&ALL), [new]);
}

#[test]
#[cfg_attr(panic = "abort", ignore = "catches a panic")]
fn calls_in_a_step_panic() {
    let world = World::new(5);
    let id = world.add();
    let before = world.state();
    let scope = world.bodies.lock_context().enter_step();
    // To prepare is possible at any time
    let state = world.interface().add_bodies_prepare(&mut []).unwrap();
    let finalize = message(|| world.interface().add_bodies_finalize(&mut [], state, ACTIVATE));
    assert!(finalize.starts_with("`BodyInterface::add_bodies_finalize` locks"), "{finalize}");
    for (name, call) in calls(&world, id).into_iter().chain(creating_calls(&world)) {
        let message = message(call);
        assert!(message.starts_with(&format!("`BodyInterface::{name}` locks")), "{message}");
        assert!(message.contains("PhysicsSystem::update"), "{message}");
    }
    assert!(message(|| world.broad_phase.optimize()).starts_with("`BroadPhase::optimize` locks"));
    drop(scope);
    assert!(world.state() == before);
}

/// Calls everything from the listener.
struct Caller {
    world: Weak<World>,
    messages: Mutex<Vec<(String, String)>>,
}

impl BodyActivationListener for Caller {
    fn on_body_activated(&self, id: BodyID, _: u64) {
        let world = self.world.upgrade().unwrap();
        for (name, call) in calls(&world, id).into_iter().chain(creating_calls(&world)) {
            self.messages.lock().unwrap().push((name.into(), message(call)));
        }
        // A query is possible
        assert_eq!(world.find(&ALL), [id]);
    }

    fn on_body_deactivated(&self, _: BodyID, _: u64) {}
}

#[test]
#[cfg_attr(panic = "abort", ignore = "catches a panic")]
fn calls_in_an_activation_listener_panic() {
    let world = Arc::new(World::new(5));
    let caller = Arc::new(Caller { world: Arc::downgrade(&world), messages: Mutex::default() });
    world.bodies.active_bodies().set_listener(Some(caller.clone()));
    let id = world.interface().create_and_add_body(&settings(), ACTIVATE).unwrap();
    let messages = caller.messages.lock().unwrap();
    assert_eq!(messages.len(), calls(&world, id).len() + creating_calls(&world).len());
    for (name, message) in &*messages {
        assert!(message.starts_with(&format!("`BodyInterface::{name}` locks")), "{message}");
        assert!(message.contains("BodyActivationListener"), "{message}");
    }
    assert!(world.interface().is_active(id));
}

/// A shape without mass whose center of mass is not at its origin.
fn without_mass() -> Shape {
    TestShape { center_of_mass: Vec3::new(3.0, 0.0, 0.0), ..TestShape::default() }.shape()
}

#[test]
fn set_shape_without_mass_changes_nothing() {
    let world = World::new(1);
    let id = world.add();
    let (state, bounds) = (world.state(), world.broad_phase.get_bounds());
    let result = world.interface().set_shape(id, without_mass(), true, ACTIVATE);
    assert!(matches!(result, Err(CreateBodyError::Mass(_))), "{result:?}");
    assert!(world.state() == state && !world.is_cache_invalid(id) && !world.interface().is_active(id));
    assert_eq!(world.broad_phase.get_bounds(), bounds);
    assert_eq!(world.interface().get_shape(id).unwrap().get_sub_type(), EShapeSubType::Sphere);
    // With the old mass it works
    world.interface().set_shape(id, without_mass(), false, ACTIVATE).unwrap();
    assert!(world.is_cache_invalid(id) && world.interface().is_active(id));
    assert_eq!(world.interface().get_center_of_mass_position(id), RVec3::new(3.0, 0.0, 0.0));
}

#[test]
fn notify_shape_changed_without_mass_updates_the_rest() {
    let world = World::new(1);
    let bi = world.interface();
    let mut settings = settings();
    settings.override_mass_properties = EOverrideMassProperties::MassAndInertiaProvided;
    settings.mass_properties_override = MassProperties { mass: 2.0, inertia: Mat44::identity() };
    settings.set_shape(without_mass());
    let id = bi.create_and_add_body(&settings, EActivation::DontActivate).unwrap();
    let inverse_inertia = bi.get_inverse_inertia(id);
    let place = AABox::new(Vec3::new(50.0, -1.0, -1.0), Vec3::new(60.0, 1.0, 1.0));
    assert!(world.find(&place).is_empty());

    // As if the center of mass moved from -49 to 3
    let result = bi.notify_shape_changed(id, Vec3::new(-49.0, 0.0, 0.0), true, ACTIVATE);
    assert!(matches!(result, Err(CreateBodyError::Mass(_))), "{result:?}");
    assert_eq!(bi.get_center_of_mass_position(id), RVec3::new(55.0, 0.0, 0.0));
    let lock = world.bodies.body_lock_interface().read(id).unwrap();
    assert_eq!(lock.body().get_world_space_bounds().get_center(), Vec3::new(55.0, 0.0, 0.0));
    drop(lock);
    assert_eq!(world.find(&place), [id]);
    assert!(world.is_cache_invalid(id) && bi.is_active(id));
    assert_eq!(bi.get_inverse_inertia(id), inverse_inertia);
}

#[test]
fn creating_fails_when_full() {
    let world = World::new(2);
    let bi = world.interface();
    world.add();
    for index in [0, 2] {
        let result = bi.create_body_with_id(BodyID::new(index), &settings());
        assert!(matches!(result, Err(CreateBodyError::InvalidID)));
    }
    let id = bi.create_body(&settings()).unwrap();
    assert!(!bi.is_added(id));
    assert!(matches!(bi.create_and_add_body(&settings(), ACTIVATE), Err(CreateBodyError::Full)));
    let body = bi.unassign_body_id(id).unwrap();
    assert!(bi.assign_custom_body_id(body, id).is_ok());
}

/// Without nodes a function fails and the body is not in the world.
#[test]
fn out_of_nodes() {
    let world = World::new(101);
    let bi = world.interface();
    let mut ids: Vec<_> = (0..100).map(|_| bi.create_body(&settings()).unwrap()).collect();
    for n in [100, 5] {
        while let Ok(state) = bi.add_bodies_prepare(&mut ids[..n]) {
            bi.add_bodies_finalize(&mut ids[..n], state, ACTIVATE).unwrap();
            bi.remove_bodies(&mut ids[..n]);
        }
    }
    // Single bodies fill the root of each layer
    let mut ids = ids.into_iter();
    let first = ids.as_slice()[0];
    for layer in [0, 1].map(ObjectLayer) {
        let failed = ids.find(|&id| {
            bi.set_object_layer(id, layer).unwrap();
            bi.add_body(id, ACTIVATE).is_err()
        });
        let failed = failed.unwrap();
        assert!(!bi.is_added(failed) && !bi.is_active(failed));
    }
    assert!(matches!(bi.create_and_add_body(&settings(), ACTIVATE), Err(CreateBodyError::OutOfNodes)));
    assert_eq!(world.bodies.get_num_bodies(), 100);

    assert!(bi.is_added(first) && bi.is_active(first));
    assert!(bi.set_object_layer(first, ObjectLayer(1)).is_err());
    assert!(!bi.is_added(first) && !bi.is_active(first) && bi.get_object_layer(first) == ObjectLayer(1));

    // Now there are nodes again
    world.broad_phase.optimize().unwrap();
    bi.add_body(first, ACTIVATE).unwrap();
    bi.create_and_add_body(&settings(), ACTIVATE).unwrap();
}

/// A full world, where bodies leave and come back without an update. `optimize` or a step then helps.
#[test]
fn out_of_nodes_in_a_full_world() {
    for is_step in [false, true] {
        let world = World::new(1000);
        let bi = world.interface();
        let ids: Vec<_> = (0..1000).map(|_| world.add()).collect();
        for _ in 0..3 {
            let readd = |&&id: &&BodyID| {
                bi.remove_body(id);
                bi.add_body(id, ACTIVATE).is_err()
            };
            let failed = *ids.iter().cycle().take(10_000).find(readd).unwrap();
            if is_step {
                world.broad_phase.frame_sync();
                let _lock = world.broad_phase.lock_modifications();
                world.broad_phase.update_finalize(world.broad_phase.update_prepare().unwrap());
            } else {
                world.broad_phase.optimize().unwrap();
            }
            world.broad_phase.frame_sync();
            bi.add_body(failed, ACTIVATE).unwrap();
            assert_eq!(world.find(&ALL).len(), 1000);
        }
    }
}

#[test]
fn constraints() {
    let world = World::new(3);
    let bi = world.interface();
    let ids = [(); 2].map(|()| world.add());
    let create = |id1, id2| bi.create_constraint(&JointSettings::default(), id1, id2);
    let constraint = create(ids[1], ids[0]).unwrap();
    assert_eq!([constraint.get_body1(), constraint.get_body2()], [ids[1], ids[0]]);
    bi.activate_constraint(constraint.get_body1(), constraint.get_body2());
    assert_eq!(world.state().1, [ids[1], ids[0]]);
    let constraint = create(ids[0], BodyID::INVALID).unwrap();
    assert!(constraint.get_body2().is_invalid());
    bi.deactivate_bodies(&ids);
    bi.activate_constraint(constraint.get_body1(), constraint.get_body2());
    assert_eq!(world.state().1, [ids[0]]);
    for [id1, id2] in [[ids[0]; 2], [ids[0], BodyID::new(2)], [BodyID::new(2), ids[0]], [BodyID::INVALID; 2]] {
        assert!(create(id1, id2).is_none());
    }
}

/// The solver has a copy of the velocities of each body, so the same body twice would give a wrong result.
#[test]
#[cfg_attr(panic = "abort", ignore = "catches a panic")]
fn a_constraint_with_the_same_body_twice_is_rejected() {
    let system = PhysicsSystem::new(PhysicsSystemSettings {
        max_bodies: 2,
        num_body_mutexes: 0,
        max_body_pairs: 1,
        max_contact_constraints: 1,
        broad_phase_layer_interface: Arc::new(Layers),
        object_vs_broad_phase_layer_filter: Arc::new(()),
        object_layer_pair_filter: Arc::new(()),
    })
    .unwrap();
    let bi = system.get_body_interface();
    let [id1, id2] = [(); 2].map(|()| bi.create_and_add_body(&settings(), ACTIVATE).unwrap());
    bi.set_position(id2, RVec3::new(10.0, 0.0, 0.0), ACTIVATE);
    let joint = |bodies| Box::new(Joint { base: ConstraintBase::new(&Default::default()), bodies });
    assert!(message(|| system.add_constraint(joint([id1; 2]))).contains("twice"));
    assert!(message(|| system.add_constraints(vec![joint([id1, id2]), joint([id2; 2])])).contains("twice"));
    assert!(system.get_constraints().is_empty());

    let world = system.add_constraint(joint([BodyID::INVALID; 2]));
    let good = system.add_constraint(joint([id1, id2]));
    assert_eq!(system.get_constraints(), [world, good]);
    let pool = JobSystemThreadPool::new(Some(rustyjolt_testkit::workers(1))).unwrap();
    assert_eq!(system.update(0.01, 1, &pool.job_system()), EPhysicsUpdateError::NONE);
    assert!(bi.get_position(id1)[1] < 0.0);
}

/// The constraint belongs to the system, which gives it only to a closure.
#[test]
fn activate_a_constraint_of_the_system() {
    let system = PhysicsSystem::new(PhysicsSystemSettings {
        max_bodies: 2,
        num_body_mutexes: 0,
        max_body_pairs: 1,
        max_contact_constraints: 1,
        broad_phase_layer_interface: Arc::new(Layers),
        object_vs_broad_phase_layer_filter: Arc::new(()),
        object_layer_pair_filter: Arc::new(()),
    })
    .unwrap();
    let bi = system.get_body_interface();
    let [id1, id2] = [(); 2].map(|()| bi.create_and_add_body(&settings(), EActivation::DontActivate).unwrap());
    let constraint = system.add_constraint(bi.create_constraint(&JointSettings::default(), id1, id2).unwrap());
    let bodies = system.with_constraint(constraint, |constraint| {
        let constraint = constraint.as_two_body_constraint().unwrap();
        (constraint.get_body1(), constraint.get_body2())
    });
    let (body1, body2) = bodies.unwrap();
    bi.activate_constraint(body1, body2);
    assert!(bi.is_active(id1) && bi.is_active(id2));
}

/// The class of a constraint and its bodies, from outside and in a step listener.
#[test]
#[cfg_attr(panic = "abort", ignore = "catches a panic")]
fn a_constraint_with_its_class_and_bodies() {
    struct Listener([ConstraintId; 2], Mutex<u32>);

    impl PhysicsStepListener for Listener {
        fn on_step(&self, context: &StepListenerContext) {
            let ids = |joint: &mut Joint, body1: BodyRef, body2: BodyRef| {
                assert_eq!([body1.get_id(), body2.get_id()], joint.bodies);
                assert_eq!(context.with_constraint(self.0[1], |c| c.base().user_data), Some(1));
            };
            assert!(self.0.iter().take(1).all(|&id| context.with_constraint_and_bodies(id, ids).is_some()));
            assert!(
                context.with_constraint_and_bodies(self.0[1], |_: &mut Joint, _, body2| body2.is_static()).unwrap()
            );
            assert!(context.with_constraint_as(self.0[0], |_: &mut GearConstraint| ()).is_none());
            *self.1.lock().unwrap() += 1;
        }
    }

    let system = PhysicsSystem::new(PhysicsSystemSettings {
        max_bodies: 2,
        num_body_mutexes: 1,
        max_body_pairs: 1,
        max_contact_constraints: 1,
        broad_phase_layer_interface: Arc::new(Layers),
        object_vs_broad_phase_layer_filter: Arc::new(()),
        object_layer_pair_filter: Arc::new(()),
    })
    .unwrap();
    let bi = system.get_body_interface();
    let [id1, id2] = [(); 2].map(|()| bi.create_and_add_body(&settings(), ACTIVATE).unwrap());
    let mut joint_settings = JointSettings::default();
    let ids = [id2, BodyID::INVALID].map(|other| {
        let id = system.add_constraint(bi.create_constraint(&joint_settings, id1, other).unwrap());
        joint_settings.0.base.user_data += 1;
        id
    });
    let panics = |f: &dyn Fn()| catch_unwind(AssertUnwindSafe(f)).is_err();
    let bodies = |id| {
        system.with_constraint_and_bodies(id, |joint: &mut Joint, body1, body2| {
            assert!(panics(&|| _ = system.with_constraint(id, |_| ())));
            assert!(panics(&|| _ = bi.get_position(id1)));
            (joint.base.user_data, body1.get_id(), body2.get_id())
        })
    };
    assert_eq!(bodies(ids[0]), Some((0, id1, id2)));
    assert_eq!(bodies(ids[1]), Some((1, id1, BodyID::INVALID)));
    assert_eq!(system.with_constraint_as(ids[1], |joint: &mut Joint| joint.base.user_data), Some(1));
    assert!(system.with_constraint_as(ids[0], |_: &mut GearConstraint| ()).is_none());
    assert!(system.with_constraint_and_bodies(ids[0], |_: &mut GearConstraint, _, _| ()).is_none());

    let listener = Arc::new(Listener(ids, Mutex::new(0)));
    system.add_step_listener(listener.clone());
    let pool = JobSystemThreadPool::new(Some(rustyjolt_testkit::workers(1))).unwrap();
    let jobs = pool.job_system();
    // Another thread can ask at the same time
    thread::scope(|threads| {
        let asking = threads.spawn(|| (0..1000).for_each(|_| assert!(bodies(ids[0]).is_some())));
        (0..100).for_each(|_| assert_eq!(system.update(0.01, 1, &jobs), EPhysicsUpdateError::NONE));
        asking.join().unwrap();
    });
    assert_eq!(*listener.1.lock().unwrap(), 100);

    bi.remove_body(id2);
    bi.destroy_body(id2);
    assert_eq!(bodies(ids[0]), None);
    system.remove_constraint(ids[1]);
    assert_eq!(bodies(ids[1]), None);
    assert!(system.with_constraint_as(ids[1], |_: &mut Joint| ()).is_none());
}

#[test]
#[cfg_attr(panic = "abort", ignore = "catches a panic")]
fn add_a_body_twice() {
    let world = World::new(1);
    let id = world.add();
    if cfg!(debug_assertions) {
        assert!(message(|| world.interface().add_body(id, ACTIVATE)).contains("already in the world"));
    } else {
        world.interface().add_body(id, ACTIVATE).unwrap();
    }
    assert_eq!(world.find(&ALL), [id]);
    world.interface().remove_body(id);
    assert!(world.find(&ALL).is_empty());
}

/// Each thread has its own bodies, and all use the same lists, locks and trees.
#[test]
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
fn several_threads() {
    let world = &World::new(64);
    // `optimize` must not run during a change
    let changes = &RwLock::new(());
    thread::scope(|threads| {
        let run = |t| {
            let (bi, random) = (world.interface(), &mut Random::new(t));
            let mut ids = Vec::new();
            for _ in 0..500 {
                let r = random.bits();
                if ids.len() < 4 {
                    // Prepared without a lock, while others change the tree
                    let mut new = [(); 4].map(|()| bi.create_body(&settings()).unwrap());
                    let state = bi.add_bodies_prepare(&mut new).unwrap();
                    let _change = changes.read().unwrap();
                    bi.add_bodies_finalize(&mut new, state, ACTIVATE).unwrap();
                    ids.extend(new);
                }
                let change = changes.read().unwrap();
                let id = ids[(r >> 3) as usize % ids.len()];
                match r % 6 {
                    0 => bi.set_position(id, RVec3::replicate((r >> 8) as Real * 1.0e-5), ACTIVATE),
                    1 => bi.set_object_layer(id, ObjectLayer(((r >> 8) % 4) as _)).unwrap(),
                    2 => bi.set_motion_type(id, EMotionType::Kinematic, ACTIVATE),
                    3 => bi.deactivate_body(id),
                    4 => bi.activate_bodies(&ids),
                    _ => {
                        ids.retain(|&other| other != id);
                        bi.remove_body(id);
                        bi.destroy_body(id);
                    }
                }
                drop(change);
                let found = world.find(&ALL);
                for id in &ids {
                    assert_eq!(found.iter().filter(|&found| found == id).count(), 1);
                }
            }
            let _change = changes.read().unwrap();
            bi.remove_bodies(&mut ids);
        };
        let handles = [0, 1, 2, 3].map(|t| threads.spawn(move || run(t)));
        // Frees the nodes
        while !handles.iter().all(|handle| handle.is_finished()) {
            let change = changes.write().unwrap();
            world.broad_phase.optimize().unwrap();
            drop(change);
            thread::yield_now();
        }
    });
    assert!(world.find(&ALL).is_empty() && world.state().1.is_empty());
}
