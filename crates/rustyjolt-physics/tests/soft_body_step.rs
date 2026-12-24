// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What a soft body gets from the world, in a step and in a custom update.

use rustyjolt_core::JobSystemThreadPool;
use rustyjolt_math::{Quat, RVec3, Vec3};
use rustyjolt_physics::soft_body::*;
use rustyjolt_physics::*;
use std::sync::{Arc, Mutex};

/// The floor and the sensors. The other layers are those of soft bodies.
const FLOOR: ObjectLayer = ObjectLayer(0);
const HITS: ObjectLayer = ObjectLayer(1);
const OTHER_LAYER: ObjectLayer = ObjectLayer(2);
const OTHER_BROAD_PHASE_LAYER: ObjectLayer = ObjectLayer(3);

struct Layers;

impl BroadPhaseLayerInterface for Layers {
    fn get_num_broad_phase_layers(&self) -> u32 {
        2
    }

    fn get_broad_phase_layer(&self, layer: ObjectLayer) -> BroadPhaseLayer {
        BroadPhaseLayer((layer != FLOOR).into())
    }
}

impl ObjectVsBroadPhaseLayerFilter for Layers {
    fn should_collide(&self, layer1: ObjectLayer, layer2: BroadPhaseLayer) -> bool {
        layer1 != OTHER_BROAD_PHASE_LAYER || layer2.0 != 0
    }
}

impl ObjectLayerPairFilter for Layers {
    fn should_collide(&self, layer1: ObjectLayer, layer2: ObjectLayer) -> bool {
        layer1 != OTHER_LAYER && layer2 != OTHER_LAYER
    }
}

struct World {
    system: PhysicsSystem,
    pool: JobSystemThreadPool,
    is_custom: bool,
}

impl World {
    /// With a box whose top is at Y = 0.
    fn new(is_custom: bool) -> Self {
        let system = PhysicsSystem::new(PhysicsSystemSettings {
            max_bodies: 80,
            num_body_mutexes: 0,
            max_body_pairs: 16,
            max_contact_constraints: 16,
            broad_phase_layer_interface: Arc::new(Layers),
            object_vs_broad_phase_layer_filter: Arc::new(Layers),
            object_layer_pair_filter: Arc::new(Layers),
        });
        let world = Self {
            system: system.unwrap(),
            pool: JobSystemThreadPool::new(Some(rustyjolt_testkit::workers(3))).unwrap(),
            is_custom,
        };
        world.add_box(Vec3::new(20.0, 1.0, 20.0), Vec3::new(0.0, -1.0, 0.0), false);
        world
    }

    fn add_box(&self, half_extent: Vec3, position: Vec3, is_sensor: bool) -> BodyID {
        let shape = BoxShape::new(half_extent, 0.0, None).unwrap();
        let position = RVec3::zero() + position;
        let mut settings = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Static, FLOOR);
        settings.is_sensor = is_sensor;
        self.system.get_body_interface().create_and_add_body(&settings, EActivation::DontActivate).unwrap()
    }

    /// A cube of size 1. It only takes part in the step if there are no custom updates.
    fn add_cube(&self, height: f32, layer: ObjectLayer) -> BodyID {
        let cube = Arc::new(SoftBodySharedSettings::create_cube(2, 1.0).unwrap());
        let position = RVec3::zero() + Vec3::new(0.0, height, 0.0);
        let settings = SoftBodyCreationSettings::new(cube, position, Quat::identity(), layer);
        let bi = self.system.get_body_interface();
        let id = bi.create_soft_body(&settings).unwrap();
        if !self.is_custom {
            bi.add_body(id, EActivation::Activate).unwrap();
        }
        id
    }

    fn update(&self, id: BodyID) {
        if self.is_custom {
            self.system.custom_update_soft_body(id, 0.02).unwrap();
        } else {
            assert_eq!(self.system.update(0.02, 1, &self.pool.job_system()), EPhysicsUpdateError::NONE);
        }
    }
}

struct NoFloor;

impl SimShapeFilter for NoFloor {
    fn should_collide(&self, _: BodyRef, _: &Shape, _: SubShapeID, _: BodyRef, _: &Shape, _: SubShapeID) -> bool {
        false
    }
}

#[test]
fn filters() {
    for is_custom in [false, true] {
        for (layer, has_filter, falls) in [
            (HITS, false, false),
            (OTHER_LAYER, false, true),
            (OTHER_BROAD_PHASE_LAYER, false, true),
            (HITS, true, true),
        ] {
            let world = World::new(is_custom);
            if has_filter {
                world.system.set_sim_shape_filter(Some(Arc::new(NoFloor)));
            }
            let cube = world.add_cube(0.6, layer);
            (0..50).for_each(|_| world.update(cube));
            let height = world.system.get_body_interface().get_position(cube).get_y();
            assert_eq!(height < 0.0, falls, "{is_custom} {layer:?} {has_filter}: {height}");
        }
    }
}

#[test]
fn combine_functions() {
    for is_custom in [false, true] {
        let run = |velocity_y, num_steps, friction: CombineFunction, restitution: CombineFunction| {
            let world = World::new(is_custom);
            world.system.set_combine_friction(friction);
            world.system.set_combine_restitution(restitution);
            let cube = world.add_cube(0.51, HITS);
            let bi = world.system.get_body_interface();
            // A soft body has the velocity of its vertices
            let mut lock = world.system.get_body_lock_interface().write(cube).unwrap();
            for vertex in lock.body().get_soft_body_mut().unwrap().get_vertices_mut() {
                vertex.velocity = Vec3::new(2.0, velocity_y, 0.0);
            }
            drop(lock);
            (0..num_steps).for_each(|_| world.update(cube));
            let position = bi.get_position(cube);
            (position.get_x(), position.get_y())
        };
        let (slides, _) = run(0.0, 40, |_, _, _, _| 0.0, |_, _, _, _| 0.0);
        let (sticks, _) = run(0.0, 40, |_, _, _, _| 1.0, |_, _, _, _| 0.0);
        let (_, lies) = run(-2.0, 5, |_, _, _, _| 0.0, |_, _, _, _| 0.0);
        let (_, bounces) = run(-2.0, 5, |_, _, _, _| 0.0, |_, _, _, _| 1.0);
        assert!(slides > sticks + 0.1, "{slides} {sticks}");
        assert!(bounces > lies, "{bounces} {lies}");
    }
}

/// The other bodies of the calls.
#[derive(Default)]
struct Listener {
    is_custom: bool,
    validated: Mutex<Vec<BodyID>>,
    sensors: Mutex<Option<Vec<BodyID>>>,
}

impl SoftBodyContactListener for Listener {
    fn on_soft_body_contact_validate(
        &self,
        context: Option<StepContext>,
        _: BodyRef,
        other_body: BodyRef,
        _: &mut SoftBodyContactSettings,
    ) -> SoftBodyValidateResult {
        assert_eq!(context.is_none(), self.is_custom);
        self.validated.lock().unwrap().push(other_body.get_id());
        SoftBodyValidateResult::AcceptContact
    }

    fn on_soft_body_contact_added(&self, context: Option<StepContext>, _: BodyRef, manifold: &SoftBodyManifold) {
        assert_eq!(context.is_none(), self.is_custom);
        let sensors = 0..manifold.get_num_sensor_contacts();
        let sensors = sensors.map(|i| manifold.get_sensor_contact_body_id(i)).collect();
        assert!(self.sensors.lock().unwrap().replace(sensors).is_none());
    }
}

/// The last sensor takes the place of one that is removed.
#[test]
fn the_order_of_sensors() {
    for is_custom in [false, true] {
        let mut has_other_order = false;
        for hits in 1..64_u32 {
            let world = World::new(is_custom);
            world.system.set_gravity(Vec3::zero());
            let listener = Arc::new(Listener { is_custom, ..Default::default() });
            world.system.set_soft_body_contact_listener(Some(listener.clone()));
            // In the middle of the cube a sensor has no vertex
            let sensors: Vec<_> = (0..6)
                .map(|i| {
                    let corner = if i % 2 == 0 { 0.5 } else { -0.5 };
                    let offset = if hits >> i & 1 != 0 { corner } else { 0.0 };
                    world.add_box(Vec3::replicate(0.1), Vec3::new(0.0, 2.0, 0.0) + Vec3::replicate(offset), true)
                })
                .collect();
            let cube = world.add_cube(2.0, HITS);
            world.update(cube);

            let has_contact = |id: &BodyID| hits >> sensors.iter().position(|s| s == id).unwrap() & 1 != 0;
            let validated = listener.validated.lock().unwrap();
            let mut expected = validated.clone();
            assert_eq!(expected.len(), 6);
            for i in (0..6).rev() {
                if !has_contact(&expected[i]) {
                    expected.swap_remove(i);
                }
            }
            assert_eq!(listener.sensors.lock().unwrap().as_ref(), Some(&expected));
            has_other_order |= validated.iter().filter(|id| has_contact(id)).ne(&expected);
        }
        assert!(has_other_order);
    }
}

#[test]
fn a_vertex_on_the_surface_has_no_contact() {
    for is_custom in [false, true] {
        for (height, has_contact) in [(0.5, false), (0.499, true)] {
            let world = World::new(is_custom);
            world.system.set_gravity(Vec3::zero());
            let listener = Arc::new(Listener { is_custom, ..Default::default() });
            world.system.set_soft_body_contact_listener(Some(listener.clone()));
            let cube = world.add_cube(height, HITS);
            world.update(cube);
            assert_eq!(listener.validated.lock().unwrap().len(), 1);
            assert_eq!(listener.sensors.lock().unwrap().is_some(), has_contact);
        }
    }
}

#[test]
fn a_custom_update_does_not_activate() {
    let world = World::new(true);
    let cube = world.add_cube(2.0, HITS);
    let bi = world.system.get_body_interface();
    bi.add_body(cube, EActivation::DontActivate).unwrap();
    world.update(cube);
    assert!(bi.get_position(cube).get_y() < 2.0);
    assert!(!bi.is_active(cube));
}

#[test]
fn the_time_before_sleep() {
    for (time_before_sleep, is_active) in [(0.05, false), (0.5, true)] {
        let world = World::new(false);
        world.system.set_gravity(Vec3::zero());
        world.system.set_physics_settings(PhysicsSettings { time_before_sleep, ..Default::default() });
        let cube = world.add_cube(2.0, HITS);
        (0..10).for_each(|_| world.update(cube));
        assert_eq!(world.system.get_body_interface().is_active(cube), is_active);
    }
}

/// The index and if the body is active now, in the order of the calls.
#[derive(Default)]
struct Activations(Mutex<Vec<(u32, bool)>>);

impl BodyActivationListener for Activations {
    fn on_body_activated(&self, id: BodyID, _: u64) {
        self.0.lock().unwrap().push((id.get_index(), true));
    }

    fn on_body_deactivated(&self, id: BodyID, _: u64) {
        self.0.lock().unwrap().push((id.get_index(), false));
    }
}

/// C++ puts 64 bodies to sleep at once, wherever they are in the list, and the others after the last body has hit the box.
#[test]
fn the_order_of_activations() {
    let run = |hit_in_step: Option<u32>| {
        let world = World::new(false);
        world.system.set_gravity(Vec3::zero());
        world.system.set_physics_settings(PhysicsSettings { time_before_sleep: 0.05, ..Default::default() });
        let bi = world.system.get_body_interface();
        let shape = BoxShape::new(Vec3::replicate(1.0), 0.0, None).unwrap();
        let position = RVec3::zero() + Vec3::new(0.0, 500.0, 0.0);
        let sleeping_box = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, HITS);
        let sleeping_box = bi.create_and_add_body(&sleeping_box, EActivation::DontActivate).unwrap();
        let cubes: Vec<_> = (0..69).map(|i| world.add_cube(3.0 + 3.0 * i as f32, HITS)).collect();
        let listener = Arc::new(Activations::default());
        world.system.set_body_activation_listener(Some(listener.clone()));
        for step in 0..20 {
            if hit_in_step == Some(step) {
                let last = world.add_cube(501.4, HITS);
                assert!(last.get_index() > cubes[cubes.len() - 1].get_index());
                bi.set_linear_velocity(last, Vec3::new(0.0, -5.0, 0.0));
                listener.0.lock().unwrap().clear();
            }
            bi.reset_sleep_timer(cubes[0]);
            world.update(cubes[0]);
            let calls = std::mem::take(&mut *listener.0.lock().unwrap());
            if !calls.is_empty() {
                return (step, calls, sleeping_box.get_index(), cubes[0].get_index());
            }
        }
        panic!("nothing sleeps");
    };
    let (step, ..) = run(None);
    let (same_step, calls, sleeping_box, first) = run(Some(step));
    assert_eq!(same_step, step);
    let sleeping = |range: std::ops::Range<u32>| range.map(move |i| (first + i, false));
    let expected: Vec<_> = sleeping(1..65).chain([(sleeping_box, true)]).chain(sleeping(65..69)).collect();
    assert_eq!(calls, expected);
}
