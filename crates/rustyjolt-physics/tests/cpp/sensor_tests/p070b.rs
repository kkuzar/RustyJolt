// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::common::{Approx, assert_approx};
use crate::contact_listener_tests::logging_contact_listener::{EType, LogEntry, LoggingContactListener, contains};
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::layers;
use EActivation::{Activate, DontActivate};
use EMotionType::{Dynamic, Kinematic, Static};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use std::sync::Arc;

const DISCRETE: EMotionQuality = EMotionQuality::Discrete;

fn context() -> PhysicsTestContext {
    PhysicsTestContext::new(1.0 / 60.0, 1)
}

fn listen(c: &PhysicsTestContext) -> Arc<LoggingContactListener> {
    let listener = Arc::new(LoggingContactListener::default());
    c.system.set_contact_listener(Some(listener.clone()));
    listener
}

fn read<R>(c: &PhysicsTestContext, id: BodyID, f: impl FnOnce(BodyRef) -> R) -> R {
    f(c.system.get_body_lock_interface().read(id).unwrap().body())
}

/// For the calls on a body that the body interface does with other effects.
fn step(c: &PhysicsTestContext, id: BodyID, f: impl FnOnce(BodyStep)) {
    f(c.system.get_body_lock_interface().write(id).unwrap().body().as_step());
}

fn island(c: &PhysicsTestContext, id: BodyID) -> u32 {
    read(c, id, |b| b.get_island_index_internal())
}

fn sensor_settings(motion: EMotionType, layer: ObjectLayer) -> BodyCreationSettings {
    let shape = BoxShape::new(Vec3::replicate(1.0), DEFAULT_CONVEX_RADIUS, None).unwrap();
    let mut settings = BodyCreationSettings::new(shape, RVec3::zero(), Quat::identity(), motion, layer);
    settings.is_sensor = true;
    settings
}

/// A discrete box with a half extent of 0.5 in the moving layer.
fn add_box(c: &PhysicsTestContext, position: RVec3, motion: EMotionType, activation: EActivation) -> BodyID {
    let (rotation, half_extent) = (Quat::identity(), Vec3::replicate(0.5));
    c.create_box(position, rotation, motion, DISCRETE, layers::MOVING, half_extent, activation)
}

/// A box that moves down through a sensor. With `sensor_first` false the sensor is created after the box.
fn body_vs_sensor(motion: EMotionType, sensor_motion: EMotionType, sensor_first: bool) {
    let c = context();
    if motion == Dynamic {
        c.zero_gravity();
    }
    let listener = listen(&c);
    let add_sensor = || {
        let activation = if sensor_motion == Static { DontActivate } else { Activate };
        c.create_body(&sensor_settings(sensor_motion, layers::SENSOR), activation)
    };
    let add_body = || {
        let id = add_box(&c, RVec3::new(0.0, 2.0, 0.0), motion, Activate);
        step(&c, id, |b| b.set_linear_velocity(Vec3::new(0.0, -1.0, 0.0)));
        id
    };
    let (sensor, body) = if sensor_first {
        let sensor = add_sensor();
        (sensor, add_body())
    } else {
        let body = add_body();
        (add_sensor(), body)
    };

    c.simulate_single_step();
    assert_eq!(listener.take().len(), 0);

    c.simulate(0.5 + c.get_step_delta_time(), || {});
    assert!(contains(&listener.take(), EType::Add, body, sensor));

    c.simulate_single_step();
    let log = listener.take();
    assert!(contains(&log, EType::Persist, body, sensor));
    assert!(!contains(&log, EType::Remove, body, sensor));

    // It left the sensor at the bottom side
    c.simulate(3.0, || {});
    assert!(contains(&listener.take(), EType::Remove, body, sensor));
    let expected = RVec3::new(0.0, (-1.5 - 3.0 * c.delta_time) as Real, 0.0);
    assert_approx!(c.system.get_body_interface().get_position(body), expected, 1.0e-4);
}

// CPP: SensorTests::TestDynamicVsSensor
#[test]
fn test_dynamic_vs_sensor() {
    body_vs_sensor(Dynamic, Static, true);
}

// CPP: SensorTests::TestKinematicVsSensor
#[test]
fn test_kinematic_vs_sensor() {
    body_vs_sensor(Kinematic, Static, true);
}

// CPP: SensorTests::TestKinematicVsKinematicSensor
#[test]
fn test_kinematic_vs_kinematic_sensor() {
    body_vs_sensor(Kinematic, Kinematic, true);
}

// CPP: SensorTests::TestKinematicVsKinematicSensorReversed
#[test]
fn test_kinematic_vs_kinematic_sensor_reversed() {
    // The order of the bodies swaps their places in the list of active bodies
    body_vs_sensor(Kinematic, Kinematic, false);
}

/// A sensor, a floor, and a sleeping box that penetrates the floor.
fn sleeping_vs_sensor(c: &PhysicsTestContext, motion: EMotionType) -> [BodyID; 3] {
    let activation = if motion == Static { DontActivate } else { Activate };
    let sensor = c.create_body(&sensor_settings(motion, layers::SENSOR), activation);
    let floor = c.create_floor();
    let y = 0.5 - c.system.get_physics_settings().max_penetration_distance;
    let body = add_box(c, RVec3::new(0.0, y as Real, 0.0), Dynamic, DontActivate);
    [sensor, floor, body]
}

// CPP: SensorTests::TestDynamicSleepingVsStaticSensor
#[test]
fn test_dynamic_sleeping_vs_static_sensor() {
    let c = context();
    let listener = listen(&c);
    let [sensor, floor, body] = sleeping_vs_sensor(&c, Static);
    let bi = c.system.get_body_interface();

    // The box sleeps: no contact
    c.simulate_single_step();
    assert_eq!(listener.take().len(), 0);
    assert!(!bi.is_active(sensor));
    assert_eq!(island(&c, body), Body::INACTIVE_INDEX);

    bi.activate_body(body);
    c.simulate_single_step();
    let log = listener.take();
    assert_eq!(log.len(), 4);
    for other in [floor, sensor] {
        assert!(contains(&log, EType::Validate, other, body));
        assert!(contains(&log, EType::Add, other, body));
    }
    assert!(!bi.is_active(sensor));
    assert_ne!(island(&c, body), Body::INACTIVE_INDEX);

    // It goes to sleep and the contacts are removed
    c.simulate(1.0, || {});
    assert!(!bi.is_active(body));
    let log = listener.take();
    assert!(contains(&log, EType::Remove, floor, body));
    assert!(contains(&log, EType::Remove, sensor, body));
    assert!(!bi.is_active(sensor));
    assert_eq!(island(&c, body), Body::INACTIVE_INDEX);
}

// CPP: SensorTests::TestDynamicSleepingVsKinematicSensor
#[test]
fn test_dynamic_sleeping_vs_kinematic_sensor() {
    let c = context();
    let listener = listen(&c);
    // The sensor is active, so it keeps finding contacts with sleeping bodies
    let [sensor, floor, body] = sleeping_vs_sensor(&c, Kinematic);
    let bi = c.system.get_body_interface();
    let inactive = Body::INACTIVE_INDEX;
    let check_islands = |body_active: bool| {
        assert_ne!(island(&c, sensor), inactive);
        assert_eq!(island(&c, body) != inactive, body_active);
        if body_active {
            // They do not interact, so they are not in the same island
            assert_ne!(island(&c, sensor), island(&c, body));
        }
    };

    c.simulate_single_step();
    let log = listener.take();
    assert_eq!(log.len(), 2);
    assert!(contains(&log, EType::Validate, sensor, body));
    assert!(contains(&log, EType::Add, sensor, body));
    check_islands(false);

    c.simulate_single_step();
    let log = listener.take();
    assert_eq!(log.len(), 1);
    assert!(contains(&log, EType::Persist, sensor, body));
    check_islands(false);

    bi.activate_body(body);
    c.simulate_single_step();
    let log = listener.take();
    assert_eq!(log.len(), 3);
    assert!(contains(&log, EType::Validate, floor, body));
    assert!(contains(&log, EType::Add, floor, body));
    assert!(contains(&log, EType::Persist, sensor, body));
    check_islands(true);

    c.simulate_single_step();
    let log = listener.take();
    assert!(log.len() >= 2); // There are validates too when the contact cache is not used
    for other in [floor, sensor] {
        assert!(contains(&log, EType::Persist, other, body));
        assert!(!contains(&log, EType::Remove, other, body));
    }
    check_islands(true);

    // Asleep, the contact with the floor is removed, the one with the sensor is not
    c.simulate(1.0, || {});
    assert!(!bi.is_active(body));
    let log = listener.take();
    assert!(contains(&log, EType::Remove, floor, body));
    assert!(!contains(&log, EType::Remove, sensor, body));
}

// CPP: SensorTests::TestSensorVsSensor
#[test]
fn test_sensor_vs_sensor() {
    for sensor_detects_sensor in [false, true] {
        let c = context();
        let listener = listen(&c);

        // Sensors collide in the moving layer, not in the sensor layer
        let layer = if sensor_detects_sensor { layers::MOVING } else { layers::SENSOR };
        let mut settings = sensor_settings(Static, layer);
        let id1 = c.create_body(&settings, DontActivate);

        settings.motion_type = Kinematic;
        settings.position = RVec3::new(0.0, 3.0, 0.0);
        settings.linear_velocity = Vec3::new(0.0, -2.0, 0.0);
        let id2 = c.create_body(&settings, Activate);

        c.simulate_single_step();
        assert_eq!(listener.take().len(), 0);

        // `Contains` when the sensors detect each other, else no calls at all
        let check = |log: &[LogEntry], kind| {
            if sensor_detects_sensor {
                assert!(contains(log, kind, id1, id2));
            } else {
                assert_eq!(log.len(), 0);
            }
        };

        c.simulate(0.5 + c.delta_time, || {});
        check(&listener.take(), EType::Add);

        c.simulate_single_step();
        let log = listener.take();
        check(&log, EType::Persist);
        if sensor_detects_sensor {
            assert!(!contains(&log, EType::Remove, id1, id2));
        }

        c.simulate(2.0, || {});
        check(&listener.take(), EType::Remove);
        let expected = settings.position + settings.linear_velocity * (2.5 + 3.0 * c.delta_time);
        assert_approx!(c.system.get_body_interface().get_position(id2), expected, 1.0e-4);
    }
}

/// Makes the contacts of one body into sensor contacts.
struct SensorOverridingListener {
    log: LoggingContactListener,
    body: BodyID,
}

impl SensorOverridingListener {
    fn override_sensor(&self, body1: BodyRef, body2: BodyRef, settings: &mut ContactSettings) {
        debug_assert!(!settings.is_sensor);
        if body1.get_id() == self.body || body2.get_id() == self.body {
            settings.is_sensor = true;
        }
    }
}

impl ContactListener for SensorOverridingListener {
    fn on_contact_validate(
        &self,
        context: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        base_offset: RVec3,
        result: &CollideShapeResult,
    ) -> ValidateResult {
        self.log.on_contact_validate(context, body1, body2, base_offset, result)
    }

    fn on_contact_added(
        &self,
        context: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        manifold: &ContactManifold,
        settings: &mut ContactSettings,
    ) {
        self.log.on_contact_added(context, body1, body2, manifold, settings);
        self.override_sensor(body1, body2, settings);
    }

    fn on_contact_persisted(
        &self,
        context: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        manifold: &ContactManifold,
        settings: &mut ContactSettings,
    ) {
        self.log.on_contact_persisted(context, body1, body2, manifold, settings);
        self.override_sensor(body1, body2, settings);
    }

    fn on_contact_removed(&self, context: StepContext, pair: &SubShapeIDPair) {
        self.log.on_contact_removed(context, pair);
    }
}

/// A static box and two boxes that move to it, where the contacts of the second are sensor contacts.
fn overriding(
    c: &PhysicsTestContext,
    static_half_extent: Vec3,
    quality: EMotionQuality,
    half_extent: f32,
    positions: [RVec3; 2],
    velocity: Vec3,
    restitution: Option<f32>,
) -> (Arc<SensorOverridingListener>, BodyID, [BodyID; 2]) {
    let shape = BoxShape::new(static_half_extent, DEFAULT_CONVEX_RADIUS, None).unwrap();
    let settings = BodyCreationSettings::new(shape, RVec3::zero(), Quat::identity(), Static, layers::NON_MOVING);
    let static_id = c.create_body(&settings, DontActivate);

    let bodies = positions.map(|position| {
        let (rotation, half_extent) = (Quat::identity(), Vec3::replicate(half_extent));
        let id = c.create_box(position, rotation, Dynamic, quality, layers::MOVING, half_extent, Activate);
        step(c, id, |b| b.set_allow_sleeping(false));
        step(c, id, |b| b.set_linear_velocity(velocity));
        if let Some(restitution) = restitution {
            c.system.get_body_interface().set_restitution(id, restitution);
        }
        id
    });
    let listener = Arc::new(SensorOverridingListener { log: Default::default(), body: bodies[1] });
    c.system.set_contact_listener(Some(listener.clone()));
    (listener, static_id, bodies)
}

// CPP: SensorTests::TestContactListenerMakesSensor
#[test]
fn test_contact_listener_makes_sensor() {
    let c = context();
    c.zero_gravity();
    let positions = [RVec3::new(-2.0, 2.0, 0.0), RVec3::new(2.0, 2.0, 0.0)];
    let velocity = Vec3::new(0.0, -1.0, 0.0);
    let (listener, static_id, [body1, body2]) =
        overriding(&c, Vec3::new(5.0, 1.0, 5.0), DISCRETE, 0.5, positions, velocity, None);

    c.simulate_single_step();
    assert_eq!(listener.log.take().len(), 0);

    c.simulate(0.5, || {});
    let log = listener.log.take();
    assert!(contains(&log, EType::Add, body1, static_id));
    assert!(contains(&log, EType::Add, body2, static_id));

    c.simulate_single_step();
    let log = listener.log.take();
    for body in [body1, body2] {
        assert!(contains(&log, EType::Persist, body, static_id));
        assert!(!contains(&log, EType::Remove, body, static_id));
    }

    // One rests on the static body, the other has fallen through
    c.simulate(3.0 + c.delta_time, || {});
    let log = listener.log.take();
    assert!(contains(&log, EType::Persist, body1, static_id));
    assert!(!contains(&log, EType::Remove, body1, static_id));
    assert!(contains(&log, EType::Remove, body2, static_id));
    let bi = c.system.get_body_interface();
    assert_approx!(bi.get_position(body1), RVec3::new(-2.0, 1.5, 0.0), 5.0e-3);
    let expected = RVec3::new(2.0, (-1.5 - 3.0 * c.delta_time) as Real, 0.0);
    assert_approx!(bi.get_position(body2), expected, 1.0e-4);
}

// CPP: SensorTests::TestContactListenerMakesSensorCCD
#[test]
fn test_contact_listener_makes_sensor_ccd() {
    let c = context();
    c.zero_gravity();
    let slop = c.system.get_physics_settings().penetration_slop;
    let positions = [RVec3::new(-0.5, 2.0, 0.0), RVec3::new(-0.5, -2.0, 0.0)];
    let velocity = Vec3::new(500.0, 0.0, 0.0);
    let quality = EMotionQuality::LinearCast;
    let (listener, static_id, [body1, body2]) =
        overriding(&c, Vec3::new(0.1, 10.0, 10.0), quality, 0.1, positions, velocity, Some(1.0));
    let bi = c.system.get_body_interface();

    c.simulate_single_step();
    let log = listener.log.take();
    assert!(contains(&log, EType::Add, body1, static_id));
    assert!(contains(&log, EType::Add, body2, static_id));
    // The first moved to the surface of the static body, the second passed through it
    let surface = positions[0] + RVec3::new((0.3 + slop) as Real, 0.0, 0.0);
    assert_approx!(bi.get_position(body1), surface, 1.0e-4);
    assert_approx!(bi.get_position(body2), positions[1] + RVec3::from(velocity * c.delta_time), 1.0e-4);

    // The sensor contact is removed, the other persists because it starts penetrating
    c.simulate_single_step();
    let log = listener.log.take();
    assert!(contains(&log, EType::Persist, body1, static_id));
    assert!(contains(&log, EType::Remove, body2, static_id));

    c.simulate_single_step();
    assert!(contains(&listener.log.take(), EType::Remove, body1, static_id));
}

// CPP: SensorTests::TestSensorVsStatic
#[test]
fn test_sensor_vs_static() {
    let c = context();
    let listener = listen(&c);
    let add_static = || {
        let (position, layer) = (RVec3::zero(), layers::NON_MOVING);
        c.create_sphere(position, 1.0, Static, DISCRETE, layer, DontActivate)
    };
    let static1 = add_static();
    // In a layer that collides with static
    let sensor = c.create_body(&sensor_settings(Kinematic, layers::MOVING), Activate);
    let static2 = add_static(); // After the sensor, so that its ID is higher

    c.simulate_single_step();
    assert_eq!(listener.take().len(), 0);

    step(&c, sensor, |b| b.set_collide_kinematic_vs_non_dynamic(true));
    c.simulate_single_step();
    let log = listener.take();
    assert_eq!(log.len(), 4); // With the validates
    assert!(contains(&log, EType::Add, static1, sensor));
    assert!(contains(&log, EType::Add, static2, sensor));

    step(&c, sensor, |b| b.set_collide_kinematic_vs_non_dynamic(false));
    c.simulate_single_step();
    let log = listener.take();
    assert_eq!(log.len(), 2);
    assert!(contains(&log, EType::Remove, static1, sensor));
    assert!(contains(&log, EType::Remove, static2, sensor));
}
