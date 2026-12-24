// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What C++ cannot do with a vehicle: wrong settings, bodies that are gone, callbacks that do what they must not.
#![allow(clippy::useless_conversion, clippy::unnecessary_cast)] // `Real` is `f32` or `f64`

#[path = "common/scene.rs"]
#[allow(dead_code)]
mod scene;

use rustyjolt_math::{Quat, RVec3, Vec3, degrees_to_radians};
use rustyjolt_physics::*;
use rustyjolt_stream::*;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering::Relaxed};

#[derive(Default)]
struct NoSettings {
    no_sleep: bool,
}

rtti!(NoSettings, "TestVehicleControllerSettings": dyn VehicleControllerSettings);

impl VehicleControllerSettings for NoSettings {
    fn construct_controller(
        &self,
        _wheels: &[Arc<dyn WheelSettings>],
    ) -> Result<Box<dyn VehicleController>, VehicleError> {
        Ok(Box::new(NoController(self.no_sleep)))
    }

    fn save_binary_state(&self, stream: &mut dyn std::io::Write) -> std::io::Result<()> {
        self.get_rtti().get_hash().save_binary_state(stream)
    }

    fn restore_binary_state(&mut self, _: &mut StreamIn) -> std::io::Result<()> {
        Ok(())
    }
}

struct NoController(bool);

impl VehicleController for NoController {
    fn get_settings(&self, _: &Vehicle) -> Arc<dyn VehicleControllerSettings> {
        Arc::new(NoSettings { no_sleep: self.0 })
    }

    fn allow_sleep(&self) -> bool {
        !self.0
    }

    fn pre_collide(&mut self, _: &mut Vehicle, _: &StepListenerContext, _: f32) {}

    fn post_collide(&mut self, _: &mut Vehicle, _: &StepListenerContext, _: f32) {}

    fn solve_longitudinal_and_lateral_constraints(&mut self, vehicle: &mut Vehicle, bodies: Bodies, _: f32) -> bool {
        // Also for the wheels without contact
        let mut impulse = false;
        for wheel in vehicle.get_wheels_mut() {
            impulse |= wheel.solve_longitudinal_constraint_part(bodies, -1.0, 1.0);
            impulse |= wheel.solve_lateral_constraint_part(bodies, -1.0, 1.0);
        }
        impulse
    }

    fn save_state(&self, _: &mut StateRecorder) -> std::io::Result<()> {
        Ok(())
    }

    fn restore_state(&mut self, _: &mut StateRecorder) -> std::io::Result<()> {
        Ok(())
    }
}

fn settings() -> VehicleConstraintSettings {
    let wheels = [(0.9, 1.5), (-0.9, 1.5), (0.9, -1.5), (-0.9, -1.5)].map(|(x, z)| {
        let position = Vec3::new(x, -0.18, z);
        Some(Arc::new(WheelSettingsBase { position, ..Default::default() }) as Arc<dyn WheelSettings>)
    });
    VehicleConstraintSettings {
        wheels: wheels.into(),
        anti_roll_bars: vec![VehicleAntiRollBar::default()],
        controller: Some(Arc::new(NoSettings::default())),
        ..Default::default()
    }
}

fn add_box(system: &PhysicsSystem, half: Vec3, y: f32, motion: EMotionType) -> BodyID {
    let shape = BoxShape::new(half, 0.05, None).unwrap();
    let layer = ObjectLayer((motion != EMotionType::Static).into());
    let position = RVec3::new(0.0, y.into(), 0.0);
    let settings = BodyCreationSettings::new(shape, position, Quat::identity(), motion, layer);
    system.get_body_interface().create_and_add_body(&settings, EActivation::Activate).unwrap()
}

/// A floor, a vehicle above it and its constraint.
struct World {
    system: PhysicsSystem,
    jobs: scene::Jobs,
    floor: BodyID,
    car: BodyID,
    id: ConstraintId,
}

impl World {
    fn new(floor_motion: EMotionType, car_motion: EMotionType) -> Self {
        let system = scene::system([16, 64, 64]);
        let floor = add_box(&system, Vec3::new(20.0, 0.5, 20.0), -0.5, floor_motion);
        if floor_motion == EMotionType::Dynamic {
            system.get_body_interface().set_gravity_factor(floor, 0.0);
        }
        let car = add_box(&system, Vec3::new(0.9, 0.2, 2.0), 0.9, car_motion);
        let mut vehicle = {
            let lock = system.get_body_lock_interface().read(car).unwrap();
            VehicleConstraint::new(lock.body(), &settings()).unwrap()
        };
        let tester = VehicleCollisionTesterRay::new(ObjectLayer(1), Vec3::axis_y(), degrees_to_radians(80.0));
        vehicle.set_vehicle_collision_tester(Arc::new(tester));
        let id = system.add_constraint(Box::new(vehicle));
        system.add_step_listener(Arc::new(VehicleStepListener(id)));
        Self { system, jobs: scene::jobs(2), floor, car, id }
    }

    fn step(&self, steps: u32) {
        for _ in 0..steps {
            assert_eq!(self.system.update(1.0 / 60.0, 1, &self.jobs), EPhysicsUpdateError::NONE);
        }
    }

    fn vehicle<R>(&self, f: impl FnOnce(&mut VehicleConstraint) -> R) -> R {
        self.system.with_constraint_as(self.id, f).unwrap()
    }

    fn contacts(&self) -> usize {
        self.vehicle(|v| v.get_wheels().iter().filter(|wheel| wheel.has_contact()).count())
    }

    fn height(&self) -> f32 {
        self.system.get_body_interface().get_position(self.car).get_y() as f32
    }
}

#[test]
fn wrong_settings_are_errors() {
    let system = scene::system([4, 4, 4]);
    let car = add_box(&system, Vec3::one(), 0.0, EMotionType::Dynamic);
    let lock = system.get_body_lock_interface().read(car).unwrap();
    let error = |change: fn(&mut VehicleConstraintSettings)| {
        let mut s = settings();
        change(&mut s);
        VehicleConstraint::new(lock.body(), &s).err()
    };
    assert_eq!(error(|_| {}), None);
    assert_eq!(error(|s| s.wheels.clear()), Some(VehicleError::NoWheels));
    assert_eq!(error(|s| s.wheels[2] = None), Some(VehicleError::Wheel(2)));
    assert_eq!(error(|s| s.controller = None), Some(VehicleError::NoController));
    for wheel in [-1, 4] {
        let mut s = settings();
        s.anti_roll_bars.push(VehicleAntiRollBar { left_wheel: wheel, ..Default::default() });
        assert_eq!(VehicleConstraint::new(lock.body(), &s).err(), Some(VehicleError::AntiRollBar(1)));
        s.anti_roll_bars[1] = VehicleAntiRollBar { right_wheel: wheel, ..Default::default() };
        assert_eq!(VehicleConstraint::new(lock.body(), &s).err(), Some(VehicleError::AntiRollBar(1)));
    }
}

#[test]
fn settings_that_cpp_cannot_save_or_restore_are_errors() {
    let mut factory = Factory::default();
    for class in [VehicleConstraintSettings::RTTI, NoSettings::RTTI] {
        assert!(factory.register(class));
    }
    let save = |s: &VehicleConstraintSettings| {
        let mut bytes = Vec::new();
        s.save_binary_state(&mut bytes).map(|()| bytes)
    };
    assert!(save(&VehicleConstraintSettings { controller: None, ..settings() }).is_err());
    assert!(save(&VehicleConstraintSettings { wheels: vec![None], ..settings() }).is_err());

    assert!(factory.register(WheelSettingsBase::RTTI));
    let restore = |bytes: &[u8]| restore_constraint_settings(&mut StreamIn::new(&mut &bytes[..], &factory));
    for wheels in [Vec::new(), settings().wheels] {
        let saved = save(&VehicleConstraintSettings { wheels, ..settings() }).unwrap();
        // Nothing after the settings is read
        let mut longer = saved.clone();
        longer.extend([7; 100]);
        let mut stream = &longer[..];
        let restored = restore_constraint_settings(&mut StreamIn::new(&mut stream, &factory)).unwrap();
        assert_eq!((save_any(&*restored), stream.len()), (saved.clone(), 100));
        (0..saved.len()).for_each(|end| assert!(restore(&saved[..end]).is_err(), "{end}"));
        // Another class of controller
        let mut unknown = saved.clone();
        *unknown.last_mut().unwrap() ^= 1;
        assert!(restore(&unknown).is_err());
    }
    // A number of wheels that the stream does not have
    let mut huge = save(&VehicleConstraintSettings { wheels: Vec::new(), ..settings() }).unwrap();
    let number = huge.len() - 8;
    huge[number..number + 4].fill(0xff);
    assert!(restore(&huge).is_err());
}

fn save_any(settings: &dyn ConstraintSettings) -> Vec<u8> {
    let mut bytes = Vec::new();
    settings.save_binary_state(&mut bytes).unwrap();
    bytes
}

#[test]
fn a_vehicle_stands_on_its_wheels() {
    let world = World::new(EMotionType::Static, EMotionType::Dynamic);
    world.step(120);
    assert_eq!(world.contacts(), 4);
    assert!(world.height() > 0.6, "{}", world.height());
    world.vehicle(|v| {
        assert!(v.get_wheels().iter().all(|wheel| wheel.get_suspension_lambda() > 0.0));
        assert_eq!(v.get_wheels()[0].get_contact_body_id(), world.floor);
        assert_eq!(v.get_world_up(), Vec3::axis_y());
    });

    // The settings of the constraint make the same vehicle again
    let again = world.vehicle(|v| v.get_constraint_settings().unwrap());
    assert!(save_any(&*again).len() > 100);
}

#[test]
fn contact_bodies_that_are_gone() {
    for motion in [EMotionType::Static, EMotionType::Dynamic] {
        let world = World::new(motion, EMotionType::Dynamic);
        world.step(30);
        assert_eq!(world.contacts(), 4);
        // No new collision tests
        world.vehicle(|v| {
            v.set_num_steps_between_collision_test_active(0);
            v.set_num_steps_between_collision_test_inactive(0);
        });
        let bodies = world.system.get_body_interface();
        bodies.remove_body(world.floor);
        world.step(1);
        // C++ keeps a static body that was removed, and cannot keep a dynamic one
        assert_eq!(world.contacts(), if motion == EMotionType::Static { 4 } else { 0 });
        bodies.destroy_body(world.floor);
        world.step(2);
        assert_eq!(world.contacts(), 0);
    }
}

#[test]
fn without_a_listener_destroyed_bodies_are_not_used() {
    let world = World::new(EMotionType::Static, EMotionType::Dynamic);
    let other = World::new(EMotionType::Dynamic, EMotionType::Dynamic);
    for world in [world, other] {
        world.step(30);
        // The listener of the vehicle is replaced by one that does nothing: a second constraint takes its ID
        let constraint = world.system.remove_constraint(world.id).unwrap();
        let id = world.system.add_constraint(constraint);
        world.system.get_body_interface().remove_body(world.floor);
        world.system.get_body_interface().destroy_body(world.floor);
        world.system.get_body_interface().activate_body(world.car);
        world.step(5);
        assert!(world.system.with_constraint(id, |_| {}).is_some());
    }
}

#[test]
fn a_vehicle_whose_body_is_gone_does_nothing() {
    let world = World::new(EMotionType::Static, EMotionType::Dynamic);
    world.step(10);
    world.system.get_body_interface().remove_body(world.car);
    world.step(2);
    world.system.get_body_interface().destroy_body(world.car);
    world.step(2);
    assert_eq!(world.contacts(), 4);

    // A static body cannot move
    let world = World::new(EMotionType::Static, EMotionType::Static);
    world.step(2);
    assert_eq!(world.contacts(), 0);
}

#[test]
fn a_kinematic_vehicle_with_its_own_gravity() {
    let world = World::new(EMotionType::Static, EMotionType::Kinematic);
    world.vehicle(|v| v.override_gravity(Vec3::new(0.0, -20.0, 0.0)));
    world.step(10);
    assert_eq!(world.contacts(), 4);
    assert_eq!(world.height(), 0.9);
}

#[test]
fn a_callback_cannot_change_the_lists_of_the_system() {
    let world = World::new(EMotionType::Static, EMotionType::Dynamic);
    let calls = Arc::new(AtomicU32::new(0));
    let counted = calls.clone();
    // A callback that replaces itself
    world.vehicle(|v| {
        v.set_pre_step_callback(Some(Box::new(move |vehicle, _| {
            counted.fetch_add(1, Relaxed);
            vehicle.set_pre_step_callback(None);
        })));
    });
    world.step(3);
    assert_eq!(calls.load(Relaxed), 1);

    // One that stays, and one after the collision tests
    let counted = calls.clone();
    world.vehicle(|v| v.set_post_step_callback(Some(Box::new(move |_, _| _ = counted.fetch_add(1, Relaxed)))));
    world.step(3);
    assert_eq!(calls.load(Relaxed), 4);
    let counted = calls.clone();
    world.vehicle(|v| v.set_post_collide_callback(Some(Box::new(move |_, _| _ = counted.fetch_add(10, Relaxed)))));
    world.step(2);
    assert_eq!(calls.load(Relaxed), 26);
}

/// Removes and destroys in a callback: a panic with a message, not a deadlock.
#[test]
#[cfg_attr(panic = "abort", ignore = "catches a panic")]
fn removing_in_a_callback_panics() {
    let removals: [fn(&PhysicsSystem, ConstraintId, BodyID); 3] = [
        |system, id, _| _ = system.remove_constraint(id),
        |system, _, car| system.get_body_interface().remove_body(car),
        |system, id, _| _ = system.with_constraint(id, |_| {}),
    ];
    for remove in removals {
        let world = World::new(EMotionType::Static, EMotionType::Dynamic);
        let system = Arc::new(world.system);
        let (weak, id, car) = (Arc::downgrade(&system), world.id, world.car);
        let caught = Arc::new(AtomicU32::new(0));
        let counted = caught.clone();
        system.with_constraint_as(id, |v: &mut VehicleConstraint| {
            v.set_post_collide_callback(Some(Box::new(move |_, _| {
                let system = weak.upgrade().unwrap();
                if catch_unwind(AssertUnwindSafe(|| remove(&system, id, car))).is_err() {
                    counted.fetch_add(1, Relaxed);
                }
            })));
        });
        assert_eq!(system.update(1.0 / 60.0, 1, &world.jobs), EPhysicsUpdateError::NONE);
        assert_eq!(caught.load(Relaxed), 1);
    }
}

#[test]
fn a_disabled_vehicle_does_not_hold() {
    let world = World::new(EMotionType::Static, EMotionType::Dynamic);
    world.vehicle(|v| v.base_mut().enabled = false);
    world.step(120);
    assert!(world.height() < 0.3, "{}", world.height());
}

#[test]
fn a_controller_can_refuse_sleep() {
    for no_sleep in [false, true] {
        let world = World::new(EMotionType::Static, EMotionType::Dynamic);
        let lock = world.system.get_body_lock_interface().read(world.car).unwrap();
        let controller = Some(Arc::new(NoSettings { no_sleep }) as Arc<dyn VehicleControllerSettings>);
        let mut vehicle =
            VehicleConstraint::new(lock.body(), &VehicleConstraintSettings { controller, ..settings() }).unwrap();
        drop(lock);
        vehicle.set_vehicle_collision_tester(world.vehicle(|v| v.get_vehicle_collision_tester().cloned()).unwrap());
        world.system.remove_constraint(world.id);
        let id = world.system.add_constraint(Box::new(vehicle));
        world.system.add_step_listener(Arc::new(VehicleStepListener(id)));
        world.step(300);
        assert_eq!(world.system.get_body_interface().is_active(world.car), no_sleep);
    }
}

#[test]
fn the_wheels_know_the_velocity_of_the_ground() {
    let world = World::new(EMotionType::Kinematic, EMotionType::Dynamic);
    world.system.get_body_interface().set_linear_velocity(world.floor, Vec3::new(1.0, 0.0, 0.0));
    world.step(10);
    world.vehicle(|v| {
        assert!(v.get_wheels().iter().all(|wheel| wheel.get_contact_point_velocity() == Vec3::new(1.0, 0.0, 0.0)));
    });
}

/// A normal along the axle of the wheel, which has no longitudinal direction.
struct Sideways(BodyID);

impl VehicleCollisionTester for Sideways {
    fn collide(&self, _: &StepListenerContext, _: &Vehicle, _: u32, origin: RVec3, _: Vec3) -> Option<WheelHit> {
        Some(WheelHit {
            body: self.0,
            sub_shape: SubShapeID::default(),
            position: origin,
            normal: Vec3::axis_x(),
            suspension_length: 0.4,
        })
    }

    fn predict_contact_properties(
        &self,
        _: &StepListenerContext,
        _: &Vehicle,
        _: u32,
        _: RVec3,
        _: Vec3,
        _: &mut WheelHit,
    ) {
    }
}

#[test]
fn directions_without_a_length() {
    let world = World::new(EMotionType::Static, EMotionType::Dynamic);
    let floor = world.floor;
    // The world up stays when there is no gravity
    world.vehicle(|v| v.override_gravity(Vec3::new(1.0, 0.0, 0.0)));
    world.step(1);
    world.vehicle(|v| v.override_gravity(Vec3::zero()));
    world.vehicle(|v| v.set_vehicle_collision_tester(Arc::new(Sideways(floor))));
    world.system.get_body_interface().set_rotation(world.car, Quat::identity(), EActivation::Activate);
    world.system.get_body_interface().set_angular_velocity(world.car, Vec3::zero());
    world.step(1);
    world.vehicle(|v| {
        assert_eq!(v.get_world_up(), -Vec3::axis_x());
        let wheel = &v.get_wheels()[0];
        assert_eq!(wheel.get_contact_longitudinal(), wheel.get_contact_normal().get_normalized_perpendicular());
    });
}

#[test]
fn the_axis_of_the_pitch_roll_limit_is_restored() {
    let world = World::new(EMotionType::Static, EMotionType::Dynamic);
    let save = || {
        let mut state = StateRecorder::default();
        world.vehicle(|v| v.save_state(&mut state)).unwrap();
        state.get_data().to_vec()
    };
    let mut bytes = save();
    // The axis, then the impulse of the limit and the number of the step
    let axis = bytes.len() - 20;
    bytes[axis..axis + 4].copy_from_slice(&0.25_f32.to_le_bytes());
    let mut state = StateRecorder::default();
    std::io::Write::write_all(&mut state, &bytes).unwrap();
    world.vehicle(|v| v.restore_state(&mut state)).unwrap();
    assert_eq!(save(), bytes);
}

#[test]
fn a_reset_keeps_the_gravity_of_the_override() {
    let world = World::new(EMotionType::Static, EMotionType::Dynamic);
    let gravity = Vec3::new(0.0, -3.0, 0.0);
    assert_eq!(world.vehicle(|v| v.get_gravity_override()), Vec3::zero());
    world.vehicle(|v| v.override_gravity(gravity));
    let mut lock = world.system.get_body_lock_interface().write(world.car).unwrap();
    world.vehicle(|v| v.reset_gravity_override(lock.body().as_step()));
    world.vehicle(|v| assert_eq!((v.is_gravity_overridden(), v.get_gravity_override()), (false, gravity)));
}
