// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What C++ cannot test: callbacks that change things or panic, destroyed characters, threads and damaged states.

#[path = "common/scene.rs"]
#[allow(dead_code)] // Only the world
mod scene;

use rustyjolt_math::{Quat, RVec3, Vec3};
use rustyjolt_physics::*;
use std::io::Write;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::{Arc, Mutex};

const DT: f32 = 1.0 / 60.0;
const GRAVITY: Vec3 = Vec3::new(0.0, -9.81, 0.0);

fn world() -> Arc<PhysicsSystem> {
    Arc::new(scene::system([64, 64, 64]))
}

fn add_box(system: &PhysicsSystem, position: RVec3, half_extent: Vec3, sensor: bool) -> BodyID {
    let shape = BoxShape::new(half_extent, 0.0, None).unwrap();
    let mut settings =
        BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Static, ObjectLayer(0));
    settings.is_sensor = sensor;
    system.get_body_interface().create_and_add_body(&settings, EActivation::DontActivate).unwrap()
}

fn add_floor(system: &PhysicsSystem) -> BodyID {
    add_box(system, RVec3::new(0.0, -1.0, 0.0), Vec3::new(50.0, 1.0, 50.0), false)
}

fn sphere(radius: f32) -> Shape {
    SphereShape::new(radius, None).unwrap().into()
}

/// A sphere of radius 0.5 that stands on the floor at `x`.
fn character(system: &PhysicsSystem, id: u32, x: f32) -> CharacterVirtual {
    let mut settings = CharacterVirtualSettings { id: CharacterID::new(id), ..Default::default() };
    settings.base.shape = Some(sphere(0.5));
    let position = RVec3::new(rustyjolt_math::Real::from(x), 0.5, 0.0);
    CharacterVirtual::new(&settings, position, Quat::identity(), 0, system).unwrap()
}

fn update(character: &mut CharacterVirtual, system: &PhysicsSystem, velocity: Vec3) {
    character.set_linear_velocity(velocity + GRAVITY * DT);
    let settings = ExtendedUpdateSettings::default();
    character.extended_update(system, DT, GRAVITY, &settings, &CharacterFilters::default());
}

type Action = Box<dyn FnMut(&'static str, BodyID) + Send>;

/// Records the calls and then does what the test wants, also a panic.
#[derive(Default)]
struct Listener {
    calls: Mutex<Vec<(&'static str, BodyID)>>,
    action: Mutex<Option<Action>>,
}

impl Listener {
    fn new(action: impl FnMut(&'static str, BodyID) + Send + 'static) -> Arc<Self> {
        Arc::new(Self { action: Mutex::new(Some(Box::new(action))), ..Default::default() })
    }

    fn call(&self, name: &'static str, body: BodyID) {
        self.calls.lock().unwrap().push((name, body));
        // Taken out, so that a panic poisons no lock
        let action = self.action.lock().unwrap().take();
        if let Some(mut action) = action {
            let result = catch_unwind(AssertUnwindSafe(|| action(name, body)));
            *self.action.lock().unwrap() = Some(action);
            if let Err(panic) = result {
                std::panic::resume_unwind(panic);
            }
        }
    }

    fn take(&self) -> Vec<(&'static str, BodyID)> {
        std::mem::take(&mut self.calls.lock().unwrap())
    }
}

impl CharacterContactListener for Listener {
    fn on_contact_validate(&self, _: &CharacterVirtual, c: &CharacterContact) -> bool {
        self.call("validate", c.key.body_b);
        true
    }

    fn on_contact_added(&self, _: &CharacterVirtual, c: &CharacterContact, _: &mut CharacterContactSettings) {
        self.call("added", c.key.body_b);
    }

    fn on_contact_persisted(&self, _: &CharacterVirtual, c: &CharacterContact, _: &mut CharacterContactSettings) {
        self.call("persisted", c.key.body_b);
    }

    fn on_contact_removed(&self, _: &CharacterVirtual, body: BodyID, _: SubShapeID) {
        self.call("removed", body);
    }

    fn on_character_contact_added(&self, _: &CharacterVirtual, _: &CharacterContact, _: &mut CharacterContactSettings) {
        self.call("character added", BodyID::INVALID);
    }

    fn on_character_contact_removed(&self, _: &CharacterVirtual, _: CharacterID, _: SubShapeID) {
        self.call("character removed", BodyID::INVALID);
    }
}

fn names(calls: &[(&'static str, BodyID)]) -> Vec<&'static str> {
    calls.iter().map(|c| c.0).collect()
}

/// Two characters 0.9 apart, which touch, in one list.
fn pair(system: &PhysicsSystem) -> (CharacterVirtual, CharacterVirtual, Arc<CharacterVsCharacterCollisionSimple>) {
    let (mut a, mut b) = (character(system, 1, 0.0), character(system, 2, 1.01));
    let list = Arc::new(CharacterVsCharacterCollisionSimple::default());
    for c in [&mut a, &mut b] {
        list.add(c.get_handle().clone());
        c.set_character_vs_character_collision(Some(list.clone()));
    }
    (a, b, list)
}

#[test]
fn the_list_is_read_in_the_order_of_the_adds() {
    let system = world();
    let (a, b, list) = pair(&system);
    let is = |read: &[Arc<CharacterHandle>], expected: &[&CharacterVirtual]| {
        read.len() == expected.len() && read.iter().zip(expected).all(|(r, c)| Arc::ptr_eq(r, c.get_handle()))
    };
    assert!(is(&list.get_characters(), &[&a, &b]));
    let before = list.get_characters();
    list.remove(a.get_handle());
    assert!(is(&list.get_characters(), &[&b]));
    // What was read before does not change
    assert!(is(&before, &[&a, &b]));
}

/// Also during a cast, which asks the listener while it goes through the list.
#[test]
fn a_callback_changes_the_list() {
    let system = world();
    add_floor(&system);
    let (mut a, b, list) = pair(&system);
    let (handle, other) = (b.get_handle().clone(), list.clone());
    let listener = Listener::new(move |name, _| {
        if name.starts_with("character") {
            other.remove(&handle);
            other.add(handle.clone());
            other.remove(&handle);
        }
    });
    a.set_listener(Some(listener.clone()));

    update(&mut a, &system, Vec3::new(1.0, 0.0, 0.0));
    assert!(names(&listener.take()).contains(&"character added"));
    update(&mut a, &system, Vec3::zero());
    let calls = names(&listener.take());
    assert!(calls.contains(&"character removed") && !calls.contains(&"character added"), "{calls:?}");
    assert!(!a.has_collided_with_character(b.get_id()));
}

#[test]
fn a_destroyed_character_is_gone() {
    let system = world();
    add_floor(&system);
    let (mut a, b, _list) = pair(&system);
    let listener = Arc::new(Listener::default());
    a.set_listener(Some(listener.clone()));
    update(&mut a, &system, Vec3::new(1.0, 0.0, 0.0));
    assert!(a.has_collided_with_character(CharacterID::new(2)));
    let position = a.get_position();
    listener.take();

    // The list and the contact of `a` still hold the handle
    b.destroy(&system);
    update(&mut a, &system, Vec3::new(1.0, 0.0, 0.0));
    assert!(names(&listener.take()).contains(&"character removed"));
    assert!(!a.has_collided_with_character(CharacterID::new(2)) && a.get_position().get_x() > position.get_x());
}

#[test]
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
fn characters_of_two_threads() {
    let system = world();
    add_floor(&system);
    let (mut a, mut b, _list) = pair(&system);
    std::thread::scope(|scope| {
        for (c, x) in [(&mut a, 1.0), (&mut b, -1.0)] {
            let system = &system;
            scope.spawn(move || (0..200).for_each(|_| update(c, system, Vec3::new(x, 0.0, 0.0))));
        }
    });
    // They can end a bit in each other, but did not pass
    assert!(a.get_position().get_x() < b.get_position().get_x());
}

/// A callback takes the body away while the character touches, sweeps or steps on it.
#[test]
fn a_callback_destroys_a_body() {
    for when in ["validate", "added", "persisted"] {
        let system = world();
        let floor = add_floor(&system);
        let mut c = character(&system, 1, 0.0);
        let bodies = system.clone();
        let listener = Listener::new(move |name, body| {
            let interface = bodies.get_body_interface();
            if name == when && body == floor {
                interface.remove_body(body);
                interface.destroy_body(body);
            }
        });
        c.set_listener(Some(listener.clone()));
        for _ in 0..4 {
            update(&mut c, &system, Vec3::new(1.0, 0.0, 0.0));
        }
        assert_eq!(system.get_num_bodies(), 0);
        assert_eq!(c.get_ground_state(), EGroundState::InAir);
        assert!(c.get_active_contacts().is_empty(), "{when}");
    }
}

/// After a panic the character still works, and each contact gets its callbacks again.
#[test]
#[cfg_attr(panic = "abort", ignore = "catches a panic")]
fn a_callback_panics() {
    let system = world();
    let floor = add_floor(&system);
    let mut c = character(&system, 1, 0.0);
    let armed = Arc::new(Mutex::new(""));
    let trigger = armed.clone();
    let listener = Listener::new(move |name, _| {
        let now = *trigger.lock().unwrap() == name;
        if now {
            *trigger.lock().unwrap() = "";
            panic!("{name}");
        }
    });
    c.set_listener(Some(listener.clone()));
    update(&mut c, &system, Vec3::zero());

    for name in ["validate", "persisted"] {
        *armed.lock().unwrap() = name;
        assert!(catch_unwind(AssertUnwindSafe(|| update(&mut c, &system, Vec3::zero()))).is_err());
        listener.take();
        update(&mut c, &system, Vec3::zero());
        assert!(names(&listener.take()).contains(&"persisted"), "{name}");
    }

    // Also a panic of the last callback
    system.get_body_interface().remove_body(floor);
    *armed.lock().unwrap() = "removed";
    assert!(catch_unwind(AssertUnwindSafe(|| update(&mut c, &system, Vec3::zero()))).is_err());
    system.get_body_interface().add_body(floor, EActivation::DontActivate).unwrap();
    listener.take();
    update(&mut c, &system, Vec3::zero());
    assert!(names(&listener.take()).contains(&"added"));
}

/// A panic leaves the tracking that the application started itself.
#[test]
#[cfg_attr(panic = "abort", ignore = "catches a panic")]
fn panic_in_a_tracking_of_the_application() {
    let system = world();
    add_floor(&system);
    let mut c = character(&system, 1, 0.0);
    let armed = Arc::new(Mutex::new(false));
    let trigger = armed.clone();
    let listener = Listener::new(move |_, _| {
        if std::mem::take(&mut *trigger.lock().unwrap()) {
            panic!("callback");
        }
    });
    c.set_listener(Some(listener.clone()));
    update(&mut c, &system, Vec3::zero());

    c.start_tracking_contact_changes();
    *armed.lock().unwrap() = true;
    assert!(catch_unwind(AssertUnwindSafe(|| update(&mut c, &system, Vec3::zero()))).is_err());
    listener.take();
    c.finish_tracking_contact_changes();
    update(&mut c, &system, Vec3::zero());
    assert_eq!(names(&listener.take()), ["validate", "persisted"]);
}

/// Only a contact that collided counts for `has_collided_with`, and a change of up is seen by others at once.
#[test]
fn contacts_at_a_distance_did_not_collide() {
    let system = world();
    let wall = add_box(&system, RVec3::new(-1.57, 0.5, 0.0), Vec3::new(1.0, 1.0, 1.0), false);
    let (mut a, mut b) = (character(&system, 1, 0.0), character(&system, 2, 1.08));
    let list = Arc::new(CharacterVsCharacterCollisionSimple::default());
    for c in [&mut a, &mut b] {
        list.add(c.get_handle().clone());
        c.set_character_vs_character_collision(Some(list.clone()));
    }
    a.update(&system, DT, Vec3::zero(), &CharacterFilters::default());
    assert_eq!(a.get_active_contacts().len(), 2);
    assert!(!a.has_collided_with(wall) && !a.has_collided_with_character(CharacterID::new(2)));

    a.set_up(Vec3::axis_x());
    assert_eq!(a.get_handle().get_state().up, Vec3::axis_x());
}

/// A sweep onto a compound takes the face of the child that it hit.
#[test]
fn padding_at_a_face_of_a_compound() {
    let system = world();
    let child = Shape::from(BoxShape::new(Vec3::new(5.0, 0.5, 5.0), 0.0, None).unwrap());
    let mut base = CompoundShapeSettings::default();
    base.add_shape(Vec3::zero(), Quat::identity(), child.clone(), 0);
    base.add_shape(Vec3::new(100.0, 0.0, 0.0), Quat::identity(), child, 0);
    let shape = StaticCompoundShapeSettings { base }.create().unwrap();
    let position = RVec3::new(0.0, -0.5, 0.0);
    let settings = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Static, ObjectLayer(0));
    system.get_body_interface().create_and_add_body(&settings, EActivation::DontActivate).unwrap();

    let mut c = character(&system, 1, 0.0);
    c.set_position(&system, RVec3::new(0.0, 2.0, 0.0));
    let filters = CharacterFilters::default();
    let contact = c.validate_movement(&system, c.get_position(), Vec3::new(2.0, -2.0, 0.0), &[], &filters).unwrap();
    // The center, which is the padding above the position, can go down to the radius and the padding
    assert!((contact.fraction - (2.02 - 0.52) / 2.0).abs() < 1.0e-4, "{}", contact.fraction);
}

/// `move_to_contact` adds the contact when the new position does not find it.
#[test]
fn move_to_a_contact_that_is_not_found() {
    let system = world();
    add_floor(&system);
    let far = add_box(&system, RVec3::new(20.0, 0.0, 0.0), Vec3::replicate(1.0), false);
    let mut c = character(&system, 1, 0.0);
    let contact = CharacterContact { key: ContactKey::body(far, SubShapeID::default()), ..Default::default() };
    c.move_to_contact(&system, c.get_position(), &contact, &CharacterFilters::default());
    assert!(c.has_collided_with(far));
}

/// The early returns of `walk_stairs` end the tracking, else no contact would be removed later.
#[test]
fn walk_stairs_that_cannot_step_ends_the_tracking() {
    let system = world();
    let floor = add_floor(&system);
    let mut c = character(&system, 1, 0.0);
    let listener = Arc::new(Listener::default());
    c.set_listener(Some(listener.clone()));
    update(&mut c, &system, Vec3::zero());
    listener.take();
    let (up, forward) = (Vec3::new(0.0, 0.4, 0.0), Vec3::new(0.1, 0.0, 0.0));
    let filters = CharacterFilters::default();
    assert!(!c.walk_stairs(&system, DT, up, forward, forward, Vec3::zero(), &filters));
    assert!(names(&listener.take()).is_empty());
    system.get_body_interface().remove_body(floor);
    update(&mut c, &system, Vec3::zero());
    assert_eq!(listener.take(), [("removed", floor)]);
}

#[test]
fn set_shape_tests_the_penetration() {
    let system = world();
    let filters = CharacterFilters::default();
    add_floor(&system);
    let mut settings = CharacterVirtualSettings::default();
    settings.base.shape = Some(sphere(0.5));
    settings.inner_body_shape = Some(sphere(0.5));
    settings.inner_body_layer = ObjectLayer(1);
    let position = RVec3::new(0.0, 0.5, 0.0);
    let mut c = CharacterVirtual::new(&settings, position, Quat::identity(), 0, &system).unwrap();
    let inner = c.get_inner_body_id();
    let handle = c.get_handle().clone();
    update(&mut c, &system, Vec3::zero());

    let big = sphere(2.0);
    assert!(!c.set_shape(&system, &big, 0.1, &filters));
    assert!(!c.get_shape().ptr_eq(&big) && !handle.get_state().shape.ptr_eq(&big));
    assert!(c.set_shape(&system, &big, f32::MAX, &filters));
    assert!(c.get_shape().ptr_eq(&big) && handle.get_state().shape.ptr_eq(&big));
    // The same shape is not tested again
    assert!(c.set_shape(&system, &big, 0.0, &filters));

    // A sensor does not stop the change
    add_box(&system, RVec3::new(0.0, 6.0, 0.0), Vec3::replicate(1.0), true);
    c.set_position(&system, RVec3::new(0.0, 4.0, 0.0));
    assert!(c.set_shape(&system, &sphere(1.5), 0.1, &filters));
    assert!(c.get_active_contacts().iter().any(|contact| contact.is_sensor_b));

    c.set_inner_body_shape(&system, &big);
    let lock = system.get_body_lock_interface().read(inner).unwrap();
    assert!(lock.body().get_shape().ptr_eq(&big));
}

#[test]
fn state_of_a_character() {
    let system = world();
    add_floor(&system);
    add_box(&system, RVec3::new(1.0, 1.0, 0.0), Vec3::new(0.5, 1.0, 1.0), false);
    let mut c = character(&system, 1, 0.0);
    for _ in 0..10 {
        update(&mut c, &system, Vec3::new(1.0, 0.0, 0.0));
    }
    let save = |c: &CharacterVirtual| {
        let mut state = StateRecorder::default();
        c.save_state(&mut state).unwrap();
        state
    };
    let mut state = save(&c);
    assert!(c.get_active_contacts().iter().filter(|c| c.had_collision).count() == 2);

    let mut other = character(&system, 2, 7.0);
    update(&mut other, &system, Vec3::zero());
    other.restore_state(&mut state.clone()).unwrap();
    assert!(save(&other).is_equal(&state));
    assert_eq!(other.get_handle().get_state().position, c.get_position());

    // Validation accepts the same state, also with contacts that did not collide, and finds another one
    state.is_validating = true;
    let mut contacts = c.get_active_contacts().to_vec();
    contacts.insert(0, CharacterContact { had_collision: false, ..contacts[0].clone() });
    other.set_active_contacts(contacts);
    other.restore_state(&mut state.clone()).unwrap();
    other.set_position(&system, RVec3::zero());
    assert!(other.restore_state(&mut state.clone()).is_err());
    state.is_validating = false;

    // A rotation that drifted, as after some hundred products, is restored as it is
    let drifted = Quat::new(0.0, 0.0, 0.0, 1.0001);
    let mut turned = character(&system, 4, 3.0);
    turned.set_rotation(&system, drifted);
    let mut state_of_turned = save(&turned);
    turned.set_rotation(&system, Quat::identity());
    turned.restore_state(&mut state_of_turned).unwrap();
    assert_eq!(turned.get_rotation(), drifted);

    // Damaged data: an error or another character, never a panic
    let data = state.get_data().to_vec();
    let recorder = |data: &[u8]| {
        let mut state = StateRecorder::default();
        state.write_all(data).unwrap();
        state
    };
    for length in 0..data.len() {
        assert!(c.restore_state(&mut recorder(&data[..length])).is_err(), "{length}");
    }
    let mut errors = 0;
    for i in 0..data.len() {
        // One byte, and 8 bytes that are NaN or infinite in both precisions
        let end = data.len().min(i + 8);
        let infinity = f64::INFINITY.to_le_bytes();
        for (value, end) in [(&[0][..], i + 1), (&[1], i + 1), (&[0x80], i + 1), (&[0xff; 8], end), (&infinity, end)] {
            let mut damaged = data.clone();
            damaged[i..end].iter_mut().zip(value.iter().cycle()).for_each(|(byte, &value)| *byte = value);
            let mut c = character(&system, 3, 0.0);
            if c.restore_state(&mut recorder(&damaged)).is_err() {
                errors += 1;
            }
            // With a rotation that is not normalized C++ asserts later, and so does a debug build here
            if c.get_rotation().is_normalized(1.0e-5) {
                c.update_ground_velocity(&system);
                update(&mut c, &system, Vec3::new(1.0, 0.0, 0.0));
            }
        }
    }
    assert!(errors > 0);
}

/// A sphere of radius 0.3 that walks along x into what is there.
fn walk_into_it(system: &PhysicsSystem) -> CharacterVirtual {
    add_floor(system);
    let mut settings = CharacterVirtualSettings::default();
    settings.base.shape = Some(sphere(0.3));
    let position = RVec3::new(0.0, 0.3, 0.0);
    let mut c = CharacterVirtual::new(&settings, position, Quat::identity(), 0, system).unwrap();
    for _ in 0..60 {
        c.set_linear_velocity(Vec3::new(1.0, 0.0, 0.0) + GRAVITY * DT);
        c.update(system, DT, GRAVITY, &CharacterFilters::default());
    }
    c
}

/// Walks into a box from x = 1 on.
fn at_a_box(system: &PhysicsSystem, height: f32, sensor: bool) -> CharacterVirtual {
    add_box(system, RVec3::new(2.0, 0.0, 0.0), Vec3::new(1.0, height, 5.0), sensor);
    walk_into_it(system)
}

/// Walks into a log of radius 0.5 whose top is at 0.4.
fn at_a_log(system: &PhysicsSystem) -> CharacterVirtual {
    let shape = CylinderShape::new(5.0, 0.5, 0.0, None).unwrap();
    let mut settings = BodyCreationSettings::new(
        shape,
        RVec3::new(1.5, -0.1, 0.0),
        Quat::rotation(Vec3::axis_x(), std::f32::consts::FRAC_PI_2),
        EMotionType::Static,
        ObjectLayer(0),
    );
    settings.is_sensor = false;
    system.get_body_interface().create_and_add_body(&settings, EActivation::DontActivate).unwrap();
    walk_into_it(system)
}

#[test]
fn can_walk_stairs_needs_support_and_a_push_into_a_steep_contact() {
    let push = Vec3::new(0.01, 0.0, 0.0);
    let mut c = at_a_box(&world(), 1.0, false);
    assert!(c.can_walk_stairs(push));
    assert!(!c.can_walk_stairs(-push) && !c.can_walk_stairs(Vec3::new(0.0, 1.0, 0.0)));

    // A sensor is no wall
    assert!(!at_a_box(&world(), 1.0, true).can_walk_stairs(push));

    // In the air, with the wall above the supporting volume
    let system = world();
    add_box(&system, RVec3::new(2.0, 5.0, 0.0), Vec3::new(1.0, 2.0, 5.0), false);
    c = character(&system, 1, 0.0);
    c.set_position(&system, RVec3::new(0.49, 5.0, 0.0));
    c.set_supporting_volume(rustyjolt_geometry::Plane::new(Vec3::axis_y(), 0.1));
    c.set_linear_velocity(push);
    c.update(&system, DT, GRAVITY, &CharacterFilters::default());
    assert_eq!(c.get_ground_state(), EGroundState::NotSupported);
    assert!(!c.can_walk_stairs(push));
}

#[test]
fn walk_stairs_at_an_angle_and_onto_an_edge() {
    let up = Vec3::new(0.0, 0.5, 0.0);
    let walk = |log: bool, forward: Vec3, forward_test: Vec3| {
        let system = world();
        let mut c = if log { at_a_log(&system) } else { at_a_box(&system, 0.35, false) };
        let filters = CharacterFilters::default();
        c.walk_stairs(&system, DT, up, forward, forward_test, Vec3::zero(), &filters)
    };
    // 37 degrees from the normal of the step: less than 45, so it is progress
    assert!(walk(false, Vec3::new(0.4, 0.0, 0.3), Vec3::zero()));
    // 53 degrees: the character only slid along the step
    assert!(!walk(false, Vec3::new(0.3, 0.0, 0.4), Vec3::zero()));

    // Only just onto the log it is too steep: the test further on decides, and it must go further
    let small = Vec3::new(0.03, 0.0, 0.0);
    assert!(!walk(true, small, Vec3::zero()));
    assert!(walk(true, small, Vec3::new(0.3, 0.0, 0.0)));
    assert!(!walk(true, small, Vec3::new(1.0e-5, 0.0, 0.0)));
}

/// The forward test lands on the ledge, but goes less far than the step that ended on the steep slope behind it.
#[test]
fn walk_stairs_whose_forward_test_does_not_go_further() {
    let system = world();
    // A slope of 60 degrees from (1.1, 0.35) up
    let shape = BoxShape::new(Vec3::new(0.5, 0.1, 5.0), 0.0, None).unwrap();
    let rotation = Quat::rotation(Vec3::axis_z(), std::f32::consts::FRAC_PI_3);
    let position = RVec3::new(1.4366, 0.733, 0.0);
    let settings = BodyCreationSettings::new(shape, position, rotation, EMotionType::Static, ObjectLayer(0));
    system.get_body_interface().create_and_add_body(&settings, EActivation::DontActivate).unwrap();
    let mut c = at_a_box(&system, 0.35, false);

    let (up, forward) = (Vec3::new(0.0, 0.5, 0.0), Vec3::new(0.4, 0.0, 0.0));
    let filters = CharacterFilters::default();
    assert!(!c.walk_stairs(&system, DT, up, forward, Vec3::new(0.1, 0.0, 0.0), Vec3::zero(), &filters));
}

/// A collector of the application sees the ID of the other character, and 0 after the last one.
#[test]
fn check_collision_gives_the_other_character() {
    #[derive(Default)]
    struct UserData(Vec<u64>);

    impl CollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> for UserData {
        fn get_early_out_fraction(&self) -> f32 {
            f32::MAX
        }

        fn reset_early_out_fraction(&mut self, _: f32) {}

        fn set_context(&mut self, _: Option<&TransformedShape>) {}

        fn get_context(&self) -> Option<&TransformedShape> {
            None
        }

        fn add_hit(&mut self, _: &CollideShapeResult) {}

        fn set_user_data(&mut self, user_data: u64) {
            self.0.push(user_data);
        }
    }

    let system = world();
    let (a, _b, _list) = pair(&system);
    let mut collector = UserData::default();
    a.check_collision(
        &system,
        a.get_position(),
        a.get_rotation(),
        Vec3::zero(),
        0.1,
        a.get_shape(),
        a.get_position(),
        &mut collector,
        &CharacterFilters::default(),
    );
    assert_eq!(collector.0, [2, 0]);
}

/// The padding of a character is corrected for each child of a mutable compound too.
#[test]
fn a_mutable_compound_moves_as_the_static_compound() {
    let walk = |mutable: bool| {
        let system = world();
        add_floor(&system);
        add_box(&system, RVec3::new(2.0, 1.0, 0.3), Vec3::new(0.3, 1.0, 1.0), false);
        let mut base = CompoundShapeSettings::default();
        for x in [-0.3, 0.3] {
            let child = BoxShape::new(Vec3::replicate(0.3), 0.05, None).unwrap();
            base.add_shape(Vec3::new(x, 0.0, 0.0), Quat::identity(), Shape::from(child), 0);
        }
        let shape: Shape = if mutable {
            MutableCompoundShapeSettings { base }.create().unwrap()
        } else {
            StaticCompoundShapeSettings { base }.create().unwrap()
        };
        let mut c = character(&system, 1, 0.0);
        assert!(c.set_shape(&system, &shape, f32::MAX, &CharacterFilters::default()));
        // A cast at an angle into the wall, where the padding changes the fraction
        let (position, filters) = (c.get_position(), CharacterFilters::default());
        let cast = c.validate_movement(&system, position, Vec3::new(3.0, 0.0, 0.7), &[], &filters);
        let mut positions = vec![(position, cast.unwrap().fraction)];
        for _ in 0..90 {
            update(&mut c, &system, Vec3::new(3.0, 0.0, 0.7));
            positions.push((c.get_position(), 0.0));
        }
        positions
    };
    assert_eq!(walk(true), walk(false));
}
