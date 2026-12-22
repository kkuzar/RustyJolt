// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Continuous collision detection: scenes against the traces of C++, and one step with a known result.

#[path = "common/scene.rs"]
mod scene;

use rustyjolt_math::{Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;
use rustyjolt_testkit::Trace;
use std::sync::{Arc, Mutex};

const RADIUS: f32 = 0.1;
const DELTA_TIME: f32 = 1.0 / 64.0;

#[derive(Clone, Copy, Debug, PartialEq)]
enum Event {
    Validate(BodyID, BodyID),
    Added(BodyID, BodyID),
    Persisted(BodyID, BodyID),
    Solved(BodyID, BodyID, Vec3),
}

/// Records the calls, answers with a fixed result and changes the settings.
struct Listener {
    events: Mutex<Vec<Event>>,
    validate: fn(BodyRef) -> ValidateResult,
    settings: fn(&mut ContactSettings),
}

impl Default for Listener {
    fn default() -> Self {
        let validate = |_: BodyRef| ValidateResult::AcceptAllContactsForThisBodyPair;
        Self { events: Mutex::default(), validate, settings: |_| {} }
    }
}

impl Listener {
    fn add(&self, event: Event) {
        self.events.lock().unwrap().push(event);
    }

    fn take(&self) -> Vec<Event> {
        std::mem::take(&mut self.events.lock().unwrap())
    }
}

impl ContactListener for Listener {
    fn on_contact_validate(
        &self,
        _: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        base_offset: RVec3,
        _: &CollideShapeResult,
    ) -> ValidateResult {
        assert_eq!(base_offset, body1.get_center_of_mass_position());
        self.add(Event::Validate(body1.get_id(), body2.get_id()));
        (self.validate)(body2)
    }

    fn on_contact_added(
        &self,
        _: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        _: &ContactManifold,
        settings: &mut ContactSettings,
    ) {
        self.add(Event::Added(body1.get_id(), body2.get_id()));
        (self.settings)(settings);
    }

    fn on_contact_persisted(
        &self,
        _: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        _: &ContactManifold,
        settings: &mut ContactSettings,
    ) {
        self.add(Event::Persisted(body1.get_id(), body2.get_id()));
        (self.settings)(settings);
    }

    fn on_contact_solved(&self, _: StepContext, body1: BodyRef, body2: BodyRef, manifold: &SolvedContactManifold) {
        self.add(Event::Solved(body1.get_id(), body2.get_id(), manifold.linear_impulse));
    }
}

/// A world without gravity. No body touches another one before a cast, so each contact is of a cast.
struct World {
    system: PhysicsSystem,
    jobs: scene::Jobs,
    listener: Arc<Listener>,
}

impl World {
    fn new(listener: Listener) -> Self {
        Self::with_limits(listener, [1000; 3], 4)
    }

    fn with_limits(listener: Listener, limits: [u32; 3], num_threads: usize) -> Self {
        let (system, listener) = (scene::system(limits), Arc::new(listener));
        system.set_gravity(Vec3::zero());
        system.set_contact_listener(Some(listener.clone()));
        Self { system, jobs: scene::jobs(num_threads), listener }
    }

    fn add(&self, shape: impl Into<Shape>, x: Real, y: Real, velocity: Option<Vec3>) -> BodyID {
        self.add_with(shape, x, y, velocity, |_| {})
    }

    fn add_with(
        &self,
        shape: impl Into<Shape>,
        x: Real,
        y: Real,
        velocity: Option<Vec3>,
        change: impl FnOnce(&mut BodyCreationSettings),
    ) -> BodyID {
        let motion_type = if velocity.is_some() { EMotionType::Dynamic } else { EMotionType::Static };
        let layer = ObjectLayer(velocity.is_some().into());
        let position = RVec3::new(x, y, 0.0);
        let mut settings = BodyCreationSettings::new(shape, position, Quat::identity(), motion_type, layer);
        settings.motion_quality = EMotionQuality::LinearCast;
        settings.linear_velocity = velocity.unwrap_or(Vec3::zero());
        (settings.linear_damping, settings.friction) = (0.0, 0.0);
        change(&mut settings);
        self.system.get_body_interface().create_and_add_body(&settings, EActivation::Activate).unwrap()
    }

    fn wall(&self, x: Real) -> BodyID {
        self.add(BoxShape::new(Vec3::new(0.05, 5.0, 5.0), 0.0, None).unwrap(), x, 0.0, None)
    }

    fn bullet(&self, x: Real, y: Real, velocity: f32) -> BodyID {
        self.add(ball(), x, y, Some(Vec3::new(velocity, 0.0, 0.0)))
    }

    fn step(&self) -> Vec<Event> {
        assert_eq!(self.system.update(DELTA_TIME, 1, &self.jobs), EPhysicsUpdateError::NONE);
        self.listener.take()
    }

    #[cfg_attr(not(feature = "double-precision"), expect(clippy::unnecessary_cast))]
    fn x(&self, id: BodyID) -> f32 {
        self.system.get_body_interface().get_position(id).get_x() as f32
    }

    fn velocity(&self, id: BodyID) -> Vec3 {
        self.system.get_body_interface().get_linear_velocity(id)
    }
}

fn ball() -> SphereShape {
    SphereShape::new(RADIUS, None).unwrap()
}

/// How deep a ball sinks into the other body. The default slop is larger.
const SLOP: f32 = 0.02;

#[track_caller]
fn assert_close(a: f32, b: f32) {
    assert!((a - b).abs() < 1.0e-3, "{a} {b}");
}

#[test]
fn a_fast_body_stops_at_a_wall() {
    let world = World::new(Listener::default());
    let wall = world.wall(1.0);
    let cast = world.bullet(0.0, 0.0, 200.0);
    let discrete = world.add_with(ball(), 0.0, 1.0, Some(Vec3::new(200.0, 0.0, 0.0)), |settings| {
        settings.motion_quality = EMotionQuality::Discrete;
    });
    let sensor = world.add_with(ball(), 0.0, 2.0, Some(Vec3::new(200.0, 0.0, 0.0)), |s| s.is_sensor = true);
    assert_eq!(world.step(), [Event::Validate(cast, wall), Event::Added(wall, cast)]);
    assert_close(world.x(cast), 0.95 - RADIUS + SLOP);
    assert_close(world.velocity(cast).get_x(), 0.0);
    // Tunneling, also for a sensor
    assert_eq!((world.x(discrete), world.x(sensor)), (3.125, 3.125));
    // The broad phase knows the new place
    let bounds = world.system.get_body_lock_interface().read(cast).unwrap().body().get_world_space_bounds();
    assert_close(bounds.max.get_x(), 0.95 + SLOP);
}

#[test]
fn a_slow_body_is_not_cast() {
    // It moves a little more or less than 0.75 times the radius
    let far = 0.75 * RADIUS / DELTA_TIME;
    for (velocity, is_cast) in [(far * 1.01, true), (far * 0.99, false)] {
        let world = World::new(Listener::default());
        let bullet = world.bullet(0.0, 0.0, velocity);
        // Further away than the distance of speculative contacts
        let wall = world.wall(0.05 + 0.1 + 0.05);
        let expected: &[_] = if is_cast { &[Event::Validate(bullet, wall), Event::Added(bullet, wall)] } else { &[] };
        assert_eq!(world.step(), expected);
    }
}

#[test]
fn the_slop_depends_on_the_settings() {
    for (slop, max_penetration, expected) in [(0.02, 0.25, 0.02), (0.02, 0.1, 0.01), (0.001, 0.25, 0.001)] {
        let world = World::new(Listener::default());
        let mut settings = world.system.get_physics_settings();
        (settings.penetration_slop, settings.linear_cast_max_penetration) = (slop, max_penetration);
        world.system.set_physics_settings(settings);
        world.wall(1.0);
        let bullet = world.bullet(0.0, 0.0, 200.0);
        world.step();
        assert!((world.x(bullet) - (0.95 - RADIUS + expected)).abs() < 2.0e-4, "{}", world.x(bullet));
    }
}

#[test]
fn two_fast_bodies_hit_each_other_once() {
    for is_swapped in [false, true] {
        let world = World::new(Listener { settings: |s| s.report_contact_solved = true, ..Default::default() });
        let velocity = if is_swapped { -150.0 } else { 150.0 };
        let position = if is_swapped { 1.0 } else { -1.0 };
        let (a, b) = (world.bullet(position, 0.0, velocity), world.bullet(-position, 0.0, -velocity));
        let events = world.step();
        let mass = 1.0 / world.system.get_body_lock_interface().read(a).unwrap().body().get_inverse_mass();
        let impulse = match events[..] {
            [Event::Validate(v1, v2), Event::Added(a1, a2), Event::Solved(s1, s2, impulse)] => {
                assert_eq!([v1, v2, a1, a2, s1, s2], [a, b, a, b, a, b]);
                impulse.get_x()
            }
            _ => panic!("{events:?}"),
        };
        assert!((impulse - velocity * mass).abs() < 1.0e-3 * impulse.abs());
        // Body b stops at the hit and only body a gets the slop
        assert!((world.x(b) - world.x(a)).abs() > 2.0 * RADIUS - SLOP - 1.0e-3);
        assert!((world.x(b) - world.x(a)).abs() < 2.0 * RADIUS);
        assert_close(world.velocity(a).get_x(), 0.0);
        assert_close(world.velocity(b).get_x(), 0.0);
    }
}

#[test]
fn an_earlier_hit_of_the_other_body_wins() {
    // The bullets would meet near 0, but a wall that only the right one touches stops it before. Both orders of the IDs.
    for is_swapped in [false, true] {
        let world = World::new(Listener::default());
        let add = |right: bool| {
            let (x, y, velocity) = if right { (1.1, 0.15, -150.0) } else { (-1.1, 0.0, 150.0) };
            world.bullet(x, y, velocity)
        };
        let first = add(is_swapped);
        let second = add(!is_swapped);
        let (left, right) = if is_swapped { (second, first) } else { (first, second) };
        world.add(BoxShape::new(Vec3::new(0.05, 5.0, 5.0), 0.0, None).unwrap(), 0.8, 5.12, None);
        world.step();
        assert_close(world.x(right), 0.85 + RADIUS - SLOP);
        assert_close(world.velocity(right).get_x(), 0.0);
        // C++: when the left bullet found the right one it stops there, but keeps its velocity
        let expected = if is_swapped { -1.1 + 150.0 * DELTA_TIME } else { -0.05 };
        assert!((world.x(left) - expected).abs() < SLOP, "{}", world.x(left));
        assert_eq!(world.velocity(left).get_x(), 150.0);
    }
}

/// The broad phase only knows where the other body is at the start, as in C++.
#[test]
fn two_fast_bodies_that_start_far_apart_do_not_hit() {
    let world = World::new(Listener::default());
    let bullets = [(-1.4, 150.0), (1.4, -150.0)].map(|(x, velocity)| world.bullet(x, 0.0, velocity));
    assert_eq!(world.step(), []);
    assert!(world.x(bullets[0]) > world.x(bullets[1]));
}

#[test]
fn of_equal_hits_the_lowest_id_counts() {
    // Each order in the tree of the broad phase, with the boxes on both sides
    for (y, is_first_later) in [(0.3, false), (0.3, true), (-0.3, false), (-0.3, true)] {
        let world = World::new(Listener::default());
        let shape = || BoxShape::new(Vec3::new(0.05, 0.3, 0.3), 0.0, None).unwrap();
        let first = world.add(shape(), 1.0, y, None);
        let second = world.add(shape(), 1.0, -y, None);
        let bodies = world.system.get_body_interface();
        let again = if is_first_later { first } else { second };
        bodies.remove_body(again);
        assert_eq!(world.step(), []);
        bodies.add_body(again, EActivation::DontActivate).unwrap();
        let bullet = world.bullet(0.0, 0.0, 200.0);
        let events = world.step();
        let added: Vec<_> = events.into_iter().filter(|event| matches!(event, Event::Added(..))).collect();
        assert_eq!(added, [Event::Added(first, bullet)]);
    }
}

#[test]
fn the_listener_can_ignore_a_hit() {
    let results = [ValidateResult::RejectContact, ValidateResult::RejectAllContactsForThisBodyPair];
    let reject: [fn(BodyRef) -> ValidateResult; 2] = [
        |body2| if body2.get_user_data() == 1 { ValidateResult::RejectContact } else { ValidateResult::AcceptContact },
        |body2| match body2.get_user_data() {
            1 => ValidateResult::RejectAllContactsForThisBodyPair,
            _ => ValidateResult::AcceptContact,
        },
    ];
    for (validate, result) in reject.into_iter().zip(results) {
        let world = World::new(Listener { validate, ..Default::default() });
        let shape = BoxShape::new(Vec3::new(0.05, 5.0, 5.0), 0.0, None).unwrap();
        let ignored = world.add_with(shape, 1.0, 0.0, None, |settings| settings.user_data = 1);
        let wall = world.wall(2.0);
        let bullet = world.bullet(0.0, 0.0, 200.0);
        let events = world.step();
        assert!(events.contains(&Event::Validate(bullet, ignored)), "{result:?}");
        assert_eq!(events.last(), Some(&Event::Added(wall, bullet)), "{result:?}");
        assert_close(world.x(bullet), 1.95 - RADIUS + SLOP);
    }

    // As a sensor the first hit does not stop the body, and C++ does not search another one
    let world = World::new(Listener { settings: |settings| settings.is_sensor = true, ..Default::default() });
    let (wall, _) = (world.wall(1.0), world.wall(2.0));
    let bullet = world.bullet(0.0, 0.0, 200.0);
    assert_eq!(world.step().last(), Some(&Event::Added(wall, bullet)));
    assert_eq!((world.x(bullet), world.velocity(bullet).get_x()), (3.125, 200.0));
}

#[test]
fn sensors_groups_and_shape_filters_are_ignored() {
    struct Filter;
    impl SimShapeFilter for Filter {
        fn should_collide(
            &self,
            _: BodyRef,
            _: &Shape,
            _: SubShapeID,
            body2: BodyRef,
            _: &Shape,
            _: SubShapeID,
        ) -> bool {
            body2.get_user_data() != 1
        }
    }
    let world = World::new(Listener::default());
    world.system.set_sim_shape_filter(Some(Arc::new(Filter)));
    let wall = || BoxShape::new(Vec3::new(0.05, 5.0, 5.0), 0.0, None).unwrap();
    let filter: Arc<dyn GroupFilter> = Arc::new(GroupFilterTable::new(1));
    let group = CollisionGroup { group_filter: Some(filter), group_id: 1, sub_group_id: 0 };
    world.add_with(wall(), 0.5, 0.0, None, |settings| settings.is_sensor = true);
    world.add_with(wall(), 1.0, 0.0, None, |settings| settings.collision_group = group.clone());
    world.add_with(wall(), 1.5, 0.0, None, |settings| settings.user_data = 1);
    let velocity = Some(Vec3::new(200.0, 0.0, 0.0));
    let bullet = world.add_with(ball(), 0.0, 0.0, velocity, |settings| settings.collision_group = group);
    assert_eq!(world.step(), []);
    assert_eq!(world.x(bullet), 3.125);
}

#[test]
fn a_hit_wakes_a_body_up() {
    let world = World::new(Listener::default());
    let sleeping: Vec<_> = (0..100_u16).map(|i| world.bullet(1.0, Real::from(i), 0.0)).collect();
    world.system.get_body_interface().deactivate_bodies(&sleeping);
    let bullets: Vec<_> = (0..100_u16).map(|i| world.bullet(0.0, Real::from(i), 200.0)).collect();
    world.step();
    assert_eq!(world.system.get_num_active_bodies(EBodyType::RigidBody), 200);
    for (sleeping, bullet) in sleeping.into_iter().zip(bullets) {
        // It has the velocity already, but moves in the next step
        assert_eq!(world.x(sleeping), 1.0);
        assert_close(world.velocity(sleeping).get_x(), 100.0);
        assert_close(world.velocity(bullet).get_x(), 100.0);
    }
}

#[test]
fn a_full_cache_does_not_stop_the_collisions() {
    for num_threads in [1, 4] {
        let world = World::with_limits(Listener::default(), [2000, 4, 4], num_threads);
        world.wall(1.0);
        let bullets: Vec<_> = (0..1000_u16)
            .map(|i| {
                let velocity = Some(Vec3::new(200.0, 0.0, 0.0));
                world.add_with(ball(), 0.0, 0.0, velocity, |settings| {
                    settings.position = RVec3::new(0.0, Real::from(i % 32) * 0.3 - 4.5, Real::from(i / 32) * 0.3 - 4.5);
                })
            })
            .collect();
        let error = world.system.update(DELTA_TIME, 1, &world.jobs);
        assert_eq!(error, EPhysicsUpdateError::MANIFOLD_CACHE_FULL);
        let events = world.listener.take();
        assert_eq!(events.iter().filter(|event| matches!(event, Event::Added(..))).count(), 1000);
        for bullet in bullets {
            assert_close(world.x(bullet), 0.95 - RADIUS + SLOP);
        }
    }
}

#[test]
fn a_body_can_be_fast_in_the_second_collision_step() {
    struct Accelerate(BodyID);
    impl PhysicsStepListener for Accelerate {
        fn on_step(&self, context: &StepListenerContext) {
            if context.is_last_step {
                context.body_mut(self.0).unwrap().set_linear_velocity(Vec3::new(400.0, 0.0, 0.0));
            }
        }
    }
    for num_threads in [1, 4] {
        let world = World::with_limits(Listener::default(), [100; 3], num_threads);
        let wall = world.wall(1.0);
        let bullet = world.bullet(0.0, 0.0, 1.0);
        world.system.add_step_listener(Arc::new(Accelerate(bullet)));
        assert_eq!(world.system.update(DELTA_TIME, 3, &world.jobs), EPhysicsUpdateError::NONE);
        assert_eq!(world.listener.take(), [Event::Validate(bullet, wall), Event::Added(wall, bullet)]);
        assert_close(world.x(bullet), 0.95 - RADIUS + SLOP);
    }
}

fn check(name: &str) {
    let golden = Trace::load(name);
    for num_threads in [1, 2, 4, 13] {
        if let Err(error) = golden.compare(&scene::trace(name, num_threads, &golden)) {
            panic!("{name} with {num_threads} threads: {error}");
        }
    }
}

#[test]
fn bullets() {
    check("Bullets");
}

#[test]
fn bullet_grid() {
    check("BulletGrid");
}

/// Also the impulses, and which bodies are active when the listener gets them.
#[test]
fn changed_masses() {
    check("BulletListener");
}
