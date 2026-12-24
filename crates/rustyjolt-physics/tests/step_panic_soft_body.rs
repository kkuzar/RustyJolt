// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! A panic in the soft body listener ends the update, comes to the caller and leaves a world that works.

#[path = "common/scene.rs"]
#[allow(dead_code)] // Only the world
mod scene;

use rustyjolt_core::sync::{AtomicU32, Ordering::Relaxed};
use rustyjolt_math::{Float3, Quat, RVec3, Real, Vec3};
use rustyjolt_physics::soft_body::{Face, *};
use rustyjolt_physics::*;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::Arc;
use std::time::Duration;

const NONE: u32 = 0;
const VALIDATE: u32 = 1;
const ADDED: u32 = 2;

/// Panics once in this callback for this soft body, after a time in which the other threads do all other work.
struct Bomb {
    place: AtomicU32,
    body: BodyID,
}

impl Bomb {
    fn call(&self, place: u32, body: BodyRef) {
        if body.get_id() == self.body && self.place.load(Relaxed) == place {
            self.place.store(NONE, Relaxed);
            std::thread::sleep(Duration::from_millis(30));
            panic!("a panic of the test");
        }
    }
}

impl SoftBodyContactListener for Bomb {
    fn on_soft_body_contact_validate(
        &self,
        _: Option<StepContext>,
        soft_body: BodyRef,
        _: BodyRef,
        _: &mut SoftBodyContactSettings,
    ) -> SoftBodyValidateResult {
        self.call(VALIDATE, soft_body);
        SoftBodyValidateResult::AcceptContact
    }

    fn on_soft_body_contact_added(&self, _: Option<StepContext>, soft_body: BodyRef, _: &SoftBodyManifold) {
        self.call(ADDED, soft_body);
    }
}

#[test]
#[cfg_attr(panic = "abort", ignore = "catches a panic")]
fn the_world_works_after_a_panic() {
    for num_threads in [1, 2, 4, 13] {
        let jobs = scene::jobs(num_threads);
        let system = scene::system([20, 100, 100]);
        let bi = system.get_body_interface();
        let floor = BoxShape::new(Vec3::new(50.0, 1.0, 50.0), 0.0, None).unwrap();
        let position = RVec3::new(0.0, -1.0, 0.0);
        let floor = BodyCreationSettings::new(floor, position, Quat::identity(), EMotionType::Static, ObjectLayer(0));
        bi.create_and_add_body(&floor, EActivation::DontActivate).unwrap();
        let cube = Arc::new(SoftBodySharedSettings::create_cube(4, 0.25).unwrap());
        let ids: Vec<_> = (0..9)
            .map(|i| {
                let position = RVec3::new((2 * i) as Real, 0.37, 0.0);
                let settings = SoftBodyCreationSettings::new(cube.clone(), position, Quat::identity(), ObjectLayer(1));
                bi.create_and_add_soft_body(&settings, EActivation::Activate).unwrap()
            })
            .collect();
        let bomb = Arc::new(Bomb { place: AtomicU32::new(NONE), body: ids[4] });
        system.set_soft_body_contact_listener(Some(bomb.clone()));
        let motion = |id| system.get_body_lock_interface().read(id).unwrap().body().get_soft_body().unwrap();
        let positions = |id| motion(id).get_vertices().iter().map(|v| v.position).collect::<Vec<_>>();
        let update = |num_steps| assert_eq!(system.update(0.02, num_steps, &jobs), EPhysicsUpdateError::NONE);

        for place in [VALIDATE, ADDED] {
            update(1);
            let before = positions(ids[4]);
            bomb.place.store(place, Relaxed);
            let panic = catch_unwind(AssertUnwindSafe(|| update(1))).unwrap_err();
            assert_eq!(panic.downcast_ref(), Some(&"a panic of the test"));
            // The state is always a whole one: the listener for contacts already gets the new one
            assert_eq!(positions(ids[4]) == before, place == VALIDATE);
            let before = positions(ids[4]);
            assert!(before.iter().all(|position| (*position - Vec3::zero()).length() < 1.0));
            update(1);
            assert!(positions(ids[4]) != before);
        }

        // All go to sleep on the floor
        (0..200).for_each(|_| update(1));
        assert_eq!(system.get_num_active_bodies(EBodyType::SoftBody), 0);
        for id in ids {
            assert!((bi.get_position(id).get_y() - 0.375).abs() < 0.02);
        }
    }
}

/// In a debug build an assertion can fail then. The other threads must not wait for the job that panics.
#[test]
#[cfg_attr(panic = "abort", ignore = "catches a panic")]
fn a_body_that_explodes() {
    let cloth = |bend_type| {
        let mut settings = SoftBodySharedSettings::default();
        for i in 0..400 {
            let position = Float3::new((i % 20) as f32 * 0.2, 0.0, (i / 20) as f32 * 0.2);
            settings.vertices.push(SoftBodySharedSettingsVertex::new(position, Float3::default(), 1.0));
        }
        for v in (0..380).filter(|v| v % 20 != 19) {
            settings.add_face(Face::new(v, v + 20, v + 1, 0));
            settings.add_face(Face::new(v + 1, v + 20, v + 21, 0));
        }
        let attributes = VertexAttributes::new(0.0, 0.0, 0.0, ELRAType::None, 1.0);
        settings.create_constraints(&[attributes], bend_type, 0.1).unwrap();
        settings.optimize().unwrap();
        Arc::new(settings)
    };
    for bend_type in [EBendType::Distance, EBendType::Dihedral] {
        let cloth = cloth(bend_type);
        for num_threads in [1, 4, 13] {
            let jobs = scene::jobs(num_threads);
            let system = scene::system([20, 100, 100]);
            let bi = system.get_body_interface();
            let update = || system.update(0.02, 2, &jobs);
            for velocity in [1.0e19, 1.0e30, f32::INFINITY, f32::NAN] {
                let ids = [0.0, 10.0, 20.0].map(|x| {
                    let position = RVec3::new(x, 0.0, 0.0);
                    let mut settings =
                        SoftBodyCreationSettings::new(cloth.clone(), position, Quat::identity(), ObjectLayer(1));
                    settings.max_linear_velocity = f32::MAX;
                    bi.create_and_add_soft_body(&settings, EActivation::Activate).unwrap()
                });
                let mut lock = system.get_body_lock_interface().write(ids[1]).unwrap();
                let mut body = lock.body();
                body.get_soft_body_mut().unwrap().get_vertex_mut(190).velocity = Vec3::new(velocity, 0.0, velocity);
                drop(lock);
                let _ = catch_unwind(AssertUnwindSafe(|| (0..3).for_each(|_| _ = update())));
                bi.remove_body(ids[1]);
                assert_eq!(update(), EPhysicsUpdateError::NONE);
                assert!(bi.get_position(ids[2]).get_y() < 0.0);
                for id in [ids[0], ids[2]] {
                    bi.remove_body(id);
                }
            }
        }
    }
}
