// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
//! "Install Contact Listener": draws the contacts and checks the calls of the listener.

use rustyjolt_core::sync::{Mutex, lock};
use rustyjolt_core::{UnorderedMap, quick_sort};
use rustyjolt_debug::DebugRenderer;
use rustyjolt_math::{Color, RMat44, RVec3, Vec3};
use rustyjolt_physics::*;
use std::sync::Arc;

/// A contact with its points on body 1, relative to an offset.
pub(crate) type Contact = (SubShapeIDPair, (RVec3, Vec<Vec3>));

/// C++: `ContactListenerImpl`. It writes no log, and an error is a message, not a stop in the debugger.
pub(crate) struct Contacts {
    /// The listener of the sample.
    next: Option<Arc<dyn ContactListener>>,
    renderer: Arc<dyn DebugRenderer>,
    contacts: Mutex<UnorderedMap<SubShapeIDPair, (RVec3, Vec<Vec3>)>>,
    /// The first wrong call.
    error: Mutex<Option<&'static str>>,
}

impl Contacts {
    /// Listens to the world before the sample does.
    pub(crate) fn install(system: &PhysicsSystem, renderer: Arc<dyn DebugRenderer>) -> Arc<Self> {
        let next = system.get_contact_listener();
        let contacts = Arc::new(Self { next, renderer, contacts: Default::default(), error: Default::default() });
        system.set_contact_listener(Some(contacts.clone()));
        contacts
    }

    /// The contacts, sorted.
    pub(crate) fn save(&self) -> Vec<Contact> {
        let mut contacts: Vec<_> = lock(&self.contacts).iter().cloned().collect();
        quick_sort(&mut contacts, |a, b| a.0 < b.0);
        contacts
    }

    pub(crate) fn restore(&self, saved: &[Contact]) {
        let mut contacts = lock(&self.contacts);
        contacts.clear();
        for (pair, points) in saved {
            contacts.try_emplace(*pair, points.clone());
        }
    }

    pub(crate) fn draw(&self) {
        for (_, (offset, points)) in lock(&self.contacts).iter() {
            for point in points {
                self.renderer.draw_wire_sphere(*offset + *point, 0.05, Color::RED, 1);
            }
        }
    }

    pub(crate) fn take_error(&self) -> Option<&'static str> {
        lock(&self.error).take()
    }

    fn check(&self, is_right: bool, error: &'static str) {
        if !is_right {
            lock(&self.error).get_or_insert(error);
        }
    }

    /// Draws a contact and keeps it. `is_new` is for `on_contact_added`.
    fn set(&self, body1: BodyRef, body2: BodyRef, manifold: &ContactManifold, is_new: bool) {
        self.check(body1.get_id() < body2.get_id(), "A contact has its bodies in the wrong order");
        let (transform, color) =
            (RMat44::translation(manifold.base_offset), if is_new { Color::GREEN } else { Color::YELLOW });
        for points in [&manifold.relative_contact_points_on1, &manifold.relative_contact_points_on2] {
            self.renderer.draw_wire_polygon(transform, points, color, 0.05);
        }
        let point = manifold.get_world_space_contact_point_on1(0);
        self.renderer.draw_arrow(point, point + manifold.world_space_normal, color, 0.05);

        let pair = SubShapeIDPair {
            body1_id: body1.get_id(),
            sub_shape_id1: manifold.sub_shape_id1,
            body2_id: body2.get_id(),
            sub_shape_id2: manifold.sub_shape_id2,
        };
        let mut contacts = lock(&self.contacts);
        let was_new = !contacts.erase(&pair);
        contacts.try_emplace(pair, (manifold.base_offset, manifold.relative_contact_points_on1.to_vec()));
        self.check(is_new || !was_new, "A contact persisted that did not exist");
        self.check(!is_new || was_new, "A contact was added that already existed");
    }
}

impl ContactListener for Contacts {
    fn on_contact_validate(
        &self,
        context: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        base_offset: RVec3,
        result: &CollideShapeResult,
    ) -> ValidateResult {
        let (type1, type2) = (body1.get_motion_type(), body2.get_motion_type());
        let is_ordered = type1 > type2 || (type1 == type2 && body1.get_id() < body2.get_id());
        self.check(is_ordered, "Bodies are validated in the wrong order");
        let point = base_offset + result.contact_point_on1;
        let direction = result.penetration_axis.normalized_or(Vec3::zero());
        self.renderer.draw_arrow(point, point - direction, Color::BLUE, 0.05);
        self.next.as_ref().map_or(ValidateResult::AcceptAllContactsForThisBodyPair, |next| {
            next.on_contact_validate(context, body1, body2, base_offset, result)
        })
    }

    fn on_contact_added(
        &self,
        context: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        manifold: &ContactManifold,
        settings: &mut ContactSettings,
    ) {
        self.set(body1, body2, manifold, true);
        if let Some(next) = &self.next {
            next.on_contact_added(context, body1, body2, manifold, settings);
        }
    }

    fn on_contact_persisted(
        &self,
        context: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        manifold: &ContactManifold,
        settings: &mut ContactSettings,
    ) {
        self.set(body1, body2, manifold, false);
        if let Some(next) = &self.next {
            next.on_contact_persisted(context, body1, body2, manifold, settings);
        }
    }

    /// C++ forgets to give this call to the sample.
    fn on_contact_solved(
        &self,
        context: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        manifold: &SolvedContactManifold,
    ) {
        if let Some(next) = &self.next {
            next.on_contact_solved(context, body1, body2, manifold);
        }
    }

    fn on_contact_removed(&self, context: StepContext, pair: &SubShapeIDPair) {
        self.check(pair.body1_id < pair.body2_id, "A contact has its bodies in the wrong order");
        let was_there = lock(&self.contacts).erase(pair);
        self.check(was_there, "A contact was removed that did not exist");
        if let Some(next) = &self.next {
            next.on_contact_removed(context, pair);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{DrawOptions, Scene, find_scene};
    use rustyjolt_core::JobSystemThreadPool;
    use rustyjolt_samples::{Keyboard, WorldSettings};

    /// The sphere falls on the floor. When the listener forgets the contact, or gets one too much, the next call is wrong.
    #[test]
    fn contacts_and_errors() {
        let options = DrawOptions::default();
        let jobs = JobSystemThreadPool::new(Some(0)).unwrap().job_system();
        let create = find_scene("HelloWorld").unwrap().create().unwrap();
        let mut scene = Scene::new(create, jobs, &options, WorldSettings::default()).ok().unwrap();
        scene.listen();
        let contacts = scene.contacts.clone().unwrap();
        let has = |scene: &Scene, color| scene.drawing.frame().lines.iter().any(|line| line.1 == color);
        let mut step = || {
            scene.step(Keyboard::default(), &options);
            [Color::BLUE, Color::GREEN, Color::YELLOW].map(|color| has(&scene, color))
        };
        // The arrows of the axes are green and blue
        while contacts.save().is_empty() {
            assert!(!step()[2]);
        }
        let [(pair, (offset, points))] = &contacts.save()[..] else { panic!() };
        assert!((*offset + points[0]).get_y().abs() < 0.1 && pair.body1_id < pair.body2_id);
        assert!(step()[2]);
        assert_eq!(contacts.take_error(), None);

        let saved = contacts.save();
        contacts.restore(&[]);
        step();
        assert_eq!(contacts.take_error(), Some("A contact persisted that did not exist"));
        contacts.restore(&saved);
        step();
        assert_eq!((contacts.save().len(), contacts.take_error()), (1, None));
    }

    /// The answer of the sample's listener counts: here the sphere falls through the floor.
    #[test]
    fn next_listener() {
        struct Reject;
        impl ContactListener for Reject {
            fn on_contact_validate(
                &self,
                _: StepContext,
                _: BodyRef,
                _: BodyRef,
                _: RVec3,
                _: &CollideShapeResult,
            ) -> ValidateResult {
                ValidateResult::RejectAllContactsForThisBodyPair
            }
        }
        let options = DrawOptions::default();
        let jobs = JobSystemThreadPool::new(Some(0)).unwrap().job_system();
        let create = find_scene("HelloWorld").unwrap().create().unwrap();
        let mut scene = Scene::new(create, jobs, &options, WorldSettings::default()).ok().unwrap();
        scene.runner.context().system.set_contact_listener(Some(Arc::new(Reject)));
        scene.listen();
        for _ in 0..60 {
            scene.step(Keyboard::default(), &options);
        }
        let context = scene.runner.context();
        assert!(context.body_interface().get_position(context.system.get_bodies()[1]).get_y() < -1.0);
        assert!(scene.contacts.as_ref().unwrap().save().is_empty());
    }
}
