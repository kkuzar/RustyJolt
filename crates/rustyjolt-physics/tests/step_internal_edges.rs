// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The removal of internal edges in a step. Its own program, because the functions of the dispatch can be set once.

#[path = "common/scene.rs"]
#[allow(dead_code)] // Only the world
mod scene;

use rustyjolt_core::sync::{AtomicBool, AtomicU32, Ordering::Relaxed};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use std::sync::Arc;

/// Two triangles of a mesh with a common edge: a hit with the front of one and with the common edge of the other. Then
/// two hits with free edges.
fn collide(
    _: &Shape,
    _: &Shape,
    _: Vec3,
    _: Vec3,
    _: &Mat44,
    _: &Mat44,
    id1: SubShapeIDCreator,
    id2: SubShapeIDCreator,
    settings: &CollideShapeSettings,
    collector: &mut CollideShapeCollector,
    _: ShapeFilterArg,
) {
    assert_eq!(settings.base.active_edge_mode, EActiveEdgeMode::CollideWithAll);
    let (a, b, c) = (Vec3::zero(), Vec3::axis_x(), Vec3::axis_z());
    let far = Vec3::new(0.0, 0.0, 50.0);
    for (i, (face, axis)) in [
        ([a, c, b], -Vec3::axis_y()),
        ([a, b, -c], Vec3::axis_z()),
        ([far, far + b, far + c], Vec3::axis_x()),
        ([-far, b - far, c - far], -Vec3::axis_x()),
    ]
    .into_iter()
    .enumerate()
    {
        if collector.should_early_out() {
            return;
        }
        let point = 0.5 * (face[0] + face[1]);
        let id2 = id2.push_id(i as u32, 2).get_id();
        let mut hit = CollideShapeResult::new(point, point, axis, 0.01, id1.get_id(), id2, BodyID::INVALID);
        face.into_iter().for_each(|v| hit.shape2_face.push(v));
        collector.add_hit(&hit);
    }
}

#[derive(Default)]
struct Counter {
    reject: AtomicBool,
    validated: AtomicU32,
    added: AtomicU32,
}

impl ContactListener for Counter {
    fn on_contact_validate(
        &self,
        _: StepContext,
        _: BodyRef,
        _: BodyRef,
        _: RVec3,
        _: &CollideShapeResult,
    ) -> ValidateResult {
        let is_first = self.validated.fetch_add(1, Relaxed) == 0;
        if self.reject.load(Relaxed) && !is_first {
            ValidateResult::RejectAllContactsForThisBodyPair
        } else {
            ValidateResult::AcceptContact
        }
    }

    fn on_contact_added(&self, _: StepContext, _: BodyRef, _: BodyRef, _: &ContactManifold, _: &mut ContactSettings) {
        self.added.fetch_add(1, Relaxed);
    }
}

#[test]
fn internal_edges_give_no_contact() {
    let mut dispatch = CollisionDispatch::default();
    dispatch.register_collide_shape(EShapeSubType::Sphere, EShapeSubType::Sphere, collide);
    assert!(dispatch.set_global().is_ok());

    let run = |enhanced, reduce, reject| {
        let system = scene::system([2, 10, 10]);
        let counter = Arc::new(Counter { reject: AtomicBool::new(reject), ..Default::default() });
        system.set_contact_listener(Some(counter.clone()));
        system.set_physics_settings(PhysicsSettings { check_active_edges: false, ..Default::default() });
        for x in [0.0, 0.1] {
            let (shape, position) = (SphereShape::new(1.0, None).unwrap(), RVec3::new(x, 0.0, 0.0));
            let motion = EMotionType::Dynamic;
            let mut body = BodyCreationSettings::new(shape, position, Quat::identity(), motion, ObjectLayer(1));
            body.enhanced_internal_edge_removal = enhanced;
            body.use_manifold_reduction = reduce;
            system.get_body_interface().create_and_add_body(&body, EActivation::Activate).unwrap();
        }
        assert_eq!(system.update(0.001, 1, &scene::jobs(1)), EPhysicsUpdateError::NONE);
        (counter.validated.load(Relaxed), counter.added.load(Relaxed))
    };
    for reduce in [false, true] {
        assert_eq!(run(false, reduce, false), (4, 4));
        assert_eq!(run(true, reduce, false), (3, 3));
        // The query stops, but the hits that waited for the others still ask, as in C++
        assert_eq!(run(false, reduce, true), (2, 1));
        assert_eq!(run(true, reduce, true), (3, 1));
    }
}
