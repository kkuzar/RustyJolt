// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The dispatch tables with the built-in functions, and the order of the calls of the shape filter.

use rustyjolt_physics::*;

#[test]
fn collectors_keep_a_clone_of_the_context() {
    fn check<R: CollisionResult + Clone, T: CollisionCollectorTraits>() {
        let mut all = AllHitCollisionCollector::<R, T>::default();
        let mut closest = ClosestHitCollisionCollector::<R, T>::default();
        let mut per_body = ClosestHitPerBodyCollisionCollector::<R, T>::default();
        let mut any = AnyHitCollisionCollector::<R, T>::default();
        let collectors: [&mut dyn CollisionCollector<R, T>; 4] = [&mut all, &mut closest, &mut per_body, &mut any];
        for collector in collectors {
            assert!(TransformedShape::get_body_id(collector.get_context()).is_invalid());
            collector.set_context(Some(&TransformedShape { body_id: BodyID::new(5), ..Default::default() }));
            assert_eq!(TransformedShape::get_body_id(collector.get_context()), BodyID::new(5));
            collector.set_context(None);
            assert!(collector.get_context().is_none());
        }
    }
    check::<CollideShapeResult, CollisionCollectorTraitsCollideShape>();
    check::<ShapeCastResult, CollisionCollectorTraitsCastShape>();
}
