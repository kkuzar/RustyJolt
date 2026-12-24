// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! A character with a shape of the application, whose bounds need not move with it. This needs its own process, because
//! the tables of `CollisionDispatch` are global.

#[path = "common/test_shape.rs"]
mod test_shape;

use rustyjolt_geometry::AABox;
use rustyjolt_math::{Quat, RVec3, Real, Vec3};
use rustyjolt_physics::EShapeSubType::{Sphere, User1};
use rustyjolt_physics::*;
use std::sync::Arc;
use test_shape::TestShape;

/// The characters that a query collided with.
#[derive(Default)]
struct Others(Vec<CharacterID>);

impl CollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> for Others {
    fn get_early_out_fraction(&self) -> f32 {
        f32::MAX
    }

    fn reset_early_out_fraction(&mut self, _: f32) {}

    fn set_context(&mut self, _: Option<&TransformedShape>) {}

    fn get_context(&self) -> Option<&TransformedShape> {
        None
    }

    fn add_hit(&mut self, _: &CollideShapeResult) {}
}

impl CharacterCollideShapeCollector for Others {
    fn set_other_character(&mut self, other: Option<&Arc<CharacterHandle>>) {
        self.0.extend(other.map(|other| other.get_id()));
    }
}

#[test]
fn the_bounds_of_a_custom_shape_are_asked_each_time() {
    let mut dispatch = CollisionDispatch::default();
    dispatch.register_collide_shape(Sphere, User1, |_, _, _, _, _, _, _, _, _, _, _| {});
    assert!(dispatch.set_global().is_ok());
    let system = PhysicsSystem::new(PhysicsSystemSettings {
        max_bodies: 1,
        num_body_mutexes: 0,
        max_body_pairs: 0,
        max_contact_constraints: 0,
        broad_phase_layer_interface: Arc::new(BroadPhaseLayerInterfaceTable::new(1, 1)),
        object_vs_broad_phase_layer_filter: Arc::new(()),
        object_layer_pair_filter: Arc::new(()),
    })
    .unwrap();
    let character = |shape: Shape, x: Real| {
        let mut settings = CharacterVirtualSettings::default();
        settings.base.shape = Some(shape);
        CharacterVirtual::new(&settings, RVec3::new(x, 0.0, 0.0), Quat::identity(), 0, &system).unwrap()
    };
    // Always at the origin, wherever its character is
    let fixed = AABox::new(Vec3::replicate(-1.0), Vec3::one());
    let custom = TestShape { sub_type: User1, world_bounds: Some(fixed), ..TestShape::default() };
    let query = character(SphereShape::new(0.5, None).unwrap().into(), 0.0);
    let other = character(custom.shape(), 100.0);
    let list = CharacterVsCharacterCollisionSimple::default();
    list.add(other.get_handle().clone());

    let mut collector = Others::default();
    let transform = query.get_center_of_mass_transform();
    list.collide_character(&query, transform, &CollideShapeSettings::default(), RVec3::zero(), &mut collector);
    assert_eq!(collector.0, [other.get_id()]);
}
