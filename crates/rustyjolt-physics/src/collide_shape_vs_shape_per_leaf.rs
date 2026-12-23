// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::*;
use rustyjolt_geometry::AABox;
use rustyjolt_math::{Mat44, Vec3};

/// A collector of one hit for [`collide_shape_vs_shape_per_leaf`].
pub trait LeafCollector:
    CollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> + Default
{
    /// The hit.
    fn into_hit(self) -> Option<CollideShapeResult>;
}

impl LeafCollector for AnyHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> {
    fn into_hit(self) -> Option<CollideShapeResult> {
        self.hit
    }
}

impl LeafCollector for ClosestHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> {
    fn into_hit(self) -> Option<CollideShapeResult> {
        self.hit
    }
}

/// As [`CollisionDispatch::collide_shape_vs_shape`], with at most 1 hit for each pair of shapes without children. For example,
/// 2 meshes in a compound against 2 spheres in a compound give at most 4 hits, and not one for each triangle.
///
/// `C` finds the hit of a pair: [`AnyHitCollisionCollector`] any one, which is faster, and [`ClosestHitCollisionCollector`]
/// the deepest one. It has no context, so the hits have no body.
pub fn collide_shape_vs_shape_per_leaf<C: LeafCollector>(
    shape1: &Shape,
    shape2: &Shape,
    scale1: Vec3,
    scale2: Vec3,
    center_of_mass_transform1: &Mat44,
    center_of_mass_transform2: &Mat44,
    id1: SubShapeIDCreator,
    id2: SubShapeIDCreator,
    settings: &CollideShapeSettings,
    collector: &mut CollideShapeCollector,
    filter: ShapeFilterArg,
) {
    /// The leaves that touch the bounds of the other shape, with their bounds and transforms.
    fn leaves(
        shape: &Shape,
        bounds: &AABox,
        transform: &Mat44,
        scale: Vec3,
        id: SubShapeIDCreator,
        filter: ShapeFilterArg,
    ) -> Vec<(AABox, Mat44, TransformedShape)> {
        let mut leaves = AllHitCollisionCollector::default();
        leaves.hits.reserve(32);
        let (position, rotation) = (transform.get_translation(), transform.get_quaternion());
        shape.collect_transformed_shapes(bounds, position, rotation, scale, id, &mut leaves, filter);
        let with_bounds = |leaf: TransformedShape| {
            (leaf.get_world_space_bounds(), leaf.get_center_of_mass_transform().to_mat44(), leaf)
        };
        leaves.hits.into_iter().map(with_bounds).collect()
    }

    let bounds1 = shape1.get_world_space_bounds(*center_of_mass_transform1, scale1);
    let bounds2 = shape2.get_world_space_bounds(*center_of_mass_transform2, scale2);
    let leaves1 = leaves(shape1, &bounds2, center_of_mass_transform1, scale1, id1, filter);
    let leaves2 = leaves(shape2, &bounds1, center_of_mass_transform2, scale2, id2, filter);
    for (bounds1, transform1, leaf1) in &leaves1 {
        for (_, transform2, leaf2) in leaves2.iter().filter(|leaf2| bounds1.overlaps(&leaf2.0)) {
            let (Some(shape1), Some(shape2)) = (&leaf1.shape, &leaf2.shape) else { continue };
            let mut leaf_collector = C::default();
            CollisionDispatch::collide_shape_vs_shape(
                shape1,
                shape2,
                leaf1.get_shape_scale(),
                leaf2.get_shape_scale(),
                transform1,
                transform2,
                leaf1.sub_shape_id_creator,
                leaf2.sub_shape_id_creator,
                settings,
                &mut leaf_collector,
                filter,
            );
            if let Some(hit) = leaf_collector.into_hit() {
                collector.add_hit(&hit);
            }
        }
    }
}
