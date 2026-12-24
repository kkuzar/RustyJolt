// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::*;
use rustyjolt_math::{Mat44, Vec3};
use std::sync::OnceLock;

/// Collides two shapes: shape 1 and 2, their scales, the transforms of their centers of mass, their paths, the settings,
/// the collector and the filter. See [`CollisionDispatch::collide_shape_vs_shape`].
pub type CollideShape = fn(
    &Shape,
    &Shape,
    Vec3,
    Vec3,
    &Mat44,
    &Mat44,
    SubShapeIDCreator,
    SubShapeIDCreator,
    &CollideShapeSettings,
    &mut CollideShapeCollector,
    ShapeFilterArg,
);

/// Casts a shape against a shape. See [`CollisionDispatch::cast_shape_vs_shape_local_space`].
pub type CastShape = fn(
    &ShapeCast,
    &ShapeCastSettings,
    &Shape,
    Vec3,
    ShapeFilterArg,
    &Mat44,
    SubShapeIDCreator,
    SubShapeIDCreator,
    &mut CastShapeCollector,
);

const NUM_SUB_SHAPE_TYPES: usize = EShapeSubType::ALL.len();

/// The functions that collide two shapes, for each pair of [`EShapeSubType`]. There is one for the whole program.
pub struct CollisionDispatch {
    collide_shape: [[CollideShape; NUM_SUB_SHAPE_TYPES]; NUM_SUB_SHAPE_TYPES],
    cast_shape: [[CastShape; NUM_SUB_SHAPE_TYPES]; NUM_SUB_SHAPE_TYPES],
}

static GLOBAL: OnceLock<CollisionDispatch> = OnceLock::new();

/// The functions for the shapes of this crate. Other pairs assert and give no hits.
impl Default for CollisionDispatch {
    fn default() -> Self {
        let mut dispatch = Self {
            collide_shape: [[|_, _, _, _, _, _, _, _, _, _, _| debug_assert!(false, "Unsupported shape pair");
                NUM_SUB_SHAPE_TYPES]; NUM_SUB_SHAPE_TYPES],
            cast_shape: [[|_, _, _, _, _, _, _, _, _| debug_assert!(false, "Unsupported shape pair");
                NUM_SUB_SHAPE_TYPES]; NUM_SUB_SHAPE_TYPES],
        };
        // In the order of `RegisterTypes.cpp`: a later function replaces an earlier one
        for register in [
            CompoundShape::register,
            ConvexShape::register,
            MutableCompoundShape::register,
            StaticCompoundShape::register,
            TriangleShape::register,
            PlaneShape::register,
            MeshShape::register,
            HeightFieldShape::register,
            crate::soft_body::SoftBodyShape::register,
            RotatedTranslatedShape::register,
            OffsetCenterOfMassShape::register,
            ScaledShape::register,
            EmptyShape::register,
        ] {
            register(&mut dispatch);
        }
        dispatch
    }
}

impl CollisionDispatch {
    /// Sets the function that collides `type1` with `type2`. Also register [`Self::reversed_collide_shape`] for the
    /// other order.
    pub fn register_collide_shape(&mut self, type1: EShapeSubType, type2: EShapeSubType, function: CollideShape) {
        self.collide_shape[type1 as usize][type2 as usize] = function;
    }

    /// Sets the function that casts `type1` against `type2`. Also register [`Self::reversed_cast_shape`] for the other
    /// order.
    pub fn register_cast_shape(&mut self, type1: EShapeSubType, type2: EShapeSubType, function: CastShape) {
        self.cast_shape[type1 as usize][type2 as usize] = function;
    }

    /// Makes these the functions of the program. This is possible once, before the first query; after that it returns
    /// them.
    pub fn set_global(self) -> Result<(), Box<Self>> {
        GLOBAL.set(self).map_err(Box::new)
    }

    fn global() -> &'static Self {
        GLOBAL.get_or_init(Self::default)
    }

    /// Collides two shapes if the filter allows it.
    ///
    /// The scales are in the local space of the shapes, and the transforms bring their centers of mass to world space.
    /// The paths lead to these shapes, when they are parts of others.
    #[inline] // For speed: the walks of compounds and decorators call it for each child
    pub fn collide_shape_vs_shape(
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
        if filter.should_collide_pair(shape1, id1.get_id(), shape2, id2.get_id()) {
            Self::global().collide_shape[shape1.get_sub_type() as usize][shape2.get_sub_type() as usize](
                shape1,
                shape2,
                scale1,
                scale2,
                center_of_mass_transform1,
                center_of_mass_transform2,
                id1,
                id2,
                settings,
                collector,
                filter,
            );
        }
    }

    /// Casts a shape against `shape` if the filter allows it.
    ///
    /// The cast is relative to the center of mass of `shape`, whose scale is `scale`. `center_of_mass_transform2`, without
    /// scale, brings the results to world space.
    #[inline] // For speed: the walks of compounds and decorators call it for each child
    pub fn cast_shape_vs_shape_local_space(
        shape_cast_local: &ShapeCast,
        settings: &ShapeCastSettings,
        shape: &Shape,
        scale: Vec3,
        filter: ShapeFilterArg,
        center_of_mass_transform2: &Mat44,
        id1: SubShapeIDCreator,
        id2: SubShapeIDCreator,
        collector: &mut CastShapeCollector,
    ) {
        if filter.should_collide_pair(shape_cast_local.shape, id1.get_id(), shape, id2.get_id()) {
            let (type1, type2) = (shape_cast_local.shape.get_sub_type(), shape.get_sub_type());
            Self::global().cast_shape[type1 as usize][type2 as usize](
                shape_cast_local,
                settings,
                shape,
                scale,
                filter,
                center_of_mass_transform2,
                id1,
                id2,
                collector,
            );
        }
    }

    /// As [`Self::cast_shape_vs_shape_local_space`], for a cast in world space.
    pub fn cast_shape_vs_shape_world_space(
        shape_cast_world: &ShapeCast,
        settings: &ShapeCastSettings,
        shape: &Shape,
        scale: Vec3,
        filter: ShapeFilterArg,
        center_of_mass_transform2: &Mat44,
        id1: SubShapeIDCreator,
        id2: SubShapeIDCreator,
        collector: &mut CastShapeCollector,
    ) {
        Self::cast_shape_vs_shape_local_space(
            &shape_cast_world.post_transformed(center_of_mass_transform2.inversed_rotation_translation()),
            settings,
            shape,
            scale,
            filter,
            center_of_mass_transform2,
            id1,
            id2,
            collector,
        );
    }

    /// A [`CollideShape`] for a pair that only has a function for the other order. It exchanges the shapes and the
    /// results.
    pub fn reversed_collide_shape(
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
        let mut collector = MapCollector { collector, map: CollideShapeResult::reversed };
        Self::collide_shape_vs_shape(
            shape2,
            shape1,
            scale2,
            scale1,
            center_of_mass_transform2,
            center_of_mass_transform1,
            id2,
            id1,
            settings,
            &mut collector,
            filter.reversed(),
        );
    }

    /// A [`CastShape`] for a pair that only has a function for the other order. It exchanges the shapes and the results.
    pub fn reversed_cast_shape(
        shape_cast: &ShapeCast,
        settings: &ShapeCastSettings,
        shape: &Shape,
        scale: Vec3,
        filter: ShapeFilterArg,
        center_of_mass_transform2: &Mat44,
        id1: SubShapeIDCreator,
        id2: SubShapeIDCreator,
        collector: &mut CastShapeCollector,
    ) {
        // The cast is relative to shape 2: now shape 2 moves in the other direction, relative to the start of shape 1
        let start_inv = shape_cast.center_of_mass_start.inversed_rotation_translation();
        let local_cast = ShapeCast::new(shape, scale, start_inv, -start_inv.multiply_3x3(shape_cast.direction));

        let world_direction = -center_of_mass_transform2.multiply_3x3(shape_cast.direction);
        let mut collector = MapCollector { collector, map: |hit: &ShapeCastResult| hit.reversed(world_direction) };
        Self::cast_shape_vs_shape_local_space(
            &local_cast,
            settings,
            shape_cast.shape,
            shape_cast.scale,
            filter.reversed(),
            &(*center_of_mass_transform2 * shape_cast.center_of_mass_start),
            id2,
            id1,
            &mut collector,
        );
    }
}

/// Changes the hits and passes them to another collector, whose early out fraction and context it uses. C++ has
/// `ReversedCollector` and `MyCollector` in the functions.
///
/// `reset` and `force_early_out` also change the other collector, unlike C++. No shape calls them.
pub(crate) struct MapCollector<'a, 'b, R, T, F> {
    pub(crate) collector: &'a mut (dyn CollisionCollector<R, T> + 'b),
    pub(crate) map: F,
}

impl<R, T: CollisionCollectorTraits, F: Fn(&R) -> R> CollisionCollector<R, T> for MapCollector<'_, '_, R, T, F> {
    fn get_early_out_fraction(&self) -> f32 {
        self.collector.get_early_out_fraction()
    }

    fn reset_early_out_fraction(&mut self, fraction: f32) {
        self.collector.reset_early_out_fraction(fraction);
    }

    fn set_context(&mut self, context: Option<&TransformedShape>) {
        self.collector.set_context(context);
    }

    fn get_context(&self) -> Option<&TransformedShape> {
        self.collector.get_context()
    }

    fn add_hit(&mut self, result: &R) {
        self.collector.add_hit(&(self.map)(result));
    }
}
