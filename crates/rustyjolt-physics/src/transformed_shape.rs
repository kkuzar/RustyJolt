// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)] // Step 0: remove it with the last `todo!()` of this file

use crate::*;
use rustyjolt_geometry::AABox;
use rustyjolt_math::*;

/// A shape with its position, rotation and scale. It has a reference to the shape, so it can be used after the lock of
/// the body is released.
///
/// All functions work without a shape: then there are no hits.
#[derive(Clone, Debug)]
pub struct TransformedShape {
    /// The position of the center of mass in world space.
    pub shape_position_com: RVec3,
    /// The rotation.
    pub shape_rotation: Quat,
    /// The shape.
    pub shape: Option<Shape>,
    /// The scale, see [`Self::get_shape_scale`].
    pub shape_scale: Float3,
    /// The body of the shape, if there is one.
    pub body_id: BodyID,
    /// The path from the shape of the body to this shape, when this is a part of it.
    pub sub_shape_id_creator: SubShapeIDCreator,
}

/// No shape.
impl Default for TransformedShape {
    fn default() -> Self {
        Self::new(RVec3::zero(), Quat::identity(), None, BodyID::INVALID, SubShapeIDCreator::default())
    }
}

impl TransformedShape {
    /// A shape with scale 1. The defaults of C++ are the last argument.
    pub fn new(
        shape_position_com: RVec3,
        shape_rotation: Quat,
        shape: Option<Shape>,
        body_id: BodyID,
        sub_shape_id_creator: SubShapeIDCreator,
    ) -> Self {
        let shape_scale = Float3::new(1.0, 1.0, 1.0);
        Self { shape_position_com, shape_rotation, shape, shape_scale, body_id, sub_shape_id_creator }
    }

    /// The body of the context of a collector, invalid without a context. C++ calls it `sGetBodyID`.
    pub fn get_body_id(context: Option<&Self>) -> BodyID {
        context.map_or(BodyID::INVALID, |ts| ts.body_id)
    }

    /// Finds the closest hit of a ray that is closer than `hit.fraction`. Returns false and does not change `hit` when
    /// there is none. Convex shapes are solid, and the back of triangles also gives hits.
    pub fn cast_ray(&self, ray: &RRayCast, hit: &mut RayCastResult) -> bool {
        todo!()
    }

    /// Finds all hits of a ray. C++ calls it `CastRay`.
    pub fn cast_ray_all(
        &self,
        ray: &RRayCast,
        settings: &RayCastSettings,
        collector: &mut CastRayCollector,
        filter: ShapeFilterArg,
    ) {
        todo!()
    }

    /// Finds the shapes that contain a point.
    pub fn collide_point(&self, point: RVec3, collector: &mut CollidePointCollector, filter: ShapeFilterArg) {
        todo!()
    }

    /// Collides `shape` (shape 1) with this shape (shape 2). The results are relative to `base_offset`; a value close to
    /// the shapes gives the best precision.
    pub fn collide_shape(
        &self,
        shape: &Shape,
        shape_scale: Vec3,
        center_of_mass_transform: RMat44,
        settings: &CollideShapeSettings,
        base_offset: RVec3,
        collector: &mut CollideShapeCollector,
        filter: ShapeFilterArg,
    ) {
        todo!()
    }

    /// Casts a shape (shape 1) against this shape (shape 2). For `base_offset` see [`Self::collide_shape`].
    pub fn cast_shape(
        &self,
        shape_cast: &RShapeCast,
        settings: &ShapeCastSettings,
        base_offset: RVec3,
        collector: &mut CastShapeCollector,
        filter: ShapeFilterArg,
    ) {
        todo!()
    }

    /// Finds the leaf shapes that touch a box in world space.
    pub fn collect_transformed_shapes(
        &self,
        bounds: &AABox,
        collector: &mut TransformedShapeCollector,
        filter: ShapeFilterArg,
    ) {
        todo!()
    }

    /// The triangles of the shape that are about in a box in world space, relative to `base_offset`. Only for leaf
    /// shapes.
    pub fn get_triangles_start(&self, bounds: &AABox, base_offset: RVec3) -> GetTrianglesContext<'_> {
        todo!()
    }

    /// The scale.
    pub fn get_shape_scale(&self) -> Vec3 {
        self.shape_scale.into()
    }

    /// Sets the scale.
    pub fn set_shape_scale(&mut self, scale: Vec3) {
        self.shape_scale = scale.store_float3();
    }

    /// The transform of the center of mass, without the scale.
    pub fn get_center_of_mass_transform(&self) -> RMat44 {
        RMat44::rotation_translation(self.shape_rotation, self.shape_position_com)
    }

    /// The inverse of [`Self::get_center_of_mass_transform`].
    pub fn get_inverse_center_of_mass_transform(&self) -> RMat44 {
        RMat44::inverse_rotation_translation(self.shape_rotation, self.shape_position_com)
    }

    /// Sets the transform of the space in which the shape was created.
    pub fn set_world_transform(&mut self, position: RVec3, rotation: Quat, scale: Vec3) {
        todo!()
    }

    /// As [`Self::set_world_transform`], from a matrix with scale. C++: `SetWorldTransform(RMat44Arg)`.
    pub fn set_world_transform_matrix(&mut self, transform: RMat44) {
        todo!()
    }

    /// The transform of the space in which the shape was created, with the scale.
    pub fn get_world_transform(&self) -> RMat44 {
        todo!()
    }

    /// The bounding box in world space.
    pub fn get_world_space_bounds(&self) -> AABox {
        self.shape.as_ref().map_or_else(AABox::default, |shape| {
            shape.get_world_space_bounds_r(self.get_center_of_mass_transform(), self.get_shape_scale())
        })
    }

    /// Takes the path to this shape from an ID that starts at the shape of the body.
    pub fn make_sub_shape_id_relative_to_shape(&self, id: SubShapeID) -> SubShapeID {
        let bits = self.sub_shape_id_creator.get_num_bits_written();
        let (root, remainder) = id.pop_id(bits);
        debug_assert!(root == self.sub_shape_id_creator.get_id().pop_id(bits).0);
        remainder
    }

    /// The normal of a face at a position in world space. For the normal of a contact use the penetration axis, which
    /// can also be that of an edge or a vertex.
    pub fn get_world_space_surface_normal(&self, id: SubShapeID, position: RVec3) -> Vec3 {
        todo!()
    }

    /// Adds the vertices of the face that is furthest against `direction`, relative to `base_offset`. See
    /// [`Shape::get_supporting_face`].
    pub fn get_supporting_face(&self, id: SubShapeID, direction: Vec3, base_offset: RVec3, face: &mut Face) {
        todo!()
    }

    /// The material of an element of the shape.
    pub fn get_material(&self, id: SubShapeID) -> PhysicsMaterialRef {
        todo!()
    }

    /// The user data of an element of the shape.
    pub fn get_sub_shape_user_data(&self, id: SubShapeID) -> u64 {
        todo!()
    }

    /// The direct child on the path `id`, and the path that remains. The child has no body and no path.
    pub fn get_sub_shape_transformed_shape(&self, id: SubShapeID) -> (Self, SubShapeID) {
        todo!()
    }
}
