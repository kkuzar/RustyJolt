// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use crate::collision_dispatch::MapCollector;
use crate::*;
use rustyjolt_geometry::AABox;
use rustyjolt_math::*;

/// A shape with its position, rotation and scale. It has a reference to the shape, so it can be used after the lock of
/// the body is released.
///
/// All functions work without a shape: then there are no hits, and the values are those of an empty shape.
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
        self.shape.as_ref().is_some_and(|shape| self.cast_ray_at(shape, ray, hit))
    }

    /// As [`Self::cast_ray`], for a shape that is not in `self`.
    pub(crate) fn cast_ray_at(&self, shape: &Shape, ray: &RRayCast, hit: &mut RayCastResult) -> bool {
        let is_hit = shape.cast_ray(&self.get_local_ray(ray), self.sub_shape_id_creator, hit);
        if is_hit {
            hit.body_id = self.body_id;
        }
        is_hit
    }

    /// Finds all hits of a ray. C++ calls it `CastRay`.
    pub fn cast_ray_all(
        &self,
        ray: &RRayCast,
        settings: &RayCastSettings,
        collector: &mut CastRayCollector,
        filter: ShapeFilterArg,
    ) {
        if let Some(shape) = &self.shape {
            collector.set_context(Some(self));
            let filter = filter.with_body_id2(self.body_id);
            shape.cast_ray_all(&self.get_local_ray(ray), settings, self.sub_shape_id_creator, collector, filter);
        }
    }

    /// Finds the shapes that contain a point.
    pub fn collide_point(&self, point: RVec3, collector: &mut CollidePointCollector, filter: ShapeFilterArg) {
        if let Some(shape) = &self.shape {
            collector.set_context(Some(self));
            let point = self.get_local_point(point);
            shape.collide_point(point, self.sub_shape_id_creator, collector, filter.with_body_id2(self.body_id));
        }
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
        if let Some(shape2) = &self.shape {
            collector.set_context(Some(self));
            CollisionDispatch::collide_shape_vs_shape(
                shape,
                shape2,
                shape_scale,
                self.get_shape_scale(),
                &center_of_mass_transform.post_translated(-base_offset).to_mat44(),
                &self.get_center_of_mass_transform().post_translated(-base_offset).to_mat44(),
                SubShapeIDCreator::default(),
                self.sub_shape_id_creator,
                settings,
                collector,
                filter.with_body_id2(self.body_id),
            );
        }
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
        if let Some(shape) = &self.shape {
            collector.set_context(Some(self));
            CollisionDispatch::cast_shape_vs_shape_world_space(
                &shape_cast.post_translated(-base_offset).into(),
                settings,
                shape,
                self.get_shape_scale(),
                filter.with_body_id2(self.body_id),
                &self.get_center_of_mass_transform().post_translated(-base_offset).to_mat44(),
                SubShapeIDCreator::default(),
                self.sub_shape_id_creator,
                collector,
            );
        }
    }

    /// Finds the leaf shapes that touch a box in world space.
    pub fn collect_transformed_shapes(
        &self,
        bounds: &AABox,
        collector: &mut TransformedShapeCollector,
        filter: ShapeFilterArg,
    ) {
        if let Some(shape) = &self.shape {
            collector.set_context(Some(self));
            // The shape works relative to its center of mass, because it has single precision
            let mut bounds = *bounds;
            bounds.translate_r(-self.shape_position_com);
            let map = |hit: &Self| Self {
                shape_position_com: hit.shape_position_com + self.shape_position_com,
                ..hit.clone()
            };
            shape.collect_transformed_shapes(
                &bounds,
                Vec3::zero(),
                self.shape_rotation,
                self.get_shape_scale(),
                self.sub_shape_id_creator,
                &mut MapCollector { collector, map },
                filter,
            );
        }
    }

    /// The triangles of the shape that are about in a box in world space, relative to `base_offset`. Only for leaf
    /// shapes.
    pub fn get_triangles_start(&self, bounds: &AABox, base_offset: RVec3) -> GetTrianglesContext<'_> {
        self.shape.as_ref().map_or_else(GetTrianglesContext::default, |shape| {
            let mut bounds = *bounds;
            bounds.translate_r(-base_offset);
            let position_com = Vec3::from(self.shape_position_com - base_offset);
            shape.get_triangles_start(&bounds, position_com, self.shape_rotation, self.get_shape_scale())
        })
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
        self.shape_position_com = position + rotation * (scale * self.get_center_of_mass());
        self.shape_rotation = rotation;
        self.set_shape_scale(scale);
    }

    /// As [`Self::set_world_transform`], from a matrix with scale. C++: `SetWorldTransform(RMat44Arg)`.
    pub fn set_world_transform_matrix(&mut self, transform: RMat44) {
        let (transform, scale) = transform.decompose();
        self.set_world_transform(transform.get_translation(), transform.get_quaternion(), scale);
    }

    /// The transform of the space in which the shape was created, with the scale.
    pub fn get_world_transform(&self) -> RMat44 {
        let mut transform = RMat44::rotation(self.shape_rotation).pre_scaled(self.get_shape_scale());
        transform.set_translation(self.shape_position_com - transform.multiply_3x3(self.get_center_of_mass()));
        transform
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
        self.shape.as_ref().map_or_else(Vec3::zero, |shape| {
            let id = self.make_sub_shape_id_relative_to_shape(id);
            let normal = shape.get_surface_normal(id, self.get_local_point(position)) / self.get_shape_scale();
            self.get_inverse_center_of_mass_transform().multiply_3x3_transposed(normal).normalized()
        })
    }

    /// Adds the vertices of the face that is furthest against `direction`, relative to `base_offset`. See
    /// [`Shape::get_supporting_face`].
    pub fn get_supporting_face(&self, id: SubShapeID, direction: Vec3, base_offset: RVec3, face: &mut Face) {
        if let Some(shape) = &self.shape {
            let transform = self.get_center_of_mass_transform().post_translated(-base_offset).to_mat44();
            let direction = transform.multiply_3x3_transposed(direction);
            let id = self.make_sub_shape_id_relative_to_shape(id);
            shape.get_supporting_face(id, direction, self.get_shape_scale(), transform, face);
        }
    }

    /// The material of an element of the shape.
    pub fn get_material(&self, id: SubShapeID) -> PhysicsMaterialRef {
        self.shape.as_ref().map_or_else(
            || default_physics_material().clone(),
            |shape| shape.get_material(self.make_sub_shape_id_relative_to_shape(id)),
        )
    }

    /// The user data of an element of the shape.
    pub fn get_sub_shape_user_data(&self, id: SubShapeID) -> u64 {
        let get = |shape: &Shape| shape.get_sub_shape_user_data(self.make_sub_shape_id_relative_to_shape(id));
        self.shape.as_ref().map_or(0, get)
    }

    /// The direct child on the path `id`, and the path that remains. The child has no body and no path.
    pub fn get_sub_shape_transformed_shape(&self, id: SubShapeID) -> (Self, SubShapeID) {
        let Some(shape) = &self.shape else {
            return Default::default();
        };
        let (mut child, remainder) =
            shape.get_sub_shape_transformed_shape(id, Vec3::zero(), self.shape_rotation, self.get_shape_scale());
        child.shape_position_com += self.shape_position_com;
        (child, remainder)
    }

    fn get_center_of_mass(&self) -> Vec3 {
        self.shape.as_ref().map_or_else(Vec3::zero, Shape::get_center_of_mass)
    }

    /// The ray in the space of the shape. Its position is small there, so single precision is sufficient.
    fn get_local_ray(&self, ray: &RRayCast) -> RayCast {
        let ray = RayCast::from(ray.transformed(self.get_inverse_center_of_mass_transform()));
        let inv_scale = self.get_shape_scale().reciprocal();
        RayCast { origin: ray.origin * inv_scale, direction: ray.direction * inv_scale }
    }

    fn get_local_point(&self, point: RVec3) -> Vec3 {
        Vec3::from(self.get_inverse_center_of_mass_transform() * point) / self.get_shape_scale()
    }
}
