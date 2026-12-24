// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::base::invalid;
use super::decorated_shape::is_finite;
use crate::shape::scale_helpers::is_inside_out;
use crate::*;
use rustyjolt_geometry::{AABox, Plane, Support};
use rustyjolt_math::{Mat44, Quat, Vec3, Vec4};
use rustyjolt_stream::{BinaryState, StreamIn, rtti};
use std::io::{Result, Write};

/// Creates a half space: everything below a plane. Only static bodies can have it.
#[derive(Clone)]
pub struct PlaneShapeSettings {
    /// The base class of C++.
    pub base: ShapeSettingsBase,
    /// The plane. Its normal points away from the half space.
    pub plane: Plane,
    /// The material, `None` for the default one.
    pub material: Option<PhysicsMaterialRef>,
    /// The bounding box ends at this distance from the origin, and collisions outside of it can be missed.
    pub half_extent: f32,
}

rtti!(PlaneShapeSettings, "PlaneShapeSettings": dyn ShapeSettings {
    ..base, "mPlane": plane, "mMaterial": material, "mHalfExtent": half_extent
});

impl Default for PlaneShapeSettings {
    fn default() -> Self {
        Self::new(Plane::default(), None, PlaneShape::DEFAULT_HALF_EXTENT)
    }
}

impl PlaneShapeSettings {
    /// The settings. The half extent is [`PlaneShape::DEFAULT_HALF_EXTENT`] by default in C++.
    pub fn new(plane: Plane, material: Option<PhysicsMaterialRef>, half_extent: f32) -> Self {
        Self { base: ShapeSettingsBase::default(), plane, material, half_extent }
    }
}

impl ShapeSettings for PlaneShapeSettings {
    fn create(&self) -> ShapeResult {
        self.base.cached(|| PlaneShape::from_settings(self).map(Shape::from))
    }

    fn base(&self) -> &ShapeSettingsBase {
        &self.base
    }

    fn base_mut(&mut self) -> &mut ShapeSettingsBase {
        &mut self.base
    }
}

/// A half space: everything below a plane. Only static and kinematic bodies can have it.
///
/// Collisions outside of its bounding box can be missed. A box is better for a floor with a size.
pub struct PlaneShape {
    /// The base class of C++. Change its values before the shape becomes a [`Shape`].
    pub base: ShapeBase,
    /// The material, `None` for the default one.
    /// C++: `PlaneShape::SetMaterial`.
    pub material: Option<PhysicsMaterialRef>,
    plane: Plane,
    half_extent: f32,
    local_bounds: AABox,
}

fn get_orthogonal_basis(normal: Vec3) -> (Vec3, Vec3) {
    let perp2 = normal.cross(Vec3::axis_y()).normalized_or(Vec3::axis_x()).cross(normal).normalized();
    (normal.cross(perp2), perp2)
}

/// The corners of a square around `center`.
fn get_square(center: Vec3, normal: Vec3, half_size: f32) -> [Vec3; 4] {
    let (perp1, perp2) = get_orthogonal_basis(normal);
    let (perp1, perp2) = (perp1 * half_size, perp2 * half_size);
    [center + perp1 + perp2, center + perp1 - perp2, center - perp1 - perp2, center - perp1 + perp2]
}

/// A face that covers the convex shape, but not more: the full square of the plane is less precise.
fn get_supporting_face(shape: &Shape, shape_com: Vec3, plane: &Plane, plane_to_world: Mat44, face: &mut Face) {
    let world_plane = plane.get_transformed(plane_to_world);
    let center = world_plane.project_point_on_plane(shape_com);
    let size = shape.get_local_bounds().get_size().length();
    get_square(center, world_plane.get_normal(), size).into_iter().for_each(|v| face.push(v));
}

impl PlaneShape {
    /// The default of C++ for [`PlaneShapeSettings::half_extent`]. C++ calls it `cDefaultHalfExtent`.
    pub const DEFAULT_HALF_EXTENT: f32 = 1000.0;

    /// The value before it is restored. Not public and not `Default`, because such a shape collides with nothing.
    pub(super) fn empty() -> Self {
        Self {
            base: ShapeBase::default(),
            material: None,
            plane: Plane::new(Vec3::axis_y(), 0.0),
            half_extent: 0.0,
            local_bounds: AABox::default(),
        }
    }

    /// A plane. The half extent is [`Self::DEFAULT_HALF_EXTENT`] by default in C++.
    pub fn new(
        plane: Plane,
        material: Option<PhysicsMaterialRef>,
        half_extent: f32,
    ) -> std::result::Result<Self, ShapeError> {
        let mut shape = Self { material, plane, half_extent, ..Self::empty() };
        shape.calculate_local_bounds()?;
        Ok(shape)
    }

    /// A plane with the user data of the settings.
    pub fn from_settings(settings: &PlaneShapeSettings) -> std::result::Result<Self, ShapeError> {
        let base = ShapeBase::new(settings.base.user_data);
        Ok(Self { base, ..Self::new(settings.plane, settings.material.clone(), settings.half_extent)? })
    }

    /// The plane.
    pub fn get_plane(&self) -> &Plane {
        &self.plane
    }

    /// See [`PlaneShapeSettings::half_extent`].
    pub fn get_half_extent(&self) -> f32 {
        self.half_extent
    }

    /// The corners of the square of the plane.
    pub(super) fn get_vertices(&self) -> [Vec3; 4] {
        let normal = self.plane.get_normal();
        get_square(-normal * self.plane.get_constant(), normal, self.half_extent)
    }

    /// The corners after a transform with a scale, in the other order if the scale turns the shape inside out.
    fn get_scaled_vertices(&self, transform: Mat44, scale: Vec3) -> [Vec3; 4] {
        let mut vertices = self.get_vertices();
        if is_inside_out(scale) {
            vertices.reverse();
        }
        let transform = transform.pre_scaled(scale);
        vertices.map(|v| transform * v)
    }

    /// Tests the values and calculates the bounding box: the corners and the same points `half_extent` behind the plane.
    fn calculate_local_bounds(&mut self) -> std::result::Result<(), ShapeError> {
        let normal = self.plane.get_normal();
        if !normal.is_normalized(1.0e-6) {
            return Err(ShapeError("Plane normal needs to be normalized!".into()));
        }
        self.local_bounds = AABox::default();
        for v in self.get_vertices() {
            let behind = v - self.half_extent * normal;
            // C++ has no test for values that are not finite
            if !is_finite(v) || !is_finite(behind) {
                return Err(ShapeError("Invalid plane or half extent".into()));
            }
            self.local_bounds.encapsulate(v);
            self.local_bounds.encapsulate(behind);
        }
        Ok(())
    }

    fn collide_convex_vs_plane(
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
        _filter: ShapeFilterArg,
    ) {
        debug_assert!(shape1.get_type() == EShapeType::Convex);
        let Some(plane_shape) = shape2.as_plane() else { return };
        let transform1 = *center_of_mass_transform1;

        // Transform the plane to the space of the convex shape
        let scaled_plane = plane_shape.plane.scaled(scale2);
        let plane =
            scaled_plane.get_transformed(transform1.inversed_rotation_translation() * *center_of_mass_transform2);
        let normal = plane.get_normal();

        // Get the support point of the convex shape in the opposite direction of the plane normal
        let mut buffer = SupportBuffer::default();
        let Some(support) = shape1.get_support_function(ESupportMode::Default, &mut buffer, scale1) else { return };
        let support_point = support.get_support(-normal);
        let signed_distance = plane.signed_distance(support_point);
        let convex_radius = support.get_convex_radius();
        let penetration_depth = -signed_distance + convex_radius;
        if penetration_depth > -settings.max_separation_distance {
            let mut result = CollideShapeResult::new(
                transform1 * (support_point - normal * convex_radius),
                transform1 * (support_point - normal * signed_distance),
                transform1.multiply_3x3(-normal),
                penetration_depth,
                id1.get_id(),
                id2.get_id(),
                TransformedShape::get_body_id(collector.get_context()),
            );

            // Gather faces
            if settings.base.collect_faces_mode == ECollectFacesMode::CollectFaces {
                let (id, face1) = (SubShapeID::default(), &mut result.shape1_face);
                shape1.get_supporting_face(id, normal, scale1, transform1, face1);
                if !face1.is_empty() {
                    let position = transform1.get_translation();
                    let face2 = &mut result.shape2_face;
                    get_supporting_face(shape1, position, &scaled_plane, *center_of_mass_transform2, face2);
                }
            }

            collector.add_hit(&result);
        }
    }

    fn cast_convex_vs_plane(
        shape_cast: &ShapeCast,
        settings: &ShapeCastSettings,
        shape: &Shape,
        scale: Vec3,
        _filter: ShapeFilterArg,
        center_of_mass_transform2: &Mat44,
        id1: SubShapeIDCreator,
        id2: SubShapeIDCreator,
        collector: &mut CastShapeCollector,
    ) {
        let convex_shape = shape_cast.shape;
        debug_assert!(convex_shape.get_type() == EShapeType::Convex);
        let Some(plane_shape) = shape.as_plane() else { return };
        let (start, transform2) = (shape_cast.center_of_mass_start, *center_of_mass_transform2);

        // The cast is relative to the center of mass of the plane, so only the scale is missing
        let plane = plane_shape.plane.scaled(scale);
        let normal = plane.get_normal();

        // Get the support point of the convex shape in the opposite direction of the plane normal in our local space
        let mut buffer = SupportBuffer::default();
        let support = convex_shape.get_support_function(ESupportMode::Default, &mut buffer, shape_cast.scale);
        let Some(support) = support else { return };
        let normal_in_convex_shape_space = start.multiply_3x3_transposed(normal);
        let support_point = start * support.get_support(-normal_in_convex_shape_space);
        let signed_distance = plane.signed_distance(support_point);
        let convex_radius = support.get_convex_radius() + settings.extra_convex_radius;
        let penetration_depth = -signed_distance + convex_radius;
        let dot = shape_cast.direction.dot(normal);

        let (fraction, com_hit, point1, point2);
        if penetration_depth > 0.0 {
            // Back face culling, or a hit that is less deep
            if (settings.back_face_mode_convex == EBackFaceMode::IgnoreBackFaces && dot > 0.0)
                || penetration_depth <= -collector.get_early_out_fraction()
            {
                return;
            }

            // We start in collision
            fraction = 0.0;
            com_hit = transform2;
            point1 = transform2 * (support_point - normal * convex_radius);
            point2 = transform2 * (support_point - normal * signed_distance);
        } else if dot < 0.0 {
            // Moving towards the plane
            fraction = penetration_depth / dot;
            debug_assert!(fraction >= 0.0);
            if fraction >= collector.get_early_out_fraction() {
                return;
            }
            com_hit = transform2.post_translated(fraction * shape_cast.direction);
            point1 = com_hit * (support_point - normal * convex_radius);
            point2 = point1;
        } else {
            return;
        }

        let mut result = ShapeCastResult::new(
            fraction,
            point1,
            point2,
            com_hit.multiply_3x3(-normal),
            dot > 0.0,
            id1.get_id(),
            id2.get_id(),
            TransformedShape::get_body_id(collector.get_context()),
        );

        // Gather faces
        if settings.base.collect_faces_mode == ECollectFacesMode::CollectFaces {
            let shape_to_world = com_hit * start;
            convex_shape.get_supporting_face(
                SubShapeID::default(),
                normal_in_convex_shape_space,
                shape_cast.scale,
                shape_to_world,
                &mut result.base.shape1_face,
            );
            if !result.base.shape1_face.is_empty() {
                let position = shape_to_world.get_translation();
                get_supporting_face(convex_shape, position, &plane, transform2, &mut result.base.shape2_face);
            }
        }

        collector.add_hit(&result);
    }

    pub(crate) fn register(dispatch: &mut CollisionDispatch) {
        let this = EShapeSubType::Plane;
        for s in EShapeSubType::CONVEX {
            dispatch.register_collide_shape(s, this, Self::collide_convex_vs_plane);
            dispatch.register_cast_shape(s, this, Self::cast_convex_vs_plane);

            dispatch.register_collide_shape(this, s, CollisionDispatch::reversed_collide_shape);
            dispatch.register_cast_shape(this, s, CollisionDispatch::reversed_cast_shape);
        }
    }
}

impl CustomShape for PlaneShape {
    fn get_type(&self) -> EShapeType {
        EShapeType::Plane
    }

    fn get_sub_type(&self) -> EShapeSubType {
        EShapeSubType::Plane
    }

    fn base(&self) -> &ShapeBase {
        &self.base
    }

    fn base_mut(&mut self) -> &mut ShapeBase {
        &mut self.base
    }

    fn get_sub_shape_id_bits_recursive(&self) -> u32 {
        0
    }

    fn get_inner_radius(&self) -> f32 {
        0.0
    }

    fn get_volume(&self) -> f32 {
        0.0
    }

    fn get_stats(&self) -> Stats {
        Stats { size_bytes: size_of::<Self>(), num_triangles: 0 }
    }

    fn must_be_static(&self) -> bool {
        true
    }

    fn get_local_bounds(&self) -> AABox {
        self.local_bounds
    }

    fn get_mass_properties(&self) -> MassProperties {
        MassProperties::default()
    }

    fn get_material(&self, id: SubShapeID) -> PhysicsMaterialRef {
        debug_assert!(id.is_empty(), "Invalid subshape ID");
        self.material.as_ref().unwrap_or_else(|| default_physics_material()).clone()
    }

    fn get_surface_normal(&self, id: SubShapeID, _local_surface_position: Vec3) -> Vec3 {
        debug_assert!(id.is_empty(), "Invalid subshape ID");
        self.plane.get_normal()
    }

    fn get_supporting_face(
        &self,
        _id: SubShapeID,
        _direction: Vec3,
        scale: Vec3,
        center_of_mass_transform: Mat44,
        vertices: &mut Face,
    ) {
        self.get_scaled_vertices(center_of_mass_transform, scale).into_iter().for_each(|v| vertices.push(v));
    }

    fn get_submerged_volume(&self, _: Mat44, _: Vec3, _: &Plane) -> SubmergedVolume {
        debug_assert!(false, "Not supported");
        SubmergedVolume::default()
    }

    fn cast_ray(&self, ray: &RayCast, id: SubShapeIDCreator, hit: &mut RayCastResult) -> bool {
        // Test starting inside of negative half space
        let distance = self.plane.signed_distance(ray.origin);
        let fraction = if distance <= 0.0 {
            0.0
        } else {
            let dot = ray.direction.dot(self.plane.get_normal());
            let fraction = -distance / dot;
            // A parallel ray does not hit
            if dot == 0.0 || !(fraction >= 0.0 && fraction < hit.fraction) {
                return false;
            }
            fraction
        };
        hit.fraction = fraction;
        hit.sub_shape_id2 = id.get_id();
        true
    }

    fn cast_ray_all(
        &self,
        this: &Shape,
        ray: &RayCast,
        settings: &RayCastSettings,
        id: SubShapeIDCreator,
        collector: &mut CastRayCollector,
        filter: ShapeFilterArg,
    ) {
        if !filter.should_collide(this, id.get_id()) {
            return;
        }

        let body_id = TransformedShape::get_body_id(collector.get_context());
        let mut hit = RayCastResult { body_id, sub_shape_id2: id.get_id(), fraction: 0.0 };

        // Inside solid half space, and willing to accept hits at fraction 0?
        let distance = self.plane.signed_distance(ray.origin);
        if settings.treat_convex_as_solid && distance <= 0.0 && collector.get_early_out_fraction() > 0.0 {
            collector.add_hit(&hit);
        }

        let dot = ray.direction.dot(self.plane.get_normal());
        if dot != 0.0 // Parallel ray will not hit plane
            && (settings.back_face_mode_convex == EBackFaceMode::CollideWithBackFaces || dot < 0.0)
        {
            hit.fraction = -distance / dot;
            if hit.fraction >= 0.0 && hit.fraction < collector.get_early_out_fraction() {
                collector.add_hit(&hit);
            }
        }
    }

    fn collide_point(
        &self,
        this: &Shape,
        point: Vec3,
        id: SubShapeIDCreator,
        collector: &mut CollidePointCollector,
        filter: ShapeFilterArg,
    ) {
        if filter.should_collide(this, id.get_id()) && self.plane.signed_distance(point) < 0.0 {
            let body_id = TransformedShape::get_body_id(collector.get_context());
            collector.add_hit(&CollidePointResult { body_id, sub_shape_id2: id.get_id() });
        }
    }

    fn collide_soft_body_vertices(
        &self,
        center_of_mass_transform: Mat44,
        scale: Vec3,
        vertices: &mut [CollideSoftBodyVertex],
        colliding_shape_index: i32,
    ) {
        let plane = self.plane.scaled(scale).get_transformed(center_of_mass_transform);
        for v in vertices.iter_mut().filter(|v| v.inv_mass > 0.0) {
            if v.update_penetration(-plane.signed_distance(v.position)) {
                v.set_collision(plane, colliding_shape_index);
            }
        }
    }

    fn get_triangles_start<'a>(
        &'a self,
        _bounds: &AABox,
        position_com: Vec3,
        rotation: Quat,
        scale: Vec3,
    ) -> GetTrianglesContext<'a> {
        let [v1, v2, v3, v4] = self.get_scaled_vertices(Mat44::rotation_translation(rotation, position_com), scale);
        GetTrianglesContext::fixed(&[[v1, v2, v3], [v1, v3, v4]], self.get_material(SubShapeID::default()))
    }

    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.base.save_binary_state(EShapeSubType::Plane, stream)?;
        self.plane.store_float4().save_binary_state(stream)?;
        self.half_extent.save_binary_state(stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.base.restore_binary_state(stream)?;
        let mut plane = self.plane.store_float4();
        plane.restore_binary_state(stream)?;
        self.plane = Vec4::from(plane).into();
        self.half_extent.restore_binary_state(stream)?;
        self.calculate_local_bounds().map_err(invalid)
    }

    fn save_material_state(&self) -> Vec<Option<PhysicsMaterialRef>> {
        vec![self.material.clone()]
    }

    fn restore_material_state(&mut self, materials: &[Option<PhysicsMaterialRef>]) -> Result<()> {
        let [material] = materials else { return Err(invalid("A plane has one material")) };
        self.material = material.clone();
        Ok(())
    }
}
