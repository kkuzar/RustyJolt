// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::lanes::{Columns, Lanes};
use crate::shape::scale_helpers::{is_inside_out, scale_convex_radius};
use crate::*;
use rustyjolt_geometry::{AABox, Plane, RayInvDirection, ray_aabox, ray_aabox_min_max};
use rustyjolt_math::{Mat44, Quat, Vec3, std_max, std_min};
use rustyjolt_stream::{BinaryState, StreamIn, rtti};
use std::io::{Error, ErrorKind, Result, Write};

/// The triangles of a box from -1 to 1.
static UNIT_BOX_TRIANGLES: [Vec3; 36] = {
    // Bit 0, 1 and 2 are set where X, Y and Z are 1
    let corners =
        [2, 6, 7, 2, 7, 3, 0, 1, 5, 0, 5, 4, 2, 0, 4, 2, 4, 6, 7, 5, 1, 7, 1, 3, 6, 4, 5, 6, 5, 7, 2, 3, 1, 2, 1, 0];
    let mut vertices = [Vec3::zero(); 36];
    let mut i = 0;
    while i < vertices.len() {
        let c = corners[i];
        vertices[i] = Vec3::new((c & 1) as f32 * 2.0 - 1.0, (c & 2) as f32 - 1.0, (c & 4) as f32 * 0.5 - 1.0);
        i += 1;
    }
    vertices
};

/// A box around the origin.
pub struct BoxShape {
    /// The base class of C++. Change its values before the shape becomes a [`Shape`].
    pub base: ConvexShape,
    half_extent: Vec3,
    convex_radius: f32,
}

/// Creates a box around the origin.
#[derive(Clone, Default)]
pub struct BoxShapeSettings {
    /// The base class of C++.
    pub base: ConvexShapeSettings,
    /// Half of the size, with the convex radius.
    pub half_extent: Vec3,
    /// The convex radius. The box does not grow with it.
    pub convex_radius: f32,
}

rtti!(BoxShapeSettings, "BoxShapeSettings": dyn ShapeSettings { ..base, "mHalfExtent": half_extent, "mConvexRadius": convex_radius });

impl BoxShapeSettings {
    /// The settings with the default density.
    pub fn new(half_extent: Vec3, convex_radius: f32, material: Option<PhysicsMaterialRef>) -> Self {
        Self { base: ConvexShapeSettings { material, ..Default::default() }, half_extent, convex_radius }
    }
}

impl ShapeSettings for BoxShapeSettings {
    fn create(&self) -> ShapeResult {
        self.base.base.cached(|| BoxShape::from_settings(self).map(Shape::from))
    }

    fn base(&self) -> &ShapeSettingsBase {
        &self.base.base
    }

    fn base_mut(&mut self) -> &mut ShapeSettingsBase {
        &mut self.base.base
    }
}

impl BoxShape {
    /// The value before it is restored. Not public and not `Default`, because such a shape collides with nothing.
    pub(super) fn empty() -> Self {
        Self { base: ConvexShape::default(), half_extent: Vec3::zero(), convex_radius: 0.0 }
    }

    /// A box with the default density. The size can be 0. The convex radius, in C++ [`DEFAULT_CONVEX_RADIUS`] by default,
    /// gets smaller when the box is too small for it. `None` is the default material.
    pub fn new(
        half_extent: Vec3,
        convex_radius: f32,
        material: Option<PhysicsMaterialRef>,
    ) -> std::result::Result<Self, ShapeError> {
        Self { base: ConvexShape::new(material), half_extent, convex_radius }.validated()
    }

    /// A box with the user data, material and density of the settings.
    pub fn from_settings(settings: &BoxShapeSettings) -> std::result::Result<Self, ShapeError> {
        let (half_extent, convex_radius) = (settings.half_extent, settings.convex_radius);
        Self { base: (&settings.base).into(), half_extent, convex_radius }.validated()
    }

    fn get_scaled_box(&self, scale: Vec3) -> AABox {
        let half_extent = scale.abs() * self.half_extent;
        AABox::new(-half_extent, half_extent)
    }

    /// Tests the values and limits the convex radius.
    fn validate(&mut self) -> std::result::Result<(), ShapeError> {
        // Also an error for NaN, unlike C++
        if !Vec3::greater_or_equal(self.half_extent, Vec3::zero()).test_all_xyz_true() {
            return Err(ShapeError("Invalid half extent".into()));
        }
        if self.convex_radius < 0.0 || self.convex_radius.is_nan() {
            return Err(ShapeError("Invalid convex radius".into()));
        }
        self.convex_radius = std_min(self.convex_radius, self.half_extent.reduce_min());
        Ok(())
    }

    fn validated(mut self) -> std::result::Result<Self, ShapeError> {
        self.validate().map(|()| self)
    }

    /// Half of the size, with the convex radius.
    pub fn get_half_extent(&self) -> Vec3 {
        self.half_extent
    }

    /// The convex radius.
    pub fn get_convex_radius(&self) -> f32 {
        self.convex_radius
    }
}

impl CustomShape for BoxShape {
    fn get_type(&self) -> EShapeType {
        EShapeType::Convex
    }

    fn get_sub_type(&self) -> EShapeSubType {
        EShapeSubType::Box
    }

    fn base(&self) -> &ShapeBase {
        &self.base.base
    }

    fn base_mut(&mut self) -> &mut ShapeBase {
        &mut self.base.base
    }

    fn get_local_bounds(&self) -> AABox {
        AABox::new(-self.half_extent, self.half_extent)
    }

    fn get_sub_shape_id_bits_recursive(&self) -> u32 {
        0
    }

    fn get_inner_radius(&self) -> f32 {
        self.half_extent.reduce_min()
    }

    fn get_volume(&self) -> f32 {
        self.get_local_bounds().get_volume()
    }

    fn get_mass_properties(&self) -> MassProperties {
        let mut p = MassProperties::default();
        p.set_mass_and_inertia_of_solid_box(2.0 * self.half_extent, self.base.density);
        p
    }

    fn get_stats(&self) -> Stats {
        Stats { size_bytes: size_of::<Self>(), num_triangles: 12 }
    }

    fn get_material(&self, id: SubShapeID) -> PhysicsMaterialRef {
        debug_assert!(id.is_empty(), "Invalid subshape ID");
        self.base.get_material().clone()
    }

    fn get_surface_normal(&self, id: SubShapeID, local_surface_position: Vec3) -> Vec3 {
        debug_assert!(id.is_empty(), "Invalid subshape ID");

        // Get component that is closest to the surface of the box
        let index = (local_surface_position.abs() - self.half_extent).abs().get_lowest_component_index();
        let mut normal = Vec3::zero();
        normal.set_component(index, if local_surface_position[index] > 0.0 { 1.0 } else { -1.0 });
        normal
    }

    fn get_supporting_face(
        &self,
        id: SubShapeID,
        direction: Vec3,
        scale: Vec3,
        center_of_mass_transform: Mat44,
        vertices: &mut Face,
    ) {
        debug_assert!(id.is_empty(), "Invalid subshape ID");
        for v in self.get_scaled_box(scale).get_supporting_face(direction) {
            vertices.push(center_of_mass_transform * v);
        }
    }

    fn get_submerged_volume(&self, center_of_mass_transform: Mat44, scale: Vec3, surface: &Plane) -> SubmergedVolume {
        ConvexShape::get_submerged_volume(&self.get_local_bounds(), center_of_mass_transform, scale, surface)
    }

    fn get_support_function<'a>(
        &'a self,
        mode: ESupportMode,
        _buffer: &'a mut SupportBuffer,
        scale: Vec3,
    ) -> Option<ConvexSupport<'a>> {
        let mut bounds = self.get_scaled_box(scale);
        let mut convex_radius = 0.0;
        if mode == ESupportMode::ExcludeConvexRadius {
            // Reduce the box by our convex radius
            convex_radius = scale_convex_radius(self.convex_radius, scale);
            let half_extent = bounds.max - Vec3::replicate(convex_radius);
            bounds = AABox::new(-half_extent, half_extent);
        }
        debug_assert!(bounds.is_valid());
        Some(ConvexSupport::Box { bounds, convex_radius })
    }

    fn cast_ray(&self, ray: &RayCast, id: SubShapeIDCreator, hit: &mut RayCastResult) -> bool {
        let inv_direction = RayInvDirection::new(ray.direction);
        let fraction = std_max(ray_aabox(ray.origin, &inv_direction, &self.get_local_bounds()), 0.0);
        if fraction < hit.fraction {
            hit.fraction = fraction;
            hit.sub_shape_id2 = id.get_id();
            return true;
        }
        false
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

        let inv_direction = RayInvDirection::new(ray.direction);
        let (min_fraction, max_fraction) = ray_aabox_min_max(ray.origin, &inv_direction, &self.get_local_bounds());
        if min_fraction <= max_fraction // Ray should intersect
            && max_fraction >= 0.0 // End of ray should be inside box
            && min_fraction < collector.get_early_out_fraction()
        // Start of ray should be before early out fraction
        {
            // Better hit than the current hit
            let body_id = TransformedShape::get_body_id(collector.get_context());
            let mut hit = RayCastResult { body_id, sub_shape_id2: id.get_id(), ..Default::default() };

            // Check front side hit
            if settings.treat_convex_as_solid || min_fraction > 0.0 {
                hit.fraction = std_max(0.0, min_fraction);
                collector.add_hit(&hit);
            }

            // Check back side hit
            if settings.back_face_mode_convex == EBackFaceMode::CollideWithBackFaces
                && max_fraction < collector.get_early_out_fraction()
            {
                hit.fraction = max_fraction;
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
        if filter.should_collide(this, id.get_id())
            && Vec3::less_or_equal(point.abs(), self.half_extent).test_all_xyz_true()
        {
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
        let inverse_transform = center_of_mass_transform.inversed_rotation_translation();
        let (rotation, translation) = (Columns::from(inverse_transform), inverse_transform.get_translation().into());
        let half_extent = scale.abs() * self.half_extent;
        let (min, max) = (Lanes::from(-half_extent), Lanes::from(half_extent));
        for v in vertices.iter_mut().filter(|v| v.inv_mass > 0.0) {
            let local_lanes = rotation.multiply_3x3(v.position.into()) + translation;
            let clamped_lanes = Lanes::select_less(local_lanes, max, local_lanes, max);
            let clamped_lanes = Lanes::select_less(min, clamped_lanes, clamped_lanes, min);
            let (local_pos, clamped_point) = (Vec3::from(local_lanes), Vec3::from(clamped_lanes));
            let (point, normal) = if clamped_point == local_pos {
                // The point is inside: find the closest side
                let delta = half_extent - local_pos.abs();
                let index = delta.get_lowest_component_index();
                if !v.update_penetration(delta[index]) {
                    continue;
                }
                let normal = local_pos.get_sign() * [Vec3::axis_x(), Vec3::axis_y(), Vec3::axis_z()][index];
                (normal * half_extent, normal)
            } else {
                // The penetration is negative, since we're not penetrating
                let normal = local_lanes - clamped_lanes;
                let length = normal.length_sq().sqrt();
                if !v.update_penetration(-length) {
                    continue;
                }
                (clamped_point, (normal / Lanes::splat(length)).into())
            };
            let plane = Plane::from_point_and_normal(point, normal).get_transformed(center_of_mass_transform);
            v.set_collision(plane, colliding_shape_index);
        }
    }

    fn get_triangles_start<'a>(
        &'a self,
        _bounds: &AABox,
        position_com: Vec3,
        rotation: Quat,
        scale: Vec3,
    ) -> GetTrianglesContext<'a> {
        GetTrianglesContext::new(
            Mat44::rotation_translation(rotation, position_com) * Mat44::scale(scale) * Mat44::scale(self.half_extent),
            is_inside_out(scale),
            &UNIT_BOX_TRIANGLES,
            None,
            self.base.get_material().clone(),
        )
    }

    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.base.save_binary_state(EShapeSubType::Box, stream)?;
        self.half_extent.save_binary_state(stream)?;
        self.convex_radius.save_binary_state(stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.base.restore_binary_state(stream)?;
        self.half_extent.restore_binary_state(stream)?;
        self.convex_radius.restore_binary_state(stream)?;
        self.validate().map_err(|e| Error::new(ErrorKind::InvalidData, e))
    }

    fn save_material_state(&self) -> Vec<Option<PhysicsMaterialRef>> {
        self.base.save_material_state()
    }

    fn restore_material_state(&mut self, materials: &[Option<PhysicsMaterialRef>]) -> Result<()> {
        self.base.restore_material_state(materials)
    }
}
