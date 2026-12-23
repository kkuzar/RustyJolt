// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::base::invalid;
use super::capsule_shape::{check, validate_size};
use crate::shape::scale_helpers::*;
use crate::*;
use rustyjolt_geometry::{AABox, Plane, ray_cylinder};
use rustyjolt_math::*;
use rustyjolt_stream::{BinaryState, StreamIn, rtti};
use std::io::{Result, Write};

/// X and Z of a circle with 8 vertices, for a face of a cylinder.
pub(super) const CIRCLE: [(f32, f32); 8] = {
    const D: f32 = std::f32::consts::FRAC_1_SQRT_2;
    [(0.0, 1.0), (D, D), (1.0, 0.0), (D, -D), (0.0, -1.0), (-D, -D), (-1.0, 0.0), (-D, D)]
};

/// The triangles of a cylinder with radius 1 from -1 to 1.
static UNIT_CYLINDER_TRIANGLES: [Vec3; 96] = {
    let mut vertices = [Vec3::zero(); 96];
    let mut i = 0;
    while i < 8 {
        let ((x1, z1), (x2, z2)) = (CIRCLE[i], CIRCLE[(i + 1) % 8]);
        let (t1, t2) = (Vec3::new(x1, 1.0, z1), Vec3::new(x2, 1.0, z2));
        let (b1, b2) = (Vec3::new(x1, -1.0, z1), Vec3::new(x2, -1.0, z2));
        // Top, bottom, side
        let new = [Vec3::axis_y(), t1, t2, Vec3::new(0.0, -1.0, 0.0), b2, b1, t1, b1, t2, t2, b1, b2];
        let mut v = 0;
        while v < 12 {
            vertices[12 * i + v] = new[v];
            v += 1;
        }
        i += 1;
    }
    vertices
};

/// Creates a cylinder along Y.
#[derive(Clone, Default)]
pub struct CylinderShapeSettings {
    /// The base class of C++.
    pub base: ConvexShapeSettings,
    /// Half of the height.
    pub half_height: f32,
    /// The radius.
    pub radius: f32,
    /// The convex radius. The cylinder does not grow with it.
    pub convex_radius: f32,
}

rtti!(CylinderShapeSettings, "CylinderShapeSettings": dyn ShapeSettings {
    ..base, "mHalfHeight": half_height, "mRadius": radius, "mConvexRadius": convex_radius
});

impl CylinderShapeSettings {
    /// The settings with the default density. The convex radius is [`DEFAULT_CONVEX_RADIUS`] by default in C++.
    pub fn new(half_height: f32, radius: f32, convex_radius: f32, material: Option<PhysicsMaterialRef>) -> Self {
        Self { base: ConvexShapeSettings { material, ..Default::default() }, half_height, radius, convex_radius }
    }
}

impl ShapeSettings for CylinderShapeSettings {
    fn create(&self) -> ShapeResult {
        self.base.base.cached(|| CylinderShape::from_settings(self).map(Shape::from))
    }

    fn base(&self) -> &ShapeSettingsBase {
        &self.base.base
    }

    fn base_mut(&mut self) -> &mut ShapeSettingsBase {
        &mut self.base.base
    }
}

/// A cylinder along Y.
pub struct CylinderShape {
    /// The base class of C++. Change its values before the shape becomes a [`Shape`].
    pub base: ConvexShape,
    half_height: f32,
    radius: f32,
    convex_radius: f32,
}

impl CylinderShape {
    /// The value before it is restored. Not public and not `Default`, because such a shape collides with nothing.
    pub(super) fn empty() -> Self {
        Self { base: ConvexShape::default(), half_height: 0.0, radius: 0.0, convex_radius: 0.0 }
    }

    /// A cylinder with the default density. The size can be 0. The convex radius, in C++ [`DEFAULT_CONVEX_RADIUS`] by
    /// default, gets smaller when the cylinder is too small for it. `None` is the default material.
    pub fn new(
        half_height: f32,
        radius: f32,
        convex_radius: f32,
        material: Option<PhysicsMaterialRef>,
    ) -> std::result::Result<Self, ShapeError> {
        Self { base: ConvexShape::new(material), half_height, radius, convex_radius }.validated()
    }

    /// A cylinder with the user data, material and density of the settings.
    pub fn from_settings(settings: &CylinderShapeSettings) -> std::result::Result<Self, ShapeError> {
        let CylinderShapeSettings { ref base, half_height, radius, convex_radius } = *settings;
        Self { base: base.into(), half_height, radius, convex_radius }.validated()
    }

    /// Tests the values and limits the convex radius.
    fn validate(&mut self) -> std::result::Result<(), ShapeError> {
        check(self.half_height >= 0.0, "Invalid height")?;
        check(self.radius >= 0.0, "Invalid radius")?;
        check(self.convex_radius >= 0.0, "Invalid convex radius")?;
        self.convex_radius = std_min(self.convex_radius, self.get_inner_radius());
        validate_size(self)
    }

    fn validated(mut self) -> std::result::Result<Self, ShapeError> {
        self.validate().map(|()| self)
    }

    /// Half of the height.
    pub fn get_half_height(&self) -> f32 {
        self.half_height
    }

    /// The radius.
    pub fn get_radius(&self) -> f32 {
        self.radius
    }

    /// The convex radius.
    pub fn get_convex_radius(&self) -> f32 {
        self.convex_radius
    }

    /// Half of the height and the radius with a scale.
    fn get_scaled(&self, scale: Vec3) -> (f32, f32) {
        debug_assert!(self.is_valid_scale(scale));
        let scale = scale.abs();
        (scale.get_y() * self.half_height, scale.get_x() * self.radius)
    }
}

/// Rotates around Y, so that X points to the horizontal part of a direction that is more than 5 degrees from vertical.
/// `xz_sq` and `y_sq` are the squares of the horizontal and the vertical part. A face of a cylinder then has a vertex at the
/// largest penetration.
pub(super) fn align_x(transform: Mat44, direction: Vec3, xz_sq: f32, y_sq: f32) -> Mat44 {
    if xz_sq > 0.00765427 * y_sq {
        let x = Vec4::new(direction.get_x(), 0.0, direction.get_z(), 0.0) / xz_sq.sqrt();
        let z = x.swizzle::<SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W>() * Vec4::new(-1.0, 0.0, 1.0, 0.0);
        transform * Mat44::new(x, Vec4::new(0.0, 1.0, 0.0, 0.0), z, Vec4::new(0.0, 0.0, 0.0, 1.0))
    } else {
        transform
    }
}

/// The part of [`ConvexSupport`] for a cylinder.
#[derive(Clone, Copy)]
pub struct CylinderSupport {
    half_height: f32,
    radius: f32,
    convex_radius: f32,
}

impl CylinderSupport {
    pub(super) fn get_convex_radius(&self) -> f32 {
        self.convex_radius
    }

    #[inline(always)]
    pub(super) fn get_support(&self, direction: Vec3) -> Vec3 {
        // Support mapping, taken from:
        // A Fast and Robust GJK Implementation for Collision Detection of Convex Objects - Gino van den Bergen
        // page 8
        let (x, y, z) = (direction.get_x(), direction.get_y(), direction.get_z());
        let o = (square(x) + square(z)).sqrt();
        if o > 0.0 {
            Vec3::new((self.radius * x) / o, sign(y) * self.half_height, (self.radius * z) / o)
        } else {
            Vec3::new(0.0, sign(y) * self.half_height, 0.0)
        }
    }
}

impl CustomShape for CylinderShape {
    fn get_type(&self) -> EShapeType {
        EShapeType::Convex
    }

    fn get_sub_type(&self) -> EShapeSubType {
        EShapeSubType::Cylinder
    }

    fn base(&self) -> &ShapeBase {
        &self.base.base
    }

    fn base_mut(&mut self) -> &mut ShapeBase {
        &mut self.base.base
    }

    fn get_sub_shape_id_bits_recursive(&self) -> u32 {
        0
    }

    fn get_stats(&self) -> Stats {
        Stats { size_bytes: size_of::<Self>(), num_triangles: 0 }
    }

    fn get_material(&self, id: SubShapeID) -> PhysicsMaterialRef {
        debug_assert!(id.is_empty(), "Invalid subshape ID");
        self.base.get_material().clone()
    }

    fn get_submerged_volume(&self, center_of_mass_transform: Mat44, scale: Vec3, surface: &Plane) -> SubmergedVolume {
        ConvexShape::get_submerged_volume(&self.get_local_bounds(), center_of_mass_transform, scale, surface)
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
        ConvexShape::cast_ray_all(this, ray, settings, id, collector, filter);
    }

    fn save_material_state(&self) -> Vec<Option<PhysicsMaterialRef>> {
        self.base.save_material_state()
    }

    fn restore_material_state(&mut self, materials: &[Option<PhysicsMaterialRef>]) -> Result<()> {
        self.base.restore_material_state(materials)
    }

    fn get_local_bounds(&self) -> AABox {
        let extent = Vec3::new(self.radius, self.half_height, self.radius);
        AABox::new(-extent, extent)
    }

    fn get_inner_radius(&self) -> f32 {
        std_min(self.half_height, self.radius)
    }

    fn get_volume(&self) -> f32 {
        2.0 * JPH_PI * self.half_height * square(self.radius)
    }

    fn get_mass_properties(&self) -> MassProperties {
        // Mass is surface of circle * height
        let radius_sq = square(self.radius);
        let height = 2.0 * self.half_height;
        let mass = JPH_PI * radius_sq * height * self.base.density;

        // Inertia according to https://en.wikipedia.org/wiki/List_of_moments_of_inertia:
        let inertia_y = radius_sq * mass * 0.5;
        let inertia_xz = inertia_y * 0.5 + mass * height * height / 12.0;
        MassProperties { mass, inertia: Mat44::scale(Vec3::new(inertia_xz, inertia_y, inertia_xz)) }
    }

    fn get_surface_normal(&self, id: SubShapeID, local_surface_position: Vec3) -> Vec3 {
        debug_assert!(id.is_empty(), "Invalid subshape ID");
        let p = local_surface_position;

        // Calculate distance to infinite cylinder surface
        let xz = Vec3::new(p.get_x(), 0.0, p.get_z());
        let xz_length = xz.length();
        let distance_to_curved_surface = (xz_length - self.radius).abs();

        // Calculate distance to top or bottom plane
        let distance_to_top_or_bottom = (p.get_y().abs() - self.half_height).abs();

        // Return normal according to closest surface
        if distance_to_curved_surface < distance_to_top_or_bottom {
            xz / xz_length
        } else if p.get_y() > 0.0 {
            Vec3::axis_y()
        } else {
            -Vec3::axis_y()
        }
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
        let (half_height, radius) = self.get_scaled(scale);
        let (x, y, z) = (direction.get_x(), direction.get_y(), direction.get_z());
        let xz_sq = square(x) + square(z);
        let y_sq = square(y);

        // Check which component is bigger
        if xz_sq > y_sq {
            // Hitting side
            let f = -radius / xz_sq.sqrt();
            let (vx, vz) = (x * f, z * f);
            vertices.push(center_of_mass_transform * Vec3::new(vx, half_height, vz));
            vertices.push(center_of_mass_transform * Vec3::new(vx, -half_height, vz));
        } else {
            // Hitting top or bottom: adjust for scale and height
            let multiplier =
                if y < 0.0 { Vec3::new(radius, half_height, radius) } else { Vec3::new(-radius, -half_height, radius) };
            let transform = align_x(center_of_mass_transform, direction, xz_sq, y_sq).pre_scaled(multiplier);
            for (x, z) in CIRCLE {
                vertices.push(transform * Vec3::new(x, 1.0, z));
            }
        }
    }

    fn get_support_function<'a>(
        &'a self,
        mode: ESupportMode,
        _buffer: &'a mut SupportBuffer,
        scale: Vec3,
    ) -> Option<ConvexSupport<'a>> {
        let (mut half_height, mut radius) = self.get_scaled(scale);
        let mut convex_radius = 0.0;
        if mode == ESupportMode::ExcludeConvexRadius {
            convex_radius = scale_convex_radius(self.convex_radius, scale);
            half_height -= convex_radius;
            radius -= convex_radius;
        }
        Some(ConvexSupport::Cylinder(CylinderSupport { half_height, radius, convex_radius }))
    }

    fn cast_ray(&self, ray: &RayCast, id: SubShapeIDCreator, hit: &mut RayCastResult) -> bool {
        let fraction = ray_cylinder(ray.origin, ray.direction, self.half_height, self.radius);
        if fraction < hit.fraction {
            hit.fraction = fraction;
            hit.sub_shape_id2 = id.get_id();
            return true;
        }
        false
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
            && point.get_y().abs() <= self.half_height // Within the height
            && square(point.get_x()) + square(point.get_z()) <= square(self.radius)
        // Within the radius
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
        debug_assert!(self.is_valid_scale(scale));
        let inverse_transform = center_of_mass_transform.inversed_rotation_translation();
        let (half_height, radius) = self.get_scaled(scale);
        for v in vertices.iter_mut().filter(|v| v.inv_mass > 0.0) {
            let local_pos = inverse_transform * v.position;

            // Calculate penetration into side surface
            let side_normal = Vec3::new(local_pos.get_x(), 0.0, local_pos.get_z());
            let side_normal_length = side_normal.length();
            let side_penetration = radius - side_normal_length;

            // Calculate penetration into top or bottom plane
            let top_penetration = half_height - local_pos.get_y().abs();

            let (point, normal) = if side_penetration < 0.0 && top_penetration < 0.0 {
                // We're outside the cylinder height and radius
                let point = side_normal * (radius / side_normal_length)
                    + Vec3::new(0.0, half_height * sign(local_pos.get_y()), 0.0);
                (point, (local_pos - point).normalized_or(Vec3::axis_y()))
            } else if side_penetration < top_penetration {
                // Side surface is closest
                let normal = if side_normal_length > 0.0 { side_normal / side_normal_length } else { Vec3::axis_x() };
                (radius * normal, normal)
            } else {
                // Top or bottom plane is closest
                let normal = Vec3::new(0.0, sign(local_pos.get_y()), 0.0);
                (half_height * normal, normal)
            };

            let plane = Plane::from_point_and_normal(point, normal);
            if v.update_penetration(-plane.signed_distance(local_pos)) {
                v.set_collision(plane.get_transformed(center_of_mass_transform), colliding_shape_index);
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
        GetTrianglesContext::new(
            Mat44::rotation_translation(rotation, position_com)
                * Mat44::scale(scale)
                * Mat44::scale(Vec3::new(self.radius, self.half_height, self.radius)),
            is_inside_out(scale),
            &UNIT_CYLINDER_TRIANGLES,
            None,
            self.base.get_material().clone(),
        )
    }

    fn is_valid_scale(&self, scale: Vec3) -> bool {
        !is_zero_scale(scale) && is_uniform_scale_xz(scale.abs())
    }

    fn make_scale_valid(&self, scale: Vec3) -> Vec3 {
        let scale = make_non_zero_scale(scale);
        scale.get_sign() * make_uniform_scale_xz(scale.abs())
    }

    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.base.save_binary_state(EShapeSubType::Cylinder, stream)?;
        self.half_height.save_binary_state(stream)?;
        self.radius.save_binary_state(stream)?;
        self.convex_radius.save_binary_state(stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.base.restore_binary_state(stream)?;
        self.half_height.restore_binary_state(stream)?;
        self.radius.restore_binary_state(stream)?;
        self.convex_radius.restore_binary_state(stream)?;
        self.validate().map_err(invalid)
    }
}
