// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::base::invalid;
use super::decorated_shape::is_finite;
use super::get_triangles_context::{unit_open_cylinder_triangles, unit_sphere_triangles};
use crate::shape::scale_helpers::{is_uniform_scale, is_zero_scale, make_non_zero_scale, make_uniform_scale};
use crate::*;
use rustyjolt_geometry::{AABox, Plane, ray_capsule};
use rustyjolt_math::{JPH_PI, Mat44, Quat, Vec3, Vec4, cubed, sign, square};
use rustyjolt_stream::{BinaryState, StreamIn, rtti};
use std::io::{Result, Write};

/// Creates a capsule: a cylinder along Y with half spheres at its ends.
#[derive(Clone, Default)]
pub struct CapsuleShapeSettings {
    /// The base class of C++.
    pub base: ConvexShapeSettings,
    /// The radius.
    pub radius: f32,
    /// Half of the height without the half spheres. 0 creates a [`SphereShape`].
    pub half_height_of_cylinder: f32,
}

rtti!(CapsuleShapeSettings, "CapsuleShapeSettings": dyn ShapeSettings {
    ..base, "mRadius": radius, "mHalfHeightOfCylinder": half_height_of_cylinder
});

impl CapsuleShapeSettings {
    /// The settings with the default density. `half_height` is without the half spheres.
    pub fn new(half_height: f32, radius: f32, material: Option<PhysicsMaterialRef>) -> Self {
        Self {
            base: ConvexShapeSettings { material, ..Default::default() },
            half_height_of_cylinder: half_height,
            radius,
        }
    }

    /// If the radius is positive and the half height is not negative. C++: `CapsuleShapeSettings::IsValid`.
    pub fn is_valid(&self) -> bool {
        self.radius > 0.0 && self.half_height_of_cylinder >= 0.0
    }

    /// If the capsule has no height, so that [`create`](ShapeSettings::create) makes a [`SphereShape`]. C++:
    /// `CapsuleShapeSettings::IsSphere`.
    pub fn is_sphere(&self) -> bool {
        self.half_height_of_cylinder == 0.0
    }
}

impl ShapeSettings for CapsuleShapeSettings {
    fn create(&self) -> ShapeResult {
        self.base.base.cached(|| {
            // Without a height it is a sphere
            if self.is_valid() && self.is_sphere() {
                let settings = SphereShapeSettings { base: self.base.clone(), radius: self.radius };
                return SphereShape::from_settings(&settings).map(Shape::from);
            }
            CapsuleShape::from_settings(self).map(Shape::from)
        })
    }

    fn base(&self) -> &ShapeSettingsBase {
        &self.base.base
    }

    fn base_mut(&mut self) -> &mut ShapeSettingsBase {
        &mut self.base.base
    }
}

/// A cylinder along Y with half spheres at its ends.
pub struct CapsuleShape {
    /// The base class of C++. Change its values before the shape becomes a [`Shape`].
    pub base: ConvexShape,
    radius: f32,
    half_height_of_cylinder: f32,
}

impl CapsuleShape {
    /// The value before it is restored. Not public and not `Default`, because such a shape collides with nothing.
    pub(super) fn empty() -> Self {
        Self { base: ConvexShape::default(), radius: 0.0, half_height_of_cylinder: 0.0 }
    }

    /// A capsule with the default density. `half_height` is without the half spheres and more than 0. `None` is the default
    /// material.
    pub fn new(
        half_height: f32,
        radius: f32,
        material: Option<PhysicsMaterialRef>,
    ) -> std::result::Result<Self, ShapeError> {
        Self { base: ConvexShape::new(material), radius, half_height_of_cylinder: half_height }.validated()
    }

    /// A capsule with the user data, material and density of the settings. The height must be more than 0.
    pub fn from_settings(settings: &CapsuleShapeSettings) -> std::result::Result<Self, ShapeError> {
        let (radius, half_height_of_cylinder) = (settings.radius, settings.half_height_of_cylinder);
        Self { base: (&settings.base).into(), radius, half_height_of_cylinder }.validated()
    }

    fn validate(&self) -> std::result::Result<(), ShapeError> {
        check(self.half_height_of_cylinder > 0.0, "Invalid height")?;
        check(self.radius > 0.0, "Invalid radius")?;
        validate_size(self)
    }

    fn validated(self) -> std::result::Result<Self, ShapeError> {
        self.validate().map(|()| self)
    }

    /// The radius.
    pub fn get_radius(&self) -> f32 {
        self.radius
    }

    /// Half of the height without the half spheres.
    pub fn get_half_height_of_cylinder(&self) -> f32 {
        self.half_height_of_cylinder
    }

    /// The top of the cylinder and the radius with a scale.
    fn get_scaled(&self, scale: Vec3) -> (Vec3, f32) {
        // No assert: a compound gets the bounds of an invalid scale, before `scale_shape` can fix it
        let scale = scale.abs().get_x();
        (Vec3::new(0.0, scale * self.half_height_of_cylinder, 0.0), scale * self.radius)
    }
}

/// An error with this text when a condition of the settings is not true. A condition with a NaN is not true, unlike in C++.
pub(super) fn check(is_valid: bool, error: &'static str) -> std::result::Result<(), ShapeError> {
    if is_valid { Ok(()) } else { Err(ShapeError(error.into())) }
}

/// Tests the calculated values of a round shape: a large size gives values that are not numbers. C++ has no such test. The
/// volume and the mass can be infinite, for example those of a static shape with the size of a planet.
pub(super) fn validate_size(shape: &impl CustomShape) -> std::result::Result<(), ShapeError> {
    let (bounds, mass) = (shape.get_local_bounds(), shape.get_mass_properties());
    let inertia = mass.inertia.get_diagonal3();
    let has_nan = [shape.get_volume(), mass.mass, inertia[0], inertia[1], inertia[2]].iter().any(|v| v.is_nan());
    let vectors = [shape.get_center_of_mass(), bounds.min, bounds.max, bounds.get_size()];
    check(!has_nan && vectors.into_iter().all(is_finite), "Invalid size or density")
}

/// The part of [`ConvexSupport`] for a capsule as a line with a convex radius.
#[derive(Clone, Copy)]
pub struct CapsuleNoConvex {
    half_height_of_cylinder: Vec3,
    convex_radius: f32,
}

impl CapsuleNoConvex {
    pub(super) fn get_convex_radius(&self) -> f32 {
        self.convex_radius
    }

    #[inline(always)]
    pub(super) fn get_support(&self, direction: Vec3) -> Vec3 {
        if direction.get_y() > 0.0 { self.half_height_of_cylinder } else { -self.half_height_of_cylinder }
    }
}

/// The part of [`ConvexSupport`] for a capsule that includes the convex radius.
#[derive(Clone, Copy)]
pub struct CapsuleWithConvex {
    half_height_of_cylinder: Vec3,
    radius: f32,
}

impl CapsuleWithConvex {
    pub(super) fn get_convex_radius(&self) -> f32 {
        0.0
    }

    #[inline(always)]
    pub(super) fn get_support(&self, direction: Vec3) -> Vec3 {
        let length = direction.length();
        let radius = if length > 0.0 { direction * (self.radius / length) } else { Vec3::zero() };
        if direction.get_y() > 0.0 {
            radius + self.half_height_of_cylinder
        } else {
            radius - self.half_height_of_cylinder
        }
    }
}

impl CustomShape for CapsuleShape {
    fn get_type(&self) -> EShapeType {
        EShapeType::Convex
    }

    fn get_sub_type(&self) -> EShapeSubType {
        EShapeSubType::Capsule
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
        let extent = Vec3::replicate(self.radius) + Vec3::new(0.0, self.half_height_of_cylinder, 0.0);
        AABox::new(-extent, extent)
    }

    fn get_world_space_bounds(&self, center_of_mass_transform: Mat44, scale: Vec3) -> AABox {
        let (height, radius) = self.get_scaled(scale);
        let extent = Vec3::replicate(radius);
        let p1 = center_of_mass_transform * -height;
        let p2 = center_of_mass_transform * height;
        AABox::new(Vec3::min(p1, p2) - extent, Vec3::max(p1, p2) + extent)
    }

    fn get_inner_radius(&self) -> f32 {
        self.radius
    }

    fn get_volume(&self) -> f32 {
        4.0 / 3.0 * JPH_PI * cubed(self.radius) + 2.0 * JPH_PI * self.half_height_of_cylinder * square(self.radius)
    }

    fn get_mass_properties(&self) -> MassProperties {
        let density = self.base.density;

        // Calculate inertia and mass according to:
        // https://www.gamedev.net/resources/_/technical/math-and-physics/capsule-inertia-tensor-r3856
        // Note that there is an error in eq 14, H^2/2 should be H^2/4 in Ixx and Izz, eq 12 does contain the correct value
        let radius_sq = square(self.radius);
        let height = 2.0 * self.half_height_of_cylinder;
        let cylinder_mass = JPH_PI * height * radius_sq * density;
        let hemisphere_mass = (2.0 * JPH_PI / 3.0) * radius_sq * self.radius * density;

        // From cylinder
        let height_sq = square(height);
        let mut inertia_y = radius_sq * cylinder_mass * 0.5;
        let mut inertia_xz = inertia_y * 0.5 + cylinder_mass * height_sq / 12.0;

        // From hemispheres
        let temp = hemisphere_mass * 4.0 * radius_sq / 5.0;
        inertia_y += temp;
        inertia_xz += temp + hemisphere_mass * (0.5 * height_sq + (3.0 / 4.0) * height * self.radius);

        MassProperties {
            mass: cylinder_mass + hemisphere_mass * 2.0,
            inertia: Mat44::scale(Vec3::new(inertia_xz, inertia_y, inertia_xz)),
        }
    }

    fn get_surface_normal(&self, id: SubShapeID, local_surface_position: Vec3) -> Vec3 {
        debug_assert!(id.is_empty(), "Invalid subshape ID");
        let (p, half_height) = (local_surface_position, self.half_height_of_cylinder);
        if p.get_y() > half_height {
            (p - Vec3::new(0.0, half_height, 0.0)).normalized()
        } else if p.get_y() < -half_height {
            (p - Vec3::new(0.0, -half_height, 0.0)).normalized()
        } else {
            Vec3::new(p.get_x(), 0.0, p.get_z()).normalized_or(Vec3::axis_x())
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
        debug_assert!(self.is_valid_scale(scale));

        // Without a horizontal direction we're hitting from top/bottom so there's no supporting face
        if Vec3::new(direction.get_x(), 0.0, direction.get_z()).length() == 0.0 {
            return;
        }

        // Get support point for top and bottom sphere in the opposite of direction (including convex radius)
        let (half_height, radius) = self.get_scaled(scale);
        let direction_length = direction.length();
        let support = (radius / direction_length) * direction;
        let support_top = half_height - support;
        let support_bottom = -half_height - support;

        // Get projection on direction. It is not normalized, so both sides of the test have its length as a factor
        let proj_top = support_top.dot(direction);
        let proj_bottom = support_bottom.dot(direction);

        // If projection is roughly equal then return line, otherwise we return nothing as there's only 1 point
        if (proj_top - proj_bottom).abs() < CAPSULE_PROJECTION_SLOP * direction_length {
            vertices.push(center_of_mass_transform * support_top);
            vertices.push(center_of_mass_transform * support_bottom);
        }
    }

    fn get_support_function<'a>(
        &'a self,
        mode: ESupportMode,
        _buffer: &'a mut SupportBuffer,
        scale: Vec3,
    ) -> Option<ConvexSupport<'a>> {
        let (half_height_of_cylinder, radius) = self.get_scaled(scale);
        Some(match mode {
            ESupportMode::IncludeConvexRadius => {
                ConvexSupport::CapsuleWithConvex(CapsuleWithConvex { half_height_of_cylinder, radius })
            }
            ESupportMode::ExcludeConvexRadius | ESupportMode::Default => {
                ConvexSupport::CapsuleNoConvex(CapsuleNoConvex { half_height_of_cylinder, convex_radius: radius })
            }
        })
    }

    fn cast_ray(&self, ray: &RayCast, id: SubShapeIDCreator, hit: &mut RayCastResult) -> bool {
        let fraction = ray_capsule(ray.origin, ray.direction, self.half_height_of_cylinder, self.radius);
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
        if !filter.should_collide(this, id.get_id()) {
            return;
        }

        // The vertical distance to the centers of the spheres, and the distance in the horizontal plane
        let radius_sq = square(self.radius);
        let delta_y = point.get_y().abs() - self.half_height_of_cylinder;
        let xz_sq = square(point.get_x()) + square(point.get_z());
        let in_sphere = xz_sq + square(delta_y) <= radius_sq;
        let in_cylinder = delta_y <= 0.0 && xz_sq <= radius_sq;
        if in_sphere || in_cylinder {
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
            let (point, normal) = if local_pos.get_y().abs() <= half_height.get_y() {
                // Near cylinder
                let normal = Vec3::new(local_pos.get_x(), 0.0, local_pos.get_z());
                let length = normal.length();
                if !v.update_penetration(radius - length) {
                    continue;
                }
                let normal = if length > 0.0 { normal / length } else { Vec3::axis_x() };
                (radius * normal, normal)
            } else {
                // Near cap
                let center = Vec3::new(0.0, sign(local_pos.get_y()) * half_height.get_y(), 0.0);
                let delta = local_pos - center;
                let distance = delta.length();
                if !v.update_penetration(radius - distance) {
                    continue;
                }
                let normal = delta / distance;
                (center + radius * normal, normal)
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
        debug_assert!(self.is_valid_scale(scale));
        let world = Mat44::rotation_translation(rotation, position_com) * Mat44::scale_uniform(scale.abs().get_x());
        let (r, half_height) = (self.radius, self.half_height_of_cylinder);
        let sphere = |y| {
            let (c1, c2, c3) = (Vec4::new(r, 0.0, 0.0, 0.0), Vec4::new(0.0, r, 0.0, 0.0), Vec4::new(0.0, 0.0, r, 0.0));
            world * Mat44::new(c1, c2, c3, Vec4::new(0.0, y, 0.0, 1.0))
        };
        let (top, bottom) = unit_sphere_triangles().split_at(unit_sphere_triangles().len() / 2);
        let parts = [
            (sphere(half_height), top),
            (world * Mat44::scale(Vec3::new(r, half_height, r)), unit_open_cylinder_triangles()),
            (sphere(-half_height), bottom),
        ];
        GetTrianglesContext::from_parts(false, &parts, self.base.get_material().clone())
    }

    fn is_valid_scale(&self, scale: Vec3) -> bool {
        !is_zero_scale(scale) && is_uniform_scale(scale.abs())
    }

    fn make_scale_valid(&self, scale: Vec3) -> Vec3 {
        let scale = make_non_zero_scale(scale);
        scale.get_sign() * make_uniform_scale(scale.abs())
    }

    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.base.save_binary_state(EShapeSubType::Capsule, stream)?;
        self.radius.save_binary_state(stream)?;
        self.half_height_of_cylinder.save_binary_state(stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.base.restore_binary_state(stream)?;
        self.radius.restore_binary_state(stream)?;
        self.half_height_of_cylinder.restore_binary_state(stream)?;
        self.validate().map_err(invalid)
    }
}
