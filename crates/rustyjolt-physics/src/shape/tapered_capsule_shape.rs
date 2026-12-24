// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::base::invalid;
use super::capsule_shape::{check, validate_size};
use crate::shape::scale_helpers::{is_uniform_scale, is_zero_scale, make_non_zero_scale, make_uniform_scale};
use crate::*;
use rustyjolt_geometry::{AABox, Plane};
use rustyjolt_math::{JPH_PI, Mat44, Quat, Vec3, sign, square, std_max, std_min};
use rustyjolt_stream::{BinaryState, StreamIn, rtti};
use std::hint::select_unpredictable;
use std::io::{Result, Write};

/// Creates a capsule with two radii.
#[derive(Clone, Default)]
pub struct TaperedCapsuleShapeSettings {
    /// The base class of C++.
    pub base: ConvexShapeSettings,
    /// Half of the distance between the centers of the spheres.
    pub half_height_of_tapered_cylinder: f32,
    /// The radius of the sphere at the top.
    pub top_radius: f32,
    /// The radius of the sphere at the bottom.
    pub bottom_radius: f32,
}

rtti!(TaperedCapsuleShapeSettings, "TaperedCapsuleShapeSettings": dyn ShapeSettings {
    ..base, "mHalfHeightOfTaperedCylinder": half_height_of_tapered_cylinder, "mTopRadius": top_radius, "mBottomRadius": bottom_radius
});

impl TaperedCapsuleShapeSettings {
    /// The settings with the default density.
    pub fn new(half_height: f32, top_radius: f32, bottom_radius: f32, material: Option<PhysicsMaterialRef>) -> Self {
        Self {
            base: ConvexShapeSettings { material, ..Default::default() },
            half_height_of_tapered_cylinder: half_height,
            top_radius,
            bottom_radius,
        }
    }

    /// If both radii are positive and the half height is not negative. C++: `TaperedCapsuleShapeSettings::IsValid`.
    pub fn is_valid(&self) -> bool {
        self.top_radius > 0.0 && self.bottom_radius > 0.0 && self.half_height_of_tapered_cylinder >= 0.0
    }

    /// If one sphere is in the other, so that [`create`](ShapeSettings::create) makes a sphere. C++:
    /// `TaperedCapsuleShapeSettings::IsSphere`.
    pub fn is_sphere(&self) -> bool {
        (self.top_radius - self.bottom_radius).abs() >= 2.0 * self.half_height_of_tapered_cylinder
    }
}

impl ShapeSettings for TaperedCapsuleShapeSettings {
    fn create(&self) -> ShapeResult {
        self.base.base.cached(|| {
            let (top_radius, bottom_radius) = (self.top_radius, self.bottom_radius);
            let half_height = self.half_height_of_tapered_cylinder;
            if self.is_valid() && self.is_sphere() {
                let (radius, center) =
                    if top_radius > bottom_radius { (top_radius, half_height) } else { (bottom_radius, -half_height) };
                let settings = SphereShapeSettings { base: self.base.clone(), radius };
                let sphere = Shape::from(SphereShape::from_settings(&settings)?);
                if center.abs() <= 1.0e-6 {
                    return Ok(sphere);
                }
                let position = Vec3::new(0.0, center, 0.0);
                let shape = Shape::from(RotatedTranslatedShape::new(position, Quat::identity(), sphere)?);
                shape.set_user_data(self.base.base.user_data);
                return Ok(shape);
            }
            if top_radius == bottom_radius {
                let base = self.base.clone();
                let settings = CapsuleShapeSettings { base, radius: top_radius, half_height_of_cylinder: half_height };
                return CapsuleShape::from_settings(&settings).map(Shape::from);
            }
            TaperedCapsuleShape::from_settings(self).map(Shape::from)
        })
    }

    fn base(&self) -> &ShapeSettingsBase {
        &self.base.base
    }

    fn base_mut(&mut self) -> &mut ShapeSettingsBase {
        &mut self.base.base
    }
}

/// A capsule with two radii.
pub struct TaperedCapsuleShape {
    /// The base class of C++. Change its values before the shape becomes a [`Shape`].
    pub base: ConvexShape,
    center_of_mass: Vec3,
    top_radius: f32,
    bottom_radius: f32,
    /// The Y of the center of the sphere at the top, relative to the center of mass.
    top_center: f32,
    bottom_center: f32,
    convex_radius: f32,
    /// The sine and the tangent of the angle between the side and the Y axis, see `TaperedCapsuleShape.gliffy`.
    sin_alpha: f32,
    tan_alpha: f32,
    /// What was drawn: not part of a clone or of the saved data.
    #[cfg(feature = "debug-renderer")]
    pub(super) draw_cache: super::draw::DrawCache<(), rustyjolt_debug::GeometryRef>,
}

impl TaperedCapsuleShape {
    /// The value before it is restored. Not public and not `Default`, because such a shape collides with nothing.
    pub(super) fn empty() -> Self {
        Self {
            base: ConvexShape::default(),
            center_of_mass: Vec3::zero(),
            top_radius: 0.0,
            bottom_radius: 0.0,
            top_center: 0.0,
            bottom_center: 0.0,
            convex_radius: 0.0,
            sin_alpha: 0.0,
            tan_alpha: 0.0,
            #[cfg(feature = "debug-renderer")]
            draw_cache: Default::default(),
        }
    }

    /// A tapered capsule with the user data, material and density of the settings. No sphere can be in the other one.
    pub fn from_settings(settings: &TaperedCapsuleShapeSettings) -> std::result::Result<Self, ShapeError> {
        let half_height = settings.half_height_of_tapered_cylinder;
        let (top_radius, bottom_radius) = (settings.top_radius, settings.bottom_radius);
        validate_radii(top_radius, bottom_radius)?;
        check(half_height > 0.0, "Invalid height")?;
        check(!settings.is_sphere(), "One sphere embedded in other sphere, please use sphere shape instead")?;

        // Approximation: The center of mass is exactly half way between the top and bottom cap of the tapered capsule
        let top_center = half_height + 0.5 * (bottom_radius - top_radius);
        let bottom_center = -half_height + 0.5 * (bottom_radius - top_radius);

        // Calculate the sin and tan of the angle that the cone surface makes with the Y axis
        let sin_alpha = (bottom_radius - top_radius) / (top_center - bottom_center);
        let shape = Self {
            base: (&settings.base).into(),
            center_of_mass: Vec3::new(0.0, half_height - top_center, 0.0),
            top_radius,
            bottom_radius,
            top_center,
            bottom_center,
            convex_radius: std_min(top_radius, bottom_radius),
            sin_alpha,
            tan_alpha: sin_alpha / (1.0 - square(sin_alpha)).sqrt(),
            #[cfg(feature = "debug-renderer")]
            draw_cache: Default::default(),
        };
        shape.validate()?;
        Ok(shape)
    }

    /// Tests the calculated or restored values.
    fn validate(&self) -> std::result::Result<(), ShapeError> {
        validate_radii(self.top_radius, self.bottom_radius)?;
        check(self.top_center > self.bottom_center, "Invalid height")?;
        check(self.convex_radius == self.get_inner_radius(), "Invalid convex radius")?;
        // C++ asserts that the sine is less than 1. But when one sphere is almost in the other, it can be 1 or a little more
        // by round off. This is not an error of the user, and then only the tangent is infinite or NaN.
        let is_steep = self.sin_alpha.abs() >= 1.0;
        check(self.sin_alpha.is_finite() && (is_steep || self.tan_alpha.is_finite()), "Invalid size or density")?;
        validate_size(self)
    }

    /// The radius of the sphere at the top.
    pub fn get_top_radius(&self) -> f32 {
        self.top_radius
    }

    /// The radius of the sphere at the bottom.
    pub fn get_bottom_radius(&self) -> f32 {
        self.bottom_radius
    }

    /// Half of the distance between the centers of the spheres.
    pub fn get_half_height(&self) -> f32 {
        0.5 * (self.top_center - self.bottom_center)
    }

    /// The centers and the radii of the top and the bottom with a scale, without the convex radius. The sign of Y is
    /// important as it flips the tapered capsule.
    fn get_scaled(&self, scale: Vec3) -> TaperedCapsuleSupport {
        // No assert: a compound gets the bounds of an invalid scale, before `scale_shape` can fix it
        let (scale_xz, scale_y) = (scale.abs().get_x(), scale.get_y());
        TaperedCapsuleSupport {
            top_center: Vec3::new(0.0, scale_y * self.top_center, 0.0),
            bottom_center: Vec3::new(0.0, scale_y * self.bottom_center, 0.0),
            top_radius: scale_xz * self.top_radius,
            bottom_radius: scale_xz * self.bottom_radius,
            convex_radius: 0.0,
        }
    }
}

fn validate_radii(top_radius: f32, bottom_radius: f32) -> std::result::Result<(), ShapeError> {
    check(top_radius > 0.0, "Invalid top radius")?;
    check(bottom_radius > 0.0, "Invalid bottom radius")
}

/// The part of [`ConvexSupport`] for a tapered capsule.
#[derive(Clone, Copy)]
pub struct TaperedCapsuleSupport {
    top_center: Vec3,
    bottom_center: Vec3,
    top_radius: f32,
    bottom_radius: f32,
    convex_radius: f32,
}

impl TaperedCapsuleSupport {
    pub(super) fn get_convex_radius(&self) -> f32 {
        self.convex_radius
    }

    #[inline(always)]
    pub(super) fn get_support(&self, direction: Vec3) -> Vec3 {
        // Check zero vector
        let length = direction.length();
        if length == 0.0 {
            return self.top_center + Vec3::new(0.0, self.top_radius, 0.0);
        }

        // Check if the support of the top sphere or bottom sphere is bigger
        let support_top = self.top_center + (self.top_radius / length) * direction;
        let support_bottom = self.bottom_center + (self.bottom_radius / length) * direction;
        select_unpredictable(support_top.dot(direction) > support_bottom.dot(direction), support_top, support_bottom)
    }
}

impl CustomShape for TaperedCapsuleShape {
    fn get_type(&self) -> EShapeType {
        EShapeType::Convex
    }

    fn get_sub_type(&self) -> EShapeSubType {
        EShapeSubType::TaperedCapsule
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

    fn get_center_of_mass(&self) -> Vec3 {
        self.center_of_mass
    }

    fn get_local_bounds(&self) -> AABox {
        let radius = std_max(self.top_radius, self.bottom_radius);
        AABox::new(
            Vec3::new(-radius, self.bottom_center - self.bottom_radius, -radius),
            Vec3::new(radius, self.top_center + self.top_radius, radius),
        )
    }

    fn get_world_space_bounds(&self, center_of_mass_transform: Mat44, scale: Vec3) -> AABox {
        let s = self.get_scaled(scale);
        let bottom_extent = Vec3::replicate(s.bottom_radius);
        let bottom_center = center_of_mass_transform * s.bottom_center;
        let top_extent = Vec3::replicate(s.top_radius);
        let top_center = center_of_mass_transform * s.top_center;
        AABox::new(
            Vec3::min(top_center - top_extent, bottom_center - bottom_extent),
            Vec3::max(top_center + top_extent, bottom_center + bottom_extent),
        )
    }

    fn get_inner_radius(&self) -> f32 {
        std_min(self.top_radius, self.bottom_radius)
    }

    fn get_volume(&self) -> f32 {
        // The shape consists of a spherical cap of the top sphere, a truncated cone and a spherical cap of the bottom sphere.
        // The cone touches the spheres at angle alpha (see TaperedCapsuleShape.gliffy), so the planes separating the parts
        // are at height sin(alpha) * radius above the sphere centers and the radii of the cone are cos(alpha) * radius.
        let (top_radius, bottom_radius) = (self.top_radius, self.bottom_radius);
        let cos_alpha_sq = 1.0 - square(self.sin_alpha);
        let top_cap_height = top_radius * (1.0 - self.sin_alpha);
        let bottom_cap_height = bottom_radius * (1.0 + self.sin_alpha);
        let cone_height = (self.top_center - self.bottom_center) * cos_alpha_sq;

        // Volume of spherical cap: pi / 3 * h^2 * (3 * r - h)
        // Volume of truncated cone: pi / 3 * h * (r1^2 + r1 * r2 + r2^2)
        JPH_PI / 3.0
            * (square(top_cap_height) * (3.0 * top_radius - top_cap_height)
                + square(bottom_cap_height) * (3.0 * bottom_radius - bottom_cap_height)
                + cone_height
                    * cos_alpha_sq
                    * (square(top_radius) + top_radius * bottom_radius + square(bottom_radius)))
    }

    /// The mass and inertia of a box with the average radius, as in C++.
    fn get_mass_properties(&self) -> MassProperties {
        let radius = 0.5 * (self.top_radius + self.bottom_radius);
        let bounds = AABox::new(
            Vec3::new(-radius, self.bottom_center - self.bottom_radius, -radius),
            Vec3::new(radius, self.top_center + self.top_radius, radius),
        );
        let mut p = MassProperties::default();
        p.set_mass_and_inertia_of_solid_box(bounds.get_size(), self.base.density);
        p
    }

    fn get_surface_normal(&self, id: SubShapeID, local_surface_position: Vec3) -> Vec3 {
        debug_assert!(id.is_empty(), "Invalid subshape ID");
        // The side touches the spheres at sin(alpha) * radius above their centers
        let p = local_surface_position;
        if p.get_y() > self.top_center + self.sin_alpha * self.top_radius {
            (p - Vec3::new(0.0, self.top_center, 0.0)).normalized()
        } else if p.get_y() < self.bottom_center + self.sin_alpha * self.bottom_radius {
            (p - Vec3::new(0.0, self.bottom_center, 0.0)).normalized()
        } else {
            // Get perpendicular vector to the surface in the xz plane. It has length 1, so with y = tan(alpha) it is
            // perpendicular to the side
            let mut perpendicular = Vec3::new(p.get_x(), 0.0, p.get_z()).normalized_or(Vec3::axis_x());
            perpendicular.set_y(self.tan_alpha);
            perpendicular.normalized()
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

        // Check zero vector
        let length = direction.length();
        if length == 0.0 {
            return;
        }

        // Get support point for top and bottom sphere in the opposite of direction (including convex radius)
        let s = self.get_scaled(scale);
        let support_top = s.top_center - (s.top_radius / length) * direction;
        let support_bottom = s.bottom_center - (s.bottom_radius / length) * direction;

        // Get projection on direction
        let proj_top = support_top.dot(direction);
        let proj_bottom = support_bottom.dot(direction);

        // If projection is roughly equal then return line, otherwise we return nothing as there's only 1 point
        if (proj_top - proj_bottom).abs() < CAPSULE_PROJECTION_SLOP * length {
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
        let mut s = self.get_scaled(scale);
        if mode != ESupportMode::IncludeConvexRadius {
            // Get radii reduced by convex radius
            s.convex_radius = scale.abs().get_x() * self.convex_radius;
            s.top_radius -= s.convex_radius;
            s.bottom_radius -= s.convex_radius;
            debug_assert!(s.top_radius >= 0.0 && s.bottom_radius >= 0.0);
            debug_assert!(
                s.top_radius == 0.0 || s.bottom_radius == 0.0,
                "Convex radius should be that of the smallest sphere"
            );
        }
        Some(ConvexSupport::TaperedCapsule(s))
    }

    fn cast_ray(&self, ray: &RayCast, id: SubShapeIDCreator, hit: &mut RayCastResult) -> bool {
        ConvexShape::cast_ray(self, ray, id, hit)
    }

    fn collide_point(
        &self,
        this: &Shape,
        point: Vec3,
        id: SubShapeIDCreator,
        collector: &mut CollidePointCollector,
        filter: ShapeFilterArg,
    ) {
        ConvexShape::collide_point(this, point, id, collector, filter);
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

        // Here the flip is a change of the vertices, so the shape gets no negative scale
        let s = self.get_scaled(scale.abs());
        let scale_y_flip = Vec3::new(1.0, sign(scale.get_y()), 1.0);
        for v in vertices.iter_mut().filter(|v| v.inv_mass > 0.0) {
            let local_pos = scale_y_flip * (inverse_transform * v.position);

            // If the vertex is inside the cone starting at the top center pointing along the y-axis with angle PI/2 - alpha
            // then the closest point is on the top sphere. This corresponds to:
            // Dot(y-axis, (local_pos - top_center) / |local_pos - top_center|) >= cos(PI/2 - alpha)
            // <=> (local_pos - top_center).y >= sin(alpha) * |local_pos - top_center|
            let from_top = local_pos - s.top_center;
            let from_top_length = from_top.length();
            let (position, normal) = if from_top.get_y() >= self.sin_alpha * from_top_length {
                // Top sphere
                let normal = if from_top_length != 0.0 { from_top / from_top_length } else { Vec3::axis_y() };
                (s.top_center + s.top_radius * normal, normal)
            } else {
                // The same for the outside of the cone at the bottom center
                let from_bottom = local_pos - s.bottom_center;
                let from_bottom_length = from_bottom.length();
                let normal = if from_bottom.get_y() <= self.sin_alpha * from_bottom_length {
                    // Bottom sphere
                    if from_bottom_length != 0.0 { from_bottom / from_bottom_length } else { -Vec3::axis_y() }
                } else {
                    // Tapered cylinder
                    let mut normal = Vec3::new(local_pos.get_x(), 0.0, local_pos.get_z()).normalized_or(Vec3::axis_x());
                    normal.set_y(self.tan_alpha);
                    normal.normalized_or(Vec3::axis_x())
                };
                (s.bottom_center + s.bottom_radius * normal, normal)
            };

            let mut plane = Plane::from_point_and_normal(position, normal);
            if v.update_penetration(-plane.signed_distance(local_pos)) {
                // Need to flip the normal's y if capsule is flipped (this corresponds to flipping both the point and the
                // normal around y)
                plane.set_normal(scale_y_flip * plane.get_normal());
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
        ConvexShape::get_triangles_start(self, position_com, rotation, scale)
    }

    fn is_valid_scale(&self, scale: Vec3) -> bool {
        !is_zero_scale(scale) && is_uniform_scale(scale.abs())
    }

    fn make_scale_valid(&self, scale: Vec3) -> Vec3 {
        let scale = make_non_zero_scale(scale);
        scale.get_sign() * make_uniform_scale(scale.abs())
    }

    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.base.save_binary_state(EShapeSubType::TaperedCapsule, stream)?;
        self.center_of_mass.save_binary_state(stream)?;
        self.top_radius.save_binary_state(stream)?;
        self.bottom_radius.save_binary_state(stream)?;
        self.top_center.save_binary_state(stream)?;
        self.bottom_center.save_binary_state(stream)?;
        self.convex_radius.save_binary_state(stream)?;
        self.sin_alpha.save_binary_state(stream)?;
        self.tan_alpha.save_binary_state(stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.base.restore_binary_state(stream)?;
        self.center_of_mass.restore_binary_state(stream)?;
        self.top_radius.restore_binary_state(stream)?;
        self.bottom_radius.restore_binary_state(stream)?;
        self.top_center.restore_binary_state(stream)?;
        self.bottom_center.restore_binary_state(stream)?;
        self.convex_radius.restore_binary_state(stream)?;
        self.sin_alpha.restore_binary_state(stream)?;
        self.tan_alpha.restore_binary_state(stream)?;
        self.validate().map_err(invalid)
    }
}
