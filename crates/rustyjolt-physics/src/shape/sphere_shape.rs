// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::get_triangles_context::unit_sphere_triangles;
use crate::shape::scale_helpers::*;
use crate::*;
use rustyjolt_geometry::{AABox, Plane, ray_sphere, ray_sphere_min_max};
use rustyjolt_math::{JPH_PI, Mat44, Quat, Vec3, cubed, square, std_max};
use rustyjolt_stream::{BinaryState, StreamIn, rtti};
use std::io::{Error, ErrorKind, Result, Write};

/// A sphere.
pub struct SphereShape {
    /// The base class of C++. Change its values before the shape becomes a [`Shape`].
    pub base: ConvexShape,
    radius: f32,
}

/// Creates a sphere.
#[derive(Clone, Default)]
pub struct SphereShapeSettings {
    /// The base class of C++.
    pub base: ConvexShapeSettings,
    /// The radius.
    pub radius: f32,
}

rtti!(SphereShapeSettings, "SphereShapeSettings": dyn ShapeSettings { ..base, "mRadius": radius });

impl SphereShapeSettings {
    /// The settings with the default density.
    pub fn new(radius: f32, material: Option<PhysicsMaterialRef>) -> Self {
        Self { base: ConvexShapeSettings { material, ..Default::default() }, radius }
    }
}

impl ShapeSettings for SphereShapeSettings {
    fn create(&self) -> ShapeResult {
        self.base.base.cached(|| SphereShape::from_settings(self).map(Shape::from))
    }

    fn base(&self) -> &ShapeSettingsBase {
        &self.base.base
    }

    fn base_mut(&mut self) -> &mut ShapeSettingsBase {
        &mut self.base.base
    }
}

impl SphereShape {
    /// The value before it is restored. Not public and not `Default`, because such a shape collides with nothing.
    pub(crate) fn empty() -> Self {
        Self { base: ConvexShape::default(), radius: 0.0 }
    }

    /// A sphere with the default density. The radius must be more than 0. `None` is the default material.
    pub fn new(radius: f32, material: Option<PhysicsMaterialRef>) -> std::result::Result<Self, ShapeError> {
        Self { base: ConvexShape::new(material), radius }.validated()
    }

    /// A sphere with the user data, material and density of the settings.
    pub fn from_settings(settings: &SphereShapeSettings) -> std::result::Result<Self, ShapeError> {
        Self { base: (&settings.base).into(), radius: settings.radius }.validated()
    }

    fn get_scaled_radius(&self, scale: Vec3) -> f32 {
        // No assert: a compound gets the bounds of an invalid scale, before `scale_shape` can fix it
        scale.abs().get_x() * self.radius
    }

    fn validate(&self) -> std::result::Result<(), ShapeError> {
        // Also an error for NaN, unlike C++
        if self.radius > 0.0 { Ok(()) } else { Err(ShapeError("Invalid radius".into())) }
    }

    fn validated(self) -> std::result::Result<Self, ShapeError> {
        self.validate().map(|()| self)
    }

    /// The radius.
    pub fn get_radius(&self) -> f32 {
        self.radius
    }
}

impl CustomShape for SphereShape {
    fn get_type(&self) -> EShapeType {
        EShapeType::Convex
    }

    fn get_sub_type(&self) -> EShapeSubType {
        EShapeSubType::Sphere
    }

    fn base(&self) -> &ShapeBase {
        &self.base.base
    }

    fn base_mut(&mut self) -> &mut ShapeBase {
        &mut self.base.base
    }

    fn get_local_bounds(&self) -> AABox {
        let half_extent = Vec3::replicate(self.radius);
        AABox::new(-half_extent, half_extent)
    }

    fn get_world_space_bounds(&self, center_of_mass_transform: Mat44, scale: Vec3) -> AABox {
        let half_extent = Vec3::replicate(self.get_scaled_radius(scale));
        let mut bounds = AABox::new(-half_extent, half_extent);
        bounds.translate(center_of_mass_transform.get_translation());
        bounds
    }

    fn get_sub_shape_id_bits_recursive(&self) -> u32 {
        0
    }

    fn get_inner_radius(&self) -> f32 {
        self.radius
    }

    fn get_volume(&self) -> f32 {
        4.0 / 3.0 * JPH_PI * cubed(self.radius)
    }

    fn get_mass_properties(&self) -> MassProperties {
        let r2 = self.radius * self.radius;
        let mass = (4.0 / 3.0 * JPH_PI) * self.radius * r2 * self.base.density;
        MassProperties { mass, inertia: Mat44::scale_uniform((2.0 / 5.0) * mass * r2) }
    }

    fn get_stats(&self) -> Stats {
        Stats { size_bytes: size_of::<Self>(), num_triangles: 0 }
    }

    fn get_material(&self, id: SubShapeID) -> PhysicsMaterialRef {
        debug_assert!(id.is_empty(), "Invalid subshape ID");
        self.base.get_material().clone()
    }

    fn get_surface_normal(&self, id: SubShapeID, local_surface_position: Vec3) -> Vec3 {
        debug_assert!(id.is_empty(), "Invalid subshape ID");
        let length = local_surface_position.length();
        if length != 0.0 { local_surface_position / length } else { Vec3::axis_y() }
    }

    fn get_submerged_volume(&self, center_of_mass_transform: Mat44, scale: Vec3, surface: &Plane) -> SubmergedVolume {
        let scaled_radius = self.get_scaled_radius(scale);
        let total_volume = (4.0 / 3.0 * JPH_PI) * cubed(scaled_radius);
        let center = center_of_mass_transform.get_translation();
        let distance_to_surface = surface.signed_distance(center);
        let (submerged_volume, center_of_buoyancy) = if distance_to_surface >= scaled_radius {
            (0.0, Vec3::zero())
        } else if distance_to_surface <= -scaled_radius {
            (total_volume, center)
        } else {
            // The volume, see: https://en.wikipedia.org/wiki/Spherical_cap
            let h = scaled_radius - distance_to_surface;
            let volume = (JPH_PI / 3.0) * square(h) * (3.0 * scaled_radius - h);

            // The center, see: http://mathworld.wolfram.com/SphericalCap.html (eq 10). Against the normal, because the part
            // is under the surface.
            let z = (3.0 / 4.0) * square(2.0 * scaled_radius - h) / (3.0 * scaled_radius - h);
            #[cfg(feature = "debug-renderer")]
            crate::draw::submerged(|renderer, base_offset| {
                let normal = surface.get_normal();
                let radius = (square(scaled_radius) - square(distance_to_surface)).sqrt();
                renderer.draw_pie(
                    base_offset + (center - distance_to_surface * normal),
                    radius,
                    normal,
                    normal.get_normalized_perpendicular(),
                    -JPH_PI,
                    JPH_PI,
                    rustyjolt_math::Color::GREEN,
                    rustyjolt_debug::CastShadow::Off,
                    rustyjolt_debug::DrawMode::Solid,
                );
            });
            (volume, center - z * surface.get_normal())
        };
        #[cfg(feature = "debug-renderer")]
        crate::draw::submerged_center(center_of_buoyancy);
        SubmergedVolume { total_volume, submerged_volume, center_of_buoyancy }
    }

    fn get_support_function<'a>(
        &'a self,
        mode: ESupportMode,
        _buffer: &'a mut SupportBuffer,
        scale: Vec3,
    ) -> Option<ConvexSupport<'a>> {
        let radius = self.get_scaled_radius(scale);
        Some(match mode {
            ESupportMode::IncludeConvexRadius => ConvexSupport::SphereWithConvex { radius },
            ESupportMode::ExcludeConvexRadius | ESupportMode::Default => ConvexSupport::SphereNoConvex { radius },
        })
    }

    fn cast_ray(&self, ray: &RayCast, id: SubShapeIDCreator, hit: &mut RayCastResult) -> bool {
        let fraction = ray_sphere(ray.origin, ray.direction, Vec3::zero(), self.radius);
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

        let (num_results, min_fraction, max_fraction) =
            ray_sphere_min_max(ray.origin, ray.direction, Vec3::zero(), self.radius);
        if num_results > 0 // Ray should intersect
            && max_fraction >= 0.0 // End of ray should be inside sphere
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
                && num_results > 1 // Ray should have 2 intersections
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
        if filter.should_collide(this, id.get_id()) && point.length_sq() <= square(self.radius) {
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
        let center = center_of_mass_transform.get_translation();
        let radius = self.get_scaled_radius(scale);
        for v in vertices.iter_mut().filter(|v| v.inv_mass > 0.0) {
            let delta = v.position - center;
            let distance = delta.length();
            if v.update_penetration(radius - distance) {
                let normal = if distance > 0.0 { delta / distance } else { Vec3::axis_y() };
                let point = center + radius * normal;
                v.set_collision(Plane::from_point_and_normal(point, normal), colliding_shape_index);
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
                * Mat44::scale(Vec3::one())
                * Mat44::scale_uniform(self.get_scaled_radius(scale)),
            false,
            unit_sphere_triangles(),
            None,
            self.base.get_material().clone(),
        )
    }

    fn is_valid_scale(&self, scale: Vec3) -> bool {
        !is_zero_scale(scale) && is_uniform_scale(scale.abs())
    }

    fn make_scale_valid(&self, scale: Vec3) -> Vec3 {
        let scale = make_non_zero_scale(scale);
        scale.get_sign() * make_uniform_scale(scale.abs())
    }

    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.base.save_binary_state(EShapeSubType::Sphere, stream)?;
        self.radius.save_binary_state(stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.base.restore_binary_state(stream)?;
        self.radius.restore_binary_state(stream)?;
        self.validate().map_err(|e| Error::new(ErrorKind::InvalidData, e))
    }

    fn save_material_state(&self) -> Vec<Option<PhysicsMaterialRef>> {
        self.base.save_material_state()
    }

    fn restore_material_state(&mut self, materials: &[Option<PhysicsMaterialRef>]) -> Result<()> {
        self.base.restore_material_state(materials)
    }
}
