// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::base::invalid;
use super::capsule_shape::{check, validate_size};
use super::cylinder_shape::{CIRCLE, align_x};
use super::get_triangles_context::{GetTrianglesContext, Triangles};
use crate::shape::scale_helpers::*;
use crate::*;
use rustyjolt_geometry::{AABox, Plane};
use rustyjolt_math::*;
use rustyjolt_stream::{BinaryState, StreamIn, rtti};
use std::hint::select_unpredictable;
use std::io::{Result, Write};

/// A top or bottom with a smaller radius has no face.
const MIN_RADIUS: f32 = 1.0e-3;

/// Creates a cylinder with two radii.
#[derive(Clone, Default)]
pub struct TaperedCylinderShapeSettings {
    /// The base class of C++.
    pub base: ConvexShapeSettings,
    /// Half of the height.
    pub half_height: f32,
    /// The radius at the top.
    pub top_radius: f32,
    /// The radius at the bottom.
    pub bottom_radius: f32,
    /// The convex radius. The shape does not grow with it.
    pub convex_radius: f32,
}

rtti!(TaperedCylinderShapeSettings, "TaperedCylinderShapeSettings": dyn ShapeSettings {
    ..base, "mHalfHeight": half_height, "mTopRadius": top_radius, "mBottomRadius": bottom_radius, "mConvexRadius": convex_radius
});

impl TaperedCylinderShapeSettings {
    /// The settings with the default density. The convex radius is [`DEFAULT_CONVEX_RADIUS`] by default in C++.
    pub fn new(
        half_height: f32,
        top_radius: f32,
        bottom_radius: f32,
        convex_radius: f32,
        material: Option<PhysicsMaterialRef>,
    ) -> Self {
        Self {
            base: ConvexShapeSettings { material, ..Default::default() },
            half_height,
            top_radius,
            bottom_radius,
            convex_radius,
        }
    }
}

impl ShapeSettings for TaperedCylinderShapeSettings {
    fn create(&self) -> ShapeResult {
        self.base.base.cached(|| {
            if self.top_radius == self.bottom_radius {
                let (base, half_height) = (self.base.clone(), self.half_height);
                let (radius, convex_radius) = (self.top_radius, self.convex_radius);
                let settings = CylinderShapeSettings { base, half_height, radius, convex_radius };
                return CylinderShape::from_settings(&settings).map(Shape::from);
            }
            TaperedCylinderShape::from_settings(self).map(Shape::from)
        })
    }

    fn base(&self) -> &ShapeSettingsBase {
        &self.base.base
    }

    fn base_mut(&mut self) -> &mut ShapeSettingsBase {
        &mut self.base.base
    }
}

/// A cylinder with two radii. One of them can be 0.
pub struct TaperedCylinderShape {
    /// The base class of C++. Change its values before the shape becomes a [`Shape`].
    pub base: ConvexShape,
    /// The Y of the top, relative to the center of mass.
    pub(super) top: f32,
    pub(super) bottom: f32,
    top_radius: f32,
    bottom_radius: f32,
    convex_radius: f32,
}

impl TaperedCylinderShape {
    /// The value before it is restored. Not public and not `Default`, because such a shape collides with nothing.
    pub(super) fn empty() -> Self {
        let base = ConvexShape::default();
        Self { base, top: 0.0, bottom: 0.0, top_radius: 0.0, bottom_radius: 0.0, convex_radius: 0.0 }
    }

    /// A tapered cylinder with the user data, material and density of the settings. The convex radius gets smaller when one
    /// of the radii is too small for it.
    pub fn from_settings(settings: &TaperedCylinderShapeSettings) -> std::result::Result<Self, ShapeError> {
        let (top_radius, bottom_radius) = (settings.top_radius, settings.bottom_radius);

        // Calculate the center of mass (using wxMaxima).
        // Radius of cross section for tapered cylinder from 0 to h:
        // r(x):=br+x*(tr-br)/h;
        // Area:
        // area(x):=%pi*r(x)^2;
        // Total volume of cylinder:
        // volume(h):=integrate(area(x),x,0,h);
        // Center of mass:
        // com(br,tr,h):=integrate(x*area(x),x,0,h)/volume(h);
        // Results:
        // ratsimp(com(br,tr,h),br,bt);
        let h = 2.0 * settings.half_height;
        let (tr, br) = (top_radius, bottom_radius);
        let (tr2, br2) = (square(tr), square(br));
        let com = h * (3.0 * tr2 + 2.0 * br * tr + br2) / (4.0 * (tr2 + br * tr + br2));

        let base = (&settings.base).into();
        let convex_radius = std_min(settings.convex_radius, std_min(top_radius, bottom_radius));
        let shape = Self { base, top: h - com, bottom: -com, top_radius, bottom_radius, convex_radius };
        shape.validate(settings.half_height > 0.0)?;
        Ok(shape)
    }

    /// Tests the calculated or restored values.
    fn validate(&self, valid_height: bool) -> std::result::Result<(), ShapeError> {
        check(self.top_radius >= 0.0, "Invalid top radius")?;
        check(self.bottom_radius >= 0.0, "Invalid bottom radius")?;
        check(self.convex_radius >= 0.0 && self.convex_radius <= self.get_inner_radius(), "Invalid convex radius")?;
        check(valid_height, "Invalid height")?;
        // Very small or large radii give a center of mass that is not a number
        validate_size(self)
    }

    /// The radius at the top.
    pub fn get_top_radius(&self) -> f32 {
        self.top_radius
    }

    /// The radius at the bottom.
    pub fn get_bottom_radius(&self) -> f32 {
        self.bottom_radius
    }

    /// The convex radius.
    pub fn get_convex_radius(&self) -> f32 {
        self.convex_radius
    }

    /// Half of the height.
    pub fn get_half_height(&self) -> f32 {
        0.5 * (self.top - self.bottom)
    }

    /// The shape and its convex radius with a scale. A negative Y flips the top and the bottom.
    #[inline(always)]
    fn get_scaled(&self, scale: Vec3) -> TaperedCylinderSupport {
        debug_assert!(self.is_valid_scale(scale));
        let abs_scale = scale.abs();
        let (scale_xz, scale_y) = (abs_scale.get_x(), scale.get_y());
        let (top, bottom) = (scale_y * self.top, scale_y * self.bottom);
        let (top_radius, bottom_radius) = (scale_xz * self.top_radius, scale_xz * self.bottom_radius);
        let convex_radius = std_min(abs_scale.get_y(), scale_xz) * self.convex_radius;
        if bottom > top {
            let (top, bottom, top_radius, bottom_radius) = (bottom, top, bottom_radius, top_radius);
            return TaperedCylinderSupport { top, bottom, top_radius, bottom_radius, convex_radius };
        }
        TaperedCylinderSupport { top, bottom, top_radius, bottom_radius, convex_radius }
    }
}

/// The part of [`ConvexSupport`] for a tapered cylinder.
#[derive(Clone, Copy)]
pub struct TaperedCylinderSupport {
    top: f32,
    bottom: f32,
    top_radius: f32,
    bottom_radius: f32,
    convex_radius: f32,
}

impl TaperedCylinderSupport {
    pub(super) fn get_convex_radius(&self) -> f32 {
        self.convex_radius
    }

    #[inline(always)]
    pub(super) fn get_support(&self, direction: Vec3) -> Vec3 {
        let (x, y, z) = (direction.get_x(), direction.get_y(), direction.get_z());
        let o = (square(x) + square(z)).sqrt();
        if o > 0.0 {
            let top = Vec3::new((self.top_radius * x) / o, self.top, (self.top_radius * z) / o);
            let bottom = Vec3::new((self.bottom_radius * x) / o, self.bottom, (self.bottom_radius * z) / o);
            select_unpredictable(direction.dot(top) > direction.dot(bottom), top, bottom)
        } else {
            Vec3::new(0.0, if y > 0.0 { self.top } else { self.bottom }, 0.0)
        }
    }

    /// The normal of the side, from its horizontal direction.
    fn get_side_normal(&self, normal_xz: Vec3) -> Vec3 {
        let tan_alpha = (self.bottom_radius - self.top_radius) / (self.top - self.bottom);
        Vec3::new(normal_xz.get_x(), tan_alpha, normal_xz.get_z()).normalized()
    }
}

/// The horizontal direction of a position, X on the axis.
fn get_side_normal_xz(position: Vec3) -> Vec3 {
    (Vec3::new(1.0, 0.0, 1.0) * position).normalized_or(Vec3::axis_x())
}

impl CustomShape for TaperedCylinderShape {
    fn get_type(&self) -> EShapeType {
        EShapeType::Convex
    }

    fn get_sub_type(&self) -> EShapeSubType {
        EShapeSubType::TaperedCylinder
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
        Vec3::new(0.0, -0.5 * (self.top + self.bottom), 0.0)
    }

    fn get_local_bounds(&self) -> AABox {
        let radius = std_max(self.top_radius, self.bottom_radius);
        AABox::new(Vec3::new(-radius, self.bottom, -radius), Vec3::new(radius, self.top, radius))
    }

    fn get_inner_radius(&self) -> f32 {
        std_min(self.top_radius, self.bottom_radius)
    }

    fn get_volume(&self) -> f32 {
        // Volume of a tapered cylinder is: integrate(%pi*(b+x*(t-b)/h)^2,x,0,h) where t is the top radius, b is the bottom
        // radius and h is the height
        let (tr, br) = (self.top_radius, self.bottom_radius);
        (JPH_PI / 3.0) * (self.top - self.bottom) * (square(tr) + tr * br + square(br))
    }

    fn get_mass_properties(&self) -> MassProperties {
        // Calculate inertia of a tapered cylinder (using wxMaxima)
        // Radius:
        // r(x):=br+(x-b)*(tr-br)/(t-b);
        // Where t=top, b=bottom, tr=top radius, br=bottom radius
        // Area of the cross section of the cylinder at x:
        // area(x):=%pi*r(x)^2;
        // Inertia x slice at x (using inertia of a solid disc, see
        // https://en.wikipedia.org/wiki/List_of_moments_of_inertia, note needs to be multiplied by density):
        // dix(x):=area(x)*r(x)^2/4;
        // Inertia y slice at y (note needs to be multiplied by density)
        // diy(x):=area(x)*r(x)^2/2;
        // Inertia tensor element xx, note that we use the parallel axis theorem to move the inertia:
        // Ixx' = Ixx + m translation^2, also note we multiply by density here:
        // Ixx(br,tr,b,t):=integrate(dix(x)+area(x)*x^2,x,b,t)*density(b,t);
        // Inertia tensor element yy:
        // Iyy(br,tr,b,t):=integrate(diy(x),x,b,t)*density(b,t);
        // Note that we can simplify Ixx by using:
        // Ixx_delta(br,tr,b,t):=Ixx(br,tr,b,t)-Iyy(br,tr,b,t)/2;
        let density = self.base.density;
        let (t, b, tr, br) = (self.top, self.bottom, self.top_radius, self.bottom_radius);
        let (t2, b2, tr2, br2) = (square(t), square(b), square(tr), square(br));
        let (t3, b3, tr3, br3) = (t * t2, b * b2, tr * tr2, br * br2);
        let (tr4, br4) = (square(tr2), square(br2));

        let inertia_y = (JPH_PI / 10.0) * density * (t - b) * (br4 + tr * br3 + tr2 * br2 + tr3 * br + tr4);
        let inertia_x_delta = (JPH_PI / 30.0)
            * density
            * ((t3 + 2.0 * b * t2 + 3.0 * b2 * t - 6.0 * b3) * br2
                + (3.0 * t3 + b * t2 - b2 * t - 3.0 * b3) * tr * br
                + (6.0 * t3 - 3.0 * b * t2 - 2.0 * b2 * t - b3) * tr2);
        let inertia_xz = inertia_x_delta + inertia_y / 2.0;
        MassProperties {
            mass: self.get_volume() * density,
            inertia: Mat44::scale(Vec3::new(inertia_xz, inertia_y, inertia_xz)),
        }
    }

    fn get_surface_normal(&self, id: SubShapeID, local_surface_position: Vec3) -> Vec3 {
        debug_assert!(id.is_empty(), "Invalid subshape ID");
        const EPSILON: f32 = 1.0e-5;
        let y = local_surface_position.get_y();
        if y > self.top - EPSILON {
            Vec3::axis_y()
        } else if y < self.bottom + EPSILON {
            Vec3::new(0.0, -1.0, 0.0)
        } else {
            self.get_scaled(Vec3::one()).get_side_normal(get_side_normal_xz(local_surface_position))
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
        let s = self.get_scaled(scale);

        // Get the normal of the side of the cylinder
        let normal_xz = get_side_normal_xz(-direction);
        let normal = s.get_side_normal(normal_xz);

        // Check if the normal is closer to the side than to the top or bottom
        let y = direction.get_y();
        if normal.dot(direction).abs() > y.abs() {
            for (radius, y) in [(s.top_radius, s.top), (s.bottom_radius, s.bottom)] {
                vertices.push(center_of_mass_transform * (normal_xz * radius + Vec3::new(0.0, y, 0.0)));
            }
            return;
        }

        let xz_sq = Vec4::new(direction.get_x(), 0.0, direction.get_z(), 0.0).length_sq();
        let transform = align_x(center_of_mass_transform, direction, xz_sq, square(y));
        let (radius, y, is_top) =
            if y < 0.0 { (s.top_radius, s.top, true) } else { (s.bottom_radius, s.bottom, false) };
        if radius > MIN_RADIUS {
            for i in 0..CIRCLE.len() {
                let (x, z) = CIRCLE[if is_top { i } else { CIRCLE.len() - 1 - i }];
                vertices.push(transform * (radius * Vec3::new(x, 0.0, z) + Vec3::new(0.0, y, 0.0)));
            }
        }
    }

    fn get_support_function<'a>(
        &'a self,
        mode: ESupportMode,
        _buffer: &'a mut SupportBuffer,
        scale: Vec3,
    ) -> Option<ConvexSupport<'a>> {
        let mut s = self.get_scaled(scale);
        if mode == ESupportMode::ExcludeConvexRadius {
            s.top -= s.convex_radius;
            s.bottom += s.convex_radius;
            s.top_radius -= s.convex_radius;
            s.bottom_radius -= s.convex_radius;
        } else {
            s.convex_radius = 0.0;
        }
        Some(ConvexSupport::TaperedCylinder(s))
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
        let y = point.get_y();
        if filter.should_collide(this, id.get_id())
            && y >= self.bottom
            && y <= self.top // Within height
            && square(point.get_x()) + square(point.get_z())
                <= square(
                    self.bottom_radius
                        + (y - self.bottom) * (self.top_radius - self.bottom_radius) / (self.top - self.bottom),
                )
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
        let inverse_transform = center_of_mass_transform.inversed_rotation_translation();
        let s = self.get_scaled(scale);
        let top_3d = Vec3::new(0.0, s.top, 0.0);
        let bottom_3d = Vec3::new(0.0, s.bottom, 0.0);
        for v in vertices.iter_mut().filter(|v| v.inv_mass > 0.0) {
            let local_pos = inverse_transform * v.position;

            // Calculate penetration into side surface
            let normal_xz = get_side_normal_xz(local_pos);
            let side_normal = s.get_side_normal(normal_xz);
            let side_support_top = normal_xz * s.top_radius + top_3d;
            let side_penetration = (side_support_top - local_pos).dot(side_normal);

            // Calculate penetration into top and bottom plane
            let top_penetration = s.top - local_pos.get_y();
            let bottom_penetration = local_pos.get_y() - s.bottom;
            let min_top_bottom_penetration = std_min(top_penetration, bottom_penetration);

            let top = (top_3d, Vec3::axis_y());
            let bottom = (bottom_3d, Vec3::new(0.0, -1.0, 0.0));
            let side = (side_support_top, side_normal);
            let edge = |point| (point, (local_pos - point).normalized_or(Vec3::axis_y()));
            let (point, normal) = if side_penetration < 0.0 || min_top_bottom_penetration < 0.0 {
                // We're outside the cylinder
                // Calculate the closest point on the line segment from bottom to top support point:
                // closest_point = bottom + fraction * (top - bottom) / |top - bottom|^2
                let side_support_bottom = normal_xz * s.bottom_radius + bottom_3d;
                let bottom_to_top = side_support_top - side_support_bottom;
                let fraction = (local_pos - side_support_bottom).dot(bottom_to_top);

                // Calculate the distance to the axis of the cylinder
                let distance_to_axis = normal_xz.dot(local_pos);
                let inside_top_radius = distance_to_axis <= s.top_radius;
                let inside_bottom_radius = distance_to_axis <= s.bottom_radius;

                // Regions of tapered cylinder (side view):
                //
                //     _  B |       |
                //      --_ |   A   |
                //          t-------+
                //    C    /         \
                //        /  tapered  \
                //     _ /  cylinder   \
                //      /-_             \
                //     b-----------------+
                //   D |        E        |
                //     |                 |
                //
                // t = side_support_top, b = side_support_bottom
                // Lines between B and C and C and D are at a 90 degree angle to the line between t and b
                if fraction >= bottom_to_top.length_sq() && !inside_top_radius {
                    edge(side_support_top) // Region B
                } else if fraction < 0.0 && !inside_bottom_radius {
                    edge(side_support_bottom) // Region D
                } else if top_penetration < 0.0 && inside_top_radius {
                    top // Region A
                } else if bottom_penetration < 0.0 && inside_bottom_radius {
                    bottom // Region E
                } else {
                    side // Region C
                }
            } else if side_penetration < min_top_bottom_penetration {
                side
            } else if top_penetration < bottom_penetration {
                top
            } else {
                bottom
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
        // Make sure the scale is not inside out
        let scale = if is_inside_out(scale) { scale.flip_sign::<-1, 1, 1>() } else { scale };
        let transform = Mat44::rotation_translation(rotation, position_com) * Mat44::scale(scale);
        GetTrianglesContext(Triangles::TaperedCylinder(TaperedCylinderTriangles {
            shape: self,
            transform,
            done: false,
        }))
    }

    fn is_valid_scale(&self, scale: Vec3) -> bool {
        !is_zero_scale(scale) && is_uniform_scale_xz(scale.abs())
    }

    fn make_scale_valid(&self, scale: Vec3) -> Vec3 {
        let scale = make_non_zero_scale(scale);
        scale.get_sign() * make_uniform_scale_xz(scale.abs())
    }

    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.base.save_binary_state(EShapeSubType::TaperedCylinder, stream)?;
        self.top.save_binary_state(stream)?;
        self.bottom.save_binary_state(stream)?;
        self.top_radius.save_binary_state(stream)?;
        self.bottom_radius.save_binary_state(stream)?;
        self.convex_radius.save_binary_state(stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.base.restore_binary_state(stream)?;
        self.top.restore_binary_state(stream)?;
        self.bottom.restore_binary_state(stream)?;
        self.top_radius.restore_binary_state(stream)?;
        self.bottom_radius.restore_binary_state(stream)?;
        self.convex_radius.restore_binary_state(stream)?;
        self.validate(self.top > self.bottom).map_err(invalid)
    }
}

/// The triangles of a tapered cylinder. C++ calls it `TCSGetTrianglesContext`.
pub(super) struct TaperedCylinderTriangles<'a> {
    shape: &'a TaperedCylinderShape,
    transform: Mat44,
    done: bool,
}

impl TaperedCylinderTriangles<'_> {
    /// See [`GetTrianglesContext::get_triangles_next`]. There are at most 28 triangles, so the first call returns all of them.
    pub(super) fn get_triangles_next(
        &mut self,
        _max_triangles: usize,
        vertices: &mut [Float3],
        materials: Option<&mut [PhysicsMaterialRef]>,
    ) -> usize {
        if std::mem::replace(&mut self.done, true) {
            return 0;
        }

        let s = self.shape;
        let [top, bottom] = [(s.top_radius, s.top), (s.bottom_radius, s.bottom)].map(|(radius, y)| {
            CIRCLE.map(|(x, z)| {
                (self.transform * (Vec3::new(0.0, y, 0.0) + radius * Vec3::new(x, 0.0, z))).store_float3()
            })
        });
        let mut num_triangles = 0;
        let mut add = |triangle: [Float3; 3]| {
            vertices[3 * num_triangles..][..3].copy_from_slice(&triangle);
            num_triangles += 1;
        };
        // The caps, if their radius is not too small
        if s.top_radius >= MIN_RADIUS {
            (2..top.len()).for_each(|i| add([top[0], top[i - 1], top[i]]));
        }
        if s.bottom_radius >= MIN_RADIUS {
            (2..bottom.len()).for_each(|i| add([bottom[0], bottom[i], bottom[i - 1]]));
        }
        // The side
        let mut last = CIRCLE.len() - 1;
        for i in 0..CIRCLE.len() {
            add([top[last], bottom[last], top[i]]);
            add([top[i], bottom[last], bottom[i]]);
            last = i;
        }

        if let Some(materials) = materials {
            materials[..num_triangles].fill(s.base.get_material().clone());
        }
        num_triangles
    }
}
