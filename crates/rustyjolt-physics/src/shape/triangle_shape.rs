// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::base::invalid;
use crate::shape::scale_helpers::*;
use crate::*;
use rustyjolt_geometry::{AABox, Plane, Support, TriangleConvexSupport, ray_triangle};
use rustyjolt_math::{Mat44, Quat, Vec3};
use rustyjolt_stream::{BinaryState, StreamIn, rtti};
use std::io::{Result, Write};

/// One triangle. It is not an efficient way to make a world of triangles, but it is useful as the shape of a query.
///
/// The convex radius is only for collisions between shapes. For everything else the triangle has no thickness.
pub struct TriangleShape {
    /// The base class of C++. Change its values before the shape becomes a [`Shape`].
    pub base: ConvexShape,
    vertices: [Vec3; 3],
    convex_radius: f32,
}

/// Creates one triangle.
///
/// It is an error if the convex radius is negative or if a value is NaN. C++ does not test for NaN.
#[derive(Clone, Default)]
pub struct TriangleShapeSettings {
    /// The base class of C++.
    pub base: ConvexShapeSettings,
    /// The first vertex. The vertices are counter clockwise.
    pub v1: Vec3,
    /// The second vertex.
    pub v2: Vec3,
    /// The third vertex.
    pub v3: Vec3,
    /// The convex radius. The triangle grows with it.
    pub convex_radius: f32,
}

rtti!(TriangleShapeSettings, "TriangleShapeSettings": dyn ShapeSettings {
    ..base, "mV1": v1, "mV2": v2, "mV3": v3, "mConvexRadius": convex_radius
});

impl TriangleShapeSettings {
    /// The settings with the default density. The convex radius is 0 by default in C++.
    pub fn new(v1: Vec3, v2: Vec3, v3: Vec3, convex_radius: f32, material: Option<PhysicsMaterialRef>) -> Self {
        Self { base: ConvexShapeSettings { material, ..Default::default() }, v1, v2, v3, convex_radius }
    }
}

impl ShapeSettings for TriangleShapeSettings {
    fn create(&self) -> ShapeResult {
        self.base.base.cached(|| TriangleShape::from_settings(self).map(Shape::from))
    }

    fn base(&self) -> &ShapeSettingsBase {
        &self.base.base
    }

    fn base_mut(&mut self) -> &mut ShapeSettingsBase {
        &mut self.base.base
    }
}

impl TriangleShape {
    /// The value before it is restored. Not public and not `Default`, as for the other shapes.
    pub(super) fn empty() -> Self {
        Self { base: ConvexShape::default(), vertices: [Vec3::zero(); 3], convex_radius: 0.0 }
    }

    /// A triangle with the default density. The vertices are counter clockwise and can be on a line. The convex radius is 0
    /// by default in C++. `None` is the default material.
    ///
    /// It is an error if the convex radius is negative or if a value is NaN. C++ does not test for NaN.
    pub fn new(
        v1: Vec3,
        v2: Vec3,
        v3: Vec3,
        convex_radius: f32,
        material: Option<PhysicsMaterialRef>,
    ) -> std::result::Result<Self, ShapeError> {
        Self { base: ConvexShape::new(material), vertices: [v1, v2, v3], convex_radius }.validated()
    }

    /// A triangle with the user data, material and density of the settings. See [`Self::new`] for the errors.
    pub fn from_settings(settings: &TriangleShapeSettings) -> std::result::Result<Self, ShapeError> {
        let vertices = [settings.v1, settings.v2, settings.v3];
        Self { base: (&settings.base).into(), vertices, convex_radius: settings.convex_radius }.validated()
    }

    fn validate(&self) -> std::result::Result<(), ShapeError> {
        if self.convex_radius < 0.0 || self.convex_radius.is_nan() {
            return Err(ShapeError("Invalid convex radius".into()));
        }
        if self.vertices.iter().any(|v| v.is_nan()) {
            return Err(ShapeError("Invalid vertex".into()));
        }
        Ok(())
    }

    fn validated(self) -> std::result::Result<Self, ShapeError> {
        self.validate().map(|()| self)
    }

    /// The vertices. C++ has a function for each one, `GetVertex1` to `GetVertex3`.
    /// C++: `TriangleShape::GetVertex1`, `TriangleShape::GetVertex2`, `TriangleShape::GetVertex3`.
    pub fn get_vertices(&self) -> [Vec3; 3] {
        self.vertices
    }

    /// The convex radius.
    pub fn get_convex_radius(&self) -> f32 {
        self.convex_radius
    }

    /// A normal of any length.
    fn get_normal(&self) -> Vec3 {
        let [v1, v2, v3] = self.vertices;
        (v2 - v1).cross(v3 - v1)
    }

    fn collide_convex_vs_triangle(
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
        let Shape::Triangle(shape2) = shape2 else { return };
        let mut buffers = Default::default();
        let mut collider = CollideConvexVsTriangles::new(
            shape1,
            scale1,
            scale2,
            *center_of_mass_transform1,
            *center_of_mass_transform2,
            id1.get_id(),
            settings,
            collector,
            &mut buffers,
        );
        let [v1, v2, v3] = shape2.vertices;
        collider.collide(v1, v2, v3, 0b111, id2.get_id());
    }

    fn collide_sphere_vs_triangle(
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
        let (Shape::Sphere(shape1), Shape::Triangle(shape2)) = (shape1, shape2) else { return };
        let mut collider = CollideSphereVsTriangles::new(
            shape1,
            scale1,
            scale2,
            *center_of_mass_transform1,
            *center_of_mass_transform2,
            id1.get_id(),
            settings,
            collector,
        );
        let [v1, v2, v3] = shape2.vertices;
        collider.collide(v1, v2, v3, 0b111, id2.get_id());
    }

    fn cast_convex_vs_triangle(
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
        let Shape::Triangle(shape) = shape else { return };
        let mut buffer = SupportBuffer::default();
        let mut caster = CastConvexVsTriangles::new(
            shape_cast,
            settings,
            scale,
            *center_of_mass_transform2,
            id1,
            collector,
            &mut buffer,
        );
        let [v1, v2, v3] = shape.vertices;
        caster.cast(v1, v2, v3, 0b111, id2.get_id());
    }

    fn cast_sphere_vs_triangle(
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
        let (Shape::Sphere(sphere), Shape::Triangle(shape)) = (shape_cast.shape, shape) else { return };
        let mut caster =
            CastSphereVsTriangles::new(sphere, shape_cast, settings, scale, *center_of_mass_transform2, id1, collector);
        let [v1, v2, v3] = shape.vertices;
        caster.cast(v1, v2, v3, 0b111, id2.get_id());
    }

    pub(crate) fn register(dispatch: &mut CollisionDispatch) {
        use EShapeSubType::{Sphere, Triangle};
        for s in EShapeSubType::CONVEX {
            dispatch.register_collide_shape(s, Triangle, Self::collide_convex_vs_triangle);
            dispatch.register_cast_shape(s, Triangle, Self::cast_convex_vs_triangle);

            // Avoid registering triangle vs triangle as a reversed test to prevent infinite recursion
            if s != Triangle {
                dispatch.register_collide_shape(Triangle, s, CollisionDispatch::reversed_collide_shape);
                dispatch.register_cast_shape(Triangle, s, CollisionDispatch::reversed_cast_shape);
            }
        }

        // Specialized collision functions
        dispatch.register_collide_shape(Sphere, Triangle, Self::collide_sphere_vs_triangle);
        dispatch.register_cast_shape(Sphere, Triangle, Self::cast_sphere_vs_triangle);
    }
}

/// The part of [`ConvexSupport`] for a triangle with a convex radius.
#[derive(Clone, Copy)]
pub struct TriangleNoConvex {
    triangle: TriangleConvexSupport,
    convex_radius: f32,
}

impl TriangleNoConvex {
    pub(super) fn get_convex_radius(&self) -> f32 {
        self.convex_radius
    }

    #[inline(always)]
    pub(super) fn get_support(&self, direction: Vec3) -> Vec3 {
        self.triangle.get_support(direction)
    }
}

/// The part of [`ConvexSupport`] for a triangle that includes the convex radius.
#[derive(Clone, Copy)]
pub struct TriangleWithConvex {
    triangle: TriangleConvexSupport,
    convex_radius: f32,
}

impl TriangleWithConvex {
    pub(super) fn get_convex_radius(&self) -> f32 {
        0.0
    }

    #[inline(always)]
    pub(super) fn get_support(&self, direction: Vec3) -> Vec3 {
        let support = self.triangle.get_support(direction);
        let length = direction.length();
        if length > 0.0 { support + (self.convex_radius / length) * direction } else { support }
    }
}

impl CustomShape for TriangleShape {
    fn get_type(&self) -> EShapeType {
        EShapeType::Convex
    }

    fn get_sub_type(&self) -> EShapeSubType {
        EShapeSubType::Triangle
    }

    fn base(&self) -> &ShapeBase {
        &self.base.base
    }

    fn base_mut(&mut self) -> &mut ShapeBase {
        &mut self.base.base
    }

    fn get_local_bounds(&self) -> AABox {
        let [v1, v2, v3] = self.vertices;
        let mut bounds = AABox::new(v1, v1);
        bounds.encapsulate(v2);
        bounds.encapsulate(v3);
        bounds.expand_by(Vec3::replicate(self.convex_radius));
        bounds
    }

    fn get_world_space_bounds(&self, center_of_mass_transform: Mat44, scale: Vec3) -> AABox {
        // No assert: a compound gets the bounds of an invalid scale, before `scale_shape` can fix it
        let [v1, v2, v3] = self.vertices.map(|v| center_of_mass_transform * (scale * v));
        let mut bounds = AABox::new(v1, v1);
        bounds.encapsulate(v2);
        bounds.encapsulate(v3);
        // With a negative scale this makes the box smaller, as in C++
        bounds.expand_by(scale * self.convex_radius);
        bounds
    }

    fn get_sub_shape_id_bits_recursive(&self) -> u32 {
        0
    }

    fn get_inner_radius(&self) -> f32 {
        self.convex_radius
    }

    fn get_volume(&self) -> f32 {
        0.0
    }

    /// A triangle has no volume, so this is not valid. A body with a triangle that moves needs its mass and inertia from
    /// [`BodyCreationSettings`], and it falls through the floor when it lies on its back.
    fn get_mass_properties(&self) -> MassProperties {
        MassProperties::default()
    }

    fn get_stats(&self) -> Stats {
        Stats { size_bytes: size_of::<Self>(), num_triangles: 1 }
    }

    fn get_material(&self, id: SubShapeID) -> PhysicsMaterialRef {
        debug_assert!(id.is_empty(), "Invalid subshape ID");
        self.base.get_material().clone()
    }

    fn get_surface_normal(&self, id: SubShapeID, _local_surface_position: Vec3) -> Vec3 {
        debug_assert!(id.is_empty(), "Invalid subshape ID");
        let normal = self.get_normal();
        let length = normal.length();
        if length != 0.0 { normal / length } else { Vec3::axis_y() }
    }

    fn get_supporting_face(
        &self,
        id: SubShapeID,
        _direction: Vec3,
        scale: Vec3,
        center_of_mass_transform: Mat44,
        vertices: &mut Face,
    ) {
        debug_assert!(id.is_empty(), "Invalid subshape ID");
        let transform = center_of_mass_transform.pre_scaled(scale);
        let [v1, v2, v3] = self.vertices;
        // Flip triangle if scaled inside out
        for v in if is_inside_out(scale) { [v1, v3, v2] } else { [v1, v2, v3] } {
            vertices.push(transform * v);
        }
    }

    fn get_submerged_volume(&self, _: Mat44, _: Vec3, _: &Plane) -> SubmergedVolume {
        SubmergedVolume::default()
    }

    fn get_support_function<'a>(
        &'a self,
        mode: ESupportMode,
        _buffer: &'a mut SupportBuffer,
        scale: Vec3,
    ) -> Option<ConvexSupport<'a>> {
        let convex_radius = scale.get_x().abs() * self.convex_radius;
        let triangle = TriangleConvexSupport(self.vertices.map(|v| scale * v));
        Some(if mode == ESupportMode::IncludeConvexRadius && convex_radius > 0.0 {
            ConvexSupport::TriangleWithConvex(TriangleWithConvex { triangle, convex_radius })
        } else {
            ConvexSupport::TriangleNoConvex(TriangleNoConvex { triangle, convex_radius })
        })
    }

    fn cast_ray(&self, ray: &RayCast, id: SubShapeIDCreator, hit: &mut RayCastResult) -> bool {
        let [v1, v2, v3] = self.vertices;
        let fraction = ray_triangle(ray.origin, ray.direction, v1, v2, v3);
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

        // Back facing check
        if settings.back_face_mode_triangles == EBackFaceMode::IgnoreBackFaces
            && self.get_normal().dot(ray.direction) > 0.0
        {
            return;
        }

        let mut hit = RayCastResult { fraction: collector.get_early_out_fraction(), ..Default::default() };
        if self.cast_ray(ray, id, &mut hit) {
            hit.body_id = TransformedShape::get_body_id(collector.get_context());
            collector.add_hit(&hit);
        }
    }

    /// Nothing can be inside of a triangle.
    fn collide_point(
        &self,
        _this: &Shape,
        _point: Vec3,
        _id: SubShapeIDCreator,
        _collector: &mut CollidePointCollector,
        _filter: ShapeFilterArg,
    ) {
    }

    fn collide_soft_body_vertices(
        &self,
        center_of_mass_transform: Mat44,
        scale: Vec3,
        vertices: &mut [CollideSoftBodyVertex],
        colliding_shape_index: i32,
    ) {
        let mut collider = CollideSoftBodyVerticesVsTriangles::new(center_of_mass_transform, scale);
        let [v1, v2, v3] = self.vertices;
        for v in vertices.iter_mut().filter(|v| v.inv_mass > 0.0) {
            collider.start_vertex(v);
            collider.process_triangle(v1, v2, v3);
            collider.finish_vertex(v, colliding_shape_index);
        }
    }

    /// The vertices keep their order when the scale is inside out, as in C++.
    fn get_triangles_start<'a>(
        &'a self,
        _bounds: &AABox,
        position_com: Vec3,
        rotation: Quat,
        scale: Vec3,
    ) -> GetTrianglesContext<'a> {
        let m = Mat44::rotation_translation(rotation, position_com) * Mat44::scale(scale);
        GetTrianglesContext::fixed(&[self.vertices.map(|v| m * v)], self.base.get_material().clone())
    }

    fn is_valid_scale(&self, scale: Vec3) -> bool {
        !is_zero_scale(scale) && (self.convex_radius == 0.0 || is_uniform_scale(scale.abs()))
    }

    fn make_scale_valid(&self, scale: Vec3) -> Vec3 {
        let scale = make_non_zero_scale(scale);
        if self.convex_radius == 0.0 { scale } else { scale.get_sign() * make_uniform_scale(scale.abs()) }
    }

    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.base.save_binary_state(EShapeSubType::Triangle, stream)?;
        for v in self.vertices {
            v.save_binary_state(stream)?;
        }
        self.convex_radius.save_binary_state(stream)
    }

    /// A negative or NaN convex radius or a NaN vertex gives an error. C++ does not check them.
    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.base.restore_binary_state(stream)?;
        for v in &mut self.vertices {
            v.restore_binary_state(stream)?;
        }
        self.convex_radius.restore_binary_state(stream)?;
        self.validate().map_err(invalid)
    }

    fn save_material_state(&self) -> Vec<Option<PhysicsMaterialRef>> {
        self.base.save_material_state()
    }

    fn restore_material_state(&mut self, materials: &[Option<PhysicsMaterialRef>]) -> Result<()> {
        self.base.restore_material_state(materials)
    }
}
