// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)] // Step 0: remove it with the last `todo!()` of this file

use crate::*;
use rustyjolt_geometry::{AABox, Plane};
use rustyjolt_math::{Mat44, Quat, Vec3};
use rustyjolt_stream::{BinaryState, StreamIn, rtti};
use std::io::{Error, ErrorKind, Result, Write};

/// A sphere.
#[derive(Default)]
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
    /// A sphere with the default density. The radius must be more than 0. `None` is the default material.
    pub fn new(radius: f32, material: Option<PhysicsMaterialRef>) -> std::result::Result<Self, ShapeError> {
        Self { base: ConvexShape::new(material), radius }.validated()
    }

    /// A sphere with the user data, material and density of the settings.
    pub fn from_settings(settings: &SphereShapeSettings) -> std::result::Result<Self, ShapeError> {
        Self { base: (&settings.base).into(), radius: settings.radius }.validated()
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
        todo!()
    }

    fn get_sub_shape_id_bits_recursive(&self) -> u32 {
        0
    }

    fn get_inner_radius(&self) -> f32 {
        self.radius
    }

    fn get_volume(&self) -> f32 {
        todo!()
    }

    fn get_mass_properties(&self) -> MassProperties {
        todo!()
    }

    fn get_stats(&self) -> Stats {
        todo!()
    }

    fn get_material(&self, id: SubShapeID) -> PhysicsMaterialRef {
        debug_assert!(id.is_empty(), "Invalid subshape ID");
        self.base.get_material().clone()
    }

    fn get_surface_normal(&self, id: SubShapeID, local_surface_position: Vec3) -> Vec3 {
        todo!()
    }

    fn get_submerged_volume(&self, center_of_mass_transform: Mat44, scale: Vec3, surface: &Plane) -> SubmergedVolume {
        todo!()
    }

    fn get_support_function<'a>(
        &'a self,
        mode: ESupportMode,
        buffer: &'a mut SupportBuffer,
        scale: Vec3,
    ) -> Option<ConvexSupport<'a>> {
        todo!()
    }

    fn cast_ray(&self, ray: &RayCast, id: SubShapeIDCreator, hit: &mut RayCastResult) -> bool {
        todo!()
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
        todo!()
    }

    fn collide_point(
        &self,
        this: &Shape,
        point: Vec3,
        id: SubShapeIDCreator,
        collector: &mut CollidePointCollector,
        filter: ShapeFilterArg,
    ) {
        todo!()
    }

    fn collide_soft_body_vertices(
        &self,
        center_of_mass_transform: Mat44,
        scale: Vec3,
        vertices: &mut [CollideSoftBodyVertex],
        colliding_shape_index: i32,
    ) {
        todo!()
    }

    fn get_triangles_start<'a>(
        &'a self,
        bounds: &AABox,
        position_com: Vec3,
        rotation: Quat,
        scale: Vec3,
    ) -> GetTrianglesContext<'a> {
        todo!()
    }

    fn is_valid_scale(&self, scale: Vec3) -> bool {
        todo!()
    }

    fn make_scale_valid(&self, scale: Vec3) -> Vec3 {
        todo!()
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
