// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)] // Step 0: remove it with the last `todo!()` of this file

use crate::*;
use rustyjolt_geometry::{AABox, Plane};
use rustyjolt_math::{Mat44, Quat, Vec3, std_min};
use rustyjolt_stream::{BinaryState, StreamIn, rtti};
use std::io::{Error, ErrorKind, Result, Write};

/// A box around the origin.
#[derive(Default)]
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

    fn get_supporting_face(
        &self,
        id: SubShapeID,
        direction: Vec3,
        scale: Vec3,
        center_of_mass_transform: Mat44,
        vertices: &mut Face,
    ) {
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
