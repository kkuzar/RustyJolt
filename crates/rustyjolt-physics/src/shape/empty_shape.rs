// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::base::invalid;
use super::decorated_shape::is_finite;
use crate::*;
use rustyjolt_geometry::{AABox, Plane};
use rustyjolt_math::{Mat44, Quat, Vec3};
use rustyjolt_stream::{BinaryState, StreamIn, rtti};
use std::io::{Result, Write};

/// Creates a shape without volume that collides with nothing.
#[derive(Clone, Default)]
pub struct EmptyShapeSettings {
    /// The base class of C++.
    pub base: ShapeSettingsBase,
    /// The center of mass.
    pub center_of_mass: Vec3,
}

rtti!(EmptyShapeSettings, "EmptyShapeSettings": dyn ShapeSettings { ..base, "mCenterOfMass": center_of_mass });

impl EmptyShapeSettings {
    /// The settings. The center of mass is 0 by default in C++.
    pub fn new(center_of_mass: Vec3) -> Self {
        Self { base: ShapeSettingsBase::default(), center_of_mass }
    }
}

impl ShapeSettings for EmptyShapeSettings {
    fn create(&self) -> ShapeResult {
        self.base.cached(|| EmptyShape::from_settings(self).map(Shape::from))
    }

    fn base(&self) -> &ShapeSettingsBase {
        &self.base
    }

    fn base_mut(&mut self) -> &mut ShapeSettingsBase {
        &mut self.base
    }
}

/// A shape without volume that collides with nothing.
pub struct EmptyShape {
    base: ShapeBase,
    center_of_mass: Vec3,
}

impl EmptyShape {
    /// The value before it is restored, and the shape of a part that is not restored yet.
    pub(crate) fn empty() -> Self {
        Self { base: ShapeBase::default(), center_of_mass: Vec3::zero() }
    }

    /// An empty shape. The center of mass is 0 by default in C++. An error when it is not finite.
    pub fn new(center_of_mass: Vec3) -> std::result::Result<Self, ShapeError> {
        Self { base: ShapeBase::default(), center_of_mass }.validated()
    }

    /// A shape with the user data of the settings.
    pub fn from_settings(settings: &EmptyShapeSettings) -> std::result::Result<Self, ShapeError> {
        Self { base: ShapeBase::new(settings.base.user_data), center_of_mass: settings.center_of_mass }.validated()
    }

    fn validate(&self) -> std::result::Result<(), ShapeError> {
        // C++ has no test
        if is_finite(self.center_of_mass) { Ok(()) } else { Err(ShapeError("Invalid center of mass".into())) }
    }

    fn validated(self) -> std::result::Result<Self, ShapeError> {
        self.validate().map(|()| self)
    }

    pub(crate) fn register(dispatch: &mut CollisionDispatch) {
        for s in EShapeSubType::ALL {
            for (type1, type2) in [(EShapeSubType::Empty, s), (s, EShapeSubType::Empty)] {
                dispatch.register_collide_shape(type1, type2, |_, _, _, _, _, _, _, _, _, _, _| ());
                dispatch.register_cast_shape(type1, type2, |_, _, _, _, _, _, _, _, _| ());
            }
        }
    }
}

impl CustomShape for EmptyShape {
    fn get_type(&self) -> EShapeType {
        EShapeType::Empty
    }

    fn get_sub_type(&self) -> EShapeSubType {
        EShapeSubType::Empty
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

    fn get_center_of_mass(&self) -> Vec3 {
        self.center_of_mass
    }

    fn get_local_bounds(&self) -> AABox {
        AABox::new(Vec3::zero(), Vec3::zero())
    }

    fn get_mass_properties(&self) -> MassProperties {
        MassProperties { mass: 1.0, inertia: Mat44::identity() }
    }

    fn get_material(&self, _: SubShapeID) -> PhysicsMaterialRef {
        default_physics_material().clone()
    }

    fn get_surface_normal(&self, _: SubShapeID, _: Vec3) -> Vec3 {
        Vec3::zero()
    }

    fn get_submerged_volume(&self, _: Mat44, _: Vec3, _: &Plane) -> SubmergedVolume {
        SubmergedVolume::default()
    }

    fn cast_ray(&self, _: &RayCast, _: SubShapeIDCreator, _: &mut RayCastResult) -> bool {
        false
    }

    fn cast_ray_all(
        &self,
        _: &Shape,
        _: &RayCast,
        _: &RayCastSettings,
        _: SubShapeIDCreator,
        _: &mut CastRayCollector,
        _: ShapeFilterArg,
    ) {
    }

    fn collide_point(
        &self,
        _: &Shape,
        _: Vec3,
        _: SubShapeIDCreator,
        _: &mut CollidePointCollector,
        _: ShapeFilterArg,
    ) {
    }

    fn collide_soft_body_vertices(&self, _: Mat44, _: Vec3, _: &mut [CollideSoftBodyVertex], _: i32) {}

    fn get_triangles_start<'a>(&'a self, _: &AABox, _: Vec3, _: Quat, _: Vec3) -> GetTrianglesContext<'a> {
        GetTrianglesContext::default()
    }

    fn is_valid_scale(&self, _: Vec3) -> bool {
        true
    }

    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.base.save_binary_state(EShapeSubType::Empty, stream)?;
        self.center_of_mass.save_binary_state(stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.base.restore_binary_state(stream)?;
        self.center_of_mass.restore_binary_state(stream)?;
        self.validate().map_err(invalid)
    }
}
