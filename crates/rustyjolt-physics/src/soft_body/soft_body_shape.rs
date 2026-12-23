// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! C++: `SoftBodyShape`.

#![expect(unused_variables)] // S6

use crate::bits::invalid;
use crate::soft_body::SoftBodyMotionProperties;
use crate::*;
use rustyjolt_core::sync::{RwLock, RwLockReadGuard, RwLockWriteGuard};
use rustyjolt_geometry::{AABox, Plane};
use rustyjolt_math::{Mat44, Quat, Vec3};
use rustyjolt_stream::StreamIn;
use std::io::Result;
use std::ops::{Deref, DerefMut};
use std::sync::{Arc, PoisonError};

/// The shape of a soft body: its faces at the positions of its vertices. Only the creation of a soft body makes it.
///
/// A query takes a snapshot, so that it can use the shape while the body changes, also after the body is destroyed.
pub struct SoftBodyShape {
    base: ShapeBase,
    state: RwLock<Arc<SoftBodyMotionProperties>>,
}

/// Write access to a soft body. The first change copies the data if there is a snapshot of it.
///
/// While it exists, this thread must not read the shape of the body again, for example its bounds: it would wait
/// forever. Do not call code of the user with it.
pub struct SoftBodyMut<'a>(RwLockWriteGuard<'a, Arc<SoftBodyMotionProperties>>);

impl Deref for SoftBodyMut<'_> {
    type Target = SoftBodyMotionProperties;

    fn deref(&self) -> &SoftBodyMotionProperties {
        &self.0
    }
}

impl DerefMut for SoftBodyMut<'_> {
    fn deref_mut(&mut self) -> &mut SoftBodyMotionProperties {
        Arc::make_mut(&mut self.0)
    }
}

impl SoftBodyShape {
    pub(crate) fn new(motion: SoftBodyMotionProperties) -> Self {
        Self { base: ShapeBase::default(), state: RwLock::new(Arc::new(motion)) }
    }

    /// For [`Shape::restore_from_binary_state`], which fails: the data of a soft body is not in its shape.
    pub(crate) fn empty() -> Self {
        Self::new(SoftBodyMotionProperties::default())
    }

    fn read(&self) -> RwLockReadGuard<'_, Arc<SoftBodyMotionProperties>> {
        self.state.read().unwrap_or_else(PoisonError::into_inner)
    }

    /// The state now.
    pub fn snapshot(&self) -> Arc<SoftBodyMotionProperties> {
        self.read().clone()
    }

    pub(crate) fn write(&self) -> SoftBodyMut<'_> {
        SoftBodyMut(self.state.write().unwrap_or_else(PoisonError::into_inner))
    }

    /// Replaces the state.
    pub(crate) fn set_state(&self, motion: SoftBodyMotionProperties) {
        *self.write().0 = Arc::new(motion);
    }

    /// The number of bits of a [`SubShapeID`] for a face. No faces give 32, as in C++.
    pub fn get_sub_shape_id_bits(&self) -> u32 {
        32 - (self.read().get_faces().len() as u32).wrapping_sub(1).leading_zeros()
    }

    /// The face of a sub shape. S6.
    pub fn get_face_index(&self, id: SubShapeID) -> u32 {
        todo!()
    }

    pub(crate) fn register(dispatch: &mut CollisionDispatch) {
        // S6
    }
}

impl CustomShape for SoftBodyShape {
    fn get_type(&self) -> EShapeType {
        EShapeType::SoftBody
    }

    fn get_sub_type(&self) -> EShapeSubType {
        EShapeSubType::SoftBody
    }

    fn base(&self) -> &ShapeBase {
        &self.base
    }

    fn base_mut(&mut self) -> &mut ShapeBase {
        &mut self.base
    }

    fn get_local_bounds(&self) -> AABox {
        self.read().get_local_bounds()
    }

    fn get_sub_shape_id_bits_recursive(&self) -> u32 {
        self.get_sub_shape_id_bits()
    }

    fn get_inner_radius(&self) -> f32 {
        0.0
    }

    fn get_mass_properties(&self) -> MassProperties {
        MassProperties::default()
    }

    fn get_volume(&self) -> f32 {
        self.read().get_volume()
    }

    fn get_stats(&self) -> Stats {
        Stats { size_bytes: size_of::<Self>(), num_triangles: self.read().get_faces().len() as u32 }
    }

    fn get_material(&self, id: SubShapeID) -> PhysicsMaterialRef {
        todo!()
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

    // As C++, a soft body does not collide with the vertices of another one
    fn collide_soft_body_vertices(
        &self,
        center_of_mass_transform: Mat44,
        scale: Vec3,
        vertices: &mut [CollideSoftBodyVertex],
        colliding_shape_index: i32,
    ) {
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

    fn restore_binary_state(&mut self, _stream: &mut StreamIn) -> Result<()> {
        Err(invalid("The shape of a soft body cannot be restored: create the soft body"))
    }
}
