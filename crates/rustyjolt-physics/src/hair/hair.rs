// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![expect(unused_variables)]

use crate::hair::{HairBuffers, HairError, HairShaders};
use crate::{ObjectLayer, PhysicsSystem};
use rustyjolt_compute::{ComputeBuffer, ComputeError, ComputeQueue, ComputeSystem};
use rustyjolt_math::{Float3, Mat44, Quat, RMat44, RVec3};
use std::sync::Arc;

/// Converts the read-back copy of a buffer of render positions with an own format. The second argument is the number of
/// vertices.
pub type RenderPositionsToFloat3 =
    Box<dyn Fn(&dyn ComputeBuffer, usize) -> Result<Vec<Float3>, ComputeError> + Send + Sync>;

/// The hair of one head.
///
/// It collides only with [`ConvexHullShape`](crate::ConvexHullShape)s, also in compound shapes.
pub struct Hair {
    groom: Arc<HairBuffers>,
}

impl Hair {
    /// Creates hair that collides as `layer`.
    pub fn new(groom: Arc<HairBuffers>, position: RVec3, rotation: Quat, layer: ObjectLayer) -> Self {
        todo!()
    }

    /// Creates the buffers. Call it before the first update.
    pub fn init(&mut self, system: &dyn ComputeSystem) -> Result<(), HairError> {
        todo!()
    }

    /// The settings and the buffers that this hair shares. C++: `GetHairSettings`
    pub fn get_groom(&self) -> &Arc<HairBuffers> {
        &self.groom
    }

    /// Moves the hair in the world. The next update sees the movement.
    pub fn set_position(&mut self, position: RVec3) {
        todo!()
    }

    /// Rotates the hair in the world. The next update sees the movement.
    pub fn set_rotation(&mut self, rotation: Quat) {
        todo!()
    }

    /// The transform from the space of the hair to the world.
    pub fn get_world_transform(&self) -> RMat44 {
        todo!()
    }

    /// The next update starts in the modeled pose without velocity.
    pub fn on_teleported(&mut self) {
        todo!()
    }

    /// Uses the vertices of a scalp that the application has skinned. The buffer must have a `Float3` for each vertex, or
    /// the shader `HairSkinRoots` must be replaced.
    pub fn set_scalp_vertices_cb(&mut self, buffer: Arc<dyn ComputeBuffer>) {
        todo!()
    }

    /// Uses the triangles of the application: three `u32` for each, or the shader `HairSkinRoots` must be replaced.
    pub fn set_scalp_triangles_cb(&mut self, buffer: Arc<dyn ComputeBuffer>) {
        todo!()
    }

    /// The transform from the space of the scalp to the hair, for an own buffer of scalp vertices.
    pub fn set_scalp_to_head(&mut self, scalp_to_head: Mat44) {
        todo!()
    }

    /// The application gives the buffer of render positions with [`set_render_positions_cb`](Self::set_render_positions_cb)
    /// and replaces the shader `HairCalculateRenderPositions`. Call it before [`init`](Self::init).
    pub fn override_render_positions_cb(&mut self, to_float3: RenderPositionsToFloat3) {
        todo!()
    }

    /// Sets the buffer for the render positions, see
    /// [`override_render_positions_cb`](Self::override_render_positions_cb).
    pub fn set_render_positions_cb(&mut self, buffer: Arc<dyn ComputeBuffer>) {
        todo!()
    }

    /// Records a step of `delta_time` seconds in `queue`. The caller executes it.
    ///
    /// `joint_matrices` are in the space of the model, one for each of `scalp_inverse_bind_pose`, and `joint_to_hair`
    /// transforms from there to the space of the hair. A groom with skinning needs them; without skinning they are ignored.
    ///
    /// This locks the bodies near the hair for reading.
    #[expect(clippy::too_many_arguments)]
    pub fn update(
        &mut self,
        delta_time: f32,
        joint_to_hair: Mat44,
        joint_matrices: Option<&[Mat44]>,
        system: &PhysicsSystem,
        shaders: &HairShaders,
        compute_system: &dyn ComputeSystem,
        queue: &mut dyn ComputeQueue,
    ) -> Result<(), HairError> {
        todo!()
    }

    /// The vertices of the scalp after skinning. `None` when the hair is not attached to a scalp.
    pub fn get_scalp_vertices_cb(&self) -> Option<&Arc<dyn ComputeBuffer>> {
        todo!()
    }

    /// The triangles of the scalp. `None` when the hair is not attached to a scalp.
    pub fn get_scalp_triangles_cb(&self) -> Option<&Arc<dyn ComputeBuffer>> {
        todo!()
    }

    /// `HairPosition` for each vertex, in the order of [`HairBuffers`]. `None` before [`init`](Self::init), as below.
    pub fn get_positions_cb(&self) -> Option<&Arc<dyn ComputeBuffer>> {
        todo!()
    }

    /// `HairVelocity` for each vertex, in the order of [`HairBuffers`].
    pub fn get_velocities_cb(&self) -> Option<&Arc<dyn ComputeBuffer>> {
        todo!()
    }

    /// The grid: a `Float4` with velocity and density for each cell.
    pub fn get_velocity_and_density_cb(&self) -> Option<&Arc<dyn ComputeBuffer>> {
        todo!()
    }

    /// A `Float3` for each of `render_vertices`, or the buffer of the application.
    pub fn get_render_positions_cb(&self) -> Option<&Arc<dyn ComputeBuffer>> {
        todo!()
    }
}
