// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The run-time data of a soft body. C++: `SoftBodyMotionProperties`; mass, damping, velocity and sleeping stay
//! where rigid bodies have them.

use crate::bits::invalid;
use crate::soft_body::layout::Layout;
use crate::soft_body::{Face, SoftBodyCreationSettings, SoftBodySharedSettings, SoftBodyVertex};
use crate::*;
use rustyjolt_geometry::AABox;
use rustyjolt_math::{Mat44, Quat, RMat44, Vec3, square};
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::Result;
use std::sync::Arc;

/// The state of a rod.
#[derive(Clone, Copy, Debug)]
pub(crate) struct RodState {
    pub rotation: Quat,
    pub angular_velocity: Vec3,
}

/// The skinned pose of a vertex.
#[derive(Clone, Copy, Debug)]
pub(crate) struct SkinState {
    pub previous_position: Vec3,
    pub position: Vec3,
    pub normal: Vec3,
}

impl Default for SkinState {
    fn default() -> Self {
        Self { previous_position: Vec3::zero(), position: Vec3::nan(), normal: Vec3::nan() }
    }
}

/// The state of a soft body, which its [`SoftBodyShape`](super::SoftBodyShape) holds.
///
/// [`BodyRef::get_soft_body`] gives a snapshot: later changes make a new copy. Keep it only for a short time, or the
/// next write copies all vertices.
#[derive(Clone)]
pub struct SoftBodyMotionProperties {
    pub(crate) settings: Arc<SoftBodySharedSettings>,
    pub(crate) layout: Arc<Layout>,
    pub(crate) vertices: Vec<SoftBodyVertex>,
    pub(crate) rod_states: Vec<RodState>,
    /// Empty, or one for each vertex.
    pub(crate) skin_state: Vec<SkinState>,
    pub(crate) skin_state_transform: RMat44,
    pub(crate) local_bounds: AABox,
    pub(crate) local_predicted_bounds: AABox,
    pub(crate) num_iterations: u32,
    pub(crate) pressure: f32,
    pub(crate) vertex_radius: f32,
    pub(crate) skinned_max_distance_multiplier: f32,
    pub(crate) update_position: bool,
    pub(crate) faces_double_sided: bool,
    pub(crate) enable_skin_constraints: bool,
    pub(crate) skin_state_previous_position_valid: bool,
    pub(crate) need_contact_callback: bool,
}

impl SoftBodyMotionProperties {
    /// Without vertices, before [`Self::initialize`]. Not the public `Default`: a user could then leave a body without
    /// groups, with `mem::take`.
    pub(crate) fn default() -> Self {
        Self {
            settings: Arc::default(),
            layout: Arc::default(),
            vertices: Vec::new(),
            rod_states: Vec::new(),
            skin_state: Vec::new(),
            skin_state_transform: RMat44::identity(),
            local_bounds: AABox::default(),
            local_predicted_bounds: AABox::default(),
            num_iterations: 5,
            pressure: 0.0,
            vertex_radius: 0.0,
            skinned_max_distance_multiplier: 1.0,
            update_position: true,
            faces_double_sided: false,
            enable_skin_constraints: true,
            skin_state_previous_position_valid: false,
            need_contact_callback: false,
        }
    }
}

impl SoftBodyMotionProperties {
    /// The settings must be those of a creation that passed its checks. As C++, the local bounds keep the old ones.
    pub(crate) fn initialize(&mut self, creation: &SoftBodyCreationSettings, settings: Arc<SoftBodySharedSettings>) {
        self.layout = Arc::new(Layout::new(&settings));
        self.num_iterations = creation.num_iterations;
        self.pressure = creation.pressure;
        self.update_position = creation.update_position;
        self.faces_double_sided = creation.faces_double_sided;
        self.vertex_radius = creation.vertex_radius;

        let rotation =
            if creation.make_rotation_identity { Mat44::rotation(creation.rotation) } else { Mat44::identity() };
        self.vertices.clear();
        for v in &settings.vertices {
            let position = rotation * Vec3::from(v.position);
            let velocity = rotation.multiply_3x3(Vec3::from(v.velocity));
            self.vertices.push(SoftBodyVertex::new(position, velocity, v.inv_mass));
            self.local_bounds.encapsulate(position);
        }

        // As C++, new settings without rods or without skinned vertices keep the old states
        if !settings.rod_stretch_shear_constraints.is_empty() {
            let rotation = rotation.get_quaternion();
            let rods = settings.rod_stretch_shear_constraints.iter();
            let angular_velocity = Vec3::zero();
            self.rod_states = rods.map(|r| RodState { rotation: rotation * r.bishop, angular_velocity }).collect();
        }
        if !settings.skinned_constraints.is_empty() {
            self.skin_state.resize(settings.vertices.len(), SkinState::default());
        }

        self.local_predicted_bounds = self.local_bounds;
        self.settings = settings;
    }

    /// The mass and inertia of the vertices, `None` when a vertex is kinematic: then both are infinite.
    pub(crate) fn calculate_mass_properties(&self) -> Option<MassProperties> {
        let mut mp = MassProperties::default();
        for v in &self.vertices {
            // As C++, also an inverse mass that is not a number is kinematic
            if v.inv_mass > 0.0 {
                let (pos, mass) = (v.position, 1.0 / v.inv_mass);
                mp.mass += mass;
                for i in 0..3 {
                    mp.inertia[(i, i)] += mass * (square(pos[(i + 1) % 3]) + square(pos[(i + 2) % 3]));
                }
                for i in 0..3 {
                    for j in (0..3).filter(|&j| j != i) {
                        mp.inertia[(i, j)] -= mass * pos[i] * pos[j];
                    }
                }
            } else {
                return None;
            }
        }
        Some(mp)
    }

    /// The shared settings.
    pub fn get_settings(&self) -> &Arc<SoftBodySharedSettings> {
        &self.settings
    }

    /// The vertices.
    pub fn get_vertices(&self) -> &[SoftBodyVertex] {
        &self.vertices
    }

    /// The vertices, to change them.
    pub fn get_vertices_mut(&mut self) -> &mut [SoftBodyVertex] {
        &mut self.vertices
    }

    /// A vertex.
    pub fn get_vertex(&self, index: u32) -> &SoftBodyVertex {
        &self.vertices[index as usize]
    }

    /// A vertex, to change it.
    pub fn get_vertex_mut(&mut self, index: u32) -> &mut SoftBodyVertex {
        &mut self.vertices[index as usize]
    }

    /// The rotation of a rod, relative to the body.
    pub fn get_rod_rotation(&self, index: u32) -> Quat {
        self.rod_states[index as usize].rotation
    }

    /// Changes the rotation of a rod.
    pub fn set_rod_rotation(&mut self, index: u32, rotation: Quat) {
        self.rod_states[index as usize].rotation = rotation;
    }

    /// The angular velocity of a rod, relative to the body.
    pub fn get_rod_angular_velocity(&self, index: u32) -> Vec3 {
        self.rod_states[index as usize].angular_velocity
    }

    /// Changes the angular velocity of a rod.
    pub fn set_rod_angular_velocity(&mut self, index: u32, velocity: Vec3) {
        self.rod_states[index as usize].angular_velocity = velocity;
    }

    /// The materials of the faces.
    pub fn get_materials(&self) -> &[Option<PhysicsMaterialRef>] {
        &self.settings.materials
    }

    /// The faces.
    pub fn get_faces(&self) -> &[Face] {
        &self.settings.faces
    }

    /// A face.
    pub fn get_face(&self, index: u32) -> &Face {
        &self.settings.faces[index as usize]
    }

    /// The number of solver iterations.
    pub fn get_num_iterations(&self) -> u32 {
        self.num_iterations
    }

    /// Changes the number of iterations, which must not be 0.
    pub fn set_num_iterations(&mut self, num_iterations: u32) {
        debug_assert!(num_iterations > 0);
        self.num_iterations = num_iterations;
    }

    /// n * R * T of the ideal gas in the body.
    pub fn get_pressure(&self) -> f32 {
        self.pressure
    }

    /// Changes the pressure.
    pub fn set_pressure(&mut self, pressure: f32) {
        self.pressure = pressure;
    }

    /// If the body moves with its vertices.
    pub fn get_update_position(&self) -> bool {
        self.update_position
    }

    /// Changes if the body moves with its vertices.
    pub fn set_update_position(&mut self, update_position: bool) {
        self.update_position = update_position;
    }

    /// If queries see both sides of the faces.
    pub fn get_faces_double_sided(&self) -> bool {
        self.faces_double_sided
    }

    /// Changes if queries see both sides of the faces.
    pub fn set_faces_double_sided(&mut self, double_sided: bool) {
        self.faces_double_sided = double_sided;
    }

    /// If the skin constraints are used.
    pub fn get_enable_skin_constraints(&self) -> bool {
        self.enable_skin_constraints
    }

    /// Turns the skin constraints on or off.
    pub fn set_enable_skin_constraints(&mut self, enable: bool) {
        self.enable_skin_constraints = enable;
    }

    /// The factor for the maximum distance of the skin constraints.
    pub fn get_skinned_max_distance_multiplier(&self) -> f32 {
        self.skinned_max_distance_multiplier
    }

    /// Changes the factor for the maximum distance.
    pub fn set_skinned_max_distance_multiplier(&mut self, multiplier: f32) {
        self.skinned_max_distance_multiplier = multiplier;
    }

    /// The size of the particles.
    pub fn get_vertex_radius(&self) -> f32 {
        self.vertex_radius
    }

    /// Changes the size of the particles.
    pub fn set_vertex_radius(&mut self, vertex_radius: f32) {
        debug_assert!(vertex_radius >= 0.0);
        self.vertex_radius = vertex_radius;
    }

    /// The bounding box of the vertices.
    pub fn get_local_bounds(&self) -> AABox {
        self.local_bounds
    }

    /// The volume inside the faces.
    pub fn get_volume(&self) -> f32 {
        self.get_volume_times_six() / 6.0
    }

    pub(crate) fn get_volume_times_six(&self) -> f32 {
        let mut six_volume = 0.0;
        for f in &self.settings.faces {
            let [x1, x2, x3] = f.vertex.map(|v| self.vertices[v as usize].position);
            // The origin is the center of the bounding box, which gives good accuracy
            six_volume += x1.cross(x2).dot(x3);
        }
        six_volume
    }

    /// The transform of the skinned positions to world space.
    pub fn get_skinned_vertex_transform(&self) -> RMat44 {
        self.skin_state_transform
    }

    /// The skinned position of a vertex before the last [`skin_vertices`](Self::skin_vertices).
    /// Panics if the body has no skinned constraints.
    /// C++: `SoftBodyMotionProperties::GetSkinnedVertexPreviousPositions`.
    pub fn get_skinned_vertex_previous_position(&self, vertex: u32) -> Vec3 {
        self.skin_state[vertex as usize].previous_position
    }

    /// The skinned position of a vertex. Panics if the body has no skinned constraints.
    /// C++: `SoftBodyMotionProperties::GetSkinnedVertexPositions`.
    pub fn get_skinned_vertex_position(&self, vertex: u32) -> Vec3 {
        self.skin_state[vertex as usize].position
    }

    /// The skinned normal of a vertex. Panics if the body has no skinned constraints.
    /// C++: `SoftBodyMotionProperties::GetSkinnedVertexNormals`.
    pub fn get_skinned_vertex_normal(&self, vertex: u32) -> Vec3 {
        self.skin_state[vertex as usize].normal
    }

    /// Asks for [`on_soft_body_contact_added`](super::SoftBodyContactListener::on_soft_body_contact_added) after the
    /// next update.
    pub fn request_contact_callback(&mut self) {
        self.need_contact_callback = true;
    }

    /// The part of the state of a body after that of a rigid body. The inverse masses, the pressure, the number of
    /// iterations and the transform of the skinned positions are not in it.
    pub(crate) fn save_state(&self, stream: &mut StateRecorder) -> Result<()> {
        for v in &self.vertices {
            v.position.save_binary_state(stream)?;
            v.velocity.save_binary_state(stream)?;
        }
        for r in &self.rod_states {
            r.rotation.save_binary_state(stream)?;
            r.angular_velocity.save_binary_state(stream)?;
        }
        for s in &self.skin_state {
            s.previous_position.save_binary_state(stream)?;
            s.position.save_binary_state(stream)?;
            s.normal.save_binary_state(stream)?;
        }
        for bounds in [self.local_bounds, self.local_predicted_bounds] {
            bounds.min.save_binary_state(stream)?;
            bounds.max.save_binary_state(stream)?;
        }
        Ok(())
    }

    /// Restores what [`Self::save_state`] saved. The stream has no counts: the body must have the same settings. `Err`
    /// also for a position, velocity or bounds that are not finite. After an error `self` is partly restored.
    pub(crate) fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        let stream = &mut StreamIn::without_factory(stream);
        for v in &mut self.vertices {
            v.position.restore_binary_state(stream)?;
            v.velocity.restore_binary_state(stream)?;
        }
        for r in &mut self.rod_states {
            r.rotation.restore_binary_state(stream)?;
            r.angular_velocity.restore_binary_state(stream)?;
        }
        for s in &mut self.skin_state {
            s.previous_position.restore_binary_state(stream)?;
            s.position.restore_binary_state(stream)?;
            s.normal.restore_binary_state(stream)?;
        }
        for bounds in [&mut self.local_bounds, &mut self.local_predicted_bounds] {
            bounds.min.restore_binary_state(stream)?;
            bounds.max.restore_binary_state(stream)?;
        }
        // The skin states can be not a number without a fault
        let finite = |v: Vec3| (0..3).all(|i| v[i].is_finite());
        let bounds = [self.local_bounds, self.local_predicted_bounds];
        if !self.vertices.iter().all(|v| finite(v.position) && finite(v.velocity))
            || !bounds.iter().all(|b| finite(b.min) && finite(b.max))
        {
            return Err(invalid("A vertex or the bounds of a soft body are not finite"));
        }
        Ok(())
    }
}
