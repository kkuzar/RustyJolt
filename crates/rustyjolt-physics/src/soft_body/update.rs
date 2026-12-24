// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The update of one soft body. C++: `SoftBodyUpdateContext`, `ParallelUpdate` and `CustomUpdate`.

mod states;
#[cfg(all(test, not(loom)))]
mod tests;

pub(crate) use states::EStatus;

use crate::soft_body::collision_response::*;
use crate::soft_body::motion_properties::RodState;
use crate::soft_body::positions::{AllChunks, Chunk, FlatStorage, OneChunk, Positions};
use crate::soft_body::solver::{
    ConstraintContext, Forces, apply_pressure, integrate_rods, integrate_vertices, process_group, update_velocities,
};
use crate::soft_body::*;
use crate::*;
use rustyjolt_core::sync::{Mutex, MutexGuard};
use rustyjolt_math::{Quat, RMat44, Vec3, square};
use states::{States, VERTEX_COLLISION_BATCH, Work};
use std::ops::Range;
use std::sync::{Arc, OnceLock, PoisonError};

/// Locks, also after a panic in a callback.
fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(PoisonError::into_inner)
}

/// A soft body in one collision step.
///
/// The threads work on data that only the update has. The last one writes the result to the shape at once, so a panic in
/// a callback leaves no half of a step. No lock is held during a callback for the contacts.
pub(crate) struct SoftBodyUpdate {
    pub body_id: BodyID,
    /// At the start of the update.
    motion: Arc<SoftBodyMotionProperties>,
    pub center_of_mass_transform: RMat44,
    forces: Forces,
    displacement_due_to_gravity: Vec3,
    delta_time: f32,
    sub_step_delta_time: f32,
    /// If one thread at a time works on the constraints, so that the positions need no chunks.
    is_flat: bool,
    states: States,
    /// What the soft body can hit, until the first iteration takes it.
    bodies: OnceLock<CollidingBodies>,
    /// The vertices of each batch that hit a shape. No two threads use one lock.
    planes: Vec<Mutex<Vec<VertexHit>>>,
    /// The sensors that a vertex is in.
    touched_sensors: Mutex<Vec<u32>>,
    solver: OnceLock<Solver>,
    output: OnceLock<Output>,
}

/// Made after the collisions.
struct Solver {
    storage: Storage,
    serial: Mutex<Serial>,
}

/// The positions and the rotations of the rods.
enum Storage {
    Flat(Mutex<FlatStorage>),
    /// See [`Layout::chunks`](super::layout::Layout::chunks). The first thread that needs a chunk makes it, so that the
    /// parallel groups share this work.
    Chunks(Box<[Mutex<Option<Box<Chunk>>>]>),
}

struct Output {
    velocity_changes: Vec<(BodyID, Vec3, Vec3)>,
    delta_position: Vec3,
    can_sleep: ECanSleep,
}

/// The work of one thread. `finish` gets the result of the last iteration.
struct UpdateWork<'a, F> {
    update: &'a SoftBodyUpdate,
    finish: F,
}

impl SoftBodyUpdate {
    /// `gravity` is that of the system. C++: `InitializeUpdateContext`.
    pub fn new(soft_body: BodyRef, gravity: Vec3, delta_time: f32) -> Self {
        let motion = soft_body.get_soft_body().expect("only soft bodies have this update");
        let center_of_mass_transform = soft_body.get_center_of_mass_transform();
        let gravity = center_of_mass_transform.multiply_3x3_transposed(soft_body.get_gravity_factor() * gravity);
        let iterations = motion.num_iterations as f32;
        let sub_step_delta_time = delta_time / iterations;
        let num_parallel_groups = (motion.layout.rods.len() as u32).saturating_sub(1);
        let output = OnceLock::new();
        if motion.vertices.is_empty() {
            // The update is done
            let (velocity_changes, delta_position, can_sleep) = (Vec::new(), Vec3::zero(), ECanSleep::CannotSleep);
            let _ = output.set(Output { velocity_changes, delta_position, can_sleep });
        }
        Self {
            body_id: soft_body.get_id(),
            center_of_mass_transform,
            forces: Forces {
                gravity,
                force: soft_body.get_accumulated_force(),
                linear_damping: soft_body.get_linear_damping(),
            },
            // The integrator changes the velocity before the position, so this is Sum(i * g * dt^2, i = 0..n) and not
            // 0.5 * g * dt^2
            displacement_due_to_gravity: (0.5
                * iterations
                * motion.num_iterations.wrapping_add(1) as f32
                * square(sub_step_delta_time))
                * gravity,
            delta_time,
            sub_step_delta_time,
            is_flat: num_parallel_groups == 0,
            states: States::new(motion.vertices.len() as u32, num_parallel_groups, motion.num_iterations),
            bodies: OnceLock::new(),
            planes: motion.vertices.chunks(VERTEX_COLLISION_BATCH as usize).map(|_| Mutex::default()).collect(),
            touched_sensors: Mutex::default(),
            solver: OnceLock::new(),
            output,
            motion,
        }
    }

    /// Finds the bodies that the soft body can hit, see [`determine_colliding_shapes`]. Before the first
    /// [`Self::parallel_update`].
    pub fn determine_colliding_shapes(&self, search: &CollisionSearch, read: &mut ReadBodies) {
        let bodies = determine_colliding_shapes(search, &self.motion, read);
        self.states.set_num_sensors(bodies.sensors.len() as u32);
        let _ = self.bodies.set(bodies);
    }

    /// Does a part of the work. Many threads can call it. The last part writes the state of the shape, calls the
    /// listener and writes the velocities and the sleep timer of the body.
    ///
    /// The thread that makes new work possible gets [`EStatus::DidWork`], so it must call this again. After a panic in
    /// the listener the other threads get [`EStatus::NoWork`] forever.
    pub fn parallel_update(
        &self,
        soft_body: BodyStep,
        context: Option<StepContext>,
        listener: Option<&dyn SoftBodyContactListener>,
        settings: &PhysicsSettings,
    ) -> EStatus {
        let finish = |motion, bodies| self.write_back(motion, bodies, soft_body, context, listener, settings);
        self.states.advance(&UpdateWork { update: self, finish })
    }

    fn solver(&self) -> &Solver {
        self.solver.get().expect("the first iteration makes it")
    }

    fn output(&self) -> &Output {
        self.output.get().expect("the update is done")
    }

    /// After [`EStatus::Done`]: what to add to the linear and angular velocity of the bodies that were hit, in world
    /// space, in the order of the broad phase. C++: `UpdateRigidBodyVelocities`.
    pub fn get_velocity_changes(&self) -> &[(BodyID, Vec3, Vec3)] {
        &self.output().velocity_changes
    }

    /// After [`EStatus::Done`]: how far the body moves, in world space.
    pub fn get_delta_position(&self) -> Vec3 {
        self.output().delta_position
    }

    /// After [`EStatus::Done`].
    pub fn get_can_sleep(&self) -> ECanSleep {
        self.output().can_sleep
    }

    fn context(&self, next_iteration: u32) -> ConstraintContext<'_> {
        ConstraintContext { motion: &self.motion, sub_step_delta_time: self.sub_step_delta_time, next_iteration }
    }

    /// Before the first iteration.
    fn make_solver(&self) -> Solver {
        let motion = &*self.motion;
        let rods = motion.rod_states.iter().map(|r| r.rotation);
        let storage = if self.is_flat {
            Storage::Flat(Mutex::new(FlatStorage::new(&motion.vertices, rods.collect())))
        } else {
            Storage::Chunks(motion.layout.chunks.iter().map(|_| Mutex::default()).collect())
        };

        let mut serial = Serial {
            hits: self.planes.iter().flat_map(|batch| std::mem::take(&mut *lock(batch))).collect(),
            angular_velocities: motion.rod_states.iter().map(|r| r.angular_velocity).collect(),
            previous_rotations: vec![Quat::identity(); motion.rod_states.len()],
            bodies: self.bodies.get().cloned().unwrap_or_default(),
            need_contact_callback: motion.need_contact_callback,
        };
        for i in std::mem::take(&mut *lock(&self.touched_sensors)) {
            serial.bodies.sensors[i as usize].has_contact = true;
            serial.need_contact_callback = true;
        }
        Solver { storage, serial: Mutex::new(serial) }
    }

    /// A chunk with the state from the start of the update.
    fn make_chunk(&self, index: usize) -> Box<Chunk> {
        let motion = &*self.motion;
        let layout = &*motion.layout;
        let mut rods = layout.rods.get(index).map_or(0..0, |r| r.start as usize..r.end as usize);
        if index + 1 == layout.rods.len() {
            rods.end = motion.rod_states.len(); // See `AllChunks`
        }
        let mut chunk = Box::new(Chunk::new(motion.rod_states[rods].iter().map(|r| r.rotation).collect()));
        for (&v, slot) in layout.chunks[index].iter().zip(0..) {
            chunk.set_vertex(slot, &motion.vertices[v as usize]);
        }
        chunk
    }

    /// The end of iteration `next_iteration - 1`, if there is one, and then the start of the next one. After the last
    /// one the result is the new state.
    fn run_alone(&self, solver: &Solver, next_iteration: u32, is_last: bool) -> Option<SoftBodyMotionProperties> {
        let serial = &mut lock(&solver.serial);
        match &solver.storage {
            Storage::Flat(flat) => {
                let flat = &mut *lock(flat);
                let result = self.run_alone_with(&mut flat.as_flat(), serial, next_iteration, is_last, |flat| {
                    update_velocities(&self.context(next_iteration), flat.reborrow());
                });
                if !is_last {
                    integrate_vertices(&self.context(next_iteration), &self.forces, flat.as_flat());
                }
                result
            }
            Storage::Chunks(chunks) => {
                // The threads of the parallel groups do the others
                let num_parallel = self.motion.layout.rods.len() - 1;
                let integrate = |chunk: &mut Chunk| {
                    integrate_vertices(&self.context(next_iteration), &self.forces, chunk.as_flat());
                };
                let has_pressure = self.motion.pressure > 0.0;
                if next_iteration == 0 && self.motion.rod_states.is_empty() && !has_pressure {
                    // Nothing else to do before the first iteration
                    for (chunk, i) in chunks.iter().zip(0..).skip(num_parallel) {
                        integrate(lock(chunk).get_or_insert_with(|| self.make_chunk(i)));
                    }
                    return None;
                }
                let mut chunks: Vec<_> = chunks.iter().map(lock).collect();
                let chunks = chunks.iter_mut().zip(0..);
                let chunks = chunks.map(|(chunk, i)| &mut **chunk.get_or_insert_with(|| self.make_chunk(i))).collect();
                let positions = &mut AllChunks { chunks, rods: &self.motion.layout.rods };
                let result = self.run_alone_with(positions, serial, next_iteration, is_last, |positions| {
                    for chunk in &mut positions.chunks {
                        update_velocities(&self.context(next_iteration), chunk.as_flat());
                    }
                });
                if !is_last {
                    positions.chunks[num_parallel..].iter_mut().for_each(|chunk| integrate(chunk));
                }
                result
            }
        }
    }

    fn run_alone_with<P: Positions>(
        &self,
        positions: &mut P,
        serial: &mut Serial,
        next_iteration: u32,
        is_last: bool,
        update_velocities: impl FnOnce(&mut P),
    ) -> Option<SoftBodyMotionProperties> {
        let motion = &*self.motion;
        let context = &self.context(next_iteration);
        if next_iteration > 0 {
            process_group(context, motion.layout.rods.len() as u32 - 1, positions);
            apply_collision_constraints(context, self.forces.gravity, positions, serial);
        }
        if is_last || motion.pressure > 0.0 {
            update_velocities(positions);
        }
        if !is_last {
            apply_pressure(context, positions);
            integrate_rods(
                context,
                &self.forces,
                positions,
                &serial.angular_velocities,
                &mut serial.previous_rotations,
            );
            return None;
        }

        // The others keep the contacts of continuous collision detection
        let vertices = motion.vertices.iter().zip(0..).map(|(v, i)| {
            let address = P::address(&motion.layout.address, i);
            SoftBodyVertex { position: positions.get(address).into(), velocity: positions.get_velocity(address), ..*v }
        });
        let mut vertices: Vec<_> = vertices.collect();
        for hit in &serial.hits {
            let v = &mut vertices[hit.vertex as usize];
            (v.collision_plane, v.colliding_shape_index) = (hit.plane, hit.shape);
            v.has_contact |= hit.has_contact;
        }
        let rods = serial.angular_velocities.iter().zip(0..);
        let rods = rods.map(|(&angular_velocity, i)| RodState { rotation: positions.get_rod(i), angular_velocity });
        Some(SoftBodyMotionProperties {
            settings: motion.settings.clone(),
            layout: motion.layout.clone(),
            vertices,
            rod_states: rods.collect(),
            skin_state: motion.skin_state.clone(),
            need_contact_callback: serial.need_contact_callback,
            ..*motion
        })
    }

    /// C++: `UpdateSoftBodyState`.
    fn write_back(
        &self,
        mut motion: SoftBodyMotionProperties,
        mut bodies: CollidingBodies,
        soft_body: BodyStep,
        context: Option<StepContext>,
        listener: Option<&dyn SoftBodyContactListener>,
        settings: &PhysicsSettings,
    ) {
        let shape = soft_body.get_shape().as_soft_body().expect("a soft body has its shape");
        if let Some(listener) = listener.filter(|_| motion.need_contact_callback) {
            for i in (0..bodies.sensors.len()).rev() {
                if !bodies.sensors[i].has_contact {
                    bodies.sensors.swap_remove(i);
                }
            }
            // The listener can also read the vertices of the body
            shape.set_state(motion.clone());
            let manifold = SoftBodyManifold::new(&motion.vertices, &bodies.shapes, &bodies.sensors);
            listener.on_soft_body_contact_added(context, *soft_body, &manifold);
            motion.need_contact_callback = false;
        }

        let transform = self.center_of_mass_transform;
        let displacement = self.displacement_due_to_gravity;
        let (delta_position, can_sleep) =
            update_soft_body_state(&mut motion, soft_body, transform, displacement, self.delta_time, settings);
        shape.set_state(motion);

        let hit = bodies.shapes.iter().filter(|shape| shape.update_velocities);
        let velocity_changes = hit
            .map(|s| {
                let linear = transform.multiply_3x3(s.linear_velocity - s.original_linear_velocity);
                (s.body_id, linear, transform.multiply_3x3(s.angular_velocity - s.original_angular_velocity))
            })
            .collect();
        let _ = self.output.set(Output { velocity_changes, delta_position, can_sleep });
    }
}

impl<F: Fn(SoftBodyMotionProperties, CollidingBodies)> Work for UpdateWork<'_, F> {
    fn collide_vertices(&self, vertices: Range<u32>) {
        let update = self.update;
        let Some(bodies) = update.bodies.get() else { return };
        if bodies.shapes.is_empty() {
            return;
        }
        let none =
            CollideSoftBodyVertex { largest_penetration: -f32::MAX, colliding_shape_index: -1, ..Default::default() };
        let mut batch = [none; VERTEX_COLLISION_BATCH as usize];
        let batch = &mut batch[..vertices.len()];
        for (to, v) in batch.iter_mut().zip(&update.motion.vertices[vertices.start as usize..]) {
            (to.position, to.inv_mass) = (v.position, v.inv_mass);
        }
        determine_collision_planes(&bodies.shapes, batch);
        let slot = &update.planes[(vertices.start / VERTEX_COLLISION_BATCH) as usize];
        let hits = batch.iter().zip(vertices).filter(|(v, _)| v.colliding_shape_index >= 0);
        let mut hit = Vec::with_capacity(batch.len());
        hit.extend(hits.map(|(v, vertex)| VertexHit {
            vertex,
            plane: v.collision_plane,
            shape: v.colliding_shape_index,
            has_contact: false,
        }));
        *lock(slot) = hit;
    }

    fn collide_sensor(&self, sensor: u32) {
        let update = self.update;
        let Some(bodies) = update.bodies.get() else { return };
        if determine_sensor_collision(&bodies.sensors[sensor as usize], &update.motion.vertices) {
            lock(&update.touched_sensors).push(sensor);
        }
    }

    fn start(&self) {
        let solver = self.update.solver.get_or_init(|| self.update.make_solver());
        self.update.run_alone(solver, 0, false);
    }

    fn process_group(&self, group: u32, next_iteration: u32) {
        let update = self.update;
        let context = &update.context(next_iteration);
        match &update.solver().storage {
            Storage::Flat(flat) => {
                process_group(context, group, &mut lock(flat).as_flat());
            }
            Storage::Chunks(chunks) => {
                let first_rod = update.motion.layout.rods[group as usize].start;
                let chunk = &mut lock(&chunks[group as usize]);
                let chunk = &mut **chunk.get_or_insert_with(|| update.make_chunk(group as usize));
                integrate_vertices(context, &update.forces, chunk.as_flat());
                process_group(context, group, &mut OneChunk { chunk, first_rod });
            }
        }
    }

    fn finish_iteration(&self, next_iteration: u32, is_last: bool) {
        let solver = self.update.solver();
        if let Some(motion) = self.update.run_alone(solver, next_iteration, is_last) {
            let bodies = std::mem::take(&mut lock(&solver.serial).bodies);
            (self.finish)(motion, bodies);
        }
    }
}

impl PhysicsSystem {
    /// Simulates one soft body, which is not added or does not take part in the step. The body does not go to sleep.
    ///
    /// A listener gets `None` for the context. The bodies that it gets are locked, so a function that locks a body, also
    /// a query of the narrow phase, panics in it. C++ allows such queries. Instead, let the listener keep the IDs and the
    /// points of the contacts, and do the queries after this function returns.
    ///
    /// Other threads can use the body at the same time, but this function replaces the state of the soft body at its end.
    /// Then all changes since the start are lost: of the vertices, of settings as the pressure, and by `restore_state`.
    /// An error is returned when it is not a soft body or when `delta_time` is not positive.
    /// C++: `SoftBodyMotionProperties::CustomUpdate`.
    pub fn custom_update_soft_body(&self, id: BodyID, delta_time: f32) -> Result<(), SoftBodyError> {
        const NAME: &str = "PhysicsSystem::custom_update_soft_body";
        let error = |text: &'static str| SoftBodyError(text.into());
        if !(delta_time > 0.0 && delta_time.is_finite()) {
            return Err(error("The time of the update is not positive"));
        }
        let listener = self.get_soft_body_contact_listener();
        let sim_shape_filter = self.get_sim_shape_filter();
        let locks = self.get_body_lock_interface();
        let missing = || error("There is no soft body with this ID");
        let (update, layer) = {
            let lock = locks.read_for(NAME, id).ok_or_else(missing)?;
            let body = Some(lock.body()).filter(|body| body.is_soft_body()).ok_or_else(missing)?;
            let update = SoftBodyUpdate::new(body, self.get_gravity(), delta_time);
            (SoftBodyUpdate { is_flat: true, ..update }, body.get_object_layer())
        };

        let search = CollisionSearch {
            context: None,
            center_of_mass_transform: update.center_of_mass_transform,
            broad_phase: self.get_broad_phase_query(),
            broad_phase_layer_filter: &self.get_default_broad_phase_layer_filter(layer),
            object_layer_filter: &self.get_default_layer_filter(layer),
            sim_shape_filter: sim_shape_filter.as_deref(),
            combine_friction: self.get_combine_friction(),
            combine_restitution: self.get_combine_restitution(),
            listener: listener.as_deref(),
        };
        update.determine_colliding_shapes(&search, &mut |other, f| {
            let lock = locks.read_multi_for(NAME, &[id, other]);
            if let (Some(soft_body), Some(body)) = (lock.body(0), lock.body(1)) {
                f(soft_body, body);
            }
        });

        // The body is locked only for the result
        let settings = self.get_physics_settings();
        let finish = |motion, bodies| {
            if let Some(mut lock) = locks.write_for(NAME, id) {
                update.write_back(motion, bodies, lock.body().as_step(), None, listener.as_deref(), &settings);
            }
        };
        let work = UpdateWork { update: &update, finish };
        while update.states.advance(&work) == EStatus::DidWork {}
        let output = update.output.get().ok_or_else(missing)?; // Another thread can destroy the body

        let interface = self.get_body_interface();
        for &(body, linear, angular) in &output.velocity_changes {
            interface.add_linear_and_angular_velocity(body, linear, angular);
        }
        if update.motion.update_position {
            let position = interface.get_position(id) + output.delta_position;
            interface.set_position(id, position, EActivation::DontActivate);
        }
        Ok(())
    }
}
