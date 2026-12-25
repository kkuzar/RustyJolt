// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The world and its bodies.

use crate::characters::Characters;
use crate::constraints::Constraints;
use crate::events::{ContactListener, Event, Events, check_not_in_listener};
use crate::shapes::check_shape;
use crate::soft_bodies::{check_force, inverse_mass_for_force};
use crate::types::*;
use rustyjolt::core::{JobSystem, JobSystemThreadPool, hash_bytes};
use rustyjolt::math;
use rustyjolt::physics::*;
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};

/// The seed of FNV-1a.
pub(crate) const HASH_SEED: u64 = 0xcbf2_9ce4_8422_2325;

/// The number of the next world. Not from `rustyjolt::core::sync`: a `static` cannot have an atomic of loom.
static NEXT_WORLD: AtomicU32 = AtomicU32::new(1);

/// Bodies that collide. All threads can use it at the same time. While a step runs, all calls wait, except `gravity`,
/// `set_gravity`, `take_events` and `set_contact_listener`.
///
/// The ID of a body has the number of its world, so another world does not know it. An ID names another body only after 256
/// bodies had the same place. Do not save IDs: the next run or world gives others.
#[derive(uniffi::Object)]
pub struct World {
    /// Use [`World::system`].
    engine: PhysicsSystem,
    events: Arc<Events>,
    jobs: Arc<dyn JobSystem>,
    /// It has the threads.
    _pool: JobSystemThreadPool,
    /// The upper half of its IDs.
    number: u32,
    num_object_layers: usize,
    /// Between the check of a body and its change no other thread destroys it. A step does not take this lock.
    changes: Mutex<()>,
    pub(crate) characters: Characters,
    pub(crate) constraints: Mutex<Constraints>,
}

impl World {
    /// The ID in the engine, if a body of this world can have it: the highest bit is only for the broad phase.
    pub(crate) fn body_id(&self, id: u64) -> Result<BodyID> {
        let is_valid = (id >> 32) as u32 == self.number && id as u32 & BodyID::BROAD_PHASE_BIT == 0;
        if is_valid { Ok(BodyID::new(id as u32)) } else { Err(JoltError::NoSuchBody) }
    }

    /// The engine, but not in a contact listener.
    pub(crate) fn system(&self) -> Result<&PhysicsSystem> {
        check_not_in_listener()?;
        Ok(&self.engine)
    }

    /// Changes bodies that exist. First it checks all of them, so an error changes nothing.
    pub(crate) fn change<T>(
        &self,
        changes: &[(u64, T)],
        check: impl Fn(BodyRef, &T) -> Result<()>,
        apply: impl Fn(BodyInterface, BodyID, &T) -> Result<()>,
    ) -> Result<()> {
        let system = self.system()?;
        let ids = changes.iter().map(|&(id, _)| self.body_id(id)).collect::<Result<Vec<_>>>()?;
        let _changes = self.lock_changes();
        let lock = system.get_body_lock_interface().read_multi(&ids);
        for (i, (_, change)) in changes.iter().enumerate() {
            check(lock.body(i).ok_or(JoltError::NoSuchBody)?, change)?;
        }
        drop(lock);
        changes.iter().zip(ids).try_for_each(|((_, change), id)| apply(system.get_body_interface(), id, change))
    }

    /// For each object layer if it is in the list.
    pub(crate) fn layers(&self, object_layers: Vec<u16>) -> Result<Vec<bool>> {
        let mut is_in_list = vec![false; self.num_object_layers];
        for layer in object_layers {
            *is_in_list.get_mut(usize::from(layer)).ok_or_else(|| invalid("an object layer does not exist"))? = true;
        }
        Ok(is_in_list)
    }

    pub(crate) fn lock_changes(&self) -> MutexGuard<'_, ()> {
        self.changes.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Adds forces or impulses. `old` has the forces that the next step already has.
    pub(crate) fn push(
        &self,
        pushes: &[(u64, math::Vec3)],
        old: impl Fn(BodyRef) -> math::Vec3,
        f: impl Fn(BodyInterface, BodyID, math::Vec3),
    ) -> Result<()> {
        let check = |body: BodyRef, &push: &math::Vec3| {
            if body.is_dynamic() {
                let inv_mass = body.get_soft_body().map_or(body.get_inverse_mass(), |soft| {
                    inverse_mass_for_force(soft.get_vertices().iter().map(|v| v.inv_mass))
                });
                check_force(old(body) + push, inv_mass)?;
            }
            Ok(())
        };
        self.change(pushes, check, |bodies, id, &push| {
            f(bodies, id, push);
            Ok(())
        })
    }

    pub(crate) fn push_forces(&self, forces: &[(u64, math::Vec3)]) -> Result<()> {
        let add = |bodies: BodyInterface, id, force| bodies.add_force(id, force, EActivation::Activate);
        self.push(forces, |body| body.get_accumulated_force(), add)
    }

    /// Checks the settings of a new body, and gives its velocities.
    pub(crate) fn check_body(&self, settings: BodySettings) -> Result<NewBody> {
        check(usize::from(settings.object_layer) < self.num_object_layers, "the object layer does not exist")?;
        let mut body = BodyCreationSettings::new(
            settings.shape.0.clone(),
            settings.position.checked("position")?,
            settings.rotation.checked()?,
            settings.motion_type.into(),
            ObjectLayer(settings.object_layer),
        );
        let linear_velocity = settings.linear_velocity.checked(MAX_SPEED, "linear_velocity")?;
        let angular_velocity = settings.angular_velocity.checked(MAX_SPEED, "angular_velocity")?;
        body.friction = check_range(settings.friction, 0.0..=MAX_FACTOR, "friction")?;
        body.restitution = check_range(settings.restitution, 0.0..=MAX_FACTOR, "restitution")?;
        body.gravity_factor = check_range(settings.gravity_factor, -MAX_FACTOR..=MAX_FACTOR, "gravity_factor")?;
        body.is_sensor = settings.is_sensor;
        body.allow_sleeping = settings.allow_sleeping;
        body.user_data = settings.user_data;
        if let Some(group) = settings.collision_group {
            body.collision_group = group.checked()?;
        }
        if let Some(mass) = settings.mass {
            body.override_mass_properties = EOverrideMassProperties::CalculateInertia;
            body.mass_properties_override.mass = check_range(mass, MIN_MASS..=MAX_MASS, "mass")?;
        }
        body.linear_damping = check_range(settings.linear_damping, 0.0..=MAX_DAMPING, "linear_damping")?;
        body.angular_damping = check_range(settings.angular_damping, 0.0..=MAX_DAMPING, "angular_damping")?;
        body.allowed_dofs = settings.freedom.checked()?;
        if settings.linear_cast {
            body.motion_quality = EMotionQuality::LinearCast;
        }
        body.enhanced_internal_edge_removal = settings.enhanced_internal_edge_removal;
        check_shape(&mut body)?;
        Ok((body, [linear_velocity, angular_velocity]))
    }

    pub(crate) fn new_body(&self, body: &NewBody) -> Result<BodyID> {
        let bodies = self.system()?.get_body_interface();
        let id = bodies.create_body(&body.0)?;
        // Not in the settings: they do not lower the velocity of a kinematic body to its maximum
        bodies.set_linear_and_angular_velocity(id, body.1[0], body.1[1]);
        Ok(id)
    }

    /// The opposite of [`body_id`](Self::body_id).
    pub(crate) fn user_id(&self, id: BodyID) -> u64 {
        u64::from(self.number) << 32 | u64::from(id.get_index_and_sequence_number())
    }
}

/// The checked settings of a body and its velocities.
pub(crate) type NewBody = (BodyCreationSettings, [math::Vec3; 2]);

/// For a change that is allowed for all bodies.
pub(crate) fn any_body<T>(_: BodyRef, _: &T) -> Result<()> {
    Ok(())
}

pub(crate) fn activation(activate: bool) -> EActivation {
    if activate { EActivation::Activate } else { EActivation::DontActivate }
}

#[uniffi::export]
impl World {
    /// An empty world with the gravity of the earth.
    #[uniffi::constructor]
    pub fn new(settings: WorldSettings) -> Result<Self> {
        check_not_in_listener()?;
        let layers = &settings.broad_phase_layers;
        let num_layers = layers.len() as u32;
        check((1..=1024).contains(&layers.len()), "broad_phase_layers has 0 or more than 1024 layers")?;
        check(layers.iter().all(|&l| l < 254), "a broad phase layer is above 253")?;
        check(settings.num_threads <= 64, "num_threads is above 64")?;
        check((1..=1_000_000).contains(&settings.max_bodies), "max_bodies is 0 or above 1000000")?;
        check(settings.max_body_pairs <= 1_000_000, "max_body_pairs is above 1000000")?;
        check(settings.max_contact_constraints <= 250_000, "max_contact_constraints is above 250000")?;

        let num_broad_phase_layers = layers.iter().fold(0, |n, &l| n.max(u32::from(l) + 1));
        let mut interface = BroadPhaseLayerInterfaceTable::new(num_layers, num_broad_phase_layers);
        for (&broad_phase_layer, layer) in layers.iter().zip(0..) {
            interface.map_object_to_broad_phase_layer(ObjectLayer(layer), BroadPhaseLayer(broad_phase_layer as u8));
        }
        let mut pairs = ObjectLayerPairFilterTable::new(num_layers);
        for &LayerPair { layer1, layer2 } in &settings.colliding_layers {
            check(u32::from(layer1.max(layer2)) < num_layers, "colliding_layers has a layer that does not exist")?;
            pairs.enable_collision(ObjectLayer(layer1), ObjectLayer(layer2));
        }
        let filter = ObjectVsBroadPhaseLayerFilterTable::new(&interface, num_broad_phase_layers, &pairs, num_layers);

        let number = NEXT_WORLD.fetch_add(1, Ordering::Relaxed);
        let events = Arc::new(Events::new(number, settings.persisted_events));
        let engine = PhysicsSystem::new(PhysicsSystemSettings {
            max_bodies: settings.max_bodies,
            num_body_mutexes: 0,
            max_body_pairs: settings.max_body_pairs,
            max_contact_constraints: settings.max_contact_constraints,
            broad_phase_layer_interface: Arc::new(interface),
            object_vs_broad_phase_layer_filter: Arc::new(filter),
            object_layer_pair_filter: Arc::new(pairs),
        })
        .map_err(invalid)?;
        engine.set_contact_listener(Some(events.clone()));
        engine.set_body_activation_listener(Some(events.clone()));
        // The thread that calls `step` works too
        let pool = JobSystemThreadPool::new(settings.num_threads.checked_sub(1).map(|n| n as usize))?;
        Ok(Self {
            engine,
            events,
            jobs: pool.job_system(),
            _pool: pool,
            number,
            num_object_layers: layers.len(),
            changes: Mutex::default(),
            characters: Characters::default(),
            constraints: Mutex::default(),
        })
    }

    /// Simulates `delta_time` seconds, at most 1, in 1 to 64 equal steps. Use one for each 1/60 of a second. A step has at
    /// least 1e-6 seconds; a `delta_time` of 0 moves nothing.
    #[uniffi::method(default(collision_steps = 1))]
    pub fn step(&self, delta_time: f32, collision_steps: u32) -> Result<()> {
        check((1..=64).contains(&collision_steps), "collision_steps is not from 1 to 64")?;
        if delta_time != 0.0 {
            check_range(delta_time, 1.0e-6 * collision_steps as f32..=1.0, "delta_time")?;
        }
        let system = self.system()?;
        self.events.begin_step();
        let EPhysicsUpdateError(flags) = system.update(delta_time, collision_steps, &self.jobs);
        let error = self.events.end_step();
        self.destroy_ended_characters();
        match error {
            Some(text) => Err(JoltError::Callback { text, flags }),
            None if flags != 0 => Err(JoltError::StepIncomplete { flags }),
            None => Ok(()),
        }
    }

    /// Makes the search for collisions faster after many bodies were added. It is slow: not for each step.
    pub fn optimize_broad_phase(&self) -> Result<()> {
        self.system()?.optimize_broad_phase().map_err(|_| JoltError::TooManyBodies)
    }

    /// In m/s².
    pub fn gravity(&self) -> Result<Vec3> {
        Ok(self.system()?.get_gravity().into())
    }

    /// In m/s², at most 1e5. Bodies that sleep do not wake up.
    pub fn set_gravity(&self, gravity: Vec3) -> Result<()> {
        self.system()?.set_gravity(gravity.checked(MAX_SPEED, "gravity")?);
        Ok(())
    }

    /// A number for the whole state of the simulation. The same calls give the same number on each system and with each
    /// number of threads.
    pub fn state_hash(&self) -> Result<u64> {
        let mut recorder = StateRecorder::default();
        self.system()?.save_state(&mut recorder, EStateRecorderState::ALL, None)?;
        Ok(hash_bytes(recorder.get_data(), HASH_SEED))
    }

    /// Creates a body and returns its ID. It is not in the world before [`Self::add_body`].
    pub fn create_body(&self, settings: BodySettings) -> Result<u64> {
        let body = self.check_body(settings)?;
        Ok(self.user_id(self.new_body(&body)?))
    }

    /// Puts a body into the world.
    #[uniffi::method(default(activate = true))]
    pub fn add_body(&self, id: u64, activate: bool) -> Result<()> {
        let is_free = |body: BodyRef, _: &()| check(!body.is_in_broad_phase(), "the body is already in the world");
        self.change(&[(id, ())], is_free, |bodies, id, _| {
            bodies.add_body(id, activation(activate)).map_err(|_| JoltError::TooManyBodies)
        })
    }

    /// Takes a body out of the world. It keeps its ID and can come back. A constraint that is enabled must not use it.
    pub fn remove_body(&self, id: u64) -> Result<()> {
        let is_added = |body: BodyRef, _: &()| {
            check(body.is_in_broad_phase(), "the body is not in the world")?;
            self.characters.check_free(body.get_id())?;
            self.check_constraints(body.get_id(), true)
        };
        self.change(&[(id, ())], is_added, |bodies, id, _| {
            bodies.remove_body(id);
            Ok(())
        })
    }

    /// Frees a body, which must not be in the world, and no constraint must use it.
    pub fn destroy_body(&self, id: u64) -> Result<()> {
        let is_free = |body: BodyRef, _: &()| {
            check(!body.is_in_broad_phase(), "remove the body from the world first")?;
            self.check_constraints(body.get_id(), false)
        };
        self.change(&[(id, ())], is_free, |bodies, id, _| {
            bodies.destroy_body(id);
            Ok(())
        })
    }

    /// What the body is doing.
    pub fn body_state(&self, id: u64) -> Result<BodyState> {
        let lock = self.system()?.get_body_lock_interface().read(self.body_id(id)?).ok_or(JoltError::NoSuchBody)?;
        let body = lock.body();
        Ok(BodyState {
            position: body.get_position().into(),
            rotation: body.get_rotation().into(),
            linear_velocity: body.get_linear_velocity().into(),
            angular_velocity: body.get_angular_velocity().into(),
            is_active: body.is_active(),
            is_added: body.is_in_broad_phase(),
            user_data: body.get_user_data(),
        })
    }

    /// Moves a body at once.
    #[uniffi::method(default(activate = true))]
    pub fn set_position_and_rotation(&self, id: u64, position: RVec3, rotation: Quat, activate: bool) -> Result<()> {
        let (position, rotation) = (position.checked("position")?, rotation.checked()?);
        self.change(&[(id, ())], any_body, |bodies, id, _| {
            bodies.set_position_and_rotation(id, position, rotation, activation(activate));
            Ok(())
        })
    }

    /// Changes the velocities (m/s and rad/s, at most 1e5). The body gets at most 500 m/s and about 47 rad/s. A static body
    /// ignores it. A velocity that is not 0 wakes the body up.
    pub fn set_velocity(&self, id: u64, linear: Vec3, angular: Vec3) -> Result<()> {
        let (linear, angular) = (linear.checked(MAX_SPEED, "linear")?, angular.checked(MAX_SPEED, "angular")?);
        self.change(&[(id, ())], any_body, |bodies, id, _| {
            bodies.set_linear_and_angular_velocity(id, linear, angular);
            Ok(())
        })
    }

    /// Adds a force (N) at the center of mass for the next step in which the body moves, and wakes the body up. Only
    /// dynamic bodies use it. All forces of a step give at most 1e5 m/s². Each vertex of a soft body gets an equal part.
    pub fn add_force(&self, id: u64, force: Vec3) -> Result<()> {
        let force = force.checked(f32::MAX.into(), "the force")?;
        self.push_forces(&[(id, force)])
    }

    /// Changes the velocity at once by an impulse (N s) at the center of mass, and wakes the body up. Only dynamic bodies
    /// use it. It gives at most 1e5 m/s.
    pub fn add_impulse(&self, id: u64, impulse: Vec3) -> Result<()> {
        let impulse = impulse.checked(f32::MAX.into(), "the impulse")?;
        self.push(&[(id, impulse)], |_| math::Vec3::zero(), |bodies, id, impulse| bodies.add_impulse(id, impulse))
    }

    /// Wakes a body up.
    pub fn activate_body(&self, id: u64) -> Result<()> {
        self.change(&[(id, ())], any_body, |bodies, id, _| {
            bodies.activate_body(id);
            Ok(())
        })
    }

    /// Stops a body and lets it sleep. The vertices of a soft body keep their velocity: when it wakes up, they move on.
    pub fn deactivate_body(&self, id: u64) -> Result<()> {
        self.change(&[(id, ())], any_body, |bodies, id, _| {
            bodies.deactivate_body(id);
            Ok(())
        })
    }

    /// What happened since the last call: contacts, then bodies that woke up or went to sleep. The order is by IDs and sub
    /// shapes, and the events of one contact or one body are in the order in which they happened. It is the same with each
    /// number of threads. An event can name a body that does not exist any more. Call it after each step: the next step
    /// drops the events of the last one. It does not wait for a step in another thread, and then gives only a part.
    pub fn take_events(&self) -> Result<Vec<Event>> {
        self.system()?;
        Ok(self.events.take())
    }

    /// Sets the listener for contacts where at least one body is in one of these object layers. Without a listener the old
    /// one is removed. A listener that keeps this `World` alive is never freed: remove it at the end. It does not wait for
    /// a step in another thread, which can still call the old one.
    #[uniffi::method(default(object_layers = []))]
    pub fn set_contact_listener(
        &self,
        listener: Option<Arc<dyn ContactListener>>,
        object_layers: Vec<u16>,
    ) -> Result<()> {
        self.system()?;
        let is_wanted = self.layers(object_layers)?;
        self.events.set_listener(listener.map(|listener| (listener, is_wanted)));
        Ok(())
    }
}
