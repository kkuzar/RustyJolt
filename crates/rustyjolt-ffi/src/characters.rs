// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
//! Characters, which walk on slopes and stairs.

use crate::shapes::check_shape;
use crate::types::{Shape, *};
use crate::world::{HASH_SEED, World};
use rustyjolt::core::hash_bytes;
use rustyjolt::geometry::Plane;
use rustyjolt::math;
use rustyjolt::physics::{
    self, BodyCreationSettings, BodyFilter, BodyID, BodyRef, CharacterFilters, CharacterID,
    CharacterVsCharacterCollisionSimple, EActivation, EGroundState, EMotionType, ObjectLayer, PhysicsSystem,
    StateRecorder,
};
use std::collections::BTreeSet;
use std::ops::RangeInclusive;
use std::sync::atomic::{AtomicU32, Ordering::Relaxed};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError, TryLockError};

/// For the mass of a character (kg).
const MASSES: RangeInclusive<f32> = 0.0..=1.0e4;
/// For the weight of a character on the ground in one update (kg m/s): more could give the smallest body an infinite velocity.
const MAX_WEIGHT_IMPULSE: f32 = 1.0e4;
/// For the force with which it pushes (N).
const MAX_STRENGTH: f32 = 1.0e5;
/// For the height of steps and other distances (m).
const MAX_DISTANCE: f32 = 1.0e3;
/// The engine does not move a character in a shorter time (s).
const DELTA_TIMES: RangeInclusive<f32> = 1.0e-4..=1.0;

/// The characters of a world.
#[derive(Default)]
pub(crate) struct Characters {
    /// The bodies that belong to them.
    bodies: Mutex<BTreeSet<BodyID>>,
    /// The bodies of characters that ended in a contact listener. They are in `bodies` too.
    ended: Mutex<BTreeSet<BodyID>>,
    /// Those that collide with each other.
    colliding: Arc<CharacterVsCharacterCollisionSimple>,
    num_created: AtomicU32,
}

impl Characters {
    fn bodies(&self) -> MutexGuard<'_, BTreeSet<BodyID>> {
        self.bodies.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn ended(&self) -> MutexGuard<'_, BTreeSet<BodyID>> {
        self.ended.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// An error for the body of a character.
    pub fn check_free(&self, id: BodyID) -> Result<()> {
        check(!self.bodies().contains(&id), "the body belongs to a character, which removes it at its end")
    }
}

/// What a character stands on.
#[derive(Clone, Copy, Debug, PartialEq, Eq, uniffi::Enum)]
pub enum GroundState {
    /// It can walk.
    OnGround,
    /// On a slope that is too steep to go up.
    OnSteepGround,
    /// It touches something that does not carry it, and must fall.
    NotSupported,
    /// It touches nothing.
    InAir,
}

/// The ground under a character.
#[derive(Clone, Copy, Debug, PartialEq, uniffi::Record)]
pub struct Ground {
    #[allow(missing_docs)]
    pub state: GroundState,
    /// `None` in the air and on another character. The body can be destroyed by now. After a step up or down in a sensor, it can
    /// be the sensor until the next update.
    pub body: Option<u64>,
    /// The part of the shape of the body, for shapes with parts.
    pub sub_shape: u32,
    /// That of the body or character.
    pub user_data: u64,
    /// Where the character touches it.
    pub position: RVec3,
    /// The direction out of the ground. 0 in the air, and when the ground is too thin to calculate it, for example a cylinder
    /// of 0.1 mm.
    pub normal: Vec3,
    /// How the ground moves there (m/s).
    pub velocity: Vec3,
}

/// The settings of both kinds of characters.
#[derive(Clone, uniffi::Record)]
pub struct CharacterBaseSettings {
    /// Usually a capsule, moved up so that its bottom is at 0. Not a mesh, a height field or a plane.
    pub shape: Arc<Shape>,
    /// The character collides with the layers with which this one collides.
    pub object_layer: u16,
    /// Where the origin of the shape is.
    #[uniffi(default)]
    pub position: RVec3,
    #[uniffi(default)]
    #[allow(missing_docs)]
    pub rotation: Quat,
    /// The direction against the gravity, with a length of 1. Without it Y.
    #[uniffi(default = None)]
    pub up: Option<Vec3>,
    /// The steepest slope that the character can go up: from 0 to π/2 (rad), by default 50°. With 0 it can go up all slopes.
    #[uniffi(default = 0.87266463)]
    pub max_slope_angle: f32,
    /// Only a contact below this height can carry the character: on the Y axis of the character, from its origin (m). For a
    /// capsule use its radius, so that it does not stand on an edge at its side. Without it all contacts can.
    #[uniffi(default = None)]
    pub support_height: Option<f32>,
    /// Removes wrong contacts with the inner edges of a mesh. It costs time.
    #[uniffi(default = false)]
    pub enhanced_internal_edge_removal: bool,
    /// A value of the user, also for the body of the character.
    #[uniffi(default = 0)]
    pub user_data: u64,
}

impl CharacterBaseSettings {
    fn checked(self, world: &World) -> Result<(physics::CharacterBaseSettings, math::RVec3, math::Quat)> {
        world.layers(vec![self.object_layer])?;
        check_character_shape(&self.shape)?;
        let up = self.up.map_or(Ok(math::Vec3::axis_y()), |up| up.checked(2.0, "up"))?;
        check(up.is_normalized(1.0e-5), "the length of up is not 1")?;
        let mut settings = physics::CharacterBaseSettings {
            up,
            max_slope_angle: check_range(self.max_slope_angle, 0.0..=std::f32::consts::FRAC_PI_2, "max_slope_angle")?,
            enhanced_internal_edge_removal: self.enhanced_internal_edge_removal,
            shape: Some(self.shape.0.clone()),
            ..Default::default()
        };
        if let Some(height) = self.support_height {
            let max = *SIZES.end();
            settings.supporting_volume =
                Plane::new(math::Vec3::axis_y(), -check_range(height, -max..=max, "support_height")?);
        }
        Ok((settings, self.position.checked("position")?, self.rotation.checked()?))
    }
}

/// The arguments of [`Character::new`].
#[derive(Clone, uniffi::Record)]
pub struct CharacterSettings {
    #[allow(missing_docs)]
    pub base: CharacterBaseSettings,
    /// From 4e-9 to 1e9 kg.
    #[uniffi(default = 80.0)]
    pub mass: f32,
    /// As for a body.
    #[uniffi(default = 0.2)]
    pub friction: f32,
    /// As for a body.
    #[uniffi(default = 1.0)]
    pub gravity_factor: f32,
}

/// The arguments of [`CharacterVirtual::new`].
#[derive(Clone, uniffi::Record)]
pub struct CharacterVirtualSettings {
    #[allow(missing_docs)]
    pub base: CharacterBaseSettings,
    /// With it the character presses on what it stands on: from 0 to 1e4 kg.
    #[uniffi(default = 70.0)]
    pub mass: f32,
    /// The largest force with which the character pushes bodies: from 0 to 1e5 N.
    #[uniffi(default = 100.0)]
    pub max_strength: f32,
    /// The distance that it keeps to everything, so that it does not get stuck: from 1e-3 to 10 m. The shape is this much
    /// above the position, so a character with its feet at the origin of the shape has the position of the floor.
    #[uniffi(default = 0.02)]
    pub padding: f32,
    /// How far around it the character looks for contacts: from 1e-3 to 10 m. More costs time, and with less it can get stuck.
    #[uniffi(default = 0.1)]
    pub predictive_contact_distance: f32,
    /// The part of a penetration that one update removes: from 0 to 1.
    #[uniffi(default = 1.0)]
    pub penetration_recovery_speed: f32,
    /// If it collides with the other characters of this world that have this too. The layers do not matter for this.
    #[uniffi(default = true)]
    pub collides_with_characters: bool,
    /// With a layer, a kinematic body with the shape of the character follows it. With it queries and sensors find the
    /// character, and other bodies collide with it during a step.
    #[uniffi(default = None)]
    pub inner_body_layer: Option<u16>,
}

/// The arguments of [`CharacterVirtual::extended_update`]. All lengths are from 0 to 1000 m.
#[derive(Clone, Copy, Debug, PartialEq, uniffi::Record)]
pub struct ExtendedUpdateSettings {
    /// How far down the character looks for the floor when it leaves the ground without a jump. 0 turns it off.
    #[uniffi(default = 0.5)]
    pub stick_to_floor: f32,
    /// The highest step that it can go up. 0 turns it off.
    #[uniffi(default = 0.4)]
    pub step_up: f32,
    /// The shortest way forward on a step.
    #[uniffi(default = 0.02)]
    pub min_step_forward: f32,
    /// How far ahead it looks for a flat place when it is on the edge of a step.
    #[uniffi(default = 0.15)]
    pub step_forward_test: f32,
    /// The largest angle between its way and the direction to the step, from 0 to π/2 (rad), by default 75°.
    #[uniffi(default = 1.3089969)]
    pub max_angle_to_step: f32,
    /// How much further down than up a step can end.
    #[uniffi(default = 0.0)]
    pub step_down_extra: f32,
}

impl Default for ExtendedUpdateSettings {
    fn default() -> Self {
        Self {
            stick_to_floor: 0.5,
            step_up: 0.4,
            min_step_forward: 0.02,
            step_forward_test: 0.15,
            max_angle_to_step: 1.308_996_9,
            step_down_extra: 0.0,
        }
    }
}

impl ExtendedUpdateSettings {
    fn checked(self, up: math::Vec3) -> Result<physics::ExtendedUpdateSettings> {
        let distance = |value, name| check_range(value, 0.0..=MAX_DISTANCE, name);
        let angle = check_range(self.max_angle_to_step, 0.0..=std::f32::consts::FRAC_PI_2, "max_angle_to_step")?;
        Ok(physics::ExtendedUpdateSettings {
            stick_to_floor_step_down: -up * distance(self.stick_to_floor, "stick_to_floor")?,
            walk_stairs_step_up: up * distance(self.step_up, "step_up")?,
            walk_stairs_min_step_forward: distance(self.min_step_forward, "min_step_forward")?,
            walk_stairs_step_forward_test: distance(self.step_forward_test, "step_forward_test")?,
            walk_stairs_cos_angle_forward_contact: math::cos(angle),
            walk_stairs_step_down_extra: -up * distance(self.step_down_extra, "step_down_extra")?,
        })
    }
}

/// What a [`CharacterVirtual`] is doing.
#[derive(Clone, Copy, Debug, PartialEq, uniffi::Record)]
pub struct CharacterState {
    /// Where the origin of its shape is.
    pub position: RVec3,
    #[allow(missing_docs)]
    pub rotation: Quat,
    /// The velocity for the next update (m/s). Only `extended_update` changes it, on a slope that is too steep.
    pub linear_velocity: Vec3,
    #[allow(missing_docs)]
    pub ground: Ground,
}

/// What a [`CharacterVirtual`] touches at the end of the last update.
#[derive(Clone, Copy, Debug, PartialEq, uniffi::Record)]
pub struct CharacterContact {
    /// The body, or `None` for another character.
    pub body: Option<u64>,
    /// [`CharacterVirtual::id`] of the other character.
    pub character: Option<u32>,
    /// The part of the shape of the other one, for shapes with parts.
    pub sub_shape: u32,
    /// That of the body or character.
    pub user_data: u64,
    #[allow(missing_docs)]
    pub position: RVec3,
    /// The direction to the character.
    pub normal: Vec3,
    /// The distance without the padding (m), negative for a penetration.
    pub distance: f32,
    /// If it is with a sensor, which does not stop the character.
    pub is_sensor: bool,
}

fn check_character_shape(shape: &Shape) -> Result<()> {
    check(!shape.0.must_be_static(), "a character cannot have a mesh, a height field or a plane")
}

/// Also checks the time.
fn checked_gravity(
    character: &physics::CharacterVirtual,
    system: &PhysicsSystem,
    delta_time: f32,
) -> Result<math::Vec3> {
    check_range(delta_time, DELTA_TIMES, "delta_time")?;
    let gravity = system.get_gravity();
    let is_light = character.get_mass() * gravity.length() * delta_time <= MAX_WEIGHT_IMPULSE;
    check(is_light, "the product of the mass of the character, the gravity and delta_time is more than 1e4")?;
    Ok(gravity)
}

/// An error when another thread uses the character: to wait for it could hang.
fn try_lock<T>(character: &Mutex<T>) -> Result<MutexGuard<'_, T>> {
    match character.try_lock() {
        Ok(character) => Ok(character),
        Err(TryLockError::Poisoned(error)) => Ok(error.into_inner()),
        Err(TryLockError::WouldBlock) => Err(JoltError::Busy),
    }
}

impl World {
    fn valid_id(&self, id: BodyID) -> Option<u64> {
        (!id.is_invalid()).then(|| self.user_id(id))
    }

    fn ground(&self, base: &physics::CharacterBase) -> Ground {
        let normal = base.get_ground_normal();
        Ground {
            state: match base.get_ground_state() {
                EGroundState::OnGround => GroundState::OnGround,
                EGroundState::OnSteepGround => GroundState::OnSteepGround,
                EGroundState::NotSupported => GroundState::NotSupported,
                EGroundState::InAir => GroundState::InAir,
            },
            body: self.valid_id(base.get_ground_body_id()),
            sub_shape: base.get_ground_sub_shape_id().get_value(),
            user_data: base.get_ground_user_data(),
            position: base.get_ground_position().into(),
            normal: if normal.is_nan() { Vec3::default() } else { normal.into() },
            velocity: base.get_ground_velocity().into(),
        }
    }

    /// At the end of a character. In a contact listener the bodies are locked: then the step removes its body.
    fn destroy_character_body(&self, id: BodyID) {
        if id.is_invalid() {
            return;
        }
        // Without the lock for changes in a listener: a thread that has it can wait for this step
        let Ok(system) = self.system() else {
            self.characters.ended().insert(id);
            return;
        };
        let _changes = self.lock_changes();
        self.remove_constraints_of(id);
        let bodies = system.get_body_interface();
        bodies.remove_body(id);
        bodies.destroy_body(id);
        self.characters.bodies().remove(&id);
    }

    /// After a step: removes the bodies of the characters that ended in its contact listener, in the order of their IDs.
    pub(crate) fn destroy_ended_characters(&self) {
        let ended = std::mem::take(&mut *self.characters.ended());
        ended.into_iter().for_each(|id| self.destroy_character_body(id));
    }
}

/// A character that is a dynamic body which does not turn, usually a capsule: cheap, and it pushes and is pushed as all bodies.
/// Move it with [`World::set_velocity`] and its [`body_id`](Self::body_id). It belongs to one thread at a time, or its
/// functions give [`JoltError::Busy`], as in a contact listener. Its body and the constraints of it are in the world until
/// this object is gone, or until the end of a step of its world when that happens in a contact listener. The end of this
/// object waits for a step in another thread.
#[derive(uniffi::Object)]
pub struct Character {
    world: Arc<World>,
    body_id: BodyID,
    character: Mutex<physics::Character>,
}

impl Drop for Character {
    fn drop(&mut self) {
        self.world.destroy_character_body(self.body_id);
    }
}

#[uniffi::export]
impl Character {
    /// Puts the body of the character into the world.
    #[uniffi::constructor]
    pub fn new(world: Arc<World>, settings: CharacterSettings) -> Result<Self> {
        let system = world.system()?;
        let (layer, user_data) = (ObjectLayer(settings.base.object_layer), settings.base.user_data);
        let (base, position, rotation) = settings.base.checked(&world)?;
        let settings = physics::CharacterSettings {
            base,
            layer,
            mass: check_range(settings.mass, MIN_MASS..=MAX_MASS, "mass")?,
            friction: check_range(settings.friction, 0.0..=MAX_FACTOR, "friction")?,
            gravity_factor: check_range(settings.gravity_factor, -MAX_FACTOR..=MAX_FACTOR, "gravity_factor")?,
            ..Default::default()
        };
        let changes = world.lock_changes();
        let character = physics::Character::new(&settings, position, rotation, user_data, system)?;
        if character.add_to_physics_system(system, EActivation::Activate).is_err() {
            system.get_body_interface().destroy_body(character.get_body_id());
            return Err(JoltError::TooManyBodies);
        }
        let body_id = character.get_body_id();
        world.characters.bodies().insert(body_id);
        drop(changes);
        Ok(Self { world, body_id, character: Mutex::new(character) })
    }

    /// For the functions of the world. The body cannot be removed or destroyed with them.
    pub fn body_id(&self) -> Result<u64> {
        Ok(self.world.user_id(self.body_id))
    }

    /// Finds the ground at most `max_distance` below or beside the character (from 0 to 1000 m). Call it after each step.
    #[uniffi::method(default(max_distance = 0.05))]
    pub fn update_ground(&self, max_distance: f32) -> Result<Ground> {
        let system = self.world.system()?;
        let mut character = try_lock(&self.character)?;
        character.post_simulation(system, check_range(max_distance, 0.0..=MAX_DISTANCE, "max_distance")?);
        Ok(self.world.ground(character.base()))
    }

    /// Changes the shape, for example to duck. False, and no change, when the new shape would be more than `max_penetration`
    /// (from 0 to 1000 m) in something. The mass stays.
    #[uniffi::method(default(max_penetration = 0.03))]
    pub fn set_shape(&self, shape: Arc<Shape>, max_penetration: f32) -> Result<bool> {
        let system = self.world.system()?;
        check_character_shape(&shape)?;
        let max_penetration = check_range(max_penetration, 0.0..=MAX_DISTANCE, "max_penetration")?;
        let mut character = try_lock(&self.character)?;
        self.world.change_shape(self.body_id, || character.set_shape(system, shape.0.clone(), max_penetration))
    }
}

/// A character that is no body: only [`update`](Self::update) and [`extended_update`](Self::extended_update) move it, and it
/// can walk on stairs. In its own update it pushes bodies, and bodies that move into it push it.
///
/// Before each update set the velocity: the way that the player wants, the velocity of the ground, and the gravity. For equal
/// runs update all characters of a world in the same order. A character belongs to one thread at a time, or its functions give
/// [`JoltError::Busy`], as in a contact listener. The end of this object is as for [`Character`].
#[derive(uniffi::Object)]
pub struct CharacterVirtual {
    world: Arc<World>,
    object_layer: ObjectLayer,
    character: Mutex<(physics::CharacterVirtual, BTreeSet<BodyID>)>,
}

/// The bodies that a character does not find.
struct Filter<'a> {
    ignored: &'a BTreeSet<BodyID>,
    finds_sensors: bool,
}

impl BodyFilter for Filter<'_> {
    fn should_collide(&self, id: BodyID) -> bool {
        !self.ignored.contains(&id)
    }

    fn should_collide_locked(&self, body: BodyRef) -> bool {
        self.finds_sensors || !body.is_sensor()
    }
}

impl Drop for CharacterVirtual {
    fn drop(&mut self) {
        let (character, _) = self.character.get_mut().unwrap_or_else(PoisonError::into_inner);
        self.world.characters.colliding.remove(character.get_handle());
        self.world.destroy_character_body(character.get_inner_body_id());
    }
}

impl CharacterVirtual {
    fn run<R>(
        &self,
        f: impl FnOnce(&mut physics::CharacterVirtual, &PhysicsSystem, &CharacterFilters) -> Result<R>,
    ) -> Result<R> {
        self.run_with(true, f)
    }

    /// Without the sensors for a change between two updates: the engine takes a sensor that it finds then as the ground.
    fn run_with<R>(
        &self,
        finds_sensors: bool,
        f: impl FnOnce(&mut physics::CharacterVirtual, &PhysicsSystem, &CharacterFilters) -> Result<R>,
    ) -> Result<R> {
        let system = self.world.system()?;
        let (character, ignored) = &mut *try_lock(&self.character)?;
        let body = &Filter { ignored, finds_sensors };
        let broad_phase_layer = &system.get_default_broad_phase_layer_filter(self.object_layer);
        let object_layer = &system.get_default_layer_filter(self.object_layer);
        f(character, system, &CharacterFilters { broad_phase_layer, object_layer, body, ..Default::default() })
    }
}

#[uniffi::export]
impl CharacterVirtual {
    /// A character in the air: it finds its ground in the first update.
    #[uniffi::constructor]
    pub fn new(world: Arc<World>, settings: CharacterVirtualSettings) -> Result<Self> {
        let system = world.system()?;
        let (object_layer, user_data) = (ObjectLayer(settings.base.object_layer), settings.base.user_data);
        let shape = settings.base.shape.clone();
        let (base, position, rotation) = settings.base.checked(&world)?;
        let distance = |value, name| check_range(value, 1.0e-3..=10.0, name);
        let mut new = physics::CharacterVirtualSettings {
            base,
            // Not the next one of the process: the ID decides the order of contacts and is in the hash
            id: CharacterID::new(world.characters.num_created.fetch_add(1, Relaxed)),
            mass: check_range(settings.mass, MASSES, "mass")?,
            max_strength: check_range(settings.max_strength, 0.0..=MAX_STRENGTH, "max_strength")?,
            character_padding: distance(settings.padding, "padding")?,
            predictive_contact_distance: distance(settings.predictive_contact_distance, "predictive_contact_distance")?,
            penetration_recovery_speed: check_range(
                settings.penetration_recovery_speed,
                0.0..=1.0,
                "penetration_recovery_speed",
            )?,
            ..Default::default()
        };
        if let Some(layer) = settings.inner_body_layer {
            world.layers(vec![layer])?;
            new.inner_body_layer = ObjectLayer(layer);
            // The engine calculates its mass, although the body is kinematic
            let motion_type = EMotionType::Dynamic;
            check_shape(&mut BodyCreationSettings::new(
                shape.0.clone(),
                position,
                rotation,
                motion_type,
                new.inner_body_layer,
            ))?;
            new.inner_body_shape = Some(shape.0.clone());
        }
        let changes = world.lock_changes();
        let mut character = physics::CharacterVirtual::new(&new, position, rotation, user_data, system)?;
        if settings.inner_body_layer.is_some() {
            world.characters.bodies().insert(character.get_inner_body_id());
        }
        drop(changes);
        if settings.collides_with_characters {
            let colliding = &world.characters.colliding;
            character.set_character_vs_character_collision(Some(colliding.clone()));
            colliding.add(character.get_handle().clone());
        }
        Ok(Self { world, object_layer, character: Mutex::new((character, BTreeSet::new())) })
    }

    /// The number of the character in its world, for [`CharacterContact::character`].
    pub fn id(&self) -> Result<u32> {
        self.run(|character, _, _| Ok(character.get_id().get_value()))
    }

    /// The body that follows the character. It cannot be removed or destroyed with the functions of the world.
    pub fn inner_body_id(&self) -> Result<Option<u64>> {
        self.run(|character, _, _| Ok(self.world.valid_id(character.get_inner_body_id())))
    }

    #[allow(missing_docs)]
    pub fn state(&self) -> Result<CharacterState> {
        self.run(|character, _, _| {
            Ok(CharacterState {
                position: character.get_position().into(),
                rotation: character.get_rotation().into(),
                linear_velocity: character.get_linear_velocity().into(),
                ground: self.world.ground(character.base()),
            })
        })
    }

    /// What the character touches at the end of the last update, also sensors. After [`set_shape`](Self::set_shape) and
    /// [`set_position_and_rotation`](Self::set_position_and_rotation) it has no sensors until the next update.
    pub fn contacts(&self) -> Result<Vec<CharacterContact>> {
        self.run(|character, _, _| {
            let contacts = character.get_active_contacts().iter().filter(|c| c.had_collision);
            let contact = |c: &physics::CharacterContact| CharacterContact {
                body: self.world.valid_id(c.key.body_b),
                character: (!c.key.character_id_b.is_invalid()).then_some(c.key.character_id_b.get_value()),
                sub_shape: c.key.sub_shape_id_b.get_value(),
                user_data: c.user_data,
                position: c.position.into(),
                normal: c.contact_normal.into(),
                distance: c.distance,
                is_sensor: c.is_sensor_b,
            };
            Ok(contacts.map(contact).collect())
        })
    }

    /// A number for the state of the character. [`World::state_hash`] has only its inner body. It is equal on each system, but
    /// not while the character stands on something for which the engine finds no [`Ground::normal`].
    pub fn state_hash(&self) -> Result<u64> {
        self.run(|character, _, _| {
            let mut recorder = StateRecorder::default();
            character.save_state(&mut recorder)?;
            Ok(hash_bytes(recorder.get_data(), HASH_SEED))
        })
    }

    /// Sets the velocity for the next update, at most 1e5 m/s on each axis.
    pub fn set_linear_velocity(&self, velocity: Vec3) -> Result<()> {
        let velocity = velocity.checked(MAX_SPEED, "velocity")?;
        self.run(|character, _, _| {
            character.set_linear_velocity(velocity);
            Ok(())
        })
    }

    /// Turns the character, for example in each frame. It finds its new contacts in the next update.
    pub fn set_rotation(&self, rotation: Quat) -> Result<()> {
        let rotation = rotation.checked()?;
        self.run(|character, system, _| {
            character.set_rotation(system, rotation);
            Ok(())
        })
    }

    /// The character goes through these bodies from the next update on, for example the one that it carries, and pushes only the
    /// others. The new list replaces the old one. Its inner body still collides with them.
    /// It has no effect on other characters: for them there is `collides_with_characters`.
    pub fn set_ignored_bodies(&self, ids: Vec<u64>) -> Result<()> {
        self.world.system()?;
        let ids = ids.into_iter().map(|id| self.world.body_id(id)).collect::<Result<_>>()?;
        try_lock(&self.character)?.1 = ids;
        Ok(())
    }

    /// Moves the character at once and finds its new contacts.
    pub fn set_position_and_rotation(&self, position: RVec3, rotation: Quat) -> Result<()> {
        let (position, rotation) = (position.checked("position")?, rotation.checked()?);
        self.run_with(false, |character, system, filters| {
            character.set_position(system, position);
            character.set_rotation(system, rotation);
            character.refresh_contacts(system, filters);
            Ok(())
        })
    }

    /// Changes the shape, for example to duck. False, and no change, when the new shape would be more than `max_penetration`
    /// (from 0 to 1000 m) in something. The inner body gets it too.
    #[uniffi::method(default(max_penetration = 0.03))]
    pub fn set_shape(&self, shape: Arc<Shape>, max_penetration: f32) -> Result<bool> {
        check_character_shape(&shape)?;
        let max_penetration = check_range(max_penetration, 0.0..=MAX_DISTANCE, "max_penetration")?;
        self.run_with(false, |character, system, filters| {
            let is_changed = character.set_shape(system, &shape.0, max_penetration, filters);
            let inner_body = character.get_inner_body_id();
            if is_changed && !inner_body.is_invalid() {
                self.world.change_shape(inner_body, || {
                    character.set_inner_body_shape(system, &shape.0);
                    true
                })?;
            }
            Ok(is_changed)
        })
    }

    /// Reads the velocity of the ground again, for [`Ground::velocity`]. Call it before you calculate the next velocity when the
    /// ground is a body that moves.
    pub fn update_ground_velocity(&self) -> Result<()> {
        self.run(|character, system, _| {
            character.update_ground_velocity(system);
            Ok(())
        })
    }

    /// Moves the character with its velocity for `delta_time` (from 1e-4 to 1 s). It slides along what it hits, and pushes bodies.
    /// The velocity does not change: add the gravity before each call. A `delta_time` of 0 does nothing.
    pub fn update(&self, delta_time: f32) -> Result<()> {
        self.run(|character, system, filters| {
            if delta_time == 0.0 {
                return Ok(());
            }
            let gravity = checked_gravity(character, system, delta_time)?;
            character.update(system, delta_time, gravity, filters);
            Ok(())
        })
    }

    /// [`update`](Self::update), and the character walks up stairs and stays on the floor when it walks down. It takes away the
    /// part of the velocity that goes into a slope that is too steep.
    #[uniffi::method(default(settings = None))]
    pub fn extended_update(&self, delta_time: f32, settings: Option<ExtendedUpdateSettings>) -> Result<()> {
        self.run(|character, system, filters| {
            let settings = settings.unwrap_or_default().checked(character.get_up())?;
            if delta_time == 0.0 {
                return Ok(());
            }
            let gravity = checked_gravity(character, system, delta_time)?;
            character.extended_update(system, delta_time, gravity, &settings, filters);
            Ok(())
        })
    }
}
