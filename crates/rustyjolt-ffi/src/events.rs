// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Events, and a contact listener of the other language.

use crate::types::*;
use rustyjolt::math;
use rustyjolt::physics::{
    self, BodyID, BodyRef, CollideShapeResult, ContactManifold, StepContext, SubShapeIDPair, ValidateResult,
};
use std::cell::Cell;
use std::collections::BTreeMap;
use std::ops::RangeInclusive;
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};

/// For the angular velocity of a surface (rad/s), which works on all of a large body.
const MAX_SURFACE_SPIN: f64 = 50.0;
/// For the factors of the inverse masses. With 0, an infinite mass, a small body between two others got an infinite
/// velocity when the listener changed its answer for a pair.
const MASS_SCALES: RangeInclusive<f32> = 0.1..=10.0;

/// A contact of two bodies.
#[derive(Clone, Debug, PartialEq, uniffi::Record)]
pub struct Contact {
    /// Its ID is lower than that of body 2. In [`ContactListener::validate`] the order is another one: dynamic, kinematic,
    /// static, and for two equal types the lower ID first. But the hit of a body with [`BodySettings::linear_cast`] has this
    /// body first.
    pub body1: u64,
    #[allow(missing_docs)]
    pub body2: u64,
    /// The value of [`BodySettings::user_data`].
    pub user_data1: u64,
    #[allow(missing_docs)]
    pub user_data2: u64,
    /// The part of the shape of body 1, for shapes with parts.
    pub sub_shape1: u32,
    #[allow(missing_docs)]
    pub sub_shape2: u32,
    /// The direction that moves body 2 out of the contact.
    pub normal: Vec3,
    /// How deep the bodies are in each other (m). Negative for a contact that can come in this step.
    pub penetration_depth: f32,
    /// The points on body 1, at most 4.
    pub points1: Vec<RVec3>,
    /// The points on body 2, as many.
    pub points2: Vec<RVec3>,
}

/// What happened to the bodies.
#[derive(Clone, Debug, PartialEq, uniffi::Enum)]
#[allow(missing_docs)]
pub enum Event {
    /// Two bodies touch now.
    ContactAdded { contact: Contact },
    /// They touched before too. Only with [`WorldSettings::persisted_events`].
    ContactPersisted { contact: Contact },
    /// They do not touch any more, or one of them sleeps or is gone.
    ContactRemoved { body1: u64, body2: u64, sub_shape1: u32, sub_shape2: u32 },
    /// The body woke up.
    BodyActivated { id: u64, user_data: u64 },
    /// The body sleeps, or it was removed.
    BodyDeactivated { id: u64, user_data: u64 },
}

impl Event {
    /// The order of the list. Several threads make the events, so only the order for one contact or one body is certain.
    fn key(&self) -> [u64; 5] {
        match *self {
            Self::ContactAdded { contact: ref c } | Self::ContactPersisted { contact: ref c } => {
                [0, c.body1, c.body2, c.sub_shape1.into(), c.sub_shape2.into()]
            }
            Self::ContactRemoved { body1, body2, sub_shape1, sub_shape2 } => {
                [0, body1, body2, sub_shape1.into(), sub_shape2.into()]
            }
            Self::BodyActivated { id, .. } | Self::BodyDeactivated { id, .. } => [1, id, 0, 0, 0],
        }
    }
}

/// How a contact is solved.
#[derive(Clone, Copy, Debug, PartialEq, uniffi::Record)]
pub struct ContactSettings {
    /// From 0 to 10.
    pub friction: f32,
    /// From 0 to 10.
    pub restitution: f32,
    /// A factor for the inverse mass and inertia of body 1, from 0.1 to 10. Give a pair of bodies always the same factors.
    /// For a body that the other one can hardly push use 0.1, and 10 for the other: together that is a factor of 100.
    pub inv_mass_scale1: f32,
    /// As above for body 2.
    pub inv_mass_scale2: f32,
    /// If the bodies do not collide. It cannot become false when one of the bodies is a sensor.
    pub is_sensor: bool,
    /// The velocity of the surface of body 2 minus that of body 1, for a conveyor belt: at most 1e5 m/s.
    pub linear_surface_velocity: Vec3,
    /// The same as an angular velocity around the center of mass of body 1: at most 50 rad/s.
    pub angular_surface_velocity: Vec3,
}

impl From<&physics::ContactSettings> for ContactSettings {
    fn from(s: &physics::ContactSettings) -> Self {
        Self {
            friction: s.combined_friction,
            restitution: s.combined_restitution,
            inv_mass_scale1: s.inv_mass_scale1,
            inv_mass_scale2: s.inv_mass_scale2,
            is_sensor: s.is_sensor,
            linear_surface_velocity: s.relative_linear_surface_velocity.into(),
            angular_surface_velocity: s.relative_angular_surface_velocity.into(),
        }
    }
}

impl ContactSettings {
    fn checked(self) -> Result<physics::ContactSettings> {
        let inv_mass_scale1 = check_range(self.inv_mass_scale1, MASS_SCALES, "inv_mass_scale1")?;
        let inv_mass_scale2 = check_range(self.inv_mass_scale2, MASS_SCALES, "inv_mass_scale2")?;
        Ok(physics::ContactSettings {
            combined_friction: check_range(self.friction, 0.0..=MAX_FACTOR, "friction")?,
            combined_restitution: check_range(self.restitution, 0.0..=MAX_FACTOR, "restitution")?,
            inv_mass_scale1,
            inv_inertia_scale1: inv_mass_scale1,
            inv_mass_scale2,
            inv_inertia_scale2: inv_mass_scale2,
            is_sensor: self.is_sensor,
            report_contact_solved: false,
            relative_linear_surface_velocity: self
                .linear_surface_velocity
                .checked(MAX_SPEED, "linear_surface_velocity")?,
            relative_angular_surface_velocity: self
                .angular_surface_velocity
                .checked(MAX_SURFACE_SPIN, "angular_surface_velocity")?,
        })
    }
}

/// Decides about contacts while a step runs. For everything else use [`World::take_events`](crate::World::take_events).
///
/// - Several threads call it at the same time, and the step waits for it: be fast.
/// - It must not use a `World`: each function gives [`JoltError::Busy`].
/// - It must not wait for another thread that uses the `World` of the step: that hangs forever, and nothing can find it.
/// - It must always give the same answer for the same contact, or runs are not equal.
/// - For a body with [`BodySettings::linear_cast`] one step can call it twice for one contact. For its hits the surface
///   velocity does nothing.
/// - After an error the contact gets the normal answer, the step goes on, and at its end [`World::step`](crate::World::step)
///   gives [`JoltError::Callback`] with one of the errors.
#[uniffi::export(foreign)]
pub trait ContactListener: Send + Sync {
    /// If the bodies can touch here. The contact has one point. It is not called for bodies that did not move, because the
    /// contact of the last step is used again.
    fn validate(&self, contact: Contact) -> Result<bool>;

    /// Gets the settings of a contact in each step and returns them, changed or not.
    fn adjust(&self, contact: Contact, settings: ContactSettings) -> Result<ContactSettings>;
}

impl From<uniffi::UnexpectedUniFFICallbackError> for JoltError {
    fn from(error: uniffi::UnexpectedUniFFICallbackError) -> Self {
        Self::Callback { text: error.reason, flags: 0 }
    }
}

thread_local! {
    static IS_IN_LISTENER: Cell<bool> = const { Cell::new(false) };
}

/// An error in a contact listener: the bodies are locked, and the call could hang.
pub(crate) fn check_not_in_listener() -> Result<()> {
    if IS_IN_LISTENER.get() { Err(JoltError::Busy) } else { Ok(()) }
}

/// While it exists, this thread is in the listener.
struct InListener;

impl InListener {
    fn enter() -> Self {
        IS_IN_LISTENER.set(true);
        Self
    }
}

impl Drop for InListener {
    fn drop(&mut self) {
        IS_IN_LISTENER.set(false);
    }
}

/// The user's listener and for each object layer if it wants the contacts.
type Listener = Option<(Arc<dyn ContactListener>, Vec<bool>)>;

/// Gets all callbacks of the engine.
pub(crate) struct Events {
    /// The number of the world.
    number: u32,
    has_persisted: bool,
    /// The events, and how many of them are from the last step or before it.
    list: Mutex<(Vec<Event>, usize)>,
    listener: Mutex<Listener>,
    error: Mutex<Option<String>>,
}

fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(PoisonError::into_inner)
}

impl Events {
    pub fn new(number: u32, has_persisted: bool) -> Self {
        Self { number, has_persisted, list: Mutex::default(), listener: Mutex::default(), error: Mutex::default() }
    }

    pub fn set_listener(&self, listener: Listener) {
        // The old one is dropped after the lock: this can call the other language
        let _old = std::mem::replace(&mut *lock(&self.listener), listener);
    }

    /// Forgets the events that nobody took after the last step.
    pub fn begin_step(&self) {
        let mut list = lock(&self.list);
        let num_old = std::mem::take(&mut list.1);
        list.0.drain(..num_old);
    }

    /// Gives an error of the listener.
    pub fn end_step(&self) -> Option<String> {
        let mut list = lock(&self.list);
        list.1 = list.0.len();
        lock(&self.error).take()
    }

    pub fn take(&self) -> Vec<Event> {
        let events = std::mem::take(&mut *lock(&self.list)).0;
        // With the place, because a contact can go and come again in each collision step
        let sorted: BTreeMap<_, _> =
            events.into_iter().enumerate().map(|(i, event)| ((event.key(), i), event)).collect();
        sorted.into_values().collect()
    }

    fn add(&self, event: Event) {
        lock(&self.list).0.push(event);
    }

    fn id(&self, id: BodyID) -> u64 {
        u64::from(self.number) << 32 | u64::from(id.get_index_and_sequence_number())
    }

    fn contact(&self, [body1, body2]: [BodyRef; 2], manifold: &ContactManifold) -> Contact {
        let points = |points: &[math::Vec3]| points.iter().map(|&p| (manifold.base_offset + p).into()).collect();
        Contact {
            body1: self.id(body1.get_id()),
            body2: self.id(body2.get_id()),
            user_data1: body1.get_user_data(),
            user_data2: body2.get_user_data(),
            sub_shape1: manifold.sub_shape_id1.get_value(),
            sub_shape2: manifold.sub_shape_id2.get_value(),
            normal: manifold.world_space_normal.into(),
            penetration_depth: manifold.penetration_depth,
            points1: points(&manifold.relative_contact_points_on1),
            points2: points(&manifold.relative_contact_points_on2),
        }
    }

    /// Asks the listener if it wants one of the layers. `None` is the normal answer.
    fn ask<R>(&self, bodies: [BodyRef; 2], f: impl FnOnce(&dyn ContactListener) -> Result<R>) -> Option<R> {
        let is_wanted = |layers: &[bool]| bodies.iter().any(|body| layers[usize::from(body.get_object_layer().0)]);
        // Before the copy, so that this is still set if the copy is the last one: freeing it can call the other language
        let _in_listener = InListener::enter();
        // A copy, so that the lock is free during the call
        let listener = lock(&self.listener).as_ref().filter(|(_, layers)| is_wanted(layers))?.0.clone();
        f(&*listener)
            .map_err(|error| {
                let text = if let JoltError::Callback { text, .. } = error { text } else { error.to_string() };
                lock(&self.error).get_or_insert(text);
            })
            .ok()
    }

    fn adjust(&self, bodies: [BodyRef; 2], manifold: &ContactManifold, settings: &mut physics::ContactSettings) {
        let old = ContactSettings::from(&*settings);
        let new = self.ask(bodies, |listener| {
            let new = listener.adjust(self.contact(bodies, manifold), old)?;
            check(new.is_sensor || !old.is_sensor, "is_sensor of a sensor cannot become false")?;
            new.checked()
        });
        if let Some(new) = new {
            *settings = new;
        }
    }
}

impl physics::ContactListener for Events {
    fn on_contact_validate(
        &self,
        _context: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        base_offset: math::RVec3,
        result: &CollideShapeResult,
    ) -> ValidateResult {
        let accept = self.ask([body1, body2], |listener| {
            listener.validate(Contact {
                body1: self.id(body1.get_id()),
                body2: self.id(body2.get_id()),
                user_data1: body1.get_user_data(),
                user_data2: body2.get_user_data(),
                sub_shape1: result.sub_shape_id1.get_value(),
                sub_shape2: result.sub_shape_id2.get_value(),
                normal: result.penetration_axis.normalized_or(math::Vec3::zero()).into(),
                penetration_depth: result.penetration_depth,
                points1: vec![(base_offset + result.contact_point_on1).into()],
                points2: vec![(base_offset + result.contact_point_on2).into()],
            })
        });
        match accept {
            None => ValidateResult::AcceptAllContactsForThisBodyPair,
            Some(true) => ValidateResult::AcceptContact,
            Some(false) => ValidateResult::RejectContact,
        }
    }

    fn on_contact_added(
        &self,
        _context: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        manifold: &ContactManifold,
        settings: &mut physics::ContactSettings,
    ) {
        self.adjust([body1, body2], manifold, settings);
        self.add(Event::ContactAdded { contact: self.contact([body1, body2], manifold) });
    }

    fn on_contact_persisted(
        &self,
        _context: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        manifold: &ContactManifold,
        settings: &mut physics::ContactSettings,
    ) {
        self.adjust([body1, body2], manifold, settings);
        if self.has_persisted {
            self.add(Event::ContactPersisted { contact: self.contact([body1, body2], manifold) });
        }
    }

    fn on_contact_removed(&self, _context: StepContext, pair: &SubShapeIDPair) {
        self.add(Event::ContactRemoved {
            body1: self.id(pair.body1_id),
            body2: self.id(pair.body2_id),
            sub_shape1: pair.sub_shape_id1.get_value(),
            sub_shape2: pair.sub_shape_id2.get_value(),
        });
    }
}

impl physics::BodyActivationListener for Events {
    fn on_body_activated(&self, id: BodyID, user_data: u64) {
        self.add(Event::BodyActivated { id: self.id(id), user_data });
    }

    fn on_body_deactivated(&self, id: BodyID, user_data: u64) {
        self.add(Event::BodyDeactivated { id: self.id(id), user_data });
    }
}
