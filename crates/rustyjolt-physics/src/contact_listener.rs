// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::*;
use rustyjolt_core::StaticArray;
use rustyjolt_math::{RVec3, Vec3, Vec4};

/// The contact points of two bodies, or of two parts of them.
#[derive(Clone, Debug, Default)]
pub struct ContactManifold {
    /// The points are relative to this.
    pub base_offset: RVec3,
    /// The direction that moves body 2 out of the collision along the shortest path.
    pub world_space_normal: Vec3,
    /// How deep the bodies are in each other. Negative for a contact that can come in this step.
    pub penetration_depth: f32,
    /// The part of body 1. When manifolds are combined it is one of the parts.
    pub sub_shape_id1: SubShapeID,
    /// The part of body 2. When manifolds are combined it is one of the parts.
    pub sub_shape_id2: SubShapeID,
    /// The points on body 1.
    pub relative_contact_points_on1: ContactPoints,
    /// The points on body 2.
    pub relative_contact_points_on2: ContactPoints,
}

impl ContactManifold {
    /// The manifold with body 1 and 2 exchanged.
    pub fn swap_shapes(&self) -> Self {
        Self {
            base_offset: self.base_offset,
            world_space_normal: -self.world_space_normal,
            penetration_depth: self.penetration_depth,
            sub_shape_id1: self.sub_shape_id2,
            sub_shape_id2: self.sub_shape_id1,
            relative_contact_points_on1: self.relative_contact_points_on2.clone(),
            relative_contact_points_on2: self.relative_contact_points_on1.clone(),
        }
    }

    /// A point on body 1.
    pub fn get_world_space_contact_point_on1(&self, index: usize) -> RVec3 {
        self.base_offset + self.relative_contact_points_on1[index]
    }

    /// A point on body 2.
    pub fn get_world_space_contact_point_on2(&self, index: usize) -> RVec3 {
        self.base_offset + self.relative_contact_points_on2[index]
    }
}

/// How a contact is solved. A [`ContactListener`] can change it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactSettings {
    /// See [`PhysicsSystem::set_combine_friction`].
    pub combined_friction: f32,
    /// See [`PhysicsSystem::set_combine_restitution`].
    pub combined_restitution: f32,
    /// Factor for the inverse mass of body 1: 0 is an infinite mass and 2 is half the mass. Give a pair of bodies
    /// always the same factors.
    pub inv_mass_scale1: f32,
    /// Factor for the inverse inertia of body 1, usually the same.
    pub inv_inertia_scale1: f32,
    /// Factor for the inverse mass of body 2.
    pub inv_mass_scale2: f32,
    /// Factor for the inverse inertia of body 2.
    pub inv_inertia_scale2: f32,
    /// If the bodies do not collide.
    pub is_sensor: bool,
    /// If [`ContactListener::on_contact_solved`] is called. Set it again in each step.
    pub report_contact_solved: bool,
    /// The velocity of the surface of body 2 minus that of body 1, for a conveyor belt.
    pub relative_linear_surface_velocity: Vec3,
    /// The angular velocity of the surface of body 2 minus that of body 1, around the center of mass of body 1.
    pub relative_angular_surface_velocity: Vec3,
}

/// In C++ the first two values and `is_sensor` have no default.
impl Default for ContactSettings {
    fn default() -> Self {
        Self {
            combined_friction: 0.0,
            combined_restitution: 0.0,
            inv_mass_scale1: 1.0,
            inv_inertia_scale1: 1.0,
            inv_mass_scale2: 1.0,
            inv_inertia_scale2: 1.0,
            is_sensor: false,
            report_contact_solved: false,
            relative_linear_surface_velocity: Vec3::zero(),
            relative_angular_surface_velocity: Vec3::zero(),
        }
    }
}

/// X, Y and Z are a point relative to [`SolvedContactManifold::friction_point`], and W is the impulse along the normal.
pub type SolvedContactPoints = StaticArray<Vec4, 4>;

/// The impulses of a contact in one step. The points are halfway between the points on the two bodies.
#[derive(Clone, Debug)]
pub struct SolvedContactManifold {
    /// Where friction works.
    pub friction_point: RVec3,
    /// See [`ContactManifold::world_space_normal`].
    pub world_space_normal: Vec3,
    /// The sum of the impulses on body 2; body 1 gets the opposite (unit: kg m/s).
    pub linear_impulse: Vec3,
    /// The sum of the angular impulses on body 1 around its center of mass (unit: kg m^2/s).
    pub angular_impulse1: Vec3,
    /// The sum of the angular impulses on body 2 around its center of mass (unit: kg m^2/s).
    pub angular_impulse2: Vec3,
    /// The friction impulse on body 2 (unit: kg m/s).
    pub friction_impulse: Vec3,
    /// The angular friction impulse on body 2 around the normal (unit: kg m^2/s).
    pub angular_friction_impulse: f32,
    /// See [`ContactManifold::sub_shape_id1`].
    pub sub_shape_id1: SubShapeID,
    /// See [`ContactManifold::sub_shape_id2`].
    pub sub_shape_id2: SubShapeID,
    /// The points with their impulses along the normal.
    pub relative_contact_points: SolvedContactPoints,
}

/// The answer of [`ContactListener::on_contact_validate`]. The strongest "no" is the highest.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum ValidateResult {
    /// Accepts this and all other contacts of the two bodies.
    AcceptAllContactsForThisBodyPair,
    /// Accepts this contact.
    AcceptContact,
    /// Rejects this contact.
    RejectContact,
    /// Rejects this and all other contacts of the two bodies.
    RejectAllContactsForThisBodyPair,
}

/// What a callback of a step can read. In C++ these are the interfaces with `NoLock` in their name.
#[derive(Clone, Copy)]
pub struct StepContext<'a> {
    bodies: Bodies<'a>,
    broad_phase: &'a dyn BroadPhaseQuery,
    contacts: &'a ContactConstraintManager,
}

impl<'a> StepContext<'a> {
    /// The step makes it.
    pub fn new(
        bodies: Bodies<'a>,
        broad_phase: &'a dyn BroadPhaseQuery,
        contacts: &'a ContactConstraintManager,
    ) -> Self {
        Self { bodies, broad_phase, contacts }
    }

    /// All bodies. A listener must not get them, because it could move a body in the step:
    ///
    /// ```compile_fail,E0624
    /// fn on_contact(c: rustyjolt_physics::StepContext) { c.bodies(); }
    /// ```
    pub(crate) fn bodies(self) -> Bodies<'a> {
        self.bodies
    }

    /// A body, `None` when it does not exist.
    pub fn body(self, id: BodyID) -> Option<BodyRef<'a>> {
        self.bodies.try_get(id)
    }

    /// Finds bodies by their bounding boxes.
    pub fn broad_phase_query(self) -> &'a dyn BroadPhaseQuery {
        self.broad_phase
    }

    /// Finds collisions with the shapes of the bodies. Do not use it in [`ContactListener::on_contact_removed`] when the
    /// result matters: see there.
    pub fn narrow_phase_query(self) -> NarrowPhaseQuery<'a> {
        NarrowPhaseQuery::for_step(self.bodies, self.broad_phase)
    }

    /// See [`PhysicsSystem::were_bodies_in_contact`].
    pub fn were_bodies_in_contact(self, id1: BodyID, id2: BodyID) -> bool {
        self.contacts.were_bodies_in_contact(id1, id2)
    }
}

/// Gets the contacts of a step. The user implements it.
///
/// Several threads call it at the same time, but not for one pair of bodies. All bodies are locked, so a function of
/// the physics system that locks panics: use the context. A thread that the callback starts and waits for must not call
/// such a function either, or the step never ends.
///
/// A body with [`EMotionQuality::LinearCast`] can get "added" and "persisted" for one contact in the same step.
pub trait ContactListener: Send + Sync {
    /// Can reject a contact. An [`ObjectLayerPairFilter`] is faster. The motion type of body 1 is not lower than that
    /// of body 2; when they are equal the ID of body 1 is lower. The result is relative to the base offset. It is not
    /// called when the contacts of the last step are used again.
    fn on_contact_validate(
        &self,
        _context: StepContext,
        _body1: BodyRef,
        _body2: BodyRef,
        _base_offset: RVec3,
        _result: &CollideShapeResult,
    ) -> ValidateResult {
        ValidateResult::AcceptAllContactsForThisBodyPair
    }

    /// There is a new contact. The ID of body 1 is lower than that of body 2. The velocities are those before the
    /// contact.
    fn on_contact_added(
        &self,
        _context: StepContext,
        _body1: BodyRef,
        _body2: BodyRef,
        _manifold: &ContactManifold,
        _settings: &mut ContactSettings,
    ) {
        {}
    }

    /// The contact was also there in the last step. The ID of body 1 is lower than that of body 2.
    fn on_contact_persisted(
        &self,
        _context: StepContext,
        _body1: BodyRef,
        _body2: BodyRef,
        _manifold: &ContactManifold,
        _settings: &mut ContactSettings,
    ) {
        {}
    }

    /// The impulses of a contact with [`ContactSettings::report_contact_solved`], once for each collision step.
    fn on_contact_solved(
        &self,
        _context: StepContext,
        _body1: BodyRef,
        _body2: BodyRef,
        _manifold: &SolvedContactManifold,
    ) {
        {}
    }

    /// The contact is not there any more, or one of the bodies sleeps. The sub shape IDs are those of the
    /// last step. A body can be destroyed: then the context does not have it.
    ///
    /// It runs while other threads solve the positions, which is a data race in C++. You can rely on what a step does not
    /// change, such as the ID, the user data, the shape, the layer and the motion type. The position, the rotation and the
    /// bounding box of a moving body can be a mix of old and new components, so the rotation is perhaps not normalized. A
    /// query of the shapes can then miss a body or find a wrong hit, and in a debug build it can panic. Remember the IDs and
    /// make the query after the update.
    fn on_contact_removed(&self, _context: StepContext, _pair: &SubShapeIDPair) {
        {}
    }
}
