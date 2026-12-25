// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use crate::*;
use contact_setup::ContactSetupPoints;
use contact_solver::{Points, dot, multiply, normals, point};
use rustyjolt_core::{
    Hash, StaticArray,
    sync::{AtomicU32, Mutex, MutexGuard, Ordering::Relaxed, RwLock, RwLockReadGuard},
};
use rustyjolt_math::{Mat44, Quat, RVec3, Real, Vec3, Vec4, std_max};
use std::io::Result;
use std::sync::{Arc, PoisonError};

/// The maximum number of jobs that find contacts. C++ calls it `cMaxConcurrency`.
const MAX_JOBS: u32 = 32;

/// Calculates friction or restitution of a contact from those of the bodies.
pub type CombineFunction = fn(BodyRef, SubShapeID, BodyRef, SubShapeID) -> f32;

/// The functions of the user for contacts. A step has a copy.
#[derive(Clone)]
#[allow(missing_docs)]
pub struct ContactCallbacks {
    pub listener: Option<Arc<dyn ContactListener>>,
    pub combine_friction: CombineFunction,
    pub combine_restitution: CombineFunction,
}

/// The defaults of C++: friction `sqrt(f1 * f2)` and restitution `max(r1, r2)`.
impl Default for ContactCallbacks {
    fn default() -> Self {
        Self {
            listener: None,
            combine_friction: |body1, _, body2, _| (body1.get_friction() * body2.get_friction()).sqrt(),
            combine_restitution: |body1, _, body2, _| std_max(body1.get_restitution(), body2.get_restitution()),
        }
    }
}

impl ContactCallbacks {
    /// Calls [`ContactListener::on_contact_validate`].
    pub fn validate_contact_point(
        &self,
        context: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        base_offset: RVec3,
        result: &CollideShapeResult,
    ) -> ValidateResult {
        match &self.listener {
            Some(listener) => listener.on_contact_validate(context, body1, body2, base_offset, result),
            None => ValidateResult::AcceptAllContactsForThisBodyPair,
        }
    }
}

/// Calls a method with the motion types of both bodies as parameters, as the dispatch tables of C++.
macro_rules! with_motion_types {
    ($this:ident.$method:ident($body1:ident, $body2:ident, $($arg:expr),*)) => {
        match $body1.get_motion_type() as u8 * 3 + $body2.get_motion_type() as u8 {
            2 => $this.$method::<STATIC, DYNAMIC>($body1, $body2, $($arg),*),
            5 => $this.$method::<KINEMATIC, DYNAMIC>($body1, $body2, $($arg),*),
            6 => $this.$method::<DYNAMIC, STATIC>($body1, $body2, $($arg),*),
            7 => $this.$method::<DYNAMIC, KINEMATIC>($body1, $body2, $($arg),*),
            8 => $this.$method::<DYNAMIC, DYNAMIC>($body1, $body2, $($arg),*),
            // Without a dynamic body there is no constraint
            _ => $this.$method::<KINEMATIC, KINEMATIC>($body1, $body2, $($arg),*),
        }
    };
}

/// If there is a contact to solve. One of the bodies must have a mass.
#[inline(always)]
fn has_constraint<const A: u8, const B: u8>(settings: &ContactSettings, body1: BodyRef, body2: BodyRef) -> bool {
    debug_assert!(
        settings.is_sensor || !(body1.is_sensor() || body2.is_sensor()),
        "Sensors cannot be converted into regular bodies by a contact callback!"
    );
    !settings.is_sensor
        && (A == DYNAMIC && settings.inv_mass_scale1 != 0.0 || B == DYNAMIC && settings.inv_mass_scale2 != 0.0)
}

/// What the functions of a [`ContactWriter`] need from the step.
#[derive(Clone, Copy)]
#[allow(missing_docs)]
pub struct ContactContext<'a> {
    pub step: StepContext<'a>,
    pub callbacks: &'a ContactCallbacks,
    pub settings: &'a PhysicsSettings,
    pub gravity: Vec3,
    pub delta_time: f32,
    pub active_bodies: &'a ActiveBodies,
    pub islands: &'a IslandBuilder,
}

impl<'a> ContactContext<'a> {
    fn setup(&self) -> ContactSetup<'a> {
        ContactSetup { settings: self.settings, gravity: self.gravity, delta_time: self.delta_time }
    }
}

/// What a job added.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ContactCounts {
    /// To size the cache of the next step.
    pub num_body_pairs: u32,
    /// To size the cache of the next step.
    pub num_manifolds: u32,
    /// The bits of `EPhysicsUpdateError`.
    pub errors: u32,
}

/// The contacts and the cache with those of the last step.
pub struct ContactConstraintManager {
    max_constraints: u32,
    callbacks: RwLock<ContactCallbacks>,
    /// By job.
    lists: Box<[Mutex<ContactList>]>,
    /// The handle for each index.
    handles: Box<[AtomicU32]>,
    /// Also counts the contacts above the maximum.
    num_constraints: AtomicU32,
    caches: ManifoldCaches,
}

impl ContactConstraintManager {
    /// Higher numbers than the limits of C++ are lowered. C++ calls it `Init`.
    pub fn new(max_body_pairs: u32, max_contact_constraints: u32) -> Self {
        let max_constraints = max_contact_constraints.clamp(4, MAX_CONTACT_CONSTRAINTS_LIMIT);
        Self {
            max_constraints,
            callbacks: RwLock::default(),
            lists: (0..MAX_JOBS).map(|_| Mutex::default()).collect(),
            handles: (0..max_constraints).map(|_| AtomicU32::new(0)).collect(),
            num_constraints: AtomicU32::new(0),
            caches: ManifoldCaches::new(max_body_pairs, max_constraints),
        }
    }

    /// Changes listener or combine functions.
    pub fn set_callbacks(&self, change: impl FnOnce(&mut ContactCallbacks)) {
        change(&mut self.callbacks.write().unwrap_or_else(PoisonError::into_inner));
    }

    /// The listener and the combine functions.
    pub fn get_callbacks(&self) -> ContactCallbacks {
        self.callbacks.read().unwrap_or_else(PoisonError::into_inner).clone()
    }

    /// The maximum number of contacts.
    pub fn get_max_constraints(&self) -> u32 {
        self.max_constraints
    }

    fn list(&self, job: u32) -> MutexGuard<'_, ContactList> {
        self.lists[job as usize].lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Locks what a job that finds contacts needs. `job` is the number of the job, below 32, and `None` for continuous
    /// collision detection. C++ calls it `GetContactAllocator`.
    pub fn begin_job(&self, job: Option<u32>) -> ContactJob<'_> {
        let step = self.caches.step();
        ContactJob {
            manager: self,
            contacts: job.map(|job| (job, self.list(job))),
            write_cache: self.caches.write(step),
            read_cache: self.caches.read(step),
        }
    }

    /// Takes the contacts after all jobs that find them. It does not take more than the maximum.
    pub fn take_contacts(&self) -> Contacts {
        let num_constraints = self.num_constraints.load(Relaxed).min(self.max_constraints);
        let lists = (0..MAX_JOBS).map(|job| std::mem::take(&mut *self.list(job))).collect();
        let handles = self.handles[..num_constraints as usize].iter().map(|handle| handle.load(Relaxed)).collect();
        Contacts::new(lists, handles)
    }

    /// Gives the memory back for the next step. C++ calls it `RecycleConstraintBuffer`.
    pub fn recycle(&self, contacts: Contacts) {
        for (job, mut list) in (0..).zip(contacts.into_parts().0) {
            list.clear();
            *self.list(job) = list;
        }
        self.num_constraints.store(0, Relaxed);
    }

    /// Locks the cache of this step for the impulses. A job does this once: all threads change the counter of the lock, so
    /// a lock for each island is slow.
    pub fn impulse_cache(&self) -> ImpulseCache<'_> {
        ImpulseCache(self.caches.write(self.caches.step()))
    }

    /// See [`ImpulseCache::store_applied_impulses`].
    pub fn store_applied_impulses(&self, contacts: &Contacts, solver: &ContactSolver) {
        self.impulse_cache().store_applied_impulses(contacts, solver);
    }

    /// See [`ImpulseCache::report_contacts_solved`].
    pub fn report_contacts_solved(
        &self,
        context: StepContext,
        callbacks: &ContactCallbacks,
        contacts: &Contacts,
        handles: &[AtomicU32],
        num_to_report: u32,
    ) {
        self.impulse_cache().report_contacts_solved(context, callbacks, contacts, handles, num_to_report);
    }

    /// Calls [`ContactListener::on_contact_removed`] and makes this cache the one of the last step. C++ calls it
    /// `FinalizeContactCacheAndCallContactPointRemovedCallbacks`.
    pub fn finalize_cache_and_call_contact_removed(
        &self,
        context: StepContext,
        callbacks: &ContactCallbacks,
        expected_num_body_pairs: u32,
        expected_num_manifolds: u32,
    ) {
        profile!("ContactConstraintManager::FinalizeContactCacheAndCallContactPointRemovedCallbacks");
        let removed = |listener: &Arc<dyn ContactListener>| {
            let listener = listener.clone();
            move |pair: &SubShapeIDPair| listener.on_contact_removed(context, pair)
        };
        let removed = callbacks.listener.as_ref().map(removed);
        let removed = removed.as_ref().map(|removed| removed as &dyn Fn(&SubShapeIDPair));
        self.caches.finalize(expected_num_body_pairs, expected_num_manifolds, removed);
    }

    /// See [`PhysicsSystem::were_bodies_in_contact`].
    pub fn were_bodies_in_contact(&self, id1: BodyID, id2: BodyID) -> bool {
        self.caches.were_bodies_in_contact(id1, id2)
    }

    /// Forgets all contacts, after a panic in a step.
    pub fn clear(&self) {
        self.caches.clear();
        (0..MAX_JOBS).for_each(|job| self.list(job).clear());
        self.num_constraints.store(0, Relaxed);
    }

    /// Saves the contacts of the last step.
    pub fn save_state(&self, stream: &mut StateRecorder, filter: Option<&dyn StateRecorderFilter>) -> Result<()> {
        self.caches.save_state(stream, filter.unwrap_or(&()))
    }

    /// Restores them.
    pub fn restore_state(&self, stream: &mut StateRecorder, filter: Option<&dyn StateRecorderFilter>) -> Result<()> {
        self.caches.restore_state(stream, filter.unwrap_or(&()))
    }
}

/// The cache of this step, while the impulses are written.
pub struct ImpulseCache<'a>(RwLockReadGuard<'a, ManifoldCache>);

impl ImpulseCache<'_> {
    /// Writes the impulses into the cache for the next step.
    pub fn store_applied_impulses(&self, contacts: &Contacts, solver: &ContactSolver) {
        for (&handle, l) in solver.handles().iter().zip(solver.lambdas()) {
            let c = contacts.get(handle);
            let non_penetration = l[POINTS..].iter().copied().take(c.num_points.into());
            let friction = [l[FRICTION1], l[FRICTION2]];
            self.0.from_handle(c.handle).store_applied_impulses(non_penetration, friction, l[ANGULAR_FRICTION]);
        }
    }

    /// Calls [`ContactListener::on_contact_solved`] with the impulses in the cache. So each batch of the island must call
    /// [`store_applied_impulses`](Self::store_applied_impulses) before `LargeIslandSplitter::mark_batch_processed`.
    pub fn report_contacts_solved(
        &self,
        context: StepContext,
        callbacks: &ContactCallbacks,
        contacts: &Contacts,
        handles: &[AtomicU32],
        num_to_report: u32,
    ) {
        let Some(listener) = &callbacks.listener else {
            debug_assert!(false, "Only a listener can ask for this");
            return;
        };
        let contacts = handles.iter().map(|handle| contacts.get(handle.load(Relaxed)));
        let reported = contacts.filter(|c| c.flags & Contact::REPORT_SOLVED != 0).take(num_to_report as usize);
        let mut num_reported = 0;
        for c in reported {
            let (body1, body2) = (context.bodies().get(c.body1.get_index()), context.bodies().get(c.body2.get_index()));
            listener.on_contact_solved(
                context,
                body1,
                body2,
                &solved_manifold(c, self.0.from_handle(c.handle), body1, body2),
            );
            num_reported += 1;
        }
        debug_assert_eq!(num_reported, num_to_report);
    }
}

/// The impulses of a contact, from the cache. C++ calls it `sReportContactSolved`.
fn solved_manifold(c: &Contact, kv: MKeyValue, body1: BodyRef, body2: BodyRef) -> SolvedContactManifold {
    let (key, manifold) = (kv.key(), kv.get());
    let vec3 = |q: Quad| Vec3::new(q.0[0], q.0[1], q.0[2]);
    let (normal, [lambda1, lambda2]) = (vec3(c.normal), manifold.friction_lambda);
    let friction_impulse = lambda1 * vec3(c.tangent1) + lambda2 * vec3(c.tangent2);
    let angular_friction_impulse = manifold.angular_friction_lambda;

    // The bodies did not move since the setup, so these are the points of the solver
    let (com1, com2) = (body1.get_center_of_mass_position(), body2.get_center_of_mass_position());
    let (rotation1, rotation2) = (Mat44::rotation(body1.get_rotation()), Mat44::rotation(body2.get_rotation()));
    let points: StaticArray<[Vec3; 2], MAX_CONTACT_POINTS> = manifold
        .contact_points
        .iter()
        .map(|p| [rotation1.multiply_3x3(p.position1.into()), rotation2.multiply_3x3(p.position2.into())])
        .collect();
    let (mut friction_r1, mut friction_r2) = (Vec3::zero(), Vec3::zero());
    for [r1, r2] in points.iter() {
        friction_r1 += *r1;
        friction_r2 += *r2;
    }
    let inv_num_points = 1.0 / points.len() as f32;
    friction_r1 *= inv_num_points;
    friction_r2 *= inv_num_points;
    let friction_point = (0.5 as Real) * ((com1 + friction_r1) + (com2 + friction_r2));
    let com1_plus_com2 = Vec3::from(com1 - friction_point) + Vec3::from(com2 - friction_point);

    let angular_friction = angular_friction_impulse * normal;
    let mut solved = SolvedContactManifold {
        friction_point,
        world_space_normal: normal,
        linear_impulse: friction_impulse,
        angular_impulse1: -friction_r1.cross(friction_impulse) - angular_friction,
        angular_impulse2: friction_r2.cross(friction_impulse) + angular_friction,
        friction_impulse,
        angular_friction_impulse,
        sub_shape_id1: key.sub_shape_id1,
        sub_shape_id2: key.sub_shape_id2,
        relative_contact_points: SolvedContactPoints::default(),
    };
    for ([r1, r2], point) in points.iter().zip(manifold.contact_points.iter()) {
        let lambda = point.non_penetration_lambda;
        let impulse = lambda * normal;
        solved.linear_impulse += impulse;
        solved.angular_impulse1 -= r1.cross(impulse);
        solved.angular_impulse2 += r2.cross(impulse);
        solved.relative_contact_points.push(Vec4::from_vec3(0.5 * (com1_plus_com2 + *r1 + *r2), lambda));
    }
    solved
}

/// The locks of a job that finds contacts.
pub struct ContactJob<'a> {
    manager: &'a ContactConstraintManager,
    contacts: Option<(u32, MutexGuard<'a, ContactList>)>,
    write_cache: RwLockReadGuard<'a, ManifoldCache>,
    read_cache: RwLockReadGuard<'a, ManifoldCache>,
}

impl ContactJob<'_> {
    /// Adds contacts.
    pub fn writer<'b>(&'b mut self, context: ContactContext<'b>) -> ContactWriter<'b> {
        ContactWriter {
            context,
            manager: self.manager,
            contacts: self.contacts.as_mut().map(|(job, list)| (*job, &mut **list)),
            allocator: self.write_cache.get_contact_allocator(),
            read_cache: &self.read_cache,
            body_pair: None,
            manifold: ContactManifold::default(),
            #[cfg(feature = "debug-renderer")]
            draw: None,
        }
    }
}

/// Adds contacts and pairs of bodies to the cache. Each job has its own. C++ calls it `ContactAllocator`.
pub struct ContactWriter<'a> {
    context: ContactContext<'a>,
    manager: &'a ContactConstraintManager,
    contacts: Option<(u32, &'a mut ContactList)>,
    allocator: ContactAllocator<'a>,
    read_cache: &'a ManifoldCache,
    /// The pair that was started last. C++ calls it `BodyPairHandle`.
    body_pair: Option<BPKeyValue<'a>>,
    /// Memory for a manifold for the listener, because it is large.
    manifold: ContactManifold,
    /// What the step draws.
    #[cfg(feature = "debug-renderer")]
    pub(crate) draw: Option<&'a crate::draw::StepDraw>,
}

/// The body with the lower ID is the first one.
fn sort_bodies<'a>(body1: BodyRef<'a>, body2: BodyRef<'a>) -> (BodyRef<'a>, BodyRef<'a>, BodyPair) {
    let (body1, body2) = if body1.get_id() < body2.get_id() { (body1, body2) } else { (body2, body1) };
    (body1, body2, BodyPair { body_a: body1.get_id(), body_b: body2.get_id() })
}

/// Position and rotation of body 2 in the space of body 1.
#[inline(always)]
fn relative_pose(body1: BodyRef, body2: BodyRef) -> (Vec3, Quat) {
    let inv_r1 = Lanes::from(body1.get_rotation().conjugated().get_xyzw());
    let delta = Vec3::from(body2.get_center_of_mass_position() - body1.get_center_of_mass_position());
    let [x, y, z, w] = inv_r1.multiply_quat(body2.get_rotation().get_xyzw().into()).to_array();
    // As `Quat * Vec3`
    let delta = Lanes::from(delta);
    let a = inv_r1.cross(delta);
    let r = inv_r1.to_array()[3] * a + inv_r1.cross(a);
    ((delta + (r + r)).into(), Quat::new(x, y, z, w))
}

impl ContactWriter<'_> {
    /// Uses the contacts of the last step when the bodies did not move relative to each other. Returns true when the
    /// pair is done.
    pub fn get_contacts_from_cache(&mut self, body1: BodyRef, body2: BodyRef) -> bool {
        let (body1, body2, key) = sort_bodies(body1, body2);
        let key_hash = key.get_hash();
        let Some(old_pair) = self.read_cache.find_body_pair(&key, key_hash) else { return false };
        let old_pair = old_pair.get();

        let settings = self.context.settings;
        let (delta_position, delta_rotation) = relative_pose(body1, body2);
        let old_delta_position = Vec3::from(old_pair.delta_position);
        if (delta_position - old_delta_position).length_sq() > settings.body_pair_cache_max_delta_position_sq {
            return false;
        }
        // p q^* of two quaternions has W = cos(angle / 2) = p . q
        let old_delta_rotation = Quat::load_float3(old_pair.delta_rotation);
        if delta_rotation.dot(old_delta_rotation).abs() < settings.body_pair_cache_cos_max_delta_rotation_div2 {
            return false;
        }

        if let Some(new_pair) = self.allocator.create_body_pair(&key, key_hash, &old_pair)
            && old_pair.first_cached_manifold != INVALID_MANIFOLD_HANDLE
        {
            let first = old_pair.first_cached_manifold;
            new_pair.set_first_cached_manifold(with_motion_types!(self.copy_manifolds(body1, body2, first)));
        }
        true
    }

    /// Adds the manifolds of the last step again and returns the first one. C++ calls it
    /// `TemplatedGetContactsFromCache`.
    fn copy_manifolds<const A: u8, const B: u8>(&mut self, body1: BodyRef, body2: BodyRef, first: u32) -> u32 {
        let rotations = [Columns::rotation(body1.get_rotation()), Columns::rotation(body2.get_rotation())];
        let delta_com = Vec3::from(body1.get_center_of_mass_position() - body2.get_center_of_mass_position());
        let delta = normals(delta_com);
        let mut activate_and_link_bodies = true;
        let (mut next, mut new_handle) = (first, INVALID_MANIFOLD_HANDLE);
        while next != INVALID_MANIFOLD_HANDLE {
            let old = self.read_cache.from_handle(next);
            let key = old.key();
            let key_hash = key.get_hash();
            let Some(new) = self.allocator.copy_manifold(old, key_hash, new_handle) else { break };
            new_handle = new.handle();

            let mut settings = self.default_settings(body1, key.sub_shape_id1, body2, key.sub_shape_id2);
            let normal = Vec3::from(rotations[1].multiply_3x3(old.contact_normal())).normalized();
            let (local, lambdas) = old.points_in_lanes();
            let r = [multiply(&rotations[0], &local[0]), multiply(&rotations[1], &local[1])];
            let distance = |k: usize| r[0][k] - r[1][k] + delta[k];
            let penetration = dot(&[distance(0), distance(1), distance(2)], &normals(normal));
            let num_points = old.num_points();
            let points = ContactSetupPoints { num_points, r, penetration, local, lambdas };

            if let Some(listener) = &self.context.callbacks.listener {
                let m = &mut self.manifold;
                m.base_offset = body1.get_center_of_mass_position();
                m.world_space_normal = normal;
                (m.sub_shape_id1, m.sub_shape_id2) = (key.sub_shape_id1, key.sub_shape_id2);
                m.relative_contact_points_on1.clear();
                m.relative_contact_points_on2.clear();
                // The cache does not have the depth
                m.penetration_depth = -f32::MAX;
                for i in 0..num_points {
                    let (on1, on2) = (point(&r[0], i), point(&r[1], i) - delta_com);
                    m.relative_contact_points_on1.push(on1);
                    m.relative_contact_points_on2.push(on2);
                    m.penetration_depth = std_max(m.penetration_depth, (on1 - on2).dot(normal));
                }
                listener.on_contact_persisted(self.context.step, body1, body2, m, &mut settings);
            }

            if has_constraint::<A, B>(&settings, body1, body2) {
                let setup = self.context.setup();
                let Some(contact) =
                    self.create_constraint::<A, B>(&mut activate_and_link_bodies, body1, body2, key_hash, new_handle)
                else {
                    break;
                };
                setup.create::<A, B>(
                    contact,
                    [body1, body2],
                    &rotations,
                    normal,
                    &points,
                    old.friction_lambdas(),
                    &settings,
                );
                #[cfg(feature = "debug-renderer")]
                if let Some(draw) = self.draw {
                    let drawn = crate::draw::DrawnContact {
                        local: &points.local,
                        num_points,
                        lambdas: points.lambdas.to_array(),
                        friction_lambdas: old.friction_lambdas(),
                        combined_friction: settings.combined_friction,
                        normal,
                    };
                    draw.contact(body1, body2, &drawn, rustyjolt_math::Color::YELLOW);
                }
            }
            old.add_flags(CachedManifold::CONTACT_PERSISTED);
            next = old.next_with_same_body_pair();
        }
        new_handle
    }

    /// Friction and restitution of a contact before the listener changes them.
    fn default_settings(
        &self,
        body1: BodyRef,
        sub_shape_id1: SubShapeID,
        body2: BodyRef,
        sub_shape_id2: SubShapeID,
    ) -> ContactSettings {
        let callbacks = self.context.callbacks;
        ContactSettings {
            combined_friction: (callbacks.combine_friction)(body1, sub_shape_id1, body2, sub_shape_id2),
            combined_restitution: (callbacks.combine_restitution)(body1, sub_shape_id1, body2, sub_shape_id2),
            is_sensor: body1.is_sensor() || body2.is_sensor(),
            ..Default::default()
        }
    }

    /// Makes space for a contact, activates and links the bodies. `None` when there are too many contacts.
    #[inline(always)]
    fn create_constraint<const A: u8, const B: u8>(
        &mut self,
        activate_and_link_bodies: &mut bool,
        body1: BodyRef,
        body2: BodyRef,
        sort_key: u64,
        handle: u32,
    ) -> Option<&mut Contact> {
        let index = self.manager.num_constraints.fetch_add(1, Relaxed);
        if index >= self.manager.max_constraints {
            self.allocator.errors |= EPhysicsUpdateError::CONTACT_CONSTRAINTS_FULL;
            return None;
        }

        let context = &self.context;
        let (dynamic1, dynamic2) = (A == DYNAMIC, B == DYNAMIC);
        if std::mem::take(activate_and_link_bodies) {
            let wake_up = [(body1, dynamic1), (body2, dynamic2)].into_iter();
            let wake_up = wake_up.filter(|(body, dynamic)| *dynamic && !body.is_active());
            let ids: StaticArray<BodyID, 2> = wake_up.map(|(body, _)| body.get_id()).collect();
            if !ids.is_empty() {
                context.active_bodies.activate(context.step.bodies(), &ids);
            }
            // A contact cannot change a kinematic body, so that does not connect islands
            if dynamic1 && dynamic2 {
                let index = BodyRef::get_index_in_active_bodies_internal;
                context.islands.link_bodies(index(body1), index(body2));
            }
        }
        let first_dynamic = if dynamic1 { body1 } else { body2 };
        debug_assert!(first_dynamic.is_dynamic());
        context.islands.link_contact(index, first_dynamic.get_index_in_active_bodies_internal());

        let (job, list) = self.contacts.as_mut().expect("continuous collision detection has no contacts to solve");
        self.manager.handles[index as usize].store(*job << Contacts::SLOT_BITS | list.len() as u32, Relaxed);
        let contact = list.add();
        contact.sort_key = [sort_key as u32, (sort_key >> 32) as u32];
        contact.handle = handle;
        Some(contact)
    }

    /// Starts a pair of bodies. False when the cache is full.
    pub fn add_body_pair(&mut self, body1: BodyRef, body2: BodyRef) -> bool {
        let (body1, body2, key) = sort_bodies(body1, body2);
        let (delta_position, delta_rotation) = relative_pose(body1, body2);
        let pair = CachedBodyPair {
            delta_position: delta_position.store_float3(),
            delta_rotation: delta_rotation.store_float3(),
            first_cached_manifold: INVALID_MANIFOLD_HANDLE,
        };
        self.body_pair = self.allocator.create_body_pair(&key, key.get_hash(), &pair);
        self.body_pair.is_some()
    }

    /// Adds a contact of the pair that was started last, and calls the listener. The first contact that is not of a
    /// sensor activates the bodies and links them in the island builder; then it clears the flag.
    pub fn add_contact_constraint(
        &mut self,
        activate_and_link_bodies: &mut bool,
        body1: BodyRef,
        body2: BodyRef,
        manifold: &ContactManifold,
    ) {
        profile!("ContactConstraintManager::AddContactConstraint");
        debug_assert!(manifold.world_space_normal.is_normalized(1.0e-6));
        let is_swapped = body2.get_id() < body1.get_id();
        let (body1, body2, _) = sort_bodies(body1, body2);
        with_motion_types!(self.add_sorted(body1, body2, activate_and_link_bodies, manifold, is_swapped));
    }

    /// C++ calls it `TemplatedAddContactConstraint`.
    fn add_sorted<const A: u8, const B: u8>(
        &mut self,
        body1: BodyRef,
        body2: BodyRef,
        activate_and_link_bodies: &mut bool,
        manifold: &ContactManifold,
        is_swapped: bool,
    ) {
        let m = ManifoldRef::new(manifold, is_swapped);
        let key = m.key(body1, body2);
        let key_hash = key.get_hash();

        // The points in the space of the bodies
        let coms = [body1, body2].map(|body| Vec3::from(body.get_center_of_mass_position() - manifold.base_offset));
        let inverse1 = Columns::rotation(body1.get_rotation().conjugated());
        let inverse2 = Columns::rotation(body2.get_rotation().conjugated());
        debug_assert!(m.on1.len() <= MAX_CONTACT_POINTS && m.on1.len() == m.on2.len());
        let points = [points_in_lanes(m.on1), points_in_lanes(m.on2)];
        // As `Mat44::inverse_rotation_translation(rotation, com) * point`
        let to_local = |inverse: &Columns, com: Vec3, p: &Points| {
            let (p, t) = (multiply(inverse, p), normals((-inverse.multiply_3x3(com.into())).into()));
            [p[0] + t[0], p[1] + t[1], p[2] + t[2]]
        };
        let local = [to_local(&inverse1, coms[0], &points[0]), to_local(&inverse2, coms[1], &points[1])];
        let cached = NewManifold {
            next_with_same_body_pair: self.body_pair.expect("no pair was started").get().first_cached_manifold,
            contact_normal: Vec3::from(inverse2.multiply_3x3(m.normal.into())).normalized().into(),
            num_points: m.on1.len(),
            local,
        };
        let Some(new) = self.allocator.create_new_manifold(&key, key_hash, &cached) else { return };

        let mut settings = self.default_settings(body1, m.sub_shape_id1, body2, m.sub_shape_id2);
        let old = self.read_cache.find_manifold(&key, key_hash);
        self.call_listener(old.is_some(), body1, body2, manifold, is_swapped, &mut settings);
        let (mut friction_lambdas, mut lambdas) = ([0.0; 3], [0.0; MAX_CONTACT_POINTS]);
        if let Some(old) = old {
            old.add_flags(CachedManifold::CONTACT_PERSISTED);
            friction_lambdas = old.friction_lambdas();
            // Take the impulse of a close point
            let max_dist_sq = Lanes::splat(self.context.settings.contact_point_preserve_lambda_max_dist_sq);
            let (old_local, old_lambdas) = old.points_in_lanes();
            for (i, lambda) in lambdas.iter_mut().enumerate().take(m.on1.len()) {
                // A bit for each old point that is close, as `Vec3::is_close`
                let close = |k: usize| {
                    let (old, new) = (&old_local[k], normals(point(&local[k], i)));
                    let delta = [new[0] - old[0], new[1] - old[1], new[2] - old[2]];
                    dot(&delta, &delta).less_or_equal(max_dist_sq)
                };
                // Behind the last old point the impulse is 0, as without a close point
                let close = close(0) & close(1);
                if close != 0 {
                    *lambda = old_lambdas.to_array()[close.trailing_zeros() as usize & 3];
                }
            }
        }

        if has_constraint::<A, B>(&settings, body1, body2) {
            let setup = self.context.setup();
            let Some(contact) =
                self.create_constraint::<A, B>(activate_and_link_bodies, body1, body2, key_hash, new.handle())
            else {
                // The next step does not find this contact in the pair. C++ also clears its points, but their impulses
                // are 0, so nobody sees them.
                return;
            };
            let relative = |p: &Points, com: Vec3| {
                let com = normals(com);
                [p[0] - com[0], p[1] - com[1], p[2] - com[2]]
            };
            let delta = |k: usize| points[0][k] - points[1][k];
            let points = ContactSetupPoints {
                num_points: m.on1.len(),
                r: [relative(&points[0], coms[0]), relative(&points[1], coms[1])],
                penetration: dot(&[delta(0), delta(1), delta(2)], &normals(m.normal)),
                local,
                lambdas: Quad(lambdas).into(),
            };
            let transposed = |m: &Columns| {
                let [x, y, z, _] = Lanes::transpose([m.0[0], m.0[1], m.0[2], Lanes::zero()]);
                Columns([x, y, z])
            };
            let rotations = [transposed(&inverse1), transposed(&inverse2)];
            setup.create::<A, B>(contact, [body1, body2], &rotations, m.normal, &points, friction_lambdas, &settings);
            #[cfg(feature = "debug-renderer")]
            if let Some(draw) = self.draw {
                let drawn = crate::draw::DrawnContact {
                    local: &points.local,
                    num_points: m.on1.len(),
                    lambdas,
                    friction_lambdas,
                    combined_friction: settings.combined_friction,
                    normal: m.normal,
                };
                draw.contact(body1, body2, &drawn, rustyjolt_math::Color::ORANGE);
            }
        }
        if let Some(pair) = self.body_pair {
            pair.set_first_cached_manifold(new.handle());
        }
    }

    /// Tells the listener of a contact.
    fn call_listener(
        &mut self,
        is_persisted: bool,
        body1: BodyRef,
        body2: BodyRef,
        manifold: &ContactManifold,
        is_swapped: bool,
        settings: &mut ContactSettings,
    ) {
        let Some(listener) = &self.context.callbacks.listener else { return };
        let mut m = manifold;
        if is_swapped {
            // As `swap_shapes`, without a copy of all points that are possible
            let swapped = &mut self.manifold;
            swapped.base_offset = manifold.base_offset;
            swapped.world_space_normal = -manifold.world_space_normal;
            swapped.penetration_depth = manifold.penetration_depth;
            (swapped.sub_shape_id1, swapped.sub_shape_id2) = (manifold.sub_shape_id2, manifold.sub_shape_id1);
            swapped.relative_contact_points_on1.clear();
            swapped.relative_contact_points_on2.clear();
            manifold.relative_contact_points_on2.iter().for_each(|&p| swapped.relative_contact_points_on1.push(p));
            manifold.relative_contact_points_on1.iter().for_each(|&p| swapped.relative_contact_points_on2.push(p));
            m = swapped;
        }
        if is_persisted {
            listener.on_contact_persisted(self.context.step, body1, body2, m, settings);
        } else {
            listener.on_contact_added(self.context.step, body1, body2, m, settings);
        }
    }

    /// For a contact of continuous collision detection: puts it in the cache, and calls the listener.
    ///
    /// Sets the friction, restitution and sensor flag of `settings`. As in C++ the other values stay: the scales of the
    /// mass and inertia of a soft body that was hit before, which the listener then sees for this contact.
    pub fn on_ccd_contact_added(
        &mut self,
        body1: BodyRef,
        body2: BodyRef,
        manifold: &ContactManifold,
        settings: &mut ContactSettings,
    ) {
        debug_assert!(manifold.world_space_normal.is_normalized(1.0e-6));
        let new = self.default_settings(body1, manifold.sub_shape_id1, body2, manifold.sub_shape_id2);
        (settings.combined_friction, settings.combined_restitution) = (new.combined_friction, new.combined_restitution);
        settings.is_sensor = false; // CCD has no sensors
        if self.context.callbacks.listener.is_some() {
            let is_swapped = body2.get_id() < body1.get_id();
            let (body1, body2, _) = sort_bodies(body1, body2);
            let key = ManifoldRef::new(manifold, is_swapped).key(body1, body2);
            let key_hash = key.get_hash();
            // The entry only tells that the listener knows the contact, in this step and in the next one
            let ccd_contact = CachedManifold::ccd_contact();
            let is_new = self.allocator.find_or_create_manifold(&key, key_hash, &ccd_contact).1;
            let old = if is_new { self.read_cache.find_manifold(&key, key_hash) } else { None };
            // A contact can be persisted several times in a step, because only the listener gives the settings
            self.call_listener(!is_new || old.is_some(), body1, body2, manifold, is_swapped, settings);
            if let Some(old) = old {
                old.add_flags(CachedManifold::CONTACT_PERSISTED);
            }
            if is_swapped {
                // CCD does not use the surface velocity
                let s = &mut *settings;
                std::mem::swap(&mut s.inv_mass_scale1, &mut s.inv_mass_scale2);
                std::mem::swap(&mut s.inv_inertia_scale1, &mut s.inv_inertia_scale2);
            }
        }
        debug_assert!(
            settings.is_sensor || !(body1.is_sensor() || body2.is_sensor()),
            "Sensors cannot be converted into regular bodies by a contact callback!"
        );
    }

    /// The result of the job.
    pub fn finish(self) -> ContactCounts {
        let ContactAllocator { num_body_pairs, num_manifolds, errors, .. } = self.allocator;
        ContactCounts { num_body_pairs, num_manifolds, errors: errors.0 }
    }
}

/// At most 4 points, 0 behind the last one.
#[inline(always)]
fn points_in_lanes(points: &[Vec3]) -> Points {
    let row = |i: usize| points.get(i).map_or(Lanes::zero(), |&p| p.into());
    let [x, y, z, _] = Lanes::transpose([row(0), row(1), row(2), row(3)]);
    [x, y, z]
}

/// A manifold for the body with the lower ID as body 1.
struct ManifoldRef<'a> {
    normal: Vec3,
    sub_shape_id1: SubShapeID,
    sub_shape_id2: SubShapeID,
    on1: &'a [Vec3],
    on2: &'a [Vec3],
}

impl<'a> ManifoldRef<'a> {
    fn new(m: &'a ContactManifold, is_swapped: bool) -> Self {
        let (on1, on2) = (&*m.relative_contact_points_on1, &*m.relative_contact_points_on2);
        let (sub_shape_id1, sub_shape_id2) = (m.sub_shape_id1, m.sub_shape_id2);
        if is_swapped {
            let normal = -m.world_space_normal;
            Self { normal, sub_shape_id1: sub_shape_id2, sub_shape_id2: sub_shape_id1, on1: on2, on2: on1 }
        } else {
            Self { normal: m.world_space_normal, sub_shape_id1, sub_shape_id2, on1, on2 }
        }
    }

    fn key(&self, body1: BodyRef, body2: BodyRef) -> SubShapeIDPair {
        let (sub_shape_id1, sub_shape_id2) = (self.sub_shape_id1, self.sub_shape_id2);
        SubShapeIDPair { body1_id: body1.get_id(), sub_shape_id1, body2_id: body2.get_id(), sub_shape_id2 }
    }
}
