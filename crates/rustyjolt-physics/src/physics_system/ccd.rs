// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

//! Continuous collision detection: bodies that move far in a step are cast, and stop at their first hit.

use super::step_world::{CCDBody, Step, StepWorld, lock};
use crate::*;
use rustyjolt_core::sync::{Mutex, Ordering::Relaxed};
use rustyjolt_core::{JobScope, quick_sort};
use rustyjolt_geometry::{RayInvDirection, ray_aabox};
use rustyjolt_math::{Mat44, RMat44, RVec3, Vec3, Vec4, clamp};
use std::sync::Arc;

/// The number of casts for a job.
const CCD_BODIES_PER_JOB: usize = 4;

/// The job that takes the bodies for continuous collision detection and starts the jobs that cast them.
pub fn post_integrate_velocity(world: &Arc<StepWorld>, step: &Step, scope: &JobScope) {
    let ccd_bodies: Vec<_> = std::mem::take(&mut *lock(&step.found_ccd_bodies)).into_iter().map(Mutex::new).collect();
    debug_assert!(ccd_bodies.len() <= world.active_bodies().get_num_active_ccd_bodies() as usize);
    let num_jobs = ccd_bodies.len().div_ceil(CCD_BODIES_PER_JOB).min(world.max_concurrency as usize);
    assert!(step.ccd_bodies.set(ccd_bodies).is_ok());
    let jobs = &step.jobs;
    if num_jobs == 0 {
        jobs.contact_removed_callbacks.remove_dependency();
        return;
    }
    jobs.resolve_ccd_contacts.add_dependency(num_jobs as u32);
    jobs.contact_removed_callbacks.add_dependency(num_jobs as u32 - 1); // It has 1 already
    let find = world.job(step, "FindCCDContacts", |world, step, _| {
        find_ccd_contacts(world, step);
        step.jobs.resolve_ccd_contacts.remove_dependency();
        step.jobs.contact_removed_callbacks.remove_dependency();
    });
    scope.create_jobs("FindCCDContacts", num_jobs, 0, find);
}

/// How far a body still moves in this step. C++ calls it `sCalculateBodyMotion`.
///
/// As in C++ this is also not zero for a body with `LinearCast` that was too slow for a cast and has moved already.
fn calculate_body_motion(body: BodyRef, delta_time: f32) -> Vec3 {
    if body.is_dynamic() && body.get_motion_quality() == EMotionQuality::LinearCast {
        delta_time * body.get_linear_velocity()
    } else {
        Vec3::zero()
    }
}

/// The place in [`Step::ccd_bodies`] of a body that is cast. C++ calls it `sGetCCDBody`.
fn get_ccd_body(body: BodyRef, step: &Step) -> Option<usize> {
    if !body.is_rigid_body() || !body.is_active() {
        return None;
    }
    // Bodies that were activated after the map was made are not in it
    let map = step.active_body_to_ccd_body.get()?;
    let i = map.get(body.get_index_in_active_bodies_internal() as usize)?.load(Relaxed);
    (i != Step::NO_CCD_BODY).then_some(i as usize)
}

/// Finds how far a body can move until it is `max_penetration` in another one.
struct NarrowPhaseCollector<'a> {
    world: &'a StepWorld,
    ccd_body: CCDBody,
    /// The hit of `ccd_body`.
    result: ShapeCastResult,
    /// If the listener must still accept the pair of bodies.
    validate_body_pair: bool,
    /// If the listener rejected all other hits of the pair.
    reject_all: bool,
    early_out_fraction: f32,
    context: Option<TransformedShape>,
}

impl CollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> for NarrowPhaseCollector<'_> {
    fn get_early_out_fraction(&self) -> f32 {
        self.early_out_fraction
    }

    fn reset_early_out_fraction(&mut self, fraction: f32) {
        self.early_out_fraction = fraction;
    }

    fn set_context(&mut self, context: Option<&TransformedShape>) {
        self.context = context.cloned();
    }

    fn get_context(&self) -> Option<&TransformedShape> {
        self.context.as_ref()
    }

    fn add_hit(&mut self, result: &ShapeCastResult) {
        let ccd_body = &mut self.ccd_body;
        let fraction = result.fraction;
        if fraction >= ccd_body.fraction_plus_slop {
            return;
        }

        // The normal points to body 2. The body can move a distance `d` more until the penetration is the maximum:
        // max_penetration / d = cos(angle between normal and movement) = normal . delta_position / |delta_position|, so as
        // a fraction it is d / |delta_position| = max_penetration / normal . delta_position
        let normal = result.base.penetration_axis.normalized();
        let denominator = normal.dot(ccd_body.delta_position);
        // Not above 0: a fraction above 1 has no use either
        if denominator <= ccd_body.max_penetration {
            return;
        }
        let fraction_plus_slop = fraction + ccd_body.max_penetration / denominator;
        // The order of the broad phase depends on how its tree was built, so of equal hits take the lowest ID
        let id2 = result.base.body_id2;
        let is_better = fraction_plus_slop < ccd_body.fraction_plus_slop
            || fraction_plus_slop == ccd_body.fraction_plus_slop
                && !ccd_body.body_id2.is_invalid()
                && id2 < ccd_body.body_id2;
        if !is_better {
            return;
        }

        let bodies = self.world.bodies();
        let body2 = bodies.get(id2.get_index());
        if self.validate_body_pair {
            let body1 = bodies.get(ccd_body.body_id1.get_index());
            // The base offset is the start of the cast
            let base_offset = body1.get_center_of_mass_position();
            let context = self.world.context();
            match self.world.callbacks.validate_contact_point(context, body1, body2, base_offset, &result.base) {
                ValidateResult::AcceptContact => {}
                ValidateResult::AcceptAllContactsForThisBodyPair => self.validate_body_pair = false,
                ValidateResult::RejectContact => return,
                ValidateResult::RejectAllContactsForThisBodyPair => {
                    self.reject_all = true;
                    self.force_early_out();
                    return;
                }
            }
        }

        ccd_body.contact_normal = normal;
        ccd_body.body_id2 = id2;
        ccd_body.sub_shape_id1 = result.base.sub_shape_id1;
        ccd_body.sub_shape_id2 = result.base.sub_shape_id2;
        ccd_body.fraction = fraction;
        ccd_body.fraction_plus_slop = fraction_plus_slop;
        self.result.clone_from(result);

        // The cast was relative to body 2, which also moves
        let movement2 = fraction * calculate_body_motion(body2, self.world.step_delta_time);
        if !movement2.is_near_zero(1.0e-12) {
            let hit = &mut self.result.base;
            hit.contact_point_on1 += movement2;
            hit.contact_point_on2 += movement2;
            hit.shape1_face.iter_mut().chain(hit.shape2_face.iter_mut()).for_each(|v| *v += movement2);
        }
        self.update_early_out_fraction(fraction_plus_slop);
    }
}

/// Casts the shape of a body against the bodies with a bounding box that it hits.
struct BroadPhaseCollector<'a> {
    step: &'a Step,
    body1: BodyRef<'a>,
    body1_extent: Vec3,
    shape_cast: RShapeCast<'a>,
    settings: ShapeCastSettings,
    collector: NarrowPhaseCollector<'a>,
    early_out_fraction: f32,
}

impl CollisionCollector<BroadPhaseCastResult, CollisionCollectorTraitsCastShape> for BroadPhaseCollector<'_> {
    fn get_early_out_fraction(&self) -> f32 {
        self.early_out_fraction
    }

    fn reset_early_out_fraction(&mut self, fraction: f32) {
        self.early_out_fraction = fraction;
    }

    fn set_context(&mut self, _context: Option<&TransformedShape>) {}

    fn get_context(&self) -> Option<&TransformedShape> {
        None
    }

    fn add_hit(&mut self, result: &BroadPhaseCastResult) {
        debug_assert!(result.fraction <= self.early_out_fraction, "the broad phase must not pass this hit");
        let (body1, world) = (self.body1, self.collector.world);
        if body1.get_id() == result.body_id {
            return;
        }
        // When both bodies are cast, the one with the lower ID finds the hit
        let body2 = world.bodies().get(result.body_id.get_index());
        if body1.get_id() > body2.get_id() && get_ccd_body(body2, self.step).is_some() {
            return;
        }
        if !body1.get_collision_group().can_collide(body2.get_collision_group()) || body2.is_sensor() {
            return;
        }

        // The movement relative to body 2
        let direction = self.shape_cast.direction - calculate_body_motion(body2, world.step_delta_time);
        if direction.length_sq() < self.collector.ccd_body.linear_cast_threshold_sq {
            return;
        }

        // The broad phase did not know the movement of body 2. So as in C++ it finds no body 2 that starts further away than
        // body 1 moves, also if both move and meet.
        let mut bounds = body2.get_world_space_bounds();
        bounds.min -= self.body1_extent;
        bounds.max += self.body1_extent;
        let center = self.shape_cast.shape_world_bounds.get_center();
        let hit_fraction = ray_aabox(center, &RayInvDirection::new(direction), &bounds);
        if hit_fraction > self.get_positive_early_out_fraction() {
            return;
        }

        let collector = &mut self.collector;
        collector.early_out_fraction = self.early_out_fraction;
        collector.validate_body_pair = true;
        collector.reject_all = false;
        self.settings.base.active_edge_movement_direction = direction;

        let filter = world.options.sim_shape_filter.as_deref();
        let filter = filter.map(|filter| SimShapeFilterWrapper { filter, body1, body2 });
        let filter = filter.as_ref().map_or_else(ShapeFilterArg::default, |filter| ShapeFilterArg::new(filter));

        // `TransformedShape::cast_shape`, without a clone of the shape: all threads would change its reference count
        let (position2, rotation2) = (body2.get_center_of_mass_position(), body2.get_rotation());
        let sub_shape_id = SubShapeIDCreator::default();
        collector.context = Some(TransformedShape::new(position2, rotation2, None, body2.get_id(), sub_shape_id));
        let base_offset = self.shape_cast.center_of_mass_start.get_translation();
        let relative_cast = RShapeCast { direction, ..self.shape_cast };
        CollisionDispatch::cast_shape_vs_shape_world_space(
            &relative_cast.post_translated(-base_offset).into(),
            &self.settings,
            body2.get_shape(),
            Vec3::one(),
            filter.with_body_id2(body2.get_id()),
            &body2.get_center_of_mass_transform().post_translated(-base_offset).to_mat44(),
            sub_shape_id,
            sub_shape_id,
            collector,
        );
        if !collector.reject_all {
            let fraction = collector.early_out_fraction;
            self.update_early_out_fraction(fraction);
        }
    }
}

/// The job that finds the first hit of the bodies.
fn find_ccd_contacts(world: &StepWorld, step: &Step) {
    let (shared, physics_settings) = (&world.shared, &world.options.settings);
    let mut contact_job = shared.contacts.begin_job(None);
    let mut contacts = contact_job.writer(world.contact_context());
    let mut settings = ShapeCastSettings {
        use_shrunken_shape_and_convex_radius: true,
        return_deepest_point: true,
        ..ShapeCastSettings::default()
    };
    settings.set_back_face_mode(EBackFaceMode::IgnoreBackFaces);
    settings.base.collect_faces_mode = ECollectFacesMode::CollectFaces;
    settings.base.active_edge_mode = if physics_settings.check_active_edges {
        EActiveEdgeMode::CollideOnlyWithActive
    } else {
        EActiveEdgeMode::CollideWithAll
    };

    let ccd_bodies = step.ccd_bodies.get().expect("the bodies are set before this job is made");
    while let Some(i) = step.next_ccd_body.take(1, ccd_bodies.len() as u32) {
        let ccd_body = &ccd_bodies[i.start as usize];
        let start = *lock(ccd_body);
        let body = world.bodies().get(start.body_id1.get_index());
        let layer = body.get_object_layer();
        let com = body.get_center_of_mass_transform();
        let shape_cast = RShapeCast::new(body.get_shape(), Vec3::one(), com, start.delta_position);
        let mut collector = BroadPhaseCollector {
            step,
            body1: body,
            body1_extent: shape_cast.shape_world_bounds.get_extent(),
            shape_cast,
            settings,
            collector: NarrowPhaseCollector {
                world,
                ccd_body: start,
                result: ShapeCastResult::default(),
                validate_body_pair: true,
                reject_all: false,
                early_out_fraction: CollisionCollectorTraitsCastShape::INITIAL_EARLY_OUT_FRACTION,
                context: None,
            },
            early_out_fraction: CollisionCollectorTraitsCastShape::INITIAL_EARLY_OUT_FRACTION,
        };
        shared.broad_phase.cast_aabox_no_lock(
            &AABoxCast { box_: shape_cast.shape_world_bounds, direction: shape_cast.direction },
            &mut collector,
            &DefaultBroadPhaseLayerFilter {
                object_vs_broad_phase_layer_filter: &*shared.object_vs_broad_phase_layer_filter,
                layer,
            },
            &DefaultObjectLayerFilter { object_layer_pair_filter: &*shared.object_layer_pair_filter, layer },
        );

        let NarrowPhaseCollector { ccd_body: mut found, result, .. } = collector.collector;
        if found.fraction_plus_slop < 1.0 {
            add_contact(world, &mut contacts, body, &com, &mut found, &result.base);
            *lock(ccd_body) = found;
        }
    }

    let counts = contacts.finish();
    step.num_body_pairs.fetch_add(counts.num_body_pairs, Relaxed);
    step.num_manifolds.fetch_add(counts.num_manifolds, Relaxed);
    world.errors.fetch_or(counts.errors, Relaxed);
}

/// Calls the contact listener for a hit and finds where the impulse works.
fn add_contact(
    world: &StepWorld,
    contacts: &mut ContactWriter,
    body1: BodyRef,
    com1: &RMat44,
    ccd_body: &mut CCDBody,
    hit: &CollideShapeResult,
) {
    let body2 = world.bodies().get(ccd_body.body_id2.get_index());
    let mut manifold = ContactManifold {
        base_offset: com1.get_translation(),
        world_space_normal: ccd_body.contact_normal,
        penetration_depth: hit.penetration_depth,
        sub_shape_id1: hit.sub_shape_id1,
        sub_shape_id2: hit.sub_shape_id2,
        relative_contact_points_on1: ContactPoints::default(),
        relative_contact_points_on2: ContactPoints::default(),
    };
    manifold_between_two_faces(
        hit.contact_point_on1,
        hit.contact_point_on2,
        hit.penetration_axis,
        world.options.settings.manifold_tolerance,
        &hit.shape1_face,
        &hit.shape2_face,
        &mut manifold.relative_contact_points_on1,
        &mut manifold.relative_contact_points_on2,
    );
    ccd_body.contact_settings = contacts.on_ccd_contact_added(body1, body2, &manifold);
    if ccd_body.contact_settings.is_sensor {
        // The listener made it a sensor, so the body does not stop
        ccd_body.fraction_plus_slop = 1.0;
        ccd_body.body_id2 = BodyID::INVALID;
        return;
    }

    // An impulse at the average point has the same result as impulses at all points
    let points = &manifold.relative_contact_points_on2;
    let point = if points.len() > 1 {
        points.iter().fold(Vec3::zero(), |sum, &point| sum + point) / points.len() as f32
    } else {
        hit.contact_point_on2
    };
    ccd_body.contact_point_on2 = manifold.base_offset + point;
}

/// The job that moves these bodies until their hit, and changes their velocities.
pub fn resolve_ccd_contacts(world: &StepWorld, step: &Step) {
    let mut ccd_bodies: Vec<CCDBody> = step.ccd_bodies.get().into_iter().flatten().map(|body| *lock(body)).collect();
    // The first hits come first. This makes the result independent of the threads, and a body can ignore a later hit when
    // it was hit itself.
    let mut order: Vec<u32> = (0..ccd_bodies.len() as u32).collect();
    let key = |&i: &u32| (ccd_bodies[i as usize].fraction_plus_slop, ccd_bodies[i as usize].body_id1);
    quick_sort(&mut order, |a, b| key(a) < key(b));

    let bodies = world.bodies();
    // C++ activates them in batches of 64, which has the same result
    let mut bodies_to_activate = Vec::new();
    for i in order {
        let ccd_body = ccd_bodies[i as usize];
        let body1 = bodies.get_step(ccd_body.body_id1.get_index());
        if !ccd_body.body_id2.is_invalid() {
            let body2 = bodies.get_step(ccd_body.body_id2.get_index());
            let ccd_body2 = get_ccd_body(*body2, step).map(|i| &mut ccd_bodies[i]);
            let mut is_hit = true;
            if let Some(ccd_body2) = ccd_body2 {
                debug_assert_eq!(ccd_body2.body_id1, ccd_body.body_id2);
                debug_assert_ne!(ccd_body2.body_id2, ccd_body.body_id1, "only one of the two bodies finds the hit");
                // Only its own hit is later, so body 2 stops here. The listener already got that hit, because to call it
                // now would need all manifolds, and only one thread could do it.
                if ccd_body2.fraction > ccd_body.fraction {
                    ccd_body2.body_id2 = BodyID::INVALID;
                    ccd_body2.fraction_plus_slop = ccd_body.fraction;
                }
                // If body 2 stopped before, there is no collision, but the last position that is known to be good is still
                // that of the hit
                is_hit = ccd_body2.fraction >= ccd_body.fraction;
            }
            if is_hit {
                solve_contact(world, &ccd_body, body1, body2);
                if body2.is_dynamic() && !body2.is_active() {
                    bodies_to_activate.push(ccd_body.body_id2);
                }
            }
        }
        body1.add_position_step(ccd_body.delta_position * ccd_body.fraction_plus_slop);
    }
    world.active_bodies().activate(bodies, &bodies_to_activate);
}

/// `ContactConstraintPart<Dynamic, Dynamic>` of C++ for a single iteration.
struct ContactPart {
    r1_x_axis: Vec3,
    r2_x_axis: Vec3,
    inv_i1_r1_x_axis: Vec3,
    inv_i2_r2_x_axis: Vec3,
    effective_mass: f32,
    bias: f32,
}

/// Mass and inertia of the bodies, 0 for a body 2 that is not dynamic, and the contact point relative to both.
struct Masses {
    inv_m1: f32,
    inv_m2: f32,
    inv_i1: Mat44,
    inv_i2: Mat44,
    r1: Vec3,
    r2: Vec3,
}

/// Linear and angular velocity of body 1, then of body 2.
type Velocities = [Vec3; 4];

impl Masses {
    /// C++ `CalculateConstraintProperties`.
    fn part(&self, axis: Vec3, bias: f32) -> ContactPart {
        debug_assert!(axis.is_normalized(1.0e-5));
        let r1_x_axis = self.r1.cross(axis);
        let inv_i1_r1_x_axis = self.inv_i1.multiply_3x3(r1_x_axis);
        let mut inverse = self.inv_m1 + inv_i1_r1_x_axis.dot(r1_x_axis);
        let r2_x_axis = self.r2.cross(axis);
        let inv_i2_r2_x_axis = self.inv_i2.multiply_3x3(r2_x_axis);
        inverse += self.inv_m2 + inv_i2_r2_x_axis.dot(r2_x_axis);
        // Without mass the constraint does nothing
        let effective_mass = if inverse < f32::MIN_POSITIVE { 0.0 } else { 1.0 / inverse };
        ContactPart { r1_x_axis, r2_x_axis, inv_i1_r1_x_axis, inv_i2_r2_x_axis, effective_mass, bias }
    }

    /// Changes the velocities and returns the impulse. C++ `SolveVelocityConstraint`.
    fn solve(&self, axis: Vec3, bias: f32, v: &mut Velocities, min: f32, max: f32) -> f32 {
        let part = self.part(axis, bias);
        let mut jv = axis * (v[0] - v[2]);
        jv += part.r1_x_axis * v[1];
        jv -= part.r2_x_axis * v[3];
        let lambda = clamp(0.0 + part.effective_mass * (jv.reduce_sum() - part.bias), min, max);
        if lambda != 0.0 {
            v[0] -= (lambda * self.inv_m1) * axis;
            v[1] -= lambda * part.inv_i1_r1_x_axis;
            v[2] += (lambda * self.inv_m2) * axis;
            v[3] += lambda * part.inv_i2_r2_x_axis;
        }
        lambda
    }
}

/// Changes the velocities of the bodies of a hit. C++ calls it `sSolveCCDContact`.
fn solve_contact(world: &StepWorld, ccd_body: &CCDBody, body1: BodyStep, body2: BodyStep) {
    let (settings, normal) = (&ccd_body.contact_settings, ccd_body.contact_normal);
    let [r1, r2] = contact_offsets(ccd_body, *body1, *body2);
    let is_dynamic2 = body2.is_dynamic();
    let masses = Masses {
        inv_m1: settings.inv_mass_scale1 * body1.get_inverse_mass(),
        inv_m2: if is_dynamic2 { settings.inv_mass_scale2 * body2.get_inverse_mass_unchecked() } else { 0.0 },
        inv_i1: settings.inv_inertia_scale1 * body1.get_inverse_inertia(),
        inv_i2: if is_dynamic2 { settings.inv_inertia_scale2 * body2.get_inverse_inertia() } else { Mat44::zero() },
        r1,
        r2,
    };

    let relative_velocity = body2.get_point_velocity_com(r2) - body1.get_point_velocity_com(r1);
    let normal_velocity = relative_velocity.dot(normal);
    let has_restitution =
        settings.combined_restitution > 0.0 && normal_velocity < -world.options.settings.min_velocity_for_restitution;
    let bias = if has_restitution { settings.combined_restitution * normal_velocity } else { 0.0 };

    let is_static2 = body2.is_static();
    let [linear2, angular2] =
        if is_static2 { [Vec3::zero(); 2] } else { [body2.get_linear_velocity(), body2.get_angular_velocity()] };
    let mut v = [body1.get_linear_velocity(), body1.get_angular_velocity(), linear2, angular2];
    let normal_impulse = masses.solve(normal, bias, &mut v, -f32::MAX, f32::MAX);

    let mut friction_impulse = Vec3::zero();
    if settings.combined_friction > 0.0 {
        let direction = relative_velocity - normal_velocity * normal;
        let length_sq = direction.length_sq();
        if length_sq > 1.0e-12 {
            let direction = direction / length_sq.sqrt();
            let max = settings.combined_friction * normal_impulse;
            friction_impulse = masses.solve(direction, 0.0, &mut v, -max, max) * direction;
        }
    }

    body1.set_linear_velocity_clamped(v[0]);
    body1.set_angular_velocity_clamped(v[1]);
    if !is_static2 {
        body2.set_linear_velocity_clamped(v[2]);
        body2.set_angular_velocity_clamped(v[3]);
    }
    if settings.report_contact_solved {
        report_contact_solved(world, ccd_body, *body1, *body2, normal_impulse, friction_impulse);
    }
}

/// The contact point relative to body 1 at the time of the hit, and to body 2.
fn contact_offsets(ccd_body: &CCDBody, body1: BodyRef, body2: BodyRef) -> [Vec3; 2] {
    let com1: RVec3 = body1.get_center_of_mass_position() + ccd_body.fraction * ccd_body.delta_position;
    [com1, body2.get_center_of_mass_position()].map(|com| Vec3::from(ccd_body.contact_point_on2 - com))
}

/// Calls [`ContactListener::on_contact_solved`]. C++ calls it `ReportCCDContactSolved`.
fn report_contact_solved(
    world: &StepWorld,
    ccd_body: &CCDBody,
    body1: BodyRef,
    body2: BodyRef,
    normal_impulse: f32,
    friction_impulse: Vec3,
) {
    let Some(listener) = &world.callbacks.listener else {
        debug_assert!(false, "Only a listener can ask for this");
        return;
    };
    // The normal points to body 2, which gets the positive impulse
    let [r1, r2] = contact_offsets(ccd_body, body1, body2);
    let linear_impulse = normal_impulse * ccd_body.contact_normal + friction_impulse;
    let mut manifold = SolvedContactManifold {
        friction_point: ccd_body.contact_point_on2,
        world_space_normal: ccd_body.contact_normal,
        linear_impulse,
        angular_impulse1: -r1.cross(linear_impulse),
        angular_impulse2: r2.cross(linear_impulse),
        friction_impulse,
        angular_friction_impulse: 0.0,
        sub_shape_id1: ccd_body.sub_shape_id1,
        sub_shape_id2: ccd_body.sub_shape_id2,
        relative_contact_points: SolvedContactPoints::default(),
    };
    manifold.relative_contact_points.push(Vec4::from_vec3(Vec3::zero(), normal_impulse));

    // The lowest ID is body 1, as in the other callbacks
    if body1.get_id() < body2.get_id() {
        listener.on_contact_solved(world.context(), body1, body2, &manifold);
    } else {
        let m = &mut manifold;
        m.world_space_normal = -m.world_space_normal;
        m.friction_impulse = -m.friction_impulse;
        m.linear_impulse = -m.linear_impulse;
        std::mem::swap(&mut m.angular_impulse1, &mut m.angular_impulse2);
        std::mem::swap(&mut m.sub_shape_id1, &mut m.sub_shape_id2);
        listener.on_contact_solved(world.context(), body2, body1, m);
    }
}
