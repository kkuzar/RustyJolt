// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_core::UnorderedMap;
use rustyjolt_math::{JPH_PI, Quat, RVec3, Vec3, std_max};
use rustyjolt_physics::*;
use std::sync::{Arc, Mutex, OnceLock, Weak};

struct PredictedVelocity {
    body_id: BodyID,
    linear_velocity: Vec3,
    angular_velocity: Vec3,
}

#[derive(Clone)]
struct PredictedImpulses {
    friction_point: RVec3,
    result: CollisionEstimationResult,
}

/// What the contacts need.
#[derive(Default)]
struct Listener {
    system: OnceLock<Weak<PhysicsSystem>>,
    body: OnceLock<[BodyID; 5]>,
    predicted_velocities: Mutex<Vec<PredictedVelocity>>,
    predicted_impulses: Mutex<UnorderedMap<SubShapeIDPair, PredictedImpulses>>,
}

/// A contact listener that rejects, changes and predicts contacts.
#[derive(Default)]
pub struct ContactListenerTest(Arc<Listener>);

fn text(v: Vec3) -> String {
    format!("{}, {}, {}", v.get_x(), v.get_y(), v.get_z())
}

fn impulses(values: impl IntoIterator<Item = f32>) -> String {
    values.into_iter().map(|impulse| format!("{impulse:.6} ")).collect()
}

impl Sample for ContactListenerTest {
    fn contact_listener(&self) -> Option<Arc<dyn ContactListener>> {
        Some(self.0.clone())
    }

    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        _ = self.0.system.set(Arc::downgrade(&context.system));

        // Floor
        context.create_floor(200.0)?;

        let box_shape = Shape::from(BoxShape::new(Vec3::new(0.5, 1.0, 2.0), DEFAULT_CONVEX_RADIUS, None)?);
        let tilted = Quat::rotation(Vec3::axis_x(), 0.25 * JPH_PI);
        let add = |mut settings: BodyCreationSettings| {
            settings.allow_sleeping = false;
            context.body_interface().create_and_add_body(&settings, EActivation::Activate)
        };
        let moving = |shape, x, rotation| {
            let position = RVec3::new(x, 10.0, 0.0);
            BodyCreationSettings::new(shape, position, rotation, EMotionType::Dynamic, layers::MOVING)
        };

        let body1 = add(moving(box_shape.clone(), 0.0, Quat::identity()))?;
        let body2 = add(moving(box_shape, 5.0, tilted))?;
        let body3 = add(moving(SphereShape::new(2.0, None)?.into(), 10.0, tilted))?;

        let mut compound_shape = StaticCompoundShapeSettings::default();
        let capsule = Shape::from(CapsuleShape::new(5.0, 1.0, None)?);
        compound_shape.base.add_shape(Vec3::zero(), Quat::identity(), capsule, 0);
        for y in [-5.0, 5.0] {
            let sphere = Shape::from(SphereShape::new(2.0, None)?);
            compound_shape.base.add_shape(Vec3::new(0.0, y, 0.0), Quat::identity(), sphere, 0);
        }
        let body4 = add(moving(compound_shape.create()?, 15.0, tilted))?;

        let mut compound_shape2 = StaticCompoundShapeSettings::default();
        // The second one will become a sensor in the contact callback
        for half_extent in [1.0, 2.0] {
            let shape = BoxShape::new(Vec3::replicate(half_extent), DEFAULT_CONVEX_RADIUS, None)?;
            compound_shape2.base.add_shape(Vec3::zero(), Quat::identity(), Shape::from(shape), 0);
        }
        let mut bcs5 = moving(compound_shape2.create()?, 20.0, Quat::identity());
        // Needed in order to prevent the physics system from combining contacts between sensor and non-sensor sub shapes
        bcs5.use_manifold_reduction = false;
        let body5 = add(bcs5)?;

        _ = self.0.body.set([body1, body2, body3, body4, body5]);
        Ok(())
    }

    fn post_physics_update(&mut self, context: &mut SampleContext, _delta_time: f32) {
        for v in self.0.predicted_velocities.lock().unwrap().drain(..) {
            if let Some(lock) = context.system.get_body_lock_interface().read(v.body_id) {
                let body = lock.body();
                let linear_velocity = body.get_linear_velocity();
                let angular_velocity = body.get_angular_velocity();
                let diff_v = (v.linear_velocity - linear_velocity).length();
                let diff_w = (v.angular_velocity - angular_velocity).length();
                if diff_v > 1.0e-3 || diff_w > 1.0e-3 {
                    println!(
                        "Mispredicted collision for body: {:08x}, v={}, w={}, predicted_v={}, predicted_w={}, diff_v={diff_v:.6}, diff_w={diff_w:.6}",
                        body.get_id().get_index(),
                        text(linear_velocity),
                        text(angular_velocity),
                        text(v.linear_velocity),
                        text(v.angular_velocity)
                    );
                }
            }
        }

        let mut predicted_impulses = self.0.predicted_impulses.lock().unwrap();
        for (pair, _) in predicted_impulses.iter() {
            println!(
                "Missing OnContactSolved callback for body: {:08x} and body: {:08x}",
                pair.body1_id.get_index(),
                pair.body2_id.get_index()
            );
        }
        predicted_impulses.clear();
    }
}

impl Listener {
    fn make_body5_partial_sensor(
        &self,
        body1: &BodyRef,
        body2: &BodyRef,
        manifold: &ContactManifold,
        settings: &mut ContactSettings,
    ) {
        let body5 = self.body.get().unwrap()[4];
        let other = if body1.get_id() == body5 { body1 } else { body2 };
        let Shape::StaticCompound(compound) = other.get_shape() else { return };
        let subshape_1 = compound.get_sub_shape_id_from_index(1, SubShapeIDCreator::default()).get_id();
        if (body1.get_id() == body5 && manifold.sub_shape_id1 == subshape_1)
            || (body2.get_id() == body5 && manifold.sub_shape_id2 == subshape_1)
        {
            println!(
                "Sensor contact detected between body {:08x} and body {:08x}",
                body1.get_id().get_index_and_sequence_number(),
                body2.get_id().get_index_and_sequence_number()
            );
            settings.is_sensor = true;
        }
    }
}

impl ContactListener for Listener {
    fn on_contact_validate(
        &self,
        _context: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        _base_offset: RVec3,
        _collision_result: &CollideShapeResult,
    ) -> ValidateResult {
        let [a, b, ..] = *self.body.get().unwrap();
        let ids = (body1.get_id(), body2.get_id());
        if ids == (a, b) || ids == (b, a) {
            ValidateResult::RejectAllContactsForThisBodyPair
        } else {
            ValidateResult::AcceptAllContactsForThisBodyPair
        }
    }

    fn on_contact_added(
        &self,
        _context: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        manifold: &ContactManifold,
        settings: &mut ContactSettings,
    ) {
        let first = self.body.get().unwrap()[0];
        if body1.get_id() == first || body2.get_id() == first {
            debug_assert!(settings.combined_restitution == 0.0);
            settings.combined_restitution = std_max(1.0, settings.combined_restitution);
        }

        self.make_body5_partial_sensor(&body1, &body2, manifold, settings);

        let result = estimate_collision_response(body1, body2, manifold, settings, 1.0, 10);

        println!(
            "Estimated velocity after collision, body1: {:08x}, v={}, w={}, body2: {:08x}, v={}, w={}, impulses: {}",
            body1.get_id().get_index(),
            text(result.linear_velocity1),
            text(result.angular_velocity1),
            body2.get_id().get_index(),
            text(result.linear_velocity2),
            text(result.angular_velocity2),
            impulses(result.contact_impulse.iter().copied())
        );

        self.predicted_velocities.lock().unwrap().extend([
            PredictedVelocity {
                body_id: body1.get_id(),
                linear_velocity: result.linear_velocity1,
                angular_velocity: result.angular_velocity1,
            },
            PredictedVelocity {
                body_id: body2.get_id(),
                linear_velocity: result.linear_velocity2,
                angular_velocity: result.angular_velocity2,
            },
        ]);

        if !settings.is_sensor {
            settings.report_contact_solved = true;

            let pair = SubShapeIDPair {
                body1_id: body1.get_id(),
                sub_shape_id1: manifold.sub_shape_id1,
                body2_id: body2.get_id(),
                sub_shape_id2: manifold.sub_shape_id2,
            };
            let friction_point = manifold.base_offset + result.friction_point;
            let predicted = PredictedImpulses { friction_point, result };
            let mut map = self.predicted_impulses.lock().unwrap();
            if let Some(old) = map.find_mut(&pair) {
                *old = predicted;
            } else {
                map.try_emplace(pair, predicted);
            }
        }
    }

    fn on_contact_persisted(
        &self,
        _context: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        manifold: &ContactManifold,
        settings: &mut ContactSettings,
    ) {
        self.make_body5_partial_sensor(&body1, &body2, manifold, settings);
    }

    fn on_contact_solved(
        &self,
        _context: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        manifold: &SolvedContactManifold,
    ) {
        let pair = SubShapeIDPair {
            body1_id: body1.get_id(),
            sub_shape_id1: manifold.sub_shape_id1,
            body2_id: body2.get_id(),
            sub_shape_id2: manifold.sub_shape_id2,
        };
        let (index1, index2) = (body1.get_id().get_index(), body2.get_id().get_index());
        let predicted = {
            let mut map = self.predicted_impulses.lock().unwrap();
            let predicted = map.find(&pair).map(|(_, predicted)| predicted.clone());
            map.erase(&pair);
            predicted
        };
        let Some(predicted) = predicted else {
            println!("Unrequested OnContactSolved callback for body: {index1:08x} and body: {index2:08x}");
            return;
        };
        let result = &predicted.result;

        let points = &manifold.relative_contact_points;
        let num_points_differ = points.len() != result.contact_impulse.len();
        let max_diff_normal = points
            .iter()
            .zip(result.contact_impulse.iter())
            .fold(0.0, |max, (point, &impulse)| std_max(max, (point.get_w() - impulse).abs()));

        let diff_friction = (manifold.friction_impulse - result.friction_impulse).length();
        let diff_angular_friction = (manifold.angular_friction_impulse - result.angular_friction_impulse).abs();
        let friction_point = manifold.friction_point;
        let diff_friction_point = Vec3::from(friction_point - predicted.friction_point).length();

        println!(
            "Solved contact between body: {index1:08x} and body: {index2:08x}, impulses: {}, friction: {}, angular friction: {:.6}, friction point: {friction_point:?}",
            impulses(points.iter().map(|point| point.get_w())),
            text(manifold.friction_impulse),
            manifold.angular_friction_impulse
        );

        const TOLERANCE: f32 = 1.0e-3;
        if num_points_differ
            || max_diff_normal > TOLERANCE
            || diff_friction > TOLERANCE
            || diff_angular_friction > TOLERANCE
            || diff_friction_point > TOLERANCE
        {
            println!(
                "Mispredicted impulses for body: {index1:08x} and body: {index2:08x}, predicted impulses: {}, predicted friction: {}, predicted angular friction: {:.6}, predicted friction point: {:?}, diff_normal={max_diff_normal:.6}, diff_friction={diff_friction:.6}, diff_angular_friction={diff_angular_friction:.6}, diff_friction_point={diff_friction_point:.6}",
                impulses(result.contact_impulse.iter().copied()),
                text(result.friction_impulse),
                result.angular_friction_impulse,
                predicted.friction_point
            );
        }
    }
}
