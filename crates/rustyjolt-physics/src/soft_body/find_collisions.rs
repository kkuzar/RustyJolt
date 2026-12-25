// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What a soft body can collide with. C++: `DetermineCollidingShapes`, `DetermineCollisionPlanes` and
//! `DetermineSensorCollisions`.

use crate::soft_body::{
    SoftBodyContactListener, SoftBodyContactSettings, SoftBodyMotionProperties, SoftBodyValidateResult, SoftBodyVertex,
};
use crate::*;
use rustyjolt_math::{Mat44, RMat44, Vec3};

#[cfg(all(test, not(loom)))]
#[path = "find_collisions_tests.rs"]
mod tests;

/// A shape without children of a body, relative to the soft body.
#[derive(Clone)]
pub(crate) struct LeafShape {
    pub transform: Mat44,
    pub scale: Vec3,
    pub shape: Shape,
}

/// A rigid body that the vertices collide with. All vectors and matrices are in the space of the soft body.
#[derive(Clone)]
pub(crate) struct CollidingShape {
    /// The transform of the body relative to the soft body.
    pub center_of_mass_transform: Mat44,
    pub shapes: Vec<LeafShape>,
    pub body_id: BodyID,
    pub motion_type: EMotionType,
    /// For a dynamic body, with the scale of the listener.
    pub inv_mass: f32,
    /// Combined of the two bodies.
    pub friction: f32,
    /// Combined of the two bodies.
    pub restitution: f32,
    pub soft_body_inv_mass_scale: f32,
    /// If the solver changed the velocities.
    pub update_velocities: bool,
    pub inv_inertia: Mat44,
    pub linear_velocity: Vec3,
    pub angular_velocity: Vec3,
    pub original_linear_velocity: Vec3,
    pub original_angular_velocity: Vec3,
}

/// A sensor near the soft body.
#[derive(Clone)]
pub(crate) struct CollidingSensor {
    #[cfg_attr(not(test), expect(dead_code))] // C++ does not use it either; the test compares it
    pub center_of_mass_transform: Mat44,
    pub shapes: Vec<LeafShape>,
    pub body_id: BodyID,
    pub has_contact: bool,
}

/// The result of [`determine_colliding_shapes`], in the order of the broad phase.
#[derive(Clone, Default)]
pub(crate) struct CollidingBodies {
    pub shapes: Vec<CollidingShape>,
    pub sensors: Vec<CollidingSensor>,
}

/// What the search needs from the system. The layer filters are those of the layer of the soft body.
pub(crate) struct CollisionSearch<'a> {
    /// `None` outside of a step.
    pub context: Option<StepContext<'a>>,
    pub center_of_mass_transform: RMat44,
    pub broad_phase: &'a dyn BroadPhaseQuery,
    pub broad_phase_layer_filter: &'a dyn BroadPhaseLayerFilter,
    pub object_layer_filter: &'a dyn ObjectLayerFilter,
    pub sim_shape_filter: Option<&'a dyn SimShapeFilter>,
    pub combine_friction: CombineFunction,
    pub combine_restitution: CombineFunction,
    pub listener: Option<&'a dyn SoftBodyContactListener>,
}

/// Calls its function with the soft body and the body of an ID, if it exists: in a step without locks, else with both
/// locked.
pub(crate) type ReadBodies<'a> = dyn FnMut(BodyID, &mut dyn FnMut(BodyRef, BodyRef)) + 'a;

/// Finds the bodies near the soft body. It reads them one at a time, so no lock is held between two calls of `read`.
pub(crate) fn determine_colliding_shapes(
    search: &CollisionSearch,
    motion: &SoftBodyMotionProperties,
    read: &mut ReadBodies,
) -> CollidingBodies {
    profile!("SoftBodyMotionProperties::DetermineCollidingShapes");
    let mut local_bounds = motion.local_bounds;
    local_bounds.encapsulate_box(&motion.local_predicted_bounds);
    local_bounds.expand_by(Vec3::replicate(motion.vertex_radius));
    let world_bounds = local_bounds.transformed_r(search.center_of_mass_transform);
    let inverse = search.center_of_mass_transform.inversed_rotation_translation();

    let mut hits = AllHitCollisionCollector::<BodyID, CollisionCollectorTraitsCollideShape>::default();
    let filters = (search.broad_phase_layer_filter, search.object_layer_filter);
    search.broad_phase.collide_aabox(&world_bounds, &mut hits, filters.0, filters.1);

    let mut result = CollidingBodies::default();
    for &id in &hits.hits {
        read(id, &mut |soft_body, body| {
            // In the broad phase the box of a moving body is wider, so test the exact one. There is no collision of two
            // soft bodies.
            if !body.is_rigid_body()
                || !soft_body.get_collision_group().can_collide(body.get_collision_group())
                || !world_bounds.overlaps(&body.get_world_space_bounds())
            {
                return;
            }

            let mut settings = SoftBodyContactSettings { is_sensor: body.is_sensor(), ..Default::default() };
            if let Some(listener) = search.listener {
                let answer = listener.on_soft_body_contact_validate(search.context, soft_body, body, &mut settings);
                let has_no_effect = !settings.is_sensor
                    && settings.inv_mass_scale1 == 0.0
                    && (body.get_motion_type() != EMotionType::Dynamic || settings.inv_mass_scale2 == 0.0);
                if answer != SoftBodyValidateResult::AcceptContact || has_no_effect {
                    return;
                }
            } else if settings.is_sensor {
                return; // Nobody can see the contact
            }

            let com = (inverse * body.get_center_of_mass_transform()).to_mat44();
            let sim_filter =
                search.sim_shape_filter.map(|filter| SimShapeFilterWrapper { filter, body1: soft_body, body2: body });
            let filter = sim_filter.as_ref().map_or_else(ShapeFilterArg::default, |f| ShapeFilterArg::new(f));
            let mut leaves =
                AllHitCollisionCollector::<TransformedShape, CollisionCollectorTraitsCollideShape>::default();
            body.get_shape().collect_transformed_shapes(
                &local_bounds,
                com.get_translation(),
                com.get_quaternion(),
                Vec3::one(),
                SubShapeIDCreator::default(),
                &mut leaves,
                filter,
            );
            let shapes: Vec<_> = leaves.hits.into_iter().filter_map(leaf_shape).collect();
            if shapes.is_empty() {
                return;
            }

            if settings.is_sensor {
                let sensor = CollidingSensor { center_of_mass_transform: com, shapes, body_id: id, has_contact: false };
                result.sensors.push(sensor);
                return;
            }
            let id1 = SubShapeID::default();
            let mut shape = CollidingShape {
                center_of_mass_transform: com,
                shapes,
                body_id: id,
                motion_type: body.get_motion_type(),
                inv_mass: 0.0,
                friction: (search.combine_friction)(soft_body, id1, body, id1),
                restitution: (search.combine_restitution)(soft_body, id1, body, id1),
                soft_body_inv_mass_scale: settings.inv_mass_scale1,
                update_velocities: false,
                inv_inertia: Mat44::zero(),
                linear_velocity: Vec3::zero(),
                angular_velocity: Vec3::zero(),
                original_linear_velocity: Vec3::zero(),
                original_angular_velocity: Vec3::zero(),
            };
            // C++ leaves these values without a value for other motion types, and does not read them
            if shape.motion_type == EMotionType::Dynamic {
                shape.inv_mass = settings.inv_mass_scale2 * body.get_inverse_mass();
                let inv_inertia = body.get_inverse_inertia_for_rotation(com.get_rotation());
                shape.inv_inertia = settings.inv_inertia_scale2 * inv_inertia;
                shape.linear_velocity = inverse.multiply_3x3(body.get_linear_velocity());
                shape.angular_velocity = inverse.multiply_3x3(body.get_angular_velocity());
                shape.original_linear_velocity = shape.linear_velocity;
                shape.original_angular_velocity = shape.angular_velocity;
            }
            result.shapes.push(shape);
        });
    }
    result
}

fn leaf_shape(leaf: TransformedShape) -> Option<LeafShape> {
    let scale = leaf.get_shape_scale();
    #[cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`
    let position = Vec3::from(leaf.shape_position_com);
    let transform = Mat44::rotation_translation(leaf.shape_rotation, position);
    leaf.shape.map(|shape| LeafShape { transform, scale, shape })
}

/// The collision planes of a batch of vertices against all shapes.
pub(crate) fn determine_collision_planes(shapes: &[CollidingShape], vertices: &mut [CollideSoftBodyVertex]) {
    profile!("SoftBodyMotionProperties::DetermineCollisionPlanes");
    for (shape, index) in shapes.iter().zip(0..) {
        for leaf in &shape.shapes {
            leaf.shape.collide_soft_body_vertices(leaf.transform, leaf.scale, vertices, index);
        }
    }
}

/// If a vertex is in the sensor.
pub(crate) fn determine_sensor_collision(sensor: &CollidingSensor, vertices: &[SoftBodyVertex]) -> bool {
    profile!("SoftBodyMotionProperties::DetermineSensorCollisions");
    // C++ has one penetration for all vertices and shapes. A NaN in it forgets the ones before, so keep the order.
    let fresh = CollideSoftBodyVertex { largest_penetration: -f32::MAX, ..Default::default() };
    let mut largest = fresh;
    for leaf in &sensor.shapes {
        for chunk in vertices.chunks(64) {
            let mut batch = [fresh; 64];
            for (to, v) in batch.iter_mut().zip(chunk) {
                (to.position, to.inv_mass) = (v.position, v.inv_mass);
            }
            let batch = &mut batch[..chunk.len()];
            leaf.shape.collide_soft_body_vertices(leaf.transform, leaf.scale, batch, 0);
            for v in batch.iter() {
                largest.update_penetration(v.largest_penetration);
            }
        }
    }
    largest.largest_penetration > 0.0
}
