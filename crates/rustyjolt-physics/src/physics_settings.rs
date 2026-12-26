// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_math::square;

/// Shapes that are closer than this collide; for GJK (unit: meter).
pub const DEFAULT_COLLISION_TOLERANCE: f32 = 1.0e-4;
/// The accuracy of the penetration depth. The algorithm stops when the squared distance changes less than this times the
/// squared depth.
pub const DEFAULT_PENETRATION_TOLERANCE: f32 = 1.0e-4;
/// The radius around convex shapes (unit: meter).
pub const DEFAULT_CONVEX_RADIUS: f32 = 0.05;
/// For capsules: decides if the supporting face is an edge or a point (unit: meter).
pub const CAPSULE_PROJECTION_SLOP: f32 = 0.02;
/// The squared distance at which two vertices are the same, to find shared edges (unit: meter^2).
pub const DEFAULT_INTERNAL_EDGE_REMOVAL_VERTEX_TOLERANCE_SQ: f32 = 1.0e-8;
/// The maximum number of jobs.
pub const MAX_PHYSICS_JOBS: usize = 2048;
/// The maximum number of barriers.
pub const MAX_PHYSICS_BARRIERS: usize = 8;

/// The settings of the simulation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PhysicsSettings {
    /// The number of body pairs that can wait for the narrow phase. A low value uses less memory, but threads can run out
    /// of work.
    pub max_in_flight_body_pairs: i32,
    /// The number of step listeners in one batch.
    pub step_listeners_batch_size: i32,
    /// The number of batches of step listeners for one job. `i32::MAX` means that only one job calls them.
    pub step_listener_batches_per_job: i32,
    /// The part of the position error that one update corrects: 0 is nothing and 1 is all.
    pub baumgarte: f32,
    /// The distance at which speculative contacts are found (unit: meter). Too large a value gives ghost collisions,
    /// because the closest points can be others when the objects hit.
    pub speculative_contact_distance: f32,
    /// How far bodies can sink into each other (unit: meter).
    pub penetration_slop: f32,
    /// A `LinearCast` body is cast when it moves more than this part of its inner radius in a step.
    pub linear_cast_threshold: f32,
    /// The part of its inner radius that a `LinearCast` body can sink into another.
    pub linear_cast_max_penetration: f32,
    /// The distance at which points are on one plane, for the contact manifold of two faces (unit: meter).
    pub manifold_tolerance: f32,
    /// The maximum correction of a position in one iteration (unit: meter).
    pub max_penetration_distance: f32,
    /// The maximum squared change of the relative position to use the collisions of the last step (unit: meter^2).
    pub body_pair_cache_max_delta_position_sq: f32,
    /// The maximum change of the relative rotation to use the collisions of the last step: `cos(angle / 2)`.
    pub body_pair_cache_cos_max_delta_rotation_div2: f32,
    /// The maximum angle between normals to combine the manifolds of sub shapes, as cosine.
    pub contact_normal_cos_max_delta_rotation: f32,
    /// The maximum squared distance between an old and a new contact point to keep its impulse (unit: meter^2).
    pub contact_point_preserve_lambda_max_dist_sq: f32,
    /// The squared distance at which two vertices are the same, to find shared edges (unit: meter^2).
    pub internal_edge_removal_vertex_tolerance_sq: f32,
    /// The number of velocity iterations. At least 2, because friction uses the impulse of the previous iteration.
    pub num_velocity_steps: u32,
    /// The number of position iterations.
    pub num_position_steps: u32,
    /// Below this velocity along the normal the restitution is 0, so that objects come to rest. More than 0 (unit: m/s).
    pub min_velocity_for_restitution: f32,
    /// The time before an object can go to sleep (unit: s).
    pub time_before_sleep: f32,
    /// An object can sleep when 3 points are slower than this: the center of mass, and the centers of the two faces of
    /// its bounding box that are the furthest away. More than 0 (unit: m/s).
    pub point_velocity_sleep_threshold: f32,
    /// Starts the solver with the impulses of the previous step.
    pub constraint_warm_start: bool,
    /// Uses the collisions of the last step when two bodies did not move relative to each other.
    pub use_body_pair_contact_cache: bool,
    /// Combines manifolds with similar normals.
    pub use_manifold_reduction: bool,
    /// Solves large islands in parallel.
    pub use_large_island_splitter: bool,
    /// If objects can go to sleep.
    pub allow_sleeping: bool,
    /// Ignores collisions with inactive edges. Only turn it off to debug.
    pub check_active_edges: bool,
    /// [`ShapeCastSettings::continue_cast`](crate::ShapeCastSettings::continue_cast) for the `LinearCast` bodies.
    pub continue_linear_cast: bool,
}

impl Default for PhysicsSettings {
    fn default() -> Self {
        Self {
            max_in_flight_body_pairs: 16384,
            step_listeners_batch_size: 8,
            step_listener_batches_per_job: 1,
            baumgarte: 0.2,
            speculative_contact_distance: 0.02,
            penetration_slop: 0.02,
            linear_cast_threshold: 0.75,
            linear_cast_max_penetration: 0.25,
            manifold_tolerance: 1.0e-3,
            max_penetration_distance: 0.2,
            body_pair_cache_max_delta_position_sq: square(0.001),
            // cos(2 degrees / 2)
            body_pair_cache_cos_max_delta_rotation_div2: 0.99984769515639123915701155881391,
            // cos(5 degrees)
            contact_normal_cos_max_delta_rotation: 0.99619469809174553229501040247389,
            contact_point_preserve_lambda_max_dist_sq: square(0.01),
            internal_edge_removal_vertex_tolerance_sq: DEFAULT_INTERNAL_EDGE_REMOVAL_VERTEX_TOLERANCE_SQ,
            num_velocity_steps: 10,
            num_position_steps: 2,
            min_velocity_for_restitution: 1.0,
            time_before_sleep: 0.5,
            point_velocity_sleep_threshold: 0.03,
            constraint_warm_start: true,
            use_body_pair_contact_cache: true,
            use_manifold_reduction: true,
            use_large_island_splitter: true,
            allow_sleeping: true,
            check_active_edges: true,
            continue_linear_cast: false,
        }
    }
}
