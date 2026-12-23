// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `RunTests` of `HairTests.cpp`, for each `&dyn ComputeSystem`. `rustyjolt-compute-wgpu` includes this file too.

use super::common::{add_strand, create_horizontal_strand, create_material, create_settings};
use crate::common::{Approx, assert_approx};
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::layers;
use rustyjolt_compute::{ComputeQueue, ComputeSystem, EBufferType, create_empty_buffer, hlsl, read_buffer};
use rustyjolt_math::{Float3, JPH_PI, Mat44, Quat, RMat44, RVec3, Vec3};
use rustyjolt_physics::hair::{Gradient, Hair, HairSettings, HairShaders, SStrand};
use rustyjolt_physics::*;
use rustyjolt_stream::{BinaryState, EStreamType, Factory, HasRTTI, StreamIn, read_object, write_object};
use std::sync::Arc;

const DELTA_TIME: f32 = 1.0 / 60.0;
const ZERO: hlsl::Float3 = hlsl::Float3::new(0.0, 0.0, 0.0);

/// What each function of C++ gets.
struct Runner<'a> {
    compute_system: &'a dyn ComputeSystem,
    queue: Box<dyn ComputeQueue>,
    shaders: HairShaders,
}

impl Runner<'_> {
    fn create_hair(&self, settings: &Arc<HairSettings>, position: RVec3) -> Hair {
        let groom = settings.init_compute(self.compute_system).unwrap();
        let mut hair = Hair::new(groom, position, Quat::identity(), layers::MOVING);
        hair.init(self.compute_system).unwrap();
        hair
    }

    fn update_only(&mut self, hair: &mut Hair, context: &PhysicsTestContext, delta_time: f32) {
        let Self { compute_system, queue, shaders } = self;
        hair.update(delta_time, Mat44::identity(), None, &context.system, shaders, *compute_system, &mut **queue)
            .unwrap();
    }

    /// Updates the hair and reads back the results.
    fn update(&mut self, hair: &mut Hair, context: &PhysicsTestContext, delta_time: f32) {
        self.update_only(hair, context, delta_time);
        hair.read_back_gpu_state(&mut *self.queue).unwrap();
    }

    /// Simulates the hair for `time` seconds and reads back the results.
    fn simulate(&mut self, hair: &mut Hair, context: &PhysicsTestContext, time: f32) {
        for _ in 0..(time / DELTA_TIME).round() as i32 {
            self.update_only(hair, context, DELTA_TIME);
        }
        hair.read_back_gpu_state(&mut *self.queue).unwrap();
    }

    fn simulates_identically(&mut self, settings: &Arc<HairSettings>, restored: &Arc<HairSettings>) {
        let c = PhysicsTestContext::default();
        let mut hair1 = self.create_hair(settings, RVec3::zero());
        let mut hair2 = self.create_hair(restored, RVec3::zero());
        for _ in 0..30 {
            self.update(&mut hair1, &c, DELTA_TIME);
            self.update(&mut hair2, &c, DELTA_TIME);
        }
        for v in 0..settings.sim_vertices.len() {
            assert!(hair1.get_positions()[v] == hair2.get_positions()[v]);
        }
    }
}

fn get_position(hair: &Hair, index: u32) -> Vec3 {
    hair.get_positions()[index as usize].into()
}

/// The length of a simulated strand in its current pose.
fn get_strand_length(hair: &Hair, strand: &SStrand) -> f32 {
    let mut length = 0.0;
    for v in strand.start_vtx + 1..strand.end_vtx {
        length += (get_position(hair, v) - get_position(hair, v - 1)).length();
    }
    length
}

fn test_hair_settings_object_stream_restore_simulates_identically(runner: &mut Runner) {
    let settings = create_horizontal_strand(create_material(), 10, 0.05, |_| {});

    // Save and restore the settings
    let mut data = Vec::new();
    assert!(write_object(&*settings, EStreamType::Text, &mut data).is_ok());
    let mut factory = Factory::default();
    assert!(factory.register(HairSettings::RTTI));
    let restored = read_object::<HairSettings>(&data, &factory);
    assert!(restored.is_ok());
    let mut restored = restored.unwrap();
    Arc::make_mut(&mut restored).init().unwrap();

    runner.simulates_identically(&settings, &restored);
}

fn test_hair_settings_binary_state_restore_simulates_identically(runner: &mut Runner) {
    let settings = create_horizontal_strand(create_material(), 10, 0.05, |_| {});

    // Save and restore the settings
    let mut restored = HairSettings::default();
    let mut data = Vec::new();
    settings.save_binary_state(&mut data).unwrap();
    restored.restore_binary_state(&mut StreamIn::without_factory(&mut &data[..])).unwrap();

    runner.simulates_identically(&settings, &Arc::new(restored));
}

fn test_hair_falls_under_gravity(runner: &mut Runner) {
    let settings = create_horizontal_strand(create_material(), 10, 0.05, |_| {});
    let strand = &settings.sim_strands[0];
    let rest_length = strand.measure_length(&settings.sim_vertices);

    let c = PhysicsTestContext::default();
    let mut hair = runner.create_hair(&settings, RVec3::zero());

    // The first update teleports the hair to its modeled pose
    runner.update(&mut hair, &c, 0.0);
    for v in strand.start_vtx..strand.end_vtx {
        assert_approx!(get_position(&hair, v), Vec3::from(settings.sim_vertices[v as usize].position), 1.0e-5);
        assert!(hair.get_velocities()[v as usize].velocity == ZERO);
        assert!(hair.get_velocities()[v as usize].angular_velocity == ZERO);
    }

    runner.simulate(&mut hair, &c, 1.0);

    // The root is fixed
    assert!(get_position(&hair, strand.start_vtx) == Vec3::zero());
    assert!(hair.get_velocities()[strand.start_vtx as usize].velocity == ZERO);

    // The tip should have dropped
    let tip = get_position(&hair, strand.end_vtx - 1);
    assert!(tip.get_y() < -0.2);

    // The strand should not have stretched and should be ordered from root to tip
    assert_approx!(get_strand_length(&hair, strand), rest_length, 0.01 * rest_length);
    for v in strand.start_vtx + 1..strand.end_vtx {
        assert!(get_position(&hair, v).get_y() < get_position(&hair, v - 1).get_y());
        assert!(hair.get_rotations()[v as usize].is_normalized(1.0e-5));
    }

    // The render positions of a simulated strand are the simulated positions
    for (v, vertex) in settings.render_vertices.iter().enumerate() {
        let simulated = get_position(&hair, vertex.influences[0].vertex_index);
        assert_approx!(Vec3::from(hair.get_render_positions()[v]), simulated, 1.0e-5);
    }

    // Teleporting the hair should restore the modeled pose
    hair.on_teleported();
    runner.update(&mut hair, &c, 0.0);
    for v in strand.start_vtx..strand.end_vtx {
        assert_approx!(get_position(&hair, v), Vec3::from(settings.sim_vertices[v as usize].position), 1.0e-5);
        assert!(hair.get_velocities()[v as usize].velocity == ZERO);
    }
}

fn test_hair_global_pose_only(runner: &mut Runner) {
    // A material that fully follows the modeled pose
    let mut m = create_material();
    m.enable_collision = false;
    m.global_pose = Gradient::constant(1.0);
    let settings = create_horizontal_strand(m, 10, 0.05, |_| {});

    let c = PhysicsTestContext::default();
    let mut hair = runner.create_hair(&settings, RVec3::zero());

    // Move the hair, this should have no effect on the hair in local space
    hair.set_position(RVec3::new(1.0, 2.0, 3.0));
    hair.set_rotation(Quat::rotation(Vec3::axis_y(), 0.5 * JPH_PI));
    runner.simulate(&mut hair, &c, 1.0);

    // The hair should not have been affected by gravity
    for (v, vertex) in settings.sim_vertices.iter().enumerate() {
        assert_approx!(get_position(&hair, v as u32), Vec3::from(vertex.position), 1.0e-5);
    }
}

fn test_hair_world_transform_influence(runner: &mut Runner) {
    for influence in [0.0, 1.0] {
        // A material without gravity so that the hair stays in place
        let mut m = create_material();
        m.gravity_factor = Gradient::constant(0.0);
        m.world_transform_influence = Gradient::constant(influence);
        let settings = create_horizontal_strand(m, 10, 0.05, |_| {});
        let strand = &settings.sim_strands[0];
        let rest_tip = Vec3::from(settings.sim_vertices[strand.end_vtx as usize - 1].position);

        let c = PhysicsTestContext::default();
        let mut hair = runner.create_hair(&settings, RVec3::new(1.0, 0.0, 0.0));
        runner.simulate(&mut hair, &c, 1.0);

        // Without gravity, the hair stays in its modeled pose
        assert_approx!(get_position(&hair, strand.end_vtx - 1), rest_tip, 1.0e-5);

        // Move the head perpendicular to the strand
        let position = RVec3::zero() + Vec3::new(1.0, 0.0, 0.1);
        hair.set_position(position);
        assert!(hair.get_world_transform() == RMat44::translation(position));
        runner.update(&mut hair, &c, DELTA_TIME);

        let tip = get_position(&hair, strand.end_vtx - 1);
        if influence == 0.0 {
            // Hair moves along with the head
            assert_approx!(tip, rest_tip, 1.0e-5);
        } else {
            // Hair lags behind in local space
            assert!(tip.get_z() < -0.01);
        }
    }
}

fn test_hair_max_delta_time(runner: &mut Runner) {
    let settings = create_horizontal_strand(create_material(), 10, 0.05, |_| {});

    let c = PhysicsTestContext::default();
    let mut hair1 = runner.create_hair(&settings, RVec3::zero());
    let mut hair2 = runner.create_hair(&settings, RVec3::zero());

    // A large time step should be clamped to the max delta time
    runner.update(&mut hair1, &c, 1.0);
    runner.update(&mut hair2, &c, settings.max_delta_time);
    let tip1 = get_position(&hair1, settings.sim_strands[0].end_vtx - 1);
    let tip2 = get_position(&hair2, settings.sim_strands[0].end_vtx - 1);
    assert!(tip1.get_y() < 0.0);
    assert_approx!(tip1, tip2, 1.0e-6);
}

fn test_hair_grid(runner: &mut Runner) {
    let mut m = create_material();
    m.grid_velocity_factor = Gradient::constant(0.05);
    m.grid_density_force_factor = 0.1;
    let (mut vertices, mut strands) = (Vec::new(), Vec::new());
    for i in 0..3 {
        let root = Vec3::new(0.0, 0.0, 0.1 * i as f32);
        add_strand(&mut vertices, &mut strands, root, Vec3::new(0.05, 0.0, 0.0), 10, 0);
    }
    let settings = create_settings(&vertices, &strands, vec![m], |_| {});

    let c = PhysicsTestContext::default();
    let mut hair = runner.create_hair(&settings, RVec3::zero());
    runner.update(&mut hair, &c, DELTA_TIME);

    // The density in the grid should add up to the number of non fixed vertices
    let mut total_density = 0.0;
    let grid = hair.get_grid_velocity_and_density();
    assert!(grid.len() == settings.neutral_density.len());
    for cell in grid {
        assert!(cell.w >= 0.0);
        total_density += cell.w;
    }
    assert_approx!(total_density, 27.0);

    // Simulate and check that the simulation remains stable
    runner.simulate(&mut hair, &c, 1.0);
    for s in &settings.sim_strands {
        let tip = get_position(&hair, s.end_vtx - 1);
        assert!(!tip.is_nan());
        assert!(tip.get_y() < -0.1);
        let rest_length = s.measure_length(&settings.sim_vertices);
        assert_approx!(get_strand_length(&hair, s), rest_length, 0.01 * rest_length);
    }
}

fn test_hair_collision(runner: &mut Runner) {
    #[derive(Clone, Copy, Debug, PartialEq)]
    enum EType {
        ConvexHull,
        InsideOutConvexHull,
        CompoundWithSphere,
        Sensor,
        CollisionDisabled,
        SphereOnly,
    }

    for hull_type in [
        EType::ConvexHull,
        EType::InsideOutConvexHull,
        EType::CompoundWithSphere,
        EType::Sensor,
        EType::CollisionDisabled,
        EType::SphereOnly,
    ] {
        let mut m = create_material();
        m.hair_radius = Gradient::constant(0.01);
        m.enable_collision = hull_type != EType::CollisionDisabled;
        let hair_radius = m.hair_radius.min;
        let settings = create_horizontal_strand(m, 10, 0.05, |settings| {
            settings.simulation_bounds_padding = Vec3::replicate(0.5);
        });
        let strand = &settings.sim_strands[0];

        // Create a floor below the hair
        const FLOOR_TOP: f32 = -0.05;
        let c = PhysicsTestContext::default();
        let mut points = Vec::new();
        for x in [-0.5, 0.5] {
            for y in [-0.05, 0.05] {
                for z in [-0.5, 0.5] {
                    points.push(Vec3::new(x, y, z));
                }
            }
        }
        let hull = ConvexHullShapeSettings::new(points, DEFAULT_CONVEX_RADIUS, None);
        let hull: Shape = ConvexHullShape::from_settings(&hull).unwrap().into();
        let sphere = || Shape::from(SphereShape::new(1.0, None).unwrap());
        let floor_position = RVec3::zero() + Vec3::new(0.5, FLOOR_TOP - 0.05, 0.0);
        let create_body = |shape: Shape, position: RVec3| {
            c.create_body_with_shape(
                shape,
                position,
                Quat::identity(),
                EMotionType::Static,
                EMotionQuality::Discrete,
                layers::NON_MOVING,
                EActivation::DontActivate,
            );
        };
        match hull_type {
            EType::ConvexHull | EType::CollisionDisabled => create_body(hull.clone(), floor_position),
            EType::InsideOutConvexHull => {
                let scaled = ScaledShape::new(hull.clone(), Vec3::new(-1.0, 1.0, 1.0)).unwrap();
                create_body(scaled.into(), floor_position);
            }
            EType::CompoundWithSphere => {
                // Add a sphere that is within the simulation bounds but doesn't touch the hair, it should be ignored as
                // it is not a convex hull
                let mut compound = StaticCompoundShapeSettings::default();
                compound.base.add_shape(Vec3::zero(), Quat::identity(), hull.clone(), 0);
                compound.base.add_shape(Vec3::zero(), Quat::identity(), sphere(), 0);
                create_body(StaticCompoundShape::from_settings(&compound).unwrap().into(), floor_position);
            }
            // Only convex hulls are supported, so the hair should not collide with this sphere
            EType::SphereOnly => create_body(sphere(), floor_position),
            EType::Sensor => {
                let (rotation, layer) = (Quat::identity(), layers::SENSOR);
                let mut bcs =
                    BodyCreationSettings::new(hull.clone(), floor_position, rotation, EMotionType::Static, layer);
                bcs.is_sensor = true;
                c.create_body(&bcs, EActivation::DontActivate);
            }
        }

        let mut hair = runner.create_hair(&settings, RVec3::zero());
        runner.simulate(&mut hair, &c, 1.0);

        if hull_type == EType::ConvexHull {
            // Add a 2nd floor next to the first one so that the collision buffers need to grow
            create_body(hull.clone(), floor_position + Vec3::new(0.0, 0.0, 0.1));
            runner.simulate(&mut hair, &c, 0.5);
        }

        let mut min_y = f32::MAX;
        for v in strand.start_vtx..strand.end_vtx {
            let y = get_position(&hair, v).get_y();
            min_y = if y < min_y { y } else { min_y };
        }

        if matches!(hull_type, EType::Sensor | EType::CollisionDisabled | EType::SphereOnly) {
            // The hair should fall through the floor
            assert!(min_y < FLOOR_TOP - 0.05, "{hull_type:?}: {min_y}");
        } else {
            // The hair should rest on the floor
            assert!(min_y.approx(FLOOR_TOP + hair_radius, 1.0e-6), "{hull_type:?}: {min_y}");
        }
    }
}

fn test_hair_render_strands(runner: &mut Runner) {
    // Two parallel strands, one of which is simulated
    let mut m = create_material();
    m.simulation_strands_fraction = 0.5;
    let (mut vertices, mut strands) = (Vec::new(), Vec::new());
    add_strand(&mut vertices, &mut strands, Vec3::zero(), Vec3::new(0.05, 0.0, 0.0), 10, 0);
    add_strand(&mut vertices, &mut strands, Vec3::new(0.0, 0.0, 0.02), Vec3::new(0.05, 0.0, 0.0), 10, 0);
    let settings = create_settings(&vertices, &strands, vec![m], |_| {});
    assert!(settings.sim_strands.len() == 1);
    let num_render_vertices = settings.render_vertices.len();

    let c = PhysicsTestContext::default();
    let mut hair = runner.create_hair(&settings, RVec3::zero());
    assert!(hair.get_render_positions_cb().is_some());

    // Create a 2nd hair that uses an externally provided render positions buffer
    let groom = settings.init_compute(runner.compute_system).unwrap();
    let mut hair_override = Hair::new(groom, RVec3::zero(), Quat::identity(), layers::MOVING);
    hair_override.override_render_positions_cb(Box::new(|buffer, num_vertices| {
        let positions = read_buffer::<hlsl::Float3>(buffer)?;
        Ok(positions[..num_vertices].iter().map(|p| Float3::new(p.x, p.y, p.z)).collect())
    }));
    let render_positions_cb =
        create_empty_buffer::<hlsl::Float3>(runner.compute_system, EBufferType::RWBuffer, num_render_vertices).unwrap();
    hair_override.set_render_positions_cb(render_positions_cb.clone());
    hair_override.init(runner.compute_system).unwrap();
    assert!(Arc::ptr_eq(hair_override.get_render_positions_cb().unwrap(), &render_positions_cb));

    let check_render_positions = |hair: &Hair, hair_override: &Hair, in_modeled_pose: bool| {
        let render_positions = hair.get_render_positions();
        assert!(render_positions.len() == num_render_vertices);
        for (v, rv) in settings.render_vertices.iter().enumerate() {
            let render_pos = Vec3::from(render_positions[v]);
            if in_modeled_pose {
                // In the modeled pose, the render positions match the input positions
                assert_approx!(render_pos, Vec3::from(rv.position), 1.0e-5);
            } else {
                // Render vertices should stay at the same distance from the simulated vertex they're attached to
                let sim_vtx = rv.influences[0].vertex_index;
                let sim_position = Vec3::from(settings.sim_vertices[sim_vtx as usize].position);
                let initial_distance = (Vec3::from(rv.position) - sim_position).length();
                assert_approx!((render_pos - get_position(hair, sim_vtx)).length(), initial_distance, 1.0e-4);
            }
            assert!(hair_override.get_render_positions()[v] == render_positions[v]);
        }
    };

    runner.update(&mut hair, &c, 0.0);
    runner.update(&mut hair_override, &c, 0.0);
    check_render_positions(&hair, &hair_override, true);

    for _ in 0..60 {
        runner.update(&mut hair, &c, DELTA_TIME);
        runner.update(&mut hair_override, &c, DELTA_TIME);
    }
    assert!(get_position(&hair, settings.sim_strands[0].end_vtx - 1).get_y() < -0.1);
    check_render_positions(&hair, &hair_override, false);
}

/// Runs all hair tests that need a compute system.
pub fn run_tests(compute_system: &dyn ComputeSystem) {
    let queue = compute_system.create_compute_queue();
    assert!(queue.is_ok());

    // In C++ `HairShaders::AllValid`
    let shaders = HairShaders::new(compute_system);
    assert!(shaders.is_ok());
    let runner = &mut Runner { compute_system, queue: queue.unwrap(), shaders: shaders.unwrap() };

    test_hair_settings_object_stream_restore_simulates_identically(runner);
    test_hair_settings_binary_state_restore_simulates_identically(runner);
    test_hair_falls_under_gravity(runner);
    test_hair_global_pose_only(runner);
    test_hair_world_transform_influence(runner);
    test_hair_max_delta_time(runner);
    test_hair_grid(runner);
    test_hair_collision(runner);
    test_hair_render_strands(runner);
}
