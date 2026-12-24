// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::hair::face::Face;
use crate::hair::groom_file::{self, GROOMS};
use crate::hair::{Simulation, groom_file::GroomFile};
use crate::random::pow;
use crate::{Error, PreUpdateParams, Sample, SampleContext, Setting, Value, layers};
use rustyjolt_debug::{CastShadow, CullMode, DrawMode, Geometry, Vertex};
use rustyjolt_math::{Color, Float2, Float3, Mat44, RMat44, RVec3, Vec3, std_max, std_min};
use rustyjolt_physics::hair::{
    ERenderStrandColor, Gradient, HairDrawSettings, HairSettings, Material, SStrand, SVertex,
};
use rustyjolt_physics::*;
use std::sync::Arc;

/// The colors of `Hair::ERenderStrandColor`.
const STRAND_COLORS: [&str; 7] = [
    "PerRenderStrand",
    "PerSimulatedStrand",
    "GravityFactor",
    "WorldInfluence",
    "GridVelocityFactor",
    "GlobalPose",
    "SkinGlobalPose",
];

/// The static variables of C++ that the menu changes.
#[derive(Clone)]
struct Options {
    groom: usize,
    limit_max_strands: bool,
    max_strands: i32,
    simulation_strands_percentage: f32,
    override_vertices_per_strand: i32,
    num_solver_iterations_per_second: i32,
    hair_radius: Gradient,
    enable_collision: bool,
    enable_lra: bool,
    bend_compliance_exponent: f32,
    stretch_compliance_exponent: f32,
    inertia_multiplier: f32,
    linear_damping: f32,
    angular_damping: f32,
    friction: f32,
    max_linear_velocity: f32,
    max_angular_velocity: f32,
    world_transform_influence: Gradient,
    gravity_factor: Gradient,
    gravity_preload_factor: f32,
    grid_velocity_factor: Gradient,
    grid_density_force_factor: f32,
    global_pose: Gradient,
    skin_global_pose: Gradient,
    draw_simulation_strand_begin: i32,
    draw_simulation_strand_count: i32,
    // What `Hair::draw` gets
    draw: [bool; 10],
    render_strand_color: usize,
    draw_initial_gravity: bool,
    draw_head_mesh: bool,
}

const DRAW_NAMES: [&str; 10] = [
    "Draw Rods",
    "Draw Unloaded Rods",
    "Draw Vertex Velocity",
    "Draw Angular Velocity",
    "Draw Rod Orientations",
    "Draw Neutral Density",
    "Draw Grid Density",
    "Draw Grid Velocity",
    "Draw Skin Points",
    "Draw Render Strands",
];

impl Options {
    /// The draw settings of `HairTest::PrePhysicsUpdate`.
    fn draw_settings(&self) -> HairDrawSettings {
        let [rods, unloaded, velocity, angular, orientations, neutral, density, grid_velocity, skin, render] =
            self.draw;
        let colors = [
            ERenderStrandColor::PerRenderStrand,
            ERenderStrandColor::PerSimulatedStrand,
            ERenderStrandColor::GravityFactor,
            ERenderStrandColor::WorldTransformInfluence,
            ERenderStrandColor::GridVelocityFactor,
            ERenderStrandColor::GlobalPose,
            ERenderStrandColor::SkinGlobalPose,
        ];
        let begin = self.draw_simulation_strand_begin as u32;
        HairDrawSettings {
            simulation_strand_begin: begin,
            simulation_strand_end: begin.wrapping_add(self.draw_simulation_strand_count as u32),
            draw_rods: rods,
            draw_unloaded_rods: unloaded,
            draw_vertex_velocity: velocity,
            draw_angular_velocity: angular,
            draw_orientations: orientations,
            draw_neutral_density: neutral,
            draw_grid_density: density,
            draw_grid_velocity: grid_velocity,
            draw_skin_points: skin,
            draw_render_strands: render,
            draw_initial_gravity: self.draw_initial_gravity,
            render_strand_color: colors.get(self.render_strand_color).copied().unwrap_or_default(),
        }
    }
}

impl Default for Options {
    fn default() -> Self {
        let mut draw = [false; 10];
        draw[9] = true;
        Self {
            groom: 0,
            limit_max_strands: true,
            max_strands: 25000,
            simulation_strands_percentage: 10.0,
            override_vertices_per_strand: 32,
            num_solver_iterations_per_second: rustyjolt_physics::hair::DEFAULT_ITERATIONS_PER_SECOND as i32,
            hair_radius: Gradient::new(0.001, 0.001),
            enable_collision: true,
            enable_lra: true,
            bend_compliance_exponent: -7.0,
            stretch_compliance_exponent: -8.0,
            inertia_multiplier: 10.0,
            linear_damping: 2.0,
            angular_damping: 2.0,
            friction: 0.2,
            max_linear_velocity: 10.0,
            max_angular_velocity: 50.0,
            world_transform_influence: Gradient::new(0.0, 1.0),
            gravity_factor: Gradient::with_fractions(0.1, 1.0, 0.2, 0.8),
            gravity_preload_factor: 1.0,
            grid_velocity_factor: Gradient::new(0.05, 0.01),
            grid_density_force_factor: 0.0,
            global_pose: Gradient::with_fractions(0.01, 0.0, 0.0, 0.3),
            skin_global_pose: Gradient::with_fractions(1.0, 0.0, 0.0, 0.1),
            draw_simulation_strand_begin: 0,
            draw_simulation_strand_count: i32::MAX,
            draw,
            render_strand_color: 1,
            draw_initial_gravity: false,
            draw_head_mesh: true,
        }
    }
}

impl Options {
    /// The values that the menu also writes into the material of the running hair. A slider of a fraction keeps the two
    /// fractions of a gradient apart, as C++ does.
    fn apply(&mut self, material: &mut Material) {
        let gradients = [
            (&mut self.hair_radius, &mut material.hair_radius),
            (&mut self.world_transform_influence, &mut material.world_transform_influence),
            (&mut self.gravity_factor, &mut material.gravity_factor),
            (&mut self.grid_velocity_factor, &mut material.grid_velocity_factor),
            (&mut self.global_pose, &mut material.global_pose),
            (&mut self.skin_global_pose, &mut material.skin_global_pose),
        ];
        for (option, current) in gradients {
            if option.min_fraction != current.min_fraction {
                option.min_fraction = std_min(option.max_fraction - 0.001, option.min_fraction);
            }
            if option.max_fraction != current.max_fraction {
                option.max_fraction = std_max(option.min_fraction + 0.001, option.max_fraction);
            }
            *current = *option;
        }
        material.enable_collision = self.enable_collision;
        material.enable_lra = self.enable_lra;
        material.bend_compliance = pow(10.0, self.bend_compliance_exponent);
        material.stretch_compliance = pow(10.0, self.stretch_compliance_exponent);
        material.inertia_multiplier = self.inertia_multiplier;
        material.linear_damping = self.linear_damping;
        material.angular_damping = self.angular_damping;
        material.friction = self.friction;
        material.max_angular_velocity = self.max_angular_velocity;
        material.grid_density_force_factor = self.grid_density_force_factor;
    }
}

/// A head with hair, which follows an animation. C++: `HairTest`
#[derive(Default)]
pub(super) struct HairTest {
    options: Options,
    /// The value of the slider at the last change.
    applied_max_linear_velocity: f32,
    head_joint: usize,
    animation: Vec<Vec<Mat44>>,
    /// The joint of each hull, `u32::MAX` for none, and its body.
    attached_bodies: Vec<(u32, BodyID)>,
    /// The triangles of the head.
    indices: Vec<u32>,
    simulation: Option<Simulation>,
    num_sim_strands: usize,
    frame: u32,
}

/// The vertices of the strands of a file, relative to the neck. The model is in tenths of inches.
fn strands(file: GroomFile, inverse_neck: Mat44) -> (Vec<SVertex>, Vec<SStrand>) {
    // C++ gives the list so many vertices and then adds those of the strands after them
    let mut vertices = vec![SVertex::default(); file.num_points as usize];
    let mut strands = Vec::with_capacity(file.strands.len());
    for points in file.strands {
        let first = vertices.len() as u32;
        for (i, p) in points.iter().enumerate() {
            let position = inverse_neck * (Vec3::new(p.y, p.z, p.x) * (2.54 / 1000.0));
            vertices.push(SVertex::new(position.store_float3(), if i == 0 { 0.0 } else { 1.0 }));
        }
        strands.push(SStrand::new(first, vertices.len() as u32, 0));
    }
    (vertices, strands)
}

impl HairTest {
    /// `CreateTriangleBatch` of C++ for indexed positions: the normal of a vertex is that of its faces.
    fn draw_head(&self, context: &SampleContext, hair: &rustyjolt_physics::hair::Hair, transform: RMat44) {
        let settings = &hair.get_groom().settings;
        let mut normals = vec![Vec3::zero(); hair.get_scalp_vertices().len()];
        let positions = hair.get_scalp_vertices();
        for triangle in self.indices.as_chunks::<3>().0 {
            let [v0, v1, v2] = triangle.map(|i| Vec3::from(positions[i as usize]));
            let normal = (v1 - v0).cross(v2 - v0).normalized();
            triangle.iter().for_each(|&i| normals[i as usize] += normal);
        }
        let vertex = |(&position, normal): (&Float3, Vec3)| Vertex {
            position,
            normal: normal.normalized().store_float3(),
            uv: Float2::default(),
            color: Color::WHITE,
        };
        let vertices: Vec<_> = positions.iter().zip(normals).map(vertex).collect();
        let batch = context.renderer.create_indexed_batch(&vertices, &self.indices);
        let geometry = Arc::new(Geometry::with_batch(batch, settings.simulation_bounds));
        context.renderer.draw_geometry(
            transform,
            Color::GREY,
            &geometry,
            CullMode::CullBackFace,
            CastShadow::On,
            DrawMode::Solid,
        );
    }
}

impl Sample for HairTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        let options = &self.options;
        // Check the groom file before all else
        let max_strands = options.limit_max_strands.then_some(options.max_strands.max(0) as u32);
        let file = groom_file::read(GROOMS.get(options.groom).copied().unwrap_or(GROOMS[0]), max_strands)?;

        let mut face = Face::read()?;
        self.head_joint = face.head_joint as usize;

        // Create the bodies of the collision hulls
        for hull in face.hulls {
            let transform = face.animation[0].get(hull.joint_index as usize).copied().unwrap_or_else(Mat44::identity);
            let inverse = transform.inversed();
            let points = hull.points.into_iter().map(|p| inverse * p).collect();
            let shape = Arc::new(ConvexHullShapeSettings::new(points, 0.0, None));
            let body = BodyCreationSettings::with_shape_settings(
                shape,
                RVec3::from(transform.get_translation()),
                transform.get_quaternion(),
                EMotionType::Kinematic,
                layers::MOVING,
            );
            let id = context.body_interface().create_and_add_body(&body, EActivation::DontActivate)?;
            self.attached_bodies.push((hull.joint_index, id));
        }

        // Make mesh relative to neck bind pose
        let inverse_bind_neck = face.inverse_bind_pose[self.head_joint];
        let bind_neck = inverse_bind_neck.inversed();
        for v in &mut face.vertices {
            *v = (inverse_bind_neck * Vec3::from(*v)).store_float3();
        }
        for m in &mut face.inverse_bind_pose {
            *m = *m * bind_neck;
        }

        // Init strands
        let neck_transform = face.animation[0][self.head_joint];
        let inverse_neck = neck_transform.inversed();
        let (mut vertices, mut strands) = strands(file, inverse_neck);

        // Resample if requested
        if options.override_vertices_per_strand > 1 {
            let n = options.override_vertices_per_strand as u32;
            vertices = HairSettings::resample(&vertices, &mut strands, n)?;
        }

        // Init hair settings
        let mut material = Material {
            gravity_preload_factor: options.gravity_preload_factor,
            simulation_strands_fraction: 0.01 * options.simulation_strands_percentage,
            ..Material::default()
        };
        material.hair_radius = options.hair_radius;
        material.world_transform_influence = options.world_transform_influence;
        material.gravity_factor = options.gravity_factor;
        material.grid_velocity_factor = options.grid_velocity_factor;
        material.global_pose = options.global_pose;
        material.skin_global_pose = options.skin_global_pose;
        self.options.apply(&mut material);
        // C++ sets 10 after the value of the slider
        material.max_linear_velocity = 10.0;
        self.applied_max_linear_velocity = self.options.max_linear_velocity;

        self.indices = face.triangles.iter().flat_map(|t| t.idx).collect();
        let mut settings = HairSettings {
            scalp_vertices: face.vertices,
            scalp_triangles: face.triangles,
            scalp_inverse_bind_pose: face.inverse_bind_pose,
            scalp_skin_weights: face.skin_weights,
            scalp_num_skin_weights_per_vertex: face.num_skin_weights_per_vertex,
            num_iterations_per_second: self.options.num_solver_iterations_per_second.max(1) as u32,
            materials: vec![material],
            simulation_bounds_padding: Vec3::replicate(0.1),
            initial_gravity: inverse_bind_neck.multiply_3x3(context.system.get_gravity()),
            ..HairSettings::default()
        };
        settings.init_render_and_simulation_strands(&vertices, &strands)?;
        // C++ writes and reads the settings here with ObjectStream, which keeps all that is set
        settings.init()?;

        // Write and read back to test SaveBinaryState
        let mut data = Vec::new();
        rustyjolt_stream::BinaryState::save_binary_state(&settings, &mut data)?;
        let mut settings = HairSettings::default();
        let mut reader = data.as_slice();
        let mut stream = rustyjolt_stream::StreamIn::without_factory(&mut reader);
        rustyjolt_stream::BinaryState::restore_binary_state(&mut settings, &mut stream)?;
        self.num_sim_strands = settings.sim_strands.len();

        let mut simulation = Simulation::new(
            settings,
            RVec3::from(neck_transform.get_translation()),
            neck_transform.get_quaternion(),
            layers::MOVING,
        )?;
        simulation.update(0.0, inverse_neck, Some(&face.animation[0]), &context.system)?;
        self.simulation = Some(simulation);
        self.animation = face.animation;

        // Update drawing range
        self.options.draw_simulation_strand_count = self.num_sim_strands as i32;
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        let Some(simulation) = &self.simulation else { return };

        simulation.draw(&self.options.draw_settings(), context);

        // Get skinned vertices
        let neck_transform = simulation.hair.get_world_transform();
        if self.options.draw_head_mesh {
            self.draw_head(context, &simulation.hair, neck_transform);
        }

        // Select the next animation frame
        self.frame += 1;
        self.frame %= self.animation.len() as u32;
        let joints = &self.animation[self.frame as usize];

        // Position the collision hulls
        let body_interface = context.body_interface();
        for &(joint, body) in &self.attached_bodies {
            let transform = joints.get(joint as usize).copied().unwrap_or_else(Mat44::identity);
            let position = RVec3::from(transform.get_translation());
            body_interface.move_kinematic(body, position, transform.get_quaternion(), params.delta_time);
        }

        // Set the new rotation of the hair
        let head = joints[self.head_joint];
        if let Some(simulation) = &mut self.simulation {
            simulation.hair.set_position(RVec3::from(head.get_translation()));
            simulation.hair.set_rotation(head.get_quaternion());

            // Update the hair
            simulation.step(params.delta_time, head.inversed(), Some(joints), &context.system);
        }
    }

    fn save_state(&self, _context: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        rustyjolt_stream::BinaryState::save_binary_state(&self.frame, stream)
    }

    fn restore_state(&mut self, _context: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        let mut data = [0; 4];
        std::io::Read::read_exact(stream, &mut data)?;
        self.frame = u32::from_le_bytes(data);
        Ok(())
    }

    fn record_state(&self, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.simulation.as_ref().map_or(Ok(()), |simulation| simulation.record(stream))
    }

    fn get_world_scale(&self) -> f32 {
        0.01
    }

    fn settings(&mut self) -> Vec<Setting<'_>> {
        fn setting(name: impl Into<String>, value: Value<'_>) -> Setting<'_> {
            Setting { name: name.into(), value, restart: false }
        }
        fn float<'a>(name: impl Into<String>, value: &'a mut f32, min: f32, max: f32, step: f32) -> Setting<'a> {
            setting(name, Value::Float { value, min, max, step })
        }
        fn int<'a>(name: &str, value: &'a mut i32, min: i32, max: i32) -> Setting<'a> {
            setting(name, Value::Int { value, min, max })
        }
        fn gradient<'a>(name: &str, g: &'a mut Gradient, max: f32, step: f32) -> [Setting<'a>; 4] {
            [
                float(format!("{name} Min"), &mut g.min, 0.0, max, step),
                float(format!("{name} Max"), &mut g.max, 0.0, max, step),
                float(format!("{name} Min Fraction"), &mut g.min_fraction, 0.0, 1.0, 0.01),
                float(format!("{name} Max Fraction"), &mut g.max_fraction, 0.0, 1.0, 0.01),
            ]
        }

        let num_sim_strands = self.num_sim_strands as i32;
        let o = &mut self.options;
        let groom = Value::Choice { value: &mut o.groom, names: &GROOMS };
        let mut settings = vec![
            Setting { name: "Select Groom".into(), value: groom, restart: true },
            setting("Limit Max Strands", Value::Bool(&mut o.limit_max_strands)),
            int("Max Strands", &mut o.max_strands, 1, 10000),
            float("Simulation Strands Percentage", &mut o.simulation_strands_percentage, 1.0, 100.0, 1.0),
            int("Override Vertices Per Strand", &mut o.override_vertices_per_strand, 1, 64),
            int("Num Solver Iterations Per Second", &mut o.num_solver_iterations_per_second, 1, 960),
        ];
        settings.extend(gradient("Hair Radius", &mut o.hair_radius, 0.01, 0.001));
        settings.extend([
            setting("Enable Collision", Value::Bool(&mut o.enable_collision)),
            setting("Enable LRA", Value::Bool(&mut o.enable_lra)),
            float("Bend Compliance (10^x)", &mut o.bend_compliance_exponent, -10.0, 0.0, 0.01),
            float("Stretch Compliance (10^x)", &mut o.stretch_compliance_exponent, -10.0, 0.0, 0.01),
            float("Inertia Multiplier", &mut o.inertia_multiplier, 1.0, 100.0, 0.1),
            float("Linear Damping", &mut o.linear_damping, 0.0, 5.0, 0.01),
            float("Angular Damping", &mut o.angular_damping, 0.0, 5.0, 0.01),
            float("Friction", &mut o.friction, 0.0, 1.0, 0.01),
            float("Max Linear Velocity", &mut o.max_linear_velocity, 0.01, 10.0, 0.01),
            float("Max Angular Velocity", &mut o.max_angular_velocity, 0.01, 50.0, 0.01),
        ]);
        settings.extend(gradient("World Transform Influence", &mut o.world_transform_influence, 1.0, 0.01));
        settings.extend(gradient("Gravity Factor", &mut o.gravity_factor, 1.0, 0.01));
        settings.push(float("Gravity Preload Factor", &mut o.gravity_preload_factor, 0.0, 1.0, 0.01));
        settings.extend(gradient("Grid Velocity Factor", &mut o.grid_velocity_factor, 1.0, 0.01));
        settings.push(float("Grid Density Force Factor", &mut o.grid_density_force_factor, 0.0, 10.0, 0.1));
        settings.extend(gradient("Global Pose", &mut o.global_pose, 1.0, 0.001));
        settings.extend(gradient("Skin Global Pose", &mut o.skin_global_pose, 1.0, 0.001));
        // As C++, a restart keeps the first strand: the menu has it also before `initialize` knows the strands, so that
        // it gets the old value
        if num_sim_strands != 1 {
            let begin = &mut o.draw_simulation_strand_begin;
            settings.push(int("Draw Simulation Strand Begin", begin, 0, (num_sim_strands - 1).max(0)));
        }
        if num_sim_strands > 1 {
            let count = &mut o.draw_simulation_strand_count;
            settings.push(int("Draw Simulation Strand Count", count, 1, num_sim_strands));
        }
        settings.extend(DRAW_NAMES.iter().zip(&mut o.draw).map(|(&name, v)| setting(name, Value::Bool(v))));
        let color = Value::Choice { value: &mut o.render_strand_color, names: &STRAND_COLORS };
        settings.extend([
            setting("Render Strands Color", color),
            setting("Draw Initial Gravity", Value::Bool(&mut o.draw_initial_gravity)),
            setting("Draw Head Mesh", Value::Bool(&mut o.draw_head_mesh)),
        ]);
        settings
    }

    fn settings_changed(&mut self, _context: &mut SampleContext) {
        let Some(simulation) = &mut self.simulation else { return };
        let hair = &mut simulation.hair;
        let mut materials = hair.get_materials().to_vec();
        if let Some(material) = materials.first_mut() {
            self.options.apply(material);
            if self.options.max_linear_velocity != self.applied_max_linear_velocity {
                self.applied_max_linear_velocity = self.options.max_linear_velocity;
                material.max_linear_velocity = self.options.max_linear_velocity;
            }
        }
        // The number of materials is the same
        simulation.error = hair.set_materials(materials).err();
        hair.set_num_iterations_per_second(self.options.num_solver_iterations_per_second.max(1) as u32);
    }

    fn get_status_string(&self) -> String {
        self.simulation.as_ref().map_or_else(String::new, Simulation::status)
    }
}
