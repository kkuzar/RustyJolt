// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Compares the simulation of hair on the CPU with C++. See `oracle/src/PhysHairUpdate.cpp`.

use rustyjolt_compute::cpu::ComputeSystemCPU;
use rustyjolt_compute::{ComputeSystem, EBufferType, create_empty_buffer, hlsl, write_buffer};
use rustyjolt_geometry::IndexedTriangleNoMaterial;
use rustyjolt_math::*;
use rustyjolt_physics::hair::*;
use rustyjolt_physics::*;
use rustyjolt_testkit::{Golden, In, Out};
use std::sync::Arc;

/// The head moves and rotates, and is sometimes teleported.
pub(super) const MOVES: u32 = 1;
/// The roots follow a scalp that this file or the shader skins.
pub(super) const SKIN: u32 = 2;
/// The strands only follow the modeled pose.
pub(super) const POSE_ONLY: u32 = 4;
pub(super) const GRID: u32 = 8;
/// Bodies move through the hair.
pub(super) const HULLS: u32 = 16;
/// Each step has another time.
pub(super) const TIMES: u32 = 32;
/// Times that are no multiple of an iteration, damping, and only the second material collides.
pub(super) const EDGES: u32 = 64;
/// More than one thread group in each dispatch. The record has only the hashes.
pub(super) const LARGE: u32 = 128;
/// The application changes the materials.
pub(super) const CHANGES: u32 = 256;

pub(super) const HAIR_LAYER: ObjectLayer = ObjectLayer(1);

/// Four layers. The hair does not collide with object layer 2 and with broad phase layer 3.
pub(super) struct Layers;

impl BroadPhaseLayerInterface for Layers {
    fn get_num_broad_phase_layers(&self) -> u32 {
        4
    }

    fn get_broad_phase_layer(&self, layer: ObjectLayer) -> BroadPhaseLayer {
        BroadPhaseLayer(layer.0 as u8)
    }
}

impl ObjectVsBroadPhaseLayerFilter for Layers {
    fn should_collide(&self, layer1: ObjectLayer, layer2: BroadPhaseLayer) -> bool {
        layer1 != HAIR_LAYER || layer2 != BroadPhaseLayer(3)
    }
}

impl ObjectLayerPairFilter for Layers {
    fn should_collide(&self, layer1: ObjectLayer, layer2: ObjectLayer) -> bool {
        layer1.0 + layer2.0 != 3
    }
}

pub(super) struct Random(rustyjolt_testkit::Random);

impl Random {
    #[cfg(feature = "debug-renderer")]
    pub(super) fn new(seed: u32) -> Self {
        Self(rustyjolt_testkit::Random::new(seed))
    }

    pub(super) fn bits(&mut self) -> u32 {
        self.0.bits()
    }

    pub(super) fn range(&mut self, min: f32, max: f32) -> f32 {
        min + (max - min) * ((self.bits() >> 8) as f32 / 16_777_216.0)
    }

    pub(super) fn range3(&mut self, min: f32, max: f32) -> Vec3 {
        let [x, y, z] = [(); 3].map(|()| self.range(min, max));
        Vec3::new(x, y, z)
    }

    pub(super) fn rotation(&mut self, size: f32) -> Quat {
        let v = self.range3(-size, size);
        Quat::new(v[0], v[1], v[2], 1.0).normalized()
    }

    pub(super) fn transform(&mut self, rotation: f32, translation: f32) -> Mat44 {
        let q = self.rotation(rotation);
        Mat44::rotation_translation(q, self.range3(-translation, translation))
    }

    fn gradient(&mut self, min: f32, max: f32) -> Gradient {
        let [min, max] = [(); 2].map(|()| self.range(min, max));
        let min_fraction = self.range(0.0, 0.4);
        Gradient::with_fractions(min, max, min_fraction, self.range(0.5, 1.0))
    }

    fn hull(&mut self) -> Shape {
        let points = (0..8).map(|_| self.range3(-0.2, 0.2)).collect();
        let settings = ConvexHullShapeSettings::new(points, DEFAULT_CONVEX_RADIUS, None);
        ConvexHullShape::from_settings(&settings).unwrap().into()
    }

    fn shape(&mut self) -> Shape {
        let r = self.bits();
        if r.is_multiple_of(4) {
            return SphereShape::new(0.2, None).unwrap().into();
        }
        let hull = self.hull();
        if r % 4 != 1 {
            return hull;
        }
        let mut compound = StaticCompoundShapeSettings::default();
        let position = self.range3(-0.2, 0.2);
        compound.base.add_shape(position, self.rotation(1.0), hull, 0);
        let position = self.range3(-0.2, 0.2);
        let rotation = self.rotation(1.0);
        let inside_out = ScaledShape::new(self.hull(), Vec3::new(-1.0, 0.7, 1.2)).unwrap();
        compound.base.add_shape(position, rotation, Shape::from(inside_out), 0);
        let sphere = SphereShape::new(0.1, None).unwrap();
        compound.base.add_shape(Vec3::zero(), Quat::identity(), Shape::from(sphere), 0);
        let shape: Shape = StaticCompoundShape::from_settings(&compound).unwrap().into();
        if (r >> 2).is_multiple_of(2) { shape } else { ScaledShape::new(shape, Vec3::replicate(-0.8)).unwrap().into() }
    }

    fn material(&mut self, features: u32, is_first: bool) -> Material {
        let r = self.bits();
        let has = |feature| features & feature != 0;
        let zero = Gradient::constant(0.0);
        let gravity_factor = self.gradient(0.0, 1.0);
        let friction = self.range(0.0, 1.0);
        let multiplier = self.range3(0.5, 100.0);
        let inertia_multiplier = self.range(1.0, 10.0);
        let hair_radius = self.gradient(0.001, 0.02);
        let world_transform_influence = self.gradient(0.0, 1.0);
        let grid_velocity_factor = self.gradient(0.0, 0.1);
        let grid_density_force_factor = self.range(0.0, 0.1);
        let global_pose = self.gradient(0.0, 0.05);
        let skin_global_pose = self.gradient(0.0, 1.0);
        let gravity_preload_factor = self.range(0.0, 1.0);
        Material {
            enable_collision: !has(POSE_ONLY) && if has(EDGES) { !is_first } else { is_first || r & 1 != 0 },
            enable_lra: r & 2 != 0,
            linear_damping: if has(EDGES) && (r >> 11).is_multiple_of(4) { 1.0e6 } else { 0.0 },
            angular_damping: if has(EDGES) && (r >> 13).is_multiple_of(2) { 1.0e6 } else { 0.0 },
            max_linear_velocity: if r & 4 != 0 { 10.0 } else { 1.0 },
            max_angular_velocity: if r & 8 != 0 { 50.0 } else { 5.0 },
            gravity_factor,
            friction,
            bend_compliance: [1.0e-7, 1.0e-5, 1.0e-4, 1.0e-3][(r >> 4) as usize % 4],
            bend_compliance_multiplier: Float4::new(multiplier[0], multiplier[1], multiplier[2], 1.0),
            stretch_compliance: if r & 64 != 0 { 1.0e-8 } else { 1.0e-5 },
            inertia_multiplier,
            hair_radius,
            world_transform_influence,
            grid_velocity_factor: if has(GRID) && r & 128 != 0 { grid_velocity_factor } else { zero },
            grid_density_force_factor: if has(GRID) && r & 256 != 0 { grid_density_force_factor } else { 0.0 },
            global_pose: match () {
                () if has(POSE_ONLY) => Gradient::constant(1.0),
                () if r & 512 != 0 && !has(EDGES) => global_pose,
                () => zero,
            },
            skin_global_pose,
            gravity_preload_factor: if r & 1024 != 0 { gravity_preload_factor } else { 0.0 },
            ..Default::default()
        }
    }

    fn materials(&mut self, features: u32) -> Vec<Material> {
        let r = if features & CHANGES != 0 { self.bits() % 5 } else { 0 };
        let features1 = features | if r > 2 { POSE_ONLY } else { 0 };
        let features2 = features | if r == 1 || r == 3 { POSE_ONLY } else { 0 };
        vec![self.material(features1, true), self.material(features2, false)]
    }
}

pub(super) struct Scene {
    pub(super) settings: HairSettings,
    pub(super) bind_pose: Vec<Mat44>,
    /// This file skins the scalp.
    pub(super) external_scalp: bool,
}

impl Scene {
    pub(super) fn new(random: &mut Random, features: u32) -> Self {
        let mut s = HairSettings { materials: random.materials(features), ..Default::default() };
        let is_large = features & LARGE != 0;

        let num_strands = if is_large { 70 } else { 2 } + random.bits() % 3;
        for _ in 0..num_strands {
            let r = random.bits();
            let num_vertices = if features & GRID != 0 || r.is_multiple_of(2) { 8 } else { 2 + (r >> 1) % 6 };
            let mut position = random.range3(-0.2, 0.2);
            let delta = 0.06 * random.range3(-1.0, 1.0).normalized_or(Vec3::axis_y());
            let start = s.sim_vertices.len() as u32;
            for v in 0..num_vertices {
                let mass = random.bits();
                let mut inv_mass = random.range(0.5, 2.0);
                if (mass >> 4).is_multiple_of(2) {
                    inv_mass = 1.0;
                }
                if v == 0 || mass.is_multiple_of(16) {
                    inv_mass = 0.0;
                }
                s.sim_vertices.push(SVertex::new(position.store_float3(), inv_mass));
                position += delta + random.range3(-0.02, 0.02);
            }
            s.sim_strands.push(SStrand::new(start, start + num_vertices, (r >> 8) % 2));
        }

        for _ in 0..if is_large { 150 } else { 6 } {
            let mut vertex = RVertex { position: random.range3(-0.3, 0.3).store_float3(), ..Default::default() };
            for influence in &mut vertex.influences {
                let r = random.bits();
                if !r.is_multiple_of(4) {
                    influence.vertex_index = (r >> 2) % s.sim_vertices.len() as u32;
                }
            }
            s.render_vertices.push(vertex);
        }

        let external_scalp = !random.bits().is_multiple_of(2);
        let mut bind_pose = Vec::new();
        if features & SKIN != 0 {
            let size = if is_large { 9 } else { 3 };
            let distance = 0.4 / (size - 1) as f32;
            for (z, x) in (0..size).flat_map(|z| (0..size).map(move |x| (z, x))) {
                let [x, z] = [x, z].map(|n| distance * n as f32 - 0.2);
                s.scalp_vertices.push(Float3::new(x, random.range(0.0, 0.05), z));
            }
            for (z, x) in (0..size - 1).flat_map(|z| (0..size - 1).map(move |x| (z, x))) {
                let v = x + size * z;
                s.scalp_triangles.push(IndexedTriangleNoMaterial::new(v, v + size, v + 1));
                s.scalp_triangles.push(IndexedTriangleNoMaterial::new(v + 1, v + size, v + size + 1));
            }
            bind_pose = (0..3).map(|_| random.transform(1.0, 0.2)).collect();
            let mut weights = Vec::new();
            for _ in 0..size * size {
                let weight = random.range(0.0, 1.0);
                weights.push(SkinWeight { joint_idx: random.bits() % 3, weight });
                weights.push(SkinWeight { joint_idx: random.bits() % 3, weight: 1.0 - weight });
            }
            if !external_scalp {
                s.scalp_inverse_bind_pose = bind_pose.iter().map(|m| m.inversed_rotation_translation()).collect();
                s.scalp_skin_weights = weights;
                s.scalp_num_skin_weights_per_vertex = 2;
            }
        }

        let [x, y, z] = [(); 3].map(|()| 2 + random.bits() % 6);
        s.grid_size = UVec4::new(x, y, z, 0);
        s.simulation_bounds_padding = random.range3(0.05, 0.3);
        s.init().unwrap();
        Self { settings: s, bind_pose, external_scalp }
    }
}

struct Hash(u32);

impl Hash {
    fn add(&mut self, values: impl IntoIterator<Item = f32>) {
        for v in values {
            let word = if v.is_nan() { 0x7fc0_0000 } else { v.to_bits() };
            self.0 = (self.0.rotate_left(5) ^ word).wrapping_mul(0x9e37_79b1);
        }
    }
}

fn update(i: &mut In, o: &mut Out, features: u32, compute_system: &ComputeSystemCPU, shaders: &HairShaders) {
    let has = |feature| features & feature != 0;
    let mut random = Random(rustyjolt_testkit::Random::new(i.u32()));
    let Scene { settings, bind_pose, external_scalp } = Scene::new(&mut random, features);
    let settings = Arc::new(settings);
    let groom = settings.init_compute(compute_system).unwrap();
    let mut queue = compute_system.create_compute_queue().unwrap();

    let is_near = random.bits().is_multiple_of(2);
    let mut position = if is_near { RVec3::zero() } else { RVec3::new(1000.0, -50.0, 300.0) };
    let mut rotation = random.rotation(1.0);

    // The bodies
    let system = PhysicsSystem::new(PhysicsSystemSettings {
        max_bodies: 16,
        num_body_mutexes: 0,
        max_body_pairs: 16,
        max_contact_constraints: 16,
        broad_phase_layer_interface: Arc::new(Layers),
        object_vs_broad_phase_layer_filter: Arc::new(Layers),
        object_layer_pair_filter: Arc::new(Layers),
    })
    .unwrap();
    system.set_gravity(random.range3(-10.0, 10.0));
    let bodies = system.get_body_interface();
    let mut ids = Vec::new();
    let mut last = None;
    for b in 0..if has(HULLS) { 8 } else { 0 } {
        let r = random.bits();
        let shape = random.shape();
        let body_position = position + random.range3(-0.5, 0.5);
        let body_rotation = random.rotation(1.0);
        let mut place = (shape, body_position, body_rotation, random.range3(-1.0, 1.0));
        if b % 2 != 0 && (r >> 7).is_multiple_of(2) {
            // At the same distance, the order of the hulls decides which angular velocity counts
            place = last.unwrap();
        }
        last = Some(place.clone());
        let (shape, body_position, body_rotation, linear_velocity) = place;
        let motion_type = [EMotionType::Static, EMotionType::Kinematic, EMotionType::Dynamic][r as usize % 3];
        let layer = ObjectLayer(((r >> 2) % 4) as _);
        let mut body = BodyCreationSettings::new(shape, body_position, body_rotation, motion_type, layer);
        body.is_sensor = (r >> 4).is_multiple_of(8);
        body.override_mass_properties = EOverrideMassProperties::MassAndInertiaProvided;
        body.mass_properties_override = MassProperties { mass: 1.0, inertia: Mat44::identity() };
        let id = bodies.create_and_add_body(&body, EActivation::DontActivate).unwrap();
        bodies.set_linear_and_angular_velocity(id, linear_velocity, random.range3(-3.0, 3.0));
        ids.push(id);
    }
    if !random.bits().is_multiple_of(2) {
        system.optimize_broad_phase().unwrap();
    }

    let mut hair = Hair::new(groom.clone(), position, rotation, HAIR_LAYER);
    let mut scalp = None;
    if has(SKIN) && external_scalp {
        let size = settings.scalp_vertices.len();
        let buffer = create_empty_buffer::<hlsl::Float3>(compute_system, EBufferType::UploadBuffer, size).unwrap();
        hair.set_scalp_vertices_cb(buffer.clone());
        hair.set_scalp_triangles_cb(groom.scalp_triangles.clone().unwrap());
        hair.set_scalp_to_head(random.transform(0.1, 0.1));
        scalp = Some(buffer);
    }
    hair.init(compute_system).unwrap();

    let joint_to_hair = random.transform(0.2, 0.1);
    let mut joints = bind_pose;
    let mut has_grid = false;
    for step in 0..60 {
        let r = random.bits();
        let times = [1.0 / 60.0, 1.0 / 30.0, 1.0 / 120.0, 1.0 / 360.0, 0.0, 1.0];
        let edge_times = [3.4_f32, 3.6, -0.4, 0.4, 0.6, 5.7].map(|n| n / 360.0);
        let delta_time = match r as usize % 6 {
            n if has(TIMES) => times[n],
            n if has(EDGES) => edge_times[n],
            _ => times[0],
        };
        if has(CHANGES) && step % 12 == 11 {
            hair.set_materials(random.materials(features)).unwrap();
        }
        if has(MOVES) && (r >> 4).is_multiple_of(4) {
            position += random.range3(-0.1, 0.1);
            rotation = (random.rotation(0.2) * rotation).normalized();
            let part = (r >> 9) % 3;
            if part != 1 {
                hair.set_position(position);
            }
            if part != 2 {
                hair.set_rotation(rotation);
            }
            if (r >> 6).is_multiple_of(8) {
                hair.on_teleported();
            }
        }
        for joint in &mut joints {
            *joint = *joint * random.transform(0.02, 0.01);
        }
        if let Some(scalp) = &scalp {
            let vertices = settings.scalp_vertices.iter().map(|&v| Vec3::from(v) + random.range3(-0.02, 0.02));
            write_buffer(&**scalp, &vertices.map(hlsl::Float3::from).collect::<Vec<_>>()).unwrap();
        }
        for &id in &ids {
            let position = bodies.get_position(id) + bodies.get_linear_velocity(id) / 60.0;
            bodies.set_position(id, position, EActivation::DontActivate);
        }

        // Without matrices, the last ones count
        let joints = (step == 0 || !(r >> 11).is_multiple_of(4)).then_some(&joints[..]);
        hair.update(delta_time, joint_to_hair, joints, &system, shaders, compute_system, &mut *queue).unwrap();
        hair.read_back_gpu_state(&mut *queue).unwrap();

        let mut hash = Hash(0);
        for ((p, q), v) in hair.get_positions().iter().zip(hair.get_rotations()).zip(hair.get_velocities()) {
            hash.add([p.x, p.y, p.z]);
            hash.add([q.get_x(), q.get_y(), q.get_z(), q.get_w()]);
            let HairVelocity { velocity: v, angular_velocity: w } = v;
            hash.add([v.x, v.y, v.z, w.x, w.y, w.z]);
        }
        hair.get_render_positions().iter().for_each(|v| hash.add([v.x, v.y, v.z]));
        hair.get_scalp_vertices().iter().for_each(|v| hash.add([v.x, v.y, v.z]));
        // In C++ the grid is not initialized before the first iteration
        let materials = hair.get_materials();
        has_grid |= materials.iter().any(Material::needs_grid)
            && !materials.iter().all(Material::global_pose_only)
            && delta_time > 0.0;
        if has_grid {
            hair.get_grid_velocity_and_density().iter().for_each(|v| hash.add([v.x, v.y, v.z, v.w]));
        }
        o.u32(hash.0);
    }
    assert_eq!(hair.get_positions().len(), settings.sim_vertices.len());
    if !has(LARGE) {
        hair.get_positions().iter().chain(hair.get_render_positions()).for_each(|v| o.f32s(&[v.x, v.y, v.z]));
    }
}

#[test]
fn hair_update() {
    let mut system = ComputeSystemCPU::default();
    hair_register_shaders(&mut system);
    let shaders = HairShaders::new(&system).unwrap();
    let golden = Golden::load("phys.hair_update");
    for (function, features) in [
        ("Falling", 0),
        ("Moving", MOVES),
        ("Skinned", SKIN | MOVES),
        ("PoseOnly", POSE_ONLY | MOVES),
        ("PoseOnlySkinned", POSE_ONLY | MOVES | SKIN | TIMES),
        ("Grid", GRID),
        ("Hulls", HULLS),
        ("Times", TIMES | MOVES | SKIN),
        ("All", TIMES | MOVES | SKIN | GRID | HULLS),
        ("Edges", EDGES | MOVES | SKIN | HULLS),
        ("Large", LARGE | MOVES | SKIN | GRID | HULLS),
        ("Changes", CHANGES | TIMES | MOVES | SKIN | GRID | HULLS),
    ] {
        golden.check(function, |i, o| update(i, o, features, &system, &shaders));
    }
}
