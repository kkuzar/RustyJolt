// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The scenes of `PerformanceTest`. The order of the bodies and of the random numbers decides the hash.

mod character_virtual;
mod ragdoll;

use crate::scene::{self, SceneFile};
use rustyjolt_geometry::IndexedTriangle;
use rustyjolt_math::{Float3, JPH_PI, Quat, RVec3, Real, Vec3, cos, sin};
use rustyjolt_physics::*;
use rustyjolt_testkit::Random;
use std::sync::Arc;
use std::time::Instant;

const NON_MOVING: ObjectLayer = ObjectLayer(0);
const MOVING: ObjectLayer = ObjectLayer(1);

/// A world with a scene in it.
pub struct World {
    pub scene: SceneFile,
    /// Only the scene `CharacterVirtual` does something in each step and adds to the hash.
    pub characters: Option<character_virtual::Characters>,
}

impl From<PhysicsSystem> for World {
    fn from(system: PhysicsSystem) -> Self {
        SceneFile::new(system).into()
    }
}

impl From<SceneFile> for World {
    fn from(scene: SceneFile) -> Self {
        Self { scene, characters: None }
    }
}

/// Makes a world with the bodies of a scene (`StartTest`).
pub type Start = Box<dyn Fn(EMotionQuality) -> World>;

/// Loads the shapes of a scene (`Load`).
pub type Load = fn() -> Start;

/// A file of `oracle/scenes`, which decides the motion quality itself.
pub fn file(name: String) -> Start {
    Box::new(move |_| {
        let mut scene = SceneFile::load(&name);
        scene.execute(None);
        scene.into()
    })
}

/// The names of `-s=`.
pub const SCENES: [(&str, Load); 8] = [
    ("Ragdoll", ragdoll::load),
    ("ConvexVsMesh", convex_vs_mesh),
    ("ConvexHullPile", convex_hull_pile),
    ("Pyramid", pyramid),
    ("LargeMesh", large_mesh),
    ("MaxBodies", max_bodies),
    ("HighSpeed", high_speed),
    ("CharacterVirtual", character_virtual::load),
];

/// A world with the limits of `PerformanceTestScene`.
fn system() -> PhysicsSystem {
    scene::system([10240, 65536, 20480])
}

/// Fewer iterations of the solver, for scenes without constraints.
fn reduce_solver_steps(system: &PhysicsSystem) {
    let mut settings = system.get_physics_settings();
    (settings.num_velocity_steps, settings.num_position_steps) = (4, 1);
    system.set_physics_settings(settings);
}

fn shape(settings: &dyn ShapeSettings) -> Shape {
    settings.create().expect("the shapes of the scenes are valid")
}

fn box_shape(x: f32, y: f32, z: f32) -> Shape {
    shape(&BoxShapeSettings::new(Vec3::new(x, y, z), DEFAULT_CONVEX_RADIUS, None))
}

fn hull(points: Vec<Vec3>) -> Shape {
    shape(&ConvexHullShapeSettings::new(points, DEFAULT_CONVEX_RADIUS, None))
}

fn add(system: &PhysicsSystem, settings: &BodyCreationSettings, activation: EActivation) {
    system.get_body_interface().create_and_add_body(settings, activation).expect("the scene fits in the world");
}

/// Settings of the static mesh of a scene.
fn mesh_body(mesh: Shape, position: RVec3) -> BodyCreationSettings {
    let mut settings = BodyCreationSettings::new(mesh, position, Quat::identity(), EMotionType::Static, NON_MOVING);
    (settings.friction, settings.restitution) = (0.5, 0.6);
    settings
}

/// A dynamic body of `ConvexVsMesh` and `LargeMesh`.
fn falling_body(shape: Shape, position: RVec3, quality: EMotionQuality) -> BodyCreationSettings {
    let mut settings = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, MOVING);
    (settings.friction, settings.restitution, settings.motion_quality) = (0.5, 0.6, quality);
    settings
}

/// The position of a body in the grids of `ConvexVsMesh` and `LargeMesh`.
fn grid_position(x: i32, height: Real, y: usize, z: i32) -> RVec3 {
    RVec3::new(7.5 * x as Real, height + 2.0 * y as Real, 7.5 * z as Real)
}

/// A terrain of `n * n` squares with waves, and half of its size.
fn grid_mesh(n: u32, cell_size: f32, waves: f32, height: impl Fn(f32, f32) -> f32) -> (MeshShapeSettings, f32) {
    let vertices = (0..=n).flat_map(|z| (0..=n).map(move |x| (x, z))).map(|(x, z)| {
        let height = height(sin(x as f32 * waves / n as f32), cos(z as f32 * waves / n as f32));
        Float3::new(cell_size * x as f32, height, cell_size * z as f32)
    });
    let squares = (0..n).flat_map(|x| (0..n).map(move |z| (n + 1) * z + x));
    let triangles = squares.flat_map(|start| {
        let next_row = start + n + 1;
        [[start, next_row, start + 1], [start + 1, next_row, next_row + 1]]
            .map(|[a, b, c]| IndexedTriangle::new(a, b, c, 0, 0))
    });
    let mesh = MeshShapeSettings::from_indexed(vertices.collect(), triangles.collect(), Vec::new());
    (mesh, n as f32 * cell_size / 2.0)
}

fn convex_vs_mesh() -> Start {
    const N: u32 = 100;
    const CELL_SIZE: f32 = 3.0;
    const MAX_HEIGHT: f32 = 5.0;

    let (mut mesh, center) = grid_mesh(N, CELL_SIZE, 50.0, |sin, cos| MAX_HEIGHT * (sin * cos));
    mesh.max_triangles_per_leaf = 4;
    let mesh = mesh_body(shape(&mesh), RVec3::new(-center as Real, MAX_HEIGHT as Real, -center as Real));

    let shapes = [
        box_shape(0.5, 0.75, 1.0),
        shape(&SphereShapeSettings::new(0.5, None)),
        shape(&CapsuleShapeSettings::new(0.75, 0.5, None)),
        hull(
            [[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 0.0, -1.0]]
                .map(|[x, y, z]| Vec3::new(x, y, z))
                .to_vec(),
        ),
    ];

    Box::new(move |quality| {
        let system = system();
        reduce_solver_steps(&system);
        add(&system, &mesh, EActivation::DontActivate);
        for x in -10..=10 {
            for (y, shape) in shapes.iter().enumerate() {
                for z in -10..=10 {
                    let body = falling_body(shape.clone(), grid_position(x, 15.0, y, z), quality);
                    add(&system, &body, EActivation::Activate);
                }
            }
        }
        system.into()
    })
}

fn convex_hull_pile() -> Start {
    let mut random = Random::default();
    let mut random_float = move || random.bits() as f32 / u32::MAX as f32 * 2.0 - 1.0;
    // C++ does not say in which order the three numbers of a point are made. Clang does x, y, z.
    let shapes: Vec<Shape> = (0..100)
        .map(|_| {
            hull(
                (0..40).map(|_| Vec3::new(1.5 * random_float(), 0.5 * random_float(), 0.75 * random_float())).collect(),
            )
        })
        .collect();

    Box::new(move |_| {
        let system = system();
        let position = RVec3::new(0.0, -0.5, 0.0);
        let mut floor = BodyCreationSettings::new(
            box_shape(50.0, 1.0, 50.0),
            position,
            Quat::identity(),
            EMotionType::Static,
            NON_MOVING,
        );
        floor.friction = 1.0;
        add(&system, &floor, EActivation::DontActivate);

        let mut random = Random::default();
        let mut shapes = shapes.iter().cycle();
        for x in 0..10 {
            for y in 0..40 {
                for z in 0..10 {
                    let position = RVec3::new(x as Real * 2.0 - 10.0, y as Real * 2.0 + 1.0, z as Real * 2.0 - 10.0);
                    let mut body = BodyCreationSettings::new(
                        shapes.next().expect("a cycle does not end").clone(),
                        position,
                        Quat::random(|| random.bits()),
                        EMotionType::Dynamic,
                        MOVING,
                    );
                    body.friction = 1.0;
                    add(&system, &body, EActivation::Activate);
                }
            }
        }
        system.into()
    })
}

/// The scene of `oracle/scenes`. As in C++, it does not use the quality: its bodies are always discrete.
fn pyramid() -> Start {
    Box::new(|_| {
        let mut scene = SceneFile::load("Pyramid");
        scene.execute(None);
        scene.system.into()
    })
}

/// Makes larger and larger meshes until it fails, and uses the last one. C++ calls the scene `LargeMeshScene`.
fn large_mesh() -> Start {
    println!("Finding the largest possible mesh, this will take some time!");
    println!("N, Num Triangles, Mesh Size, Size / Triangle, SubShapeID Bits, Time");
    let mut best = None;
    // Not in C++: the tests stop earlier, because the search needs more than 8 GB
    let max_n = std::env::var("RUSTYJOLT_LARGE_MESH_MAX_N").ok().and_then(|value| value.parse().ok());
    for n in (500u32..=max_n.unwrap_or(u32::MAX)).step_by(500) {
        const MAX_HEIGHT: f32 = 50.0;
        let center = n as f32 * 1.0 / 2.0;
        let mut settings = MeshShapeSettings::default();
        settings.triangle_vertices.reserve(((n + 1) * (n + 1)) as usize);
        for x in 0..=n {
            for z in 0..=n {
                let height = MAX_HEIGHT * sin(x as f32 * 50.0 / n as f32) * cos(z as f32 * 50.0 / n as f32);
                settings.triangle_vertices.push(Float3::new(x as f32 - center, height, z as f32 - center));
            }
        }
        settings.indexed_triangles.reserve((2 * n * n) as usize);
        for x in 0..n {
            for z in 0..n {
                let (v, next_row) = (x + z * (n + 1), x + (z + 1) * (n + 1));
                settings.indexed_triangles.push(IndexedTriangle::new(v, v + 1, next_row, 0, 0));
                settings.indexed_triangles.push(IndexedTriangle::new(v + 1, next_row + 1, next_row, 0, 0));
            }
        }
        let start = Instant::now();
        let result = settings.create();
        let time = start.elapsed().as_secs_f64();
        match result {
            Err(error) => {
                println!("Mesh creation failed with error: {}", error.0);
                break;
            }
            Ok(mesh) => {
                let stats = mesh.get_stats();
                let per_triangle = stats.size_bytes as f64 / f64::from(stats.num_triangles);
                let bits = mesh.get_sub_shape_id_bits_recursive();
                println!("{n}, {}, {}, {per_triangle:.1}, {bits}, {time:.3}", stats.num_triangles, stats.size_bytes);
                best = Some(mesh);
            }
        }
    }
    let mesh = mesh_body(best.expect("the first mesh is small"), RVec3::zero());
    let cube = box_shape(0.5, 0.75, 1.0);

    Box::new(move |quality| {
        let system = system();
        add(&system, &mesh, EActivation::DontActivate);
        for x in -10..=10 {
            for y in 0..10 {
                for z in -10..=10 {
                    let body = falling_body(cube.clone(), grid_position(x, 55.0, y, z), quality);
                    add(&system, &body, EActivation::Activate);
                }
            }
        }
        system.into()
    })
}

/// As many boxes as Jolt supports.
fn max_bodies() -> Start {
    Box::new(|_| {
        let system =
            scene::system([PhysicsSystem::MAX_BODIES_LIMIT, MAX_BODY_PAIRS_LIMIT, MAX_CONTACT_CONSTRAINTS_LIMIT]);
        reduce_solver_steps(&system);
        const NUM_BODIES: usize = PhysicsSystem::MAX_BODIES_LIMIT as usize;
        // uint(pow(float(NUM_BODIES), 1.0f / 3.0f)) + 1
        const PER_AXIS: u32 = 204;
        let mut settings = BodyCreationSettings::new(
            box_shape(0.5, 0.5, 0.5),
            RVec3::zero(),
            Quat::identity(),
            EMotionType::Dynamic,
            MOVING,
        );
        settings.override_mass_properties = EOverrideMassProperties::MassAndInertiaProvided;
        settings.mass_properties_override.set_mass_and_inertia_of_solid_box(Vec3::replicate(1.0), 1000.0);

        let interface = system.get_body_interface();
        let mut ids = Vec::with_capacity(NUM_BODIES);
        let mut num_constraints = 0;
        let cells = (0..PER_AXIS).flat_map(|z| (0..PER_AXIS).flat_map(move |y| (0..PER_AXIS).map(move |x| (x, y, z))));
        for (x, y, z) in cells.take(NUM_BODIES) {
            // At the limit of contacts the boxes are further apart, so that they don't collide
            let spacing = if num_constraints < MAX_CONTACT_CONSTRAINTS_LIMIT { 1.0 } else { 2.0 };
            settings.position = RVec3::new(spacing * x as Real, 2.0 * y as Real, 2.0 * z as Real);
            ids.push(interface.create_body(&settings).expect("the scene fits in the world"));
            // From the 2nd box onwards in a row, we will get a contact constraint
            if x > 0 {
                num_constraints += 1;
            }
        }
        let state = interface.add_bodies_prepare(&mut ids).expect("the broad phase has room for all bodies");
        interface.add_bodies_finalize(&mut ids, state, EActivation::Activate).expect("the bodies are prepared");
        system.into()
    })
}

/// Many fast bodies in a closed box.
fn high_speed() -> Start {
    const SIZE: f32 = 0.5;
    let mut compound = CompoundShapeSettings::default();
    let capsule: Arc<dyn ShapeSettings> = Arc::new(CapsuleShapeSettings::new(SIZE, 0.25 * SIZE, None));
    compound.add_shape(Vec3::new(0.0, SIZE, 0.0), Quat::identity(), capsule, 0);
    let half_extent = Vec3::new(SIZE, 0.25 * SIZE, 0.25 * SIZE);
    let arm: Arc<dyn ShapeSettings> = Arc::new(BoxShapeSettings::new(half_extent, DEFAULT_CONVEX_RADIUS, None));
    compound.add_shape(Vec3::new(SIZE, 0.0, 0.0), Quat::identity(), arm, 0);
    let shapes = [
        shape(&SphereShapeSettings::new(SIZE, None)),
        box_shape(0.5 * SIZE, SIZE, 1.0 * SIZE),
        shape(&StaticCompoundShapeSettings { base: compound }),
    ];

    Box::new(move |_| {
        let system = system();
        const SPEED: f32 = 250.0;
        const WALL_THICKNESS: f32 = 0.2;
        const HALF_BOX_SIZE: f32 = 50.0;
        const POS_RANGE: f32 = 0.9 * HALF_BOX_SIZE;

        // A hollow box around the objects
        let half = HALF_BOX_SIZE as Real;
        let mut wall = BodyCreationSettings::new(
            box_shape(HALF_BOX_SIZE, WALL_THICKNESS, HALF_BOX_SIZE),
            RVec3::zero(),
            Quat::identity(),
            EMotionType::Static,
            NON_MOVING,
        );
        (wall.restitution, wall.friction) = (1.0, 1.0);
        let around_x = Quat::rotation(Vec3::axis_x(), 0.5 * JPH_PI);
        let around_z = Quat::rotation(Vec3::axis_z(), 0.5 * JPH_PI);
        for (position, rotation) in [
            ([0.0, -half, 0.0], Quat::identity()),
            ([0.0, half, 0.0], Quat::identity()),
            ([0.0, 0.0, -half], around_x),
            ([0.0, 0.0, half], around_x),
            ([-half, 0.0, 0.0], around_z),
            ([half, 0.0, 0.0], around_z),
        ] {
            (wall.position, wall.rotation) = (RVec3::new(position[0], position[1], position[2]), rotation);
            add(&system, &wall, EActivation::DontActivate);
        }

        let mut random = Random::default();
        let random_float =
            |random: &mut Random, min: f32, max: f32| min + random.bits() as f32 * (max - min) / u32::MAX as f32;
        for shape in shapes.iter().cycle().take(5000) {
            let [x, y, z] = std::array::from_fn(|_| random_float(&mut random, -POS_RANGE, POS_RANGE) as Real);
            let rotation = Quat::random(|| random.bits());
            let mut body =
                BodyCreationSettings::new(shape.clone(), RVec3::new(x, y, z), rotation, EMotionType::Dynamic, MOVING);
            body.motion_quality = EMotionQuality::LinearCast;
            body.friction = random_float(&mut random, 0.5, 1.0);
            body.restitution = random_float(&mut random, 0.9, 1.0);
            body.linear_velocity = SPEED * Vec3::random(|| random.bits());
            add(&system, &body, EActivation::Activate);
        }
        system.into()
    })
}
