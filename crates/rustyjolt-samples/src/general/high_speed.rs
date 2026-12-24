// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::random::Random;
use crate::rig::rig_pile::load_scene;
use crate::{Error, Sample, SampleContext, Setting, Value, layers};
use rustyjolt_geometry::Triangle;
use rustyjolt_math::{JPH_PI, Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;

const SCENES: [&str; 3] = ["Simple", "Convex Hull On Large Triangles", "Convex Hull On Terrain1"];

/// Spawns a number of high speed objects to check that they don't tunnel through geometry.
#[derive(Default)]
pub struct HighSpeedTest {
    scene: usize,
}

fn create_domino_blocks(
    context: &SampleContext,
    offset: RVec3,
    num_walls: i32,
    density: f32,
    radius: f32,
) -> Result<(), Error> {
    let mut box_shape = BoxShapeSettings::new(Vec3::new(0.9, 1.0, 0.1), DEFAULT_CONVEX_RADIUS, None);
    box_shape.base.density = density; // Make box more heavy so the bouncing ball keeps a higher velocity
    let position = RVec3::zero();
    let mut settings = BodyCreationSettings::new(
        box_shape.create()?,
        position,
        Quat::identity(),
        EMotionType::Dynamic,
        layers::MOVING,
    );

    let bodies = context.body_interface();
    for i in 0..num_walls {
        settings.position = offset + Vec3::new(2.0 * i as f32, 1.0, -1.1 - radius);
        bodies.create_and_add_body(&settings, EActivation::DontActivate)?;

        settings.position = offset + Vec3::new(2.0 * i as f32, 1.0, 1.1 + radius);
        bodies.create_and_add_body(&settings, EActivation::DontActivate)?;
    }

    settings.position = offset + Vec3::new(-1.1 - radius, 1.0, 0.0);
    settings.rotation = Quat::rotation(Vec3::axis_y(), 0.5 * JPH_PI);
    bodies.create_and_add_body(&settings, EActivation::DontActivate)?;
    Ok(())
}

/// Creates a body, gives it a velocity and adds it.
fn launch(
    context: &SampleContext,
    settings: &BodyCreationSettings,
    velocity: Vec3,
    activation: EActivation,
) -> Result<(), Error> {
    let bodies = context.body_interface();
    let id = bodies.create_body(settings)?;
    if let Some(mut lock) = context.system.get_body_lock_interface().write(id) {
        lock.body().as_step().set_linear_velocity(velocity);
    }
    bodies.add_body(id, activation)?;
    Ok(())
}

fn create_dynamic_object(
    context: &SampleContext,
    position: RVec3,
    velocity: Vec3,
    shape: impl Into<Shape>,
    motion_quality: EMotionQuality,
) -> Result<(), Error> {
    let (rotation, motion) = (Quat::identity(), EMotionType::Dynamic);
    let mut settings = BodyCreationSettings::new(shape.into(), position, rotation, motion, layers::MOVING);
    settings.friction = 0.0;
    settings.restitution = 1.0;
    settings.linear_damping = 0.0;
    settings.angular_damping = 0.0;
    settings.motion_quality = motion_quality;

    let activation = if velocity.is_near_zero(1.0e-12) { EActivation::DontActivate } else { EActivation::Activate };
    launch(context, &settings, velocity, activation)
}

fn create_simple_scene(context: &SampleContext) -> Result<(), Error> {
    context.create_floor(200.0)?;

    let radius = 0.1;
    let num_walls = 5;
    let density = 2000.0;
    let speed = 240.0;
    let last_wall = 2.0 * num_walls as f32 - 1.0;
    let cast = EMotionQuality::LinearCast;
    let discrete = EMotionQuality::Discrete;
    let ball = || SphereShape::new(radius, None);
    let cube = || BoxShape::new(Vec3::replicate(radius), DEFAULT_CONVEX_RADIUS, None);
    let step = Vec3::new(0.0, 0.0, 5.0);
    let object =
        |position, velocity, shape, quality| create_dynamic_object(context, position, velocity, shape, quality);

    let mut offset = RVec3::new(0.0, 0.0, -30.0);

    {
        let mut triangles = Vec::new();
        for i in 0..num_walls {
            let x = 2.0 * i as f32;
            let triangle = |a, b, c| Triangle::new(a, b, c, 0, 0);
            triangles.push(triangle(
                Vec3::new(x - 1.0, 0.0, -1.0 - radius),
                Vec3::new(x + 1.0, 0.0, -1.0 - radius),
                Vec3::new(x, 2.0, -1.0 - radius),
            ));
            triangles.push(triangle(
                Vec3::new(x - 1.0, 0.0, 1.0 + radius),
                Vec3::new(x, 2.0, 1.0 + radius),
                Vec3::new(x + 1.0, 0.0, 1.0 + radius),
            ));
        }
        triangles.push(Triangle::new(
            Vec3::new(-1.0 - radius, 0.0, -1.0),
            Vec3::new(-1.0 - radius, 2.0, 0.0),
            Vec3::new(-1.0 - radius, 0.0, 1.0),
            0,
            0,
        ));
        let mesh = MeshShapeSettings::new(&triangles, Vec::new()).create()?;
        let mut walls =
            BodyCreationSettings::new(mesh, offset, Quat::identity(), EMotionType::Static, layers::NON_MOVING);
        walls.restitution = 1.0;
        walls.friction = 0.0;
        context.body_interface().create_and_add_body(&walls, EActivation::DontActivate)?;

        object(offset + Vec3::new(last_wall, 1.0, 0.0), Vec3::new(-speed, 0.0, -speed), Shape::from(ball()?), cast)?;
    }

    offset += step;

    {
        create_domino_blocks(context, offset, num_walls, density, radius)?;

        object(offset + Vec3::new(last_wall, 1.0, 0.0), Vec3::new(-speed, 0.0, -speed), ball()?.into(), cast)?;
    }

    offset += step;

    {
        create_domino_blocks(context, offset, num_walls, density, radius)?;

        let small = Shape::from(BoxShape::new(Vec3::replicate(0.5 * radius), 0.01, None)?);
        let scaled = ScaledShape::new(small, Vec3::replicate(2.0))?;
        object(offset + Vec3::new(last_wall, 1.0, 0.0), Vec3::new(-speed, 0.0, -speed), scaled.into(), cast)?;
    }

    offset += step;

    object(offset + Vec3::new(-1.0, 0.0, 0.0), Vec3::new(0.0, speed, 0.0), cube()?.into(), cast)?;
    object(offset + Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, -speed, 0.0), cube()?.into(), cast)?;

    offset += step;

    {
        let box_shape = Shape::from(BoxShape::new(Vec3::new(1.0, 1.0, 0.1), DEFAULT_CONVEX_RADIUS, None)?);
        let mut enclosing_shape = StaticCompoundShapeSettings::default();
        let quarter = Quat::rotation(Vec3::axis_y(), 0.5 * JPH_PI);
        for (position, rotation) in [
            (Vec3::new(0.0, 0.0, 1.0), Quat::identity()),
            (Vec3::new(0.0, 0.0, -1.0), Quat::identity()),
            (Vec3::new(1.0, 0.0, 0.0), quarter),
            (Vec3::new(-1.0, 0.0, 0.0), quarter),
        ] {
            enclosing_shape.base.add_shape(position, rotation, box_shape.clone(), 0);
        }
        let enclosing = BodyCreationSettings::new(
            enclosing_shape.create()?,
            offset + Vec3::new(0.0, 1.0, 0.0),
            Quat::identity(),
            EMotionType::Kinematic,
            layers::MOVING,
        );
        context.body_interface().create_and_add_body(&enclosing, EActivation::Activate)?;

        let velocity = Vec3::new(-speed, 0.0, -0.5 * speed);
        object(offset + Vec3::new(0.0, 0.5, 0.0), velocity, ball()?.into(), cast)?;
    }

    offset += step;

    // Two cubes against each other: the position of each, its velocity and quality
    let pairs = [
        [(1.0, 0.0, -speed, cast), (-1.0, 0.0, speed, cast)],
        [(1.0, 0.0, -speed, cast), (-1.0, radius, speed, cast)],
        [(1.0, 0.0, -speed, cast), (-1.0, 0.0, 60.0, discrete)],
        [(1.0, 0.0, -speed, cast), (0.0, 0.0, 0.0, cast)],
        [(1.0, 0.0, -speed, cast), (0.0, 0.0, 0.0, discrete)],
    ];
    for pair in pairs {
        for (x, z, velocity, quality) in pair {
            object(offset + Vec3::new(x, 0.5, z), Vec3::new(velocity, 0.0, 0.0), cube()?.into(), quality)?;
        }

        offset += step;
    }

    // Thin boxes that fall fast
    for (angle, restitution) in [(0.5, 0.0), (0.25, 0.0), (0.5, 1.0), (0.25, 1.0)] {
        let box_settings = BoxShapeSettings::new(Vec3::new(0.05, 0.8, 0.03), 0.015, None);
        let mut settings = BodyCreationSettings::new(
            box_settings.create()?,
            offset + Vec3::new(0.0, 1.0, 0.0),
            Quat::rotation(Vec3::axis_x(), angle * JPH_PI),
            EMotionType::Dynamic,
            layers::MOVING,
        );
        settings.motion_quality = EMotionQuality::LinearCast;
        settings.restitution = restitution;
        settings.friction = 1.0;

        launch(context, &settings, Vec3::new(0.0, -100.0, 0.0), EActivation::Activate)?;

        offset += step;
    }
    Ok(())
}

#[rustfmt::skip]
const VERTICES: [[f32; 3]; 23] = [
    [-0.044661, 0.001230, 0.003877],
    [-0.024743, -0.042562, 0.003877],
    [-0.012336, -0.021073, 0.048484],
    [0.016066, 0.028121, -0.049904],
    [-0.023734, 0.043275, -0.024153],
    [0.020812, 0.036341, -0.019530],
    [0.012495, 0.021936, 0.045288],
    [0.026750, 0.001230, 0.049273],
    [0.045495, 0.001230, -0.022077],
    [0.022193, -0.036274, -0.021126],
    [0.022781, -0.037291, 0.029558],
    [0.014691, -0.023280, 0.052897],
    [-0.012187, -0.020815, -0.040214],
    [0.000541, 0.001230, -0.056224],
    [-0.039882, 0.001230, -0.019461],
    [0.000541, 0.001230, 0.056022],
    [-0.020614, -0.035411, -0.020551],
    [-0.019485, 0.035916, 0.027001],
    [-0.023968, 0.043680, 0.003877],
    [-0.020051, 0.001230, 0.039543],
    [0.026213, 0.001230, -0.040589],
    [-0.010797, 0.020868, 0.043152],
    [-0.012378, 0.023607, -0.040876],
];

fn create_fast_small_convex_objects(context: &SampleContext) -> Result<(), Error> {
    let vertices = VERTICES.map(|[x, y, z]| Vec3::new(x, y, z)).to_vec();
    let shape = ConvexHullShapeSettings::new(vertices, DEFAULT_CONVEX_RADIUS, None).create()?;
    let (position, rotation) = (RVec3::zero(), Quat::identity());
    let mut settings = BodyCreationSettings::new(shape, position, rotation, EMotionType::Dynamic, layers::MOVING);
    settings.motion_quality = EMotionQuality::LinearCast;

    let mut random = Random::default();
    for x in -25..25 {
        for y in -25..25 {
            let origin = RVec3::new(x as Real, 100.0, y as Real);
            let direction = Vec3::new(0.0, -100.0, 0.0);
            let ray = RRayCast { origin, direction };
            let query = context.system.get_narrow_phase_query();
            let broad_phase_filter = SpecifiedBroadPhaseLayerFilter(layers::broad_phase_layers::NON_MOVING);
            let object_filter = SpecifiedObjectLayerFilter(layers::NON_MOVING);
            if let Some(hit) = query.cast_ray(&ray, 1.0 + f32::EPSILON, &broad_phase_filter, &object_filter, &()) {
                settings.position = ray.get_point_on_ray(hit.fraction) + RVec3::new(0.0, 10.0, 0.0);
                settings.rotation = Quat::random(|| random.bits());
                settings.restitution = random.range(0.0, 0.1);

                let velocity_x = random.range(-10.0, 10.0);
                let velocity = Vec3::new(velocity_x, -100.0, random.range(-10.0, 10.0));
                launch(context, &settings, velocity, EActivation::Activate)?;
            }
        }
    }
    Ok(())
}

impl Sample for HighSpeedTest {
    fn get_world_scale(&self) -> f32 {
        if self.scene == 0 { 1.0 } else { 0.2 }
    }

    fn settings(&mut self) -> Vec<Setting<'_>> {
        let scene = Value::Choice { value: &mut self.scene, names: &SCENES };
        vec![Setting { name: "Select Scene".into(), value: scene, restart: true }]
    }

    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        match self.scene {
            0 => return create_simple_scene(context),
            1 => drop(context.create_large_triangle_floor()?),
            _ => load_scene("Terrain1", context)?,
        }
        create_fast_small_convex_objects(context)
    }
}
