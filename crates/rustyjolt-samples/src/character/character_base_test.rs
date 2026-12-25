// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The test scene of the character samples. C++: `CharacterBaseTest`.

use crate::assets::read_asset;
use crate::{CameraState, Error, InputParams, Key, PreUpdateParams, SampleContext, Setting, Value, layers};
use rustyjolt_debug::{CastShadow, DrawMode};
use rustyjolt_geometry::{AABox, IndexedTriangle, Plane, Triangle};
use rustyjolt_math::{
    Color, Float3, JPH_PI, Mat44, Quat, RMat44, RVec3, Vec3, cos, degrees_to_radians, sin, std_max, std_min, tan,
};
use rustyjolt_physics::*;
use rustyjolt_stream::{BinaryState, Factory, HasRTTI, StreamIn, read_object_complete};
use std::io::Result;
use std::sync::Arc;

pub(super) const HEIGHT_STANDING: f32 = 1.35;
pub(super) const RADIUS_STANDING: f32 = 0.3;
const HEIGHT_CROUCHING: f32 = 0.8;
const RADIUS_CROUCHING: f32 = 0.3;
const INNER_SHAPE_FRACTION: f32 = 0.9;

const SCENES: [&str; 7] = [
    "PerlinMesh",
    "PerlinHeightField",
    "ObstacleCourse",
    "InitiallyIntersecting",
    "InitiallyIntersecting2",
    "Terrain1",
    "Terrain2",
];

const RAMP_BLOCKS_TIME: f32 = 5.0;

fn r(x: f32, y: f32, z: f32) -> RVec3 {
    RVec3::from(Vec3::new(x, y, z))
}

/// The capsule of a character that stands on its origin.
pub(super) fn standing_capsule(height: f32, radius: f32, fraction: f32) -> std::result::Result<Shape, Error> {
    let capsule = CapsuleShape::new(0.5 * fraction * height, fraction * radius, None)?;
    let offset = Vec3::new(0.0, 0.5 * height + radius, 0.0);
    Ok(RotatedTranslatedShape::new(offset, Quat::identity(), capsule.into())?.into())
}

/// Accepts contacts that touch the lower sphere of the capsule.
pub(super) fn supporting_volume() -> Plane {
    Plane::new(Vec3::axis_y(), -RADIUS_STANDING)
}

/// The shapes for the stances.
pub(super) struct Stances {
    pub standing: Shape,
    pub crouching: Shape,
    pub inner_standing: Shape,
    pub inner_crouching: Shape,
}

impl Stances {
    fn new(shape_type: usize) -> std::result::Result<Self, Error> {
        let shape = |height: f32, radius: f32, fraction: f32| -> std::result::Result<Shape, Error> {
            let center = 0.5 * height + radius;
            let shape: Shape = match shape_type {
                0 => return standing_capsule(height, radius, fraction),
                1 => CylinderShape::new(fraction * center, fraction * radius, DEFAULT_CONVEX_RADIUS, None)?.into(),
                2 => BoxShape::new(fraction * Vec3::new(radius, center, radius), DEFAULT_CONVEX_RADIUS, None)?.into(),
                _ => {
                    let mut compound = StaticCompoundShapeSettings::default();
                    let capsule = CapsuleShape::new(0.5 * fraction * height, fraction * radius, None)?;
                    let half_extent = fraction * Vec3::new(radius, center, radius);
                    let cube = BoxShape::new(half_extent, DEFAULT_CONVEX_RADIUS, None)?;
                    let (left, right) = (Vec3::new(-0.3, center, 0.0), Vec3::new(0.3, center, 0.0));
                    compound.base.add_shape(left, Quat::identity(), Shape::from(capsule), 0);
                    compound.base.add_shape(right, Quat::identity(), Shape::from(cube), 0);
                    return Ok(compound.create()?);
                }
            };
            let offset = Vec3::new(0.0, center, 0.0);
            Ok(RotatedTranslatedShape::new(offset, Quat::identity(), shape)?.into())
        };
        Ok(Self {
            standing: shape(HEIGHT_STANDING, RADIUS_STANDING, 1.0)?,
            crouching: shape(HEIGHT_CROUCHING, RADIUS_CROUCHING, 1.0)?,
            inner_standing: shape(HEIGHT_STANDING, RADIUS_STANDING, INNER_SHAPE_FRACTION)?,
            inner_crouching: shape(HEIGHT_CROUCHING, RADIUS_CROUCHING, INNER_SHAPE_FRACTION)?,
        })
    }
}

/// What [`CharacterBaseTest::initialize`] makes.
#[derive(Default)]
pub(super) struct CharacterBaseTest {
    stances: Option<Stances>,

    /// Boxes on the ramp.
    pub ramp_blocks: Vec<BodyID>,
    ramp_blocks_time_left: f32,
    pub conveyor_belt_body: BodyID,
    pub sensor_body: BodyID,

    /// The virtual characters, so that they can collide.
    pub character_vs_character: Arc<CharacterVsCharacterCollisionSimple>,

    // Settings
    scene: Scene,
    pub(super) shape_type: usize,
    pub control_movement_during_jump: ControlDuringJump,
    pub character_speed: Speed,
    pub jump_speed: JumpSpeed,

    time: f32,
    /// Recorded before the physics update to align with the drawn world.
    camera_pivot: RVec3,

    // Moving bodies
    rotating_body: BodyID,
    rotating_wall_body: BodyID,
    rotating_and_translating_body: BodyID,
    smooth_vertically_moving_body: BodyID,
    reversing_vertically_moving_body: BodyID,
    reversing_vertically_moving_velocity: Velocity,
    horizontally_moving_body: BodyID,
    moving_corners: Vec<(BodyID, RVec3)>,

    // Moving characters
    animated_character: Option<Character>,
    pub animated_character_virtual: Option<CharacterVirtual>,
    pub animated_character_virtual_with_inner_body: Option<CharacterVirtual>,

    // Player input
    pub control_input: Vec3,
    pub jump: bool,
    was_jump: bool,
    pub switch_stance: bool,
    was_switch_stance: bool,
}

macro_rules! value_with_default {
    ($($name:ident($t:ty) = $value:expr;)*) => {$(
        pub(super) struct $name(pub $t);
        impl Default for $name {
            fn default() -> Self {
                Self($value)
            }
        }
    )*};
}
value_with_default! {
    Scene(usize) = 2;
    ControlDuringJump(bool) = true;
    Speed(f32) = 6.0;
    JumpSpeed(f32) = 4.0;
    Velocity(f32) = 1.0;
}

const ROTATING: [f32; 3] = [-5.0, 0.15, 15.0];
const ROTATING_WALL: [f32; 3] = [5.0, 1.0, 25.0];
const ROTATING_AND_TRANSLATING: [f32; 3] = [-10.0, 0.15, 27.5];
const SMOOTH_VERTICALLY_MOVING: [f32; 3] = [0.0, 2.0, 15.0];
const REVERSING_VERTICALLY_MOVING: [f32; 3] = [0.0, 0.15, 25.0];
const HORIZONTALLY_MOVING: [f32; 3] = [5.0, 1.0, 15.0];
const RAMP: [f32; 3] = [15.0, 2.2, 15.0];
const RAMP_BLOCKS_DELTA: [f32; 3] = [2.0, 0.0, 0.0];
const CHARACTER_VELOCITY: [f32; 3] = [0.0, 0.0, 2.0];

fn v([x, y, z]: [f32; 3]) -> Vec3 {
    Vec3::new(x, y, z)
}

fn p([x, y, z]: [f32; 3]) -> RVec3 {
    r(x, y, z)
}

fn horizontally_moving_orientation() -> Quat {
    Quat::rotation(Vec3::axis_z(), 0.5 * JPH_PI)
}

fn ramp_orientation() -> Quat {
    Quat::rotation(Vec3::axis_x(), -0.25 * JPH_PI)
}

fn ramp_blocks_start() -> RVec3 {
    p(RAMP) + Vec3::new(-3.0, 3.0, 1.5)
}

fn corners_orientation() -> Quat {
    Quat::rotation(Vec3::axis_y(), -0.5 * JPH_PI)
}

impl CharacterBaseTest {
    pub fn stances(&self) -> &Stances {
        self.stances.as_ref().expect("initialize made the shapes")
    }

    /// `CharacterBaseTest::Initialize`.
    pub fn initialize(&mut self, context: &mut SampleContext) -> std::result::Result<(), Error> {
        self.stances = Some(Stances::new(self.shape_type)?);
        match SCENES[self.scene.0] {
            "PerlinMesh" => _ = context.create_mesh_terrain()?,
            "PerlinHeightField" => _ = context.create_height_field_terrain()?,
            "InitiallyIntersecting" => {
                context.create_floor(200.0)?;

                // A grid of boxes that are initially intersecting with the character
                let shape = BoxShape::new(Vec3::new(0.1, 0.1, 0.1), DEFAULT_CONVEX_RADIUS, None)?;
                let mut settings = fixed(shape, r(0.0, 0.5, 0.0), Quat::identity());
                for x in 0..4 {
                    for y in 0..=10 {
                        for z in 0..=10 {
                            settings.position = r(-0.5 + 0.1 * x as f32, 0.1 + 0.1 * y as f32, -0.5 + 0.1 * z as f32);
                            add(context, &settings, EActivation::DontActivate)?;
                        }
                    }
                }
            }
            "InitiallyIntersecting2" => {
                context.create_floor(200.0)?;

                // Two very steep sloped floors that are initially intersecting with the character
                let shape = BoxShape::new(Vec3::new(1.0, 0.1, 1.0), DEFAULT_CONVEX_RADIUS, None)?;
                let rotation = |degrees| Quat::rotation(Vec3::axis_z(), degrees_to_radians(degrees));
                let mut settings = fixed(shape, r(0.0, 0.0, 0.0), rotation(75.0));
                add(context, &settings, EActivation::DontActivate)?;
                settings.rotation = rotation(-75.0);
                add(context, &settings, EActivation::DontActivate)?;
            }
            "ObstacleCourse" => self.obstacle_course(context)?,
            name => load_scene(context, name)?,
        }
        Ok(())
    }

    fn obstacle_course(&mut self, context: &mut SampleContext) -> std::result::Result<(), Error> {
        let (identity, inactive, active) = (Quat::identity(), EActivation::DontActivate, EActivation::Activate);
        let new_box = |x, y, z| BoxShape::new(Vec3::new(x, y, z), DEFAULT_CONVEX_RADIUS, None).map(Shape::from);
        let offset_box = |offset, half_extent: Vec3| -> std::result::Result<Shape, Error> {
            let shape = BoxShape::new(half_extent, DEFAULT_CONVEX_RADIUS, None)?;
            Ok(RotatedTranslatedShape::new(offset, Quat::identity(), shape.into())?.into())
        };
        let rotation_x = |degrees| Quat::rotation(Vec3::axis_x(), degrees_to_radians(degrees));

        context.create_floor(1000.0)?;

        // Ramps with different inclinations
        let ramp = offset_box(Vec3::new(0.0, 0.0, -2.5), Vec3::new(1.0, 0.05, 2.5))?;
        for angle in 0..18 {
            let position = r(-15.0 + angle as f32 * 2.0, 0.0, -10.0);
            add(context, &fixed(ramp.clone(), position, rotation_x(10.0 * angle as f32)), inactive)?;
        }

        // Ramps with different inclinations intersecting with a steep slope
        let ramp2 = offset_box(Vec3::new(0.0, 2.0, 0.0), Vec3::new(0.05, 2.0, 1.0))?;
        for angle in 0..9 {
            let x = -15.0 + angle as f32 * 2.0;
            let position = r(x, 0.0, -20.0 - angle as f32 * 0.1);
            add(context, &fixed(ramp.clone(), position, rotation_x(10.0 * angle as f32)), inactive)?;
            let rotation = Quat::rotation(Vec3::axis_z(), degrees_to_radians(20.0));
            add(context, &fixed(ramp2.clone(), r(x, 0.0, -21.0), rotation), inactive)?;
        }

        // Wall of vertical pillars. Convex radius 0 because otherwise it is a bumpy wall
        let wall: Shape = BoxShape::new(Vec3::new(0.1, 2.5, 0.1), 0.0, None)?.into();
        for z in 0..30 {
            add(context, &fixed(wall.clone(), r(0.0, 2.5, 2.0 + 0.2 * z as f32), identity), inactive)?;
        }

        // Kinematic blocks to test interacting with moving objects
        let kinematic = new_box(1.0, 0.15, 3.0)?;
        let wall = new_box(3.0, 1.0, 0.15)?;
        let mover = |shape: &Shape, position, rotation| {
            let shape = shape.clone();
            let settings =
                BodyCreationSettings::new(shape, p(position), rotation, EMotionType::Kinematic, layers::MOVING);
            add(context, &settings, active)
        };
        self.rotating_body = mover(&kinematic, ROTATING, identity)?;
        self.rotating_wall_body = mover(&wall, ROTATING_WALL, identity)?;
        self.rotating_and_translating_body = mover(&kinematic, ROTATING_AND_TRANSLATING, identity)?;
        self.smooth_vertically_moving_body = mover(&kinematic, SMOOTH_VERTICALLY_MOVING, identity)?;
        self.reversing_vertically_moving_body = mover(&kinematic, REVERSING_VERTICALLY_MOVING, identity)?;
        self.horizontally_moving_body = mover(&kinematic, HORIZONTALLY_MOVING, horizontally_moving_orientation())?;

        // Conveyor belt (only works with virtual character)
        self.conveyor_belt_body =
            add(context, &fixed(new_box(1.0, 0.15, 3.0)?, r(-10.0, 0.15, 15.0), identity), active)?;

        // A rolling sphere towards the player
        let mut settings = dynamic(SphereShape::new(0.2, None)?, r(0.0, 0.2, -1.0), identity);
        settings.linear_velocity = Vec3::new(0.0, 0.0, 2.0);
        add(context, &settings, active)?;

        // Dynamic blocks to test player pushing blocks
        let block = new_box(0.5, 0.5, 0.5)?;
        for y in 0..3 {
            add(context, &dynamic(block.clone(), r(5.0, 0.5 + y as f32, 0.0), identity), inactive)?;
        }

        // Dynamic block on a static step (to test pushing block on stairs)
        add(context, &fixed(new_box(0.5, 0.15, 0.5)?, r(10.0, 0.15, 0.0), identity), inactive)?;
        add(context, &dynamic(new_box(0.5, 0.5, 0.5)?, r(10.0, 0.8, 0.0), identity), inactive)?;

        // Dynamic spheres to test player pushing stuff you can step on
        let mut h = 0.0;
        for y in 0..3 {
            let radius = 0.4 - 0.1 * y as f32;
            h += radius;
            let settings = dynamic(SphereShape::new(radius, None)?, r(15.0, h, 0.0), identity);
            h += radius;
            add(context, &settings, inactive)?;
        }

        // A seesaw to test character gravity
        let b1 = add(context, &fixed(new_box(1.0, 0.2, 0.05)?, r(20.0, 0.2, 0.0), identity), inactive)?;
        let b2 = add(context, &dynamic(new_box(1.0, 0.05, 5.0)?, r(20.0, 0.45, 0.0), identity), active)?;
        let hinge = HingeConstraintSettings {
            point1: r(20.0, 0.4, 0.0),
            point2: r(20.0, 0.4, 0.0),
            hinge_axis1: Vec3::axis_x(),
            hinge_axis2: Vec3::axis_x(),
            ..Default::default()
        };
        let hinge = context.body_interface().create_constraint(&hinge, b1, b2).ok_or("no hinge")?;
        context.system.add_constraint(hinge);

        // A board above the character to crouch and jump up against
        let h = 0.5 * HEIGHT_CROUCHING + RADIUS_CROUCHING + 0.1;
        for x in 0..2 {
            let z = if x == 0 { -0.95 } else { 0.95 };
            add(context, &fixed(new_box(1.0, h, 0.05)?, r(25.0, h, z), identity), inactive)?;
        }
        add(context, &dynamic(new_box(1.0, 0.05, 1.0)?, r(25.0, 2.0 * h + 0.05, 0.0), identity), active)?;

        // A floating static block
        add(context, &fixed(new_box(0.5, 0.5, 0.5)?, r(30.0, 1.5, 0.0), identity), inactive)?;

        // Ramp with blocks on it
        add(context, &fixed(new_box(4.0, 0.1, 3.0)?, p(RAMP), ramp_orientation()), inactive)?;
        let mut settings = dynamic(new_box(0.5, 0.5, 0.5)?, ramp_blocks_start(), ramp_orientation());
        for _ in 0..4 {
            self.ramp_blocks.push(add(context, &settings, active)?);
            settings.position += v(RAMP_BLOCKS_DELTA);
        }

        // Three funnels with walls that are too steep to climb
        let funnel = new_box(0.1, 1.0, 1.0)?;
        let funnels = [(2, 5.0, JPH_PI), (3, 7.5, 2.0 / 3.0 * JPH_PI), (4, 10.0, 0.5 * JPH_PI)];
        for (sides, x, angle) in funnels {
            for i in 0..sides {
                let rotation = Quat::rotation(Vec3::axis_y(), angle * i as f32);
                let position = r(x, 0.1, 5.0) + rotation * Vec3::new(0.2, 0.0, 0.0);
                let tilt = rotation * Quat::rotation(Vec3::axis_z(), -degrees_to_radians(40.0));
                add(context, &fixed(funnel.clone(), position, tilt), inactive)?;
            }
        }

        // A mesh with a steep slope and an acute angle with triangles that face downwards
        let vec3 = Vec3::new;
        let triangles = [
            triangle(vec3(-0.5, 0.0, 0.0), vec3(0.5, 0.0, 0.0), vec3(-0.5, 1.1, -1.0)),
            triangle(vec3(0.5, 0.0, 0.0), vec3(0.5, 1.1, -1.0), vec3(-0.5, 1.1, -1.0)),
            triangle(vec3(-0.5, 0.0, 0.0), vec3(-0.5, 0.0, -1.0), vec3(0.5, 0.0, 0.0)),
            triangle(vec3(0.5, 0.0, 0.0), vec3(-0.5, 0.0, -1.0), vec3(0.5, 0.0, -1.0)),
        ];
        let rotation = Quat::rotation(Vec3::axis_y(), JPH_PI);
        add_mesh(context, MeshShapeSettings::new(&triangles, Vec::new()), r(12.5, 0.5, 4.0), rotation)?;

        // Small bumps, large bumps and stairs
        let (small_height, small_width) = (0.05, 0.01);
        let half_extent = Vec3::new(2.0, 0.5 * small_height, 0.5 * small_width);
        let step: Shape = BoxShape::new(half_extent, 0.0, None)?.into();
        for i in 0..10 {
            let position = r(-5.0, 0.0, 2.5) + Vec3::new(0.0, 0.5 * small_height, 0.5 * i as f32);
            add(context, &fixed(step.clone(), position, identity), inactive)?;
        }
        let (large_height, large_width) = (0.3, 0.1);
        let step = new_box(2.0, 0.5 * large_height, 0.5 * large_width)?;
        for i in 0..5 {
            let position = r(-10.0, 0.0, 2.5) + Vec3::new(0.0, 0.5 * large_height, 2.0 * i as f32);
            add(context, &fixed(step.clone(), position, identity), inactive)?;
        }
        let height = 0.3;
        let stairs = r(-15.0, 0.0, 2.5);
        let step = new_box(2.0, 0.5 * height, 0.5 * height)?;
        for i in 0..10 {
            let position = stairs + Vec3::new(0.0, height * (0.5 + i as f32), height * i as f32);
            add(context, &fixed(step.clone(), position, identity), inactive)?;
        }

        // A wall beside the stairs
        let position = stairs + Vec3::new(-2.5, 2.0, 5.0 * height);
        add(context, &fixed(new_box(0.5, 2.0, 5.0 * height)?, position, identity), inactive)?;

        // Stairs from triangles
        let mut triangles = Vec::new();
        let rear_z = 10.0 * height;
        for i in 0..10 {
            let base = Vec3::new(0.0, height * i as f32, height * i as f32);

            // Left side
            let b1 = base + Vec3::new(2.0, 0.0, 0.0);
            let s1 = b1 + Vec3::new(0.0, height, 0.0);
            let p1 = s1 + Vec3::new(0.0, 0.0, height);

            // Right side
            let width = Vec3::new(-4.0, 0.0, 0.0);
            let (b2, s2, p2) = (b1 + width, s1 + width, p1 + width);

            triangles.push(triangle(s1, b1, s2));
            triangles.push(triangle(b1, b2, s2));
            triangles.push(triangle(s1, p2, p1));
            triangles.push(triangle(s1, s2, p2));

            // Side of stairs
            let rb2 = Vec3::new(b2.get_x(), b2.get_y(), rear_z);
            let rs2 = Vec3::new(s2.get_x(), s2.get_y(), rear_z);
            triangles.push(triangle(s2, b2, rs2));
            triangles.push(triangle(rs2, b2, rb2));
        }
        add_mesh(context, MeshShapeSettings::new(&triangles, Vec::new()), r(-20.0, 0.0, 2.5), identity)?;

        // A wall to the side and behind the stairs
        let position = stairs + Vec3::new(-7.5, 2.0, 10.0 * height + 0.25);
        add(context, &fixed(new_box(0.5, 2.0, 0.25)?, position, identity), inactive)?;

        // Stairs with too little space between the steps
        let delta = 0.05;
        let step = new_box(2.0, 0.5 * height, 0.5 * height)?;
        for i in 0..10 {
            let position = r(-15.0, 0.0, 10.0) + Vec3::new(0.0, height * (0.5 + i as f32), delta * i as f32);
            add(context, &fixed(step.clone(), position, identity), inactive)?;
        }

        // The same from triangles
        let mut triangles = Vec::new();
        for i in 0..10 {
            let base = Vec3::new(0.0, height * i as f32, delta * i as f32);

            // Left side
            let b1 = base - Vec3::new(2.0, 0.0, 0.0);
            let s1 = b1 + Vec3::new(0.0, height, 0.0);
            let p1 = s1 + Vec3::new(0.0, 0.0, delta);

            // Right side
            let width = Vec3::new(4.0, 0.0, 0.0);
            let (b2, s2, p2) = (b1 + width, s1 + width, p1 + width);

            triangles.push(triangle(s1, s2, b1));
            triangles.push(triangle(b1, s2, b2));
            triangles.push(triangle(s1, p1, p2));
            triangles.push(triangle(s1, p2, s2));
        }
        add_mesh(context, MeshShapeSettings::new(&triangles, Vec::new()), r(-20.0, 0.0, 10.0), identity)?;

        // Walls at varying angles
        let (wall_height, wall_width, step_start, step_end, segments) = (3.0, 2.0, 0.5, 4.0, 25);
        let mut triangles = Vec::new();
        let mut p1 = Vec3::new(0.5 * wall_width, 0.0, 0.0);
        let h = Vec3::new(0.0, wall_height, 0.0);
        for i in 0..segments {
            let delta = step_start + i as f32 * (step_end - step_start) / (segments - 1) as f32;
            let x = if i & 1 != 0 { 0.5 * wall_width } else { -0.5 * wall_width };
            let p2 = Vec3::new(x, 0.0, p1.get_z() + delta);
            triangles.push(triangle(p1, p1 + h, p2 + h));
            triangles.push(triangle(p1, p2 + h, p2));
            p1 = p2;
        }
        add_mesh(context, MeshShapeSettings::new(&triangles, Vec::new()), r(-25.0, 0.0, -27.0), identity)?;

        // A half cylinder with caps to test the contact point limit
        add_mesh(context, half_cylinder(), r(5.0, 0.0, 8.0), identity)?;

        // A box made of polygons (the character should not get stuck behind the back facing side)
        let vertices = [
            [-1.0, 1.0, -1.0],
            [1.0, 1.0, -1.0],
            [1.0, 1.0, 1.0],
            [-1.0, 1.0, 1.0],
            [-1.0, -1.0, -1.0],
            [1.0, -1.0, -1.0],
            [1.0, -1.0, 1.0],
            [-1.0, -1.0, 1.0],
        ];
        let triangles = [
            [0, 3, 2],
            [0, 2, 1],
            [4, 5, 6],
            [4, 6, 7],
            [0, 4, 3],
            [3, 4, 7],
            [2, 6, 5],
            [2, 5, 1],
            [3, 7, 6],
            [3, 6, 2],
            [0, 1, 5],
            [0, 5, 4],
        ];
        let mesh = MeshShapeSettings::from_indexed(
            vertices.map(|[x, y, z]| Float3::new(x, y, z)).to_vec(),
            triangles.map(|[a, b, c]| IndexedTriangle::new(a, b, c, 0, 0)).to_vec(),
            Vec::new(),
        );
        add_mesh(context, mesh, r(30.0, 1.5, 5.0), identity)?;

        // A sensor
        let mut sensor = BodyCreationSettings::new(
            new_box(1.0, 1.0, 1.0)?,
            r(30.0, 0.9, -5.0),
            identity,
            EMotionType::Kinematic,
            layers::SENSOR,
        );
        sensor.is_sensor = true;
        self.sensor_body = add(context, &sensor, active)?;

        self.create_characters(context)?;
        self.create_corners(context)
    }

    fn create_characters(&mut self, context: &SampleContext) -> std::result::Result<(), Error> {
        let identity = Quat::identity();
        let base = CharacterBaseSettings {
            shape: Some(self.stances().standing.clone()),
            supporting_volume: supporting_volume(),
            ..Default::default()
        };

        let settings = CharacterSettings { base: base.clone(), layer: layers::MOVING, ..Default::default() };
        let character = Character::new(&settings, r(-3.5, 0.0, 3.0), identity, 0, &context.system)?;
        character.add_to_physics_system(&context.system, EActivation::Activate)?;
        self.animated_character = Some(character);

        let new_virtual = |x, inner_body_shape| -> std::result::Result<CharacterVirtual, Error> {
            let settings = CharacterVirtualSettings { base: base.clone(), inner_body_shape, ..Default::default() };
            let mut character = CharacterVirtual::new(&settings, r(x, 0.0, 3.0), identity, 0, &context.system)?;
            character.set_character_vs_character_collision(Some(self.character_vs_character.clone()));
            self.character_vs_character.add(character.get_handle().clone());
            Ok(character)
        };
        let character = new_virtual(-5.0, None)?;
        let with_inner_body = new_virtual(-6.5, Some(self.stances().inner_standing.clone()))?;
        self.animated_character_virtual = Some(character);
        self.animated_character_virtual_with_inner_body = Some(with_inner_body);
        Ok(())
    }

    /// Corners and slopes that used to make `CharacterVirtual` jitter. Each is a single shape so that it can be moved
    /// as a whole, with a static and a moving version. In local space the character approaches them from +X.
    fn create_corners(&mut self, context: &SampleContext) -> std::result::Result<(), Error> {
        let mut index = 0;
        let mut create_bodies = |mut compound: StaticCompoundShapeSettings,
                                 walls: &[Triangle],
                                 height: f32|
         -> std::result::Result<(), Error> {
            if !walls.is_empty() {
                let mesh = MeshShapeSettings::new(walls, Vec::new()).create()?;
                compound.base.add_shape(Vec3::zero(), Quat::identity(), mesh, 0);
            }
            let shape = compound.create()?;

            let offset = index as f32 * Vec3::new(7.0, 0.0, 0.0) + Vec3::new(0.0, height, 0.0);
            index += 1;
            let position = r(-20.0, 0.0, -35.0) + offset;
            add(context, &fixed(shape.clone(), position, corners_orientation()), EActivation::DontActivate)?;

            // The moving version at the position that it has at time 0
            let position = r(-20.0, 0.0, -45.0) + offset;
            let start = position + Vec3::new(0.0, 0.0, 2.0);
            let (rotation, motion) = (corners_orientation(), EMotionType::Kinematic);
            let mut moving = BodyCreationSettings::new(shape, start, rotation, motion, layers::MOVING);
            // Mesh shapes have no mass properties
            moving.override_mass_properties = EOverrideMassProperties::MassAndInertiaProvided;
            moving.mass_properties_override.set_mass_and_inertia_of_solid_box(Vec3::replicate(5.0), 1000.0);
            self.moving_corners.push((add(context, &moving, EActivation::Activate)?, position));
            Ok(())
        };

        // Walk up a 10 degree slope into a 135 degree corner, and into a wall at an angle so that the character slides
        for corner_angle in [degrees_to_radians(135.0), JPH_PI] {
            let slope = degrees_to_radians(10.0);
            let rotation = Quat::rotation(Vec3::axis_z(), -slope);
            let mut compound = StaticCompoundShapeSettings::default();
            add_slab(&mut compound, rotation * Vec3::new(1.5, 0.0, 0.0), rotation, 2.5, 3.0)?;
            let mut walls = Vec::new();
            add_corner_walls(&mut walls, Vec3::zero(), corner_angle);
            create_bodies(compound, &walls, 4.0 * sin(slope) + 0.5)?;
        }

        // Steep pocket: a 30 degree ramp that turns into a 70 degree slope inside a 120 degree corner
        let (ramp, steep) = (degrees_to_radians(30.0), degrees_to_radians(70.0));
        let ramp_rotation = Quat::rotation(Vec3::axis_z(), -ramp);
        let steep_rotation = Quat::rotation(Vec3::axis_z(), -steep);
        let mut compound = StaticCompoundShapeSettings::default();
        add_slab(&mut compound, ramp_rotation * Vec3::new(1.0, 0.0, 0.0), ramp_rotation, 2.0, 2.5)?;
        let steep_start = Vec3::new(-0.3, tan(ramp) * 0.3, 0.0);
        let top = steep_start + steep_rotation * Vec3::new(-1.2, 0.0, 0.0);
        add_slab(&mut compound, top, steep_rotation, 1.5, 1.5)?;
        let mut walls = Vec::new();
        add_corner_walls(&mut walls, Vec3::new(-1.0, 0.0, 0.0), degrees_to_radians(120.0));
        create_bodies(compound, &walls, 3.0 * sin(ramp) + 0.5)?;

        // Steep V: a valley of a 55 and a 60 degree slope that rises 10 degrees towards -X
        let incline = degrees_to_radians(10.0);
        let tilt = Quat::rotation(Vec3::axis_z(), -incline);
        let mut compound = StaticCompoundShapeSettings::default();
        for side_angle in [55.0, -60.0] {
            let rotation = tilt * Quat::rotation(Vec3::axis_x(), degrees_to_radians(side_angle));
            let z = if side_angle > 0.0 { -1.45 } else { 1.45 };
            add_slab(&mut compound, rotation * Vec3::new(0.0, 0.0, z), rotation, 3.0, 1.5)?;
        }
        create_bodies(compound, &[], 3.0 * sin(incline))?;

        // Jump into a 130 and a 100 degree corner
        for corner_angle in [130.0, 100.0] {
            let mut compound = StaticCompoundShapeSettings::default();
            add_slab(&mut compound, Vec3::new(1.5, 0.0, 0.0), Quat::identity(), 2.5, 3.0)?;
            let mut walls = Vec::new();
            add_corner_walls(&mut walls, Vec3::zero(), degrees_to_radians(corner_angle));
            create_bodies(compound, &walls, 0.5)?;
        }

        create_bodies(StaticCompoundShapeSettings::default(), &gondola(), 0.5)
    }

    /// `CharacterBaseTest::ProcessInput`.
    pub fn process_input(&mut self, params: &InputParams) {
        self.control_input = control_input(params);

        // Rotate controls to align with the camera
        let forward = params.camera.forward;
        let forward = Vec3::new(forward.get_x(), 0.0, forward.get_z()).normalized_or(Vec3::axis_x());
        self.control_input = Quat::from_to(Vec3::axis_x(), forward) * self.control_input;

        // Check actions
        self.jump = params.keyboard.is_key_pressed_and_triggered(Key::RControl, &mut self.was_jump);
        self.switch_stance = params.keyboard.is_key_pressed_and_triggered(Key::RShift, &mut self.was_switch_stance);
    }

    /// `CharacterBaseTest::PrePhysicsUpdate` without `HandleInput`, which the sample calls after this.
    pub fn pre_physics_update(
        &mut self,
        context: &mut SampleContext,
        params: &PreUpdateParams,
        character_position: RVec3,
    ) {
        let delta_time = params.delta_time;
        self.time += delta_time;
        self.camera_pivot = character_position;

        // Animate bodies
        let bodies = context.body_interface();
        let time = self.time;
        let swing = Quat::rotation(Vec3::axis_y(), JPH_PI * sin(time));
        if !self.rotating_body.is_invalid() {
            bodies.move_kinematic(self.rotating_body, p(ROTATING), swing, delta_time);
        }
        if !self.rotating_wall_body.is_invalid() {
            bodies.move_kinematic(self.rotating_wall_body, p(ROTATING_WALL), swing, delta_time);
        }
        if !self.rotating_and_translating_body.is_invalid() {
            let position = p(ROTATING_AND_TRANSLATING) + 5.0 * Vec3::new(sin(JPH_PI * time), 0.0, cos(JPH_PI * time));
            bodies.move_kinematic(self.rotating_and_translating_body, position, swing, delta_time);
        }
        if !self.horizontally_moving_body.is_invalid() {
            let position = p(HORIZONTALLY_MOVING) + Vec3::new(3.0 * sin(time), 0.0, 0.0);
            let rotation = horizontally_moving_orientation();
            bodies.move_kinematic(self.horizontally_moving_body, position, rotation, delta_time);
        }
        if !self.smooth_vertically_moving_body.is_invalid() {
            let position = p(SMOOTH_VERTICALLY_MOVING) + Vec3::new(0.0, 1.75 * sin(time), 0.0);
            bodies.move_kinematic(self.smooth_vertically_moving_body, position, Quat::identity(), delta_time);
        }
        if !self.reversing_vertically_moving_body.is_invalid() {
            let position = bodies.get_position(self.reversing_vertically_moving_body);
            let start = p(REVERSING_VERTICALLY_MOVING).get_y();
            let velocity = &mut self.reversing_vertically_moving_velocity.0;
            if position.get_y() < start {
                *velocity = 1.0;
            } else if position.get_y() > start + 5.0 {
                *velocity = -1.0;
            }
            let target = position + Vec3::new(0.0, *velocity * 3.0 * delta_time, 0.0);
            bodies.move_kinematic(self.reversing_vertically_moving_body, target, Quat::identity(), delta_time);
        }
        for &(body, position) in &self.moving_corners {
            let offset =
                Vec3::new(sin(0.25 * JPH_PI * time), 1.0 - cos(0.1 * JPH_PI * time), cos(0.25 * JPH_PI * time));
            let rotation = Quat::rotation(Vec3::axis_y(), 0.25 * JPH_PI * sin(time)) * corners_orientation();
            bodies.move_kinematic(body, position + 2.0 * offset, rotation, delta_time);
        }

        // Animate character
        if let Some(character) = &self.animated_character {
            character.set_linear_velocity(&context.system, sin(time) * v(CHARACTER_VELOCITY));
        }

        // Animate character virtual
        for character in [&mut self.animated_character_virtual, &mut self.animated_character_virtual_with_inner_body]
            .into_iter()
            .flatten()
        {
            let com = character.get_center_of_mass_transform();
            draw_padded_character(context, character.get_shape(), character.get_character_padding(), com);

            // Update velocity and apply gravity
            let gravity = context.system.get_gravity();
            let mut velocity = Vec3::zero();
            if character.get_ground_state() != EGroundState::OnGround {
                let up = self.animated_character.as_ref().expect("made with the others").get_up();
                velocity = character.get_linear_velocity() * up + gravity * delta_time;
            }
            velocity += sin(time) * v(CHARACTER_VELOCITY);
            character.set_linear_velocity(velocity);

            // Move character
            let system = &context.system;
            let broad_phase_layer = system.get_default_broad_phase_layer_filter(layers::MOVING);
            let object_layer = system.get_default_layer_filter(layers::MOVING);
            let filters = CharacterFilters {
                broad_phase_layer: &broad_phase_layer,
                object_layer: &object_layer,
                ..Default::default()
            };
            character.set_debug_renderer(Some(context.renderer.clone()), params.draw_switches);
            character.extended_update(system, delta_time, gravity, &ExtendedUpdateSettings::default(), &filters);
        }

        // Reset ramp blocks
        self.ramp_blocks_time_left -= delta_time;
        if self.ramp_blocks_time_left < 0.0 {
            for (i, &block) in self.ramp_blocks.iter().enumerate() {
                let position = ramp_blocks_start() + i as f32 * v(RAMP_BLOCKS_DELTA);
                bodies.set_position_and_rotation(block, position, ramp_orientation(), EActivation::Activate);
                bodies.set_linear_and_angular_velocity(block, Vec3::zero(), Vec3::zero());
            }
            self.ramp_blocks_time_left = RAMP_BLOCKS_TIME;
        }
    }

    /// The menu. The sliders of the movement apply at once.
    pub fn settings(&mut self) -> Vec<Setting<'_>> {
        let choice = |value, names| Value::Choice { value, names };
        let slider = |value| Value::Float { value, min: 0.1, max: 10.0, step: 0.1 };
        let setting = |name: &str, value, restart| Setting { name: name.into(), value, restart };
        vec![
            setting("Select Scene", choice(&mut self.scene.0, &SCENES), true),
            setting("Control Movement During Jump", Value::Bool(&mut self.control_movement_during_jump.0), false),
            setting("Character Speed", slider(&mut self.character_speed.0), false),
            setting("Character Jump Speed", slider(&mut self.jump_speed.0), false),
            setting("Shape Type", choice(&mut self.shape_type, &["Capsule", "Cylinder", "Box", "Compound"]), true),
        ]
    }

    pub fn get_initial_camera(camera: &mut CameraState) {
        // The local space offset, look down the x axis and slightly down
        camera.pos = RVec3::zero();
        camera.forward = Vec3::new(10.0, -2.0, 0.0).normalized();
    }

    pub fn get_camera_pivot(&self, heading: f32, pitch: f32) -> RMat44 {
        camera_behind(self.camera_pivot, heading, pitch)
    }

    pub fn save_state(&self, stream: &mut StateRecorder) -> Result<()> {
        self.time.save_binary_state(stream)?;
        self.ramp_blocks_time_left.save_binary_state(stream)?;
        self.reversing_vertically_moving_velocity.0.save_binary_state(stream)?;
        [&self.animated_character_virtual, &self.animated_character_virtual_with_inner_body]
            .into_iter()
            .flatten()
            .try_for_each(|character| character.save_state(stream))
    }

    pub fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        let input = &mut StreamIn::without_factory(stream);
        self.time.restore_binary_state(input)?;
        self.ramp_blocks_time_left.restore_binary_state(input)?;
        self.reversing_vertically_moving_velocity.0.restore_binary_state(input)?;
        [&mut self.animated_character_virtual, &mut self.animated_character_virtual_with_inner_body]
            .into_iter()
            .flatten()
            .try_for_each(|character| character.restore_state(stream))
    }

    pub fn save_input_state(&self, stream: &mut StateRecorder) -> Result<()> {
        self.control_input.save_binary_state(stream)?;
        self.jump.save_binary_state(stream)?;
        self.switch_stance.save_binary_state(stream)
    }

    pub fn restore_input_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        let stream = &mut StreamIn::without_factory(stream);
        self.control_input.restore_binary_state(stream)?;
        self.jump.restore_binary_state(stream)?;
        self.switch_stance.restore_binary_state(stream)
    }

    /// `DrawCharacterState`.
    pub fn draw_character_state(
        &self,
        context: &SampleContext,
        character: &rustyjolt_physics::CharacterBase,
        transform: RMat44,
        velocity: Vec3,
    ) {
        let renderer = &context.renderer;

        // Drawing prior to update since the physics system state is also that prior to the simulation step
        renderer.draw_coordinate_system(transform, 0.1);

        // The state of the ground contact
        let ground_state = character.get_ground_state();
        if ground_state != EGroundState::InAir {
            let position = character.get_ground_position();
            let ground_velocity = character.get_ground_velocity();
            renderer.draw_marker(position, Color::RED, 0.1);
            renderer.draw_arrow(position, position + 2.0 * character.get_ground_normal(), Color::GREEN, 0.1);
            if !ground_velocity.is_near_zero(1.0e-12) {
                renderer.draw_arrow(position, position + ground_velocity, Color::BLUE, 0.1);
            }
        }

        let translation = transform.get_translation();
        if !velocity.is_near_zero(1.0e-12) {
            renderer.draw_arrow(translation, translation + velocity, Color::YELLOW, 0.1);
        }

        let horizontal = Vec3::new(velocity.get_x(), 0.0, velocity.get_z()).length();
        let color = if horizontal > 1.01 * self.character_speed.0 { Color::RED } else { Color::WHITE };
        let text = format!(
            "State: {ground_state:?}\nMat: {}\nHorizontal Vel: {horizontal:.1} m/s\nVertical Vel: {:.1} m/s",
            character.get_ground_material().get_debug_name(),
            velocity.get_y()
        );
        renderer.draw_text_3d(translation, &text, color, 0.25);
    }
}

/// The arrow keys, with length 1.
pub(super) fn control_input(params: &InputParams) -> Vec3 {
    let mut input = Vec3::zero();
    let pressed = |key| params.keyboard.is_key_pressed(key);
    if pressed(Key::Left) {
        input.set_z(-1.0);
    }
    if pressed(Key::Right) {
        input.set_z(1.0);
    }
    if pressed(Key::Up) {
        input.set_x(1.0);
    }
    if pressed(Key::Down) {
        input.set_x(-1.0);
    }
    if input != Vec3::zero() {
        input = input.normalized();
    }
    input
}

/// The center of the character + distance behind based on the heading and pitch of the camera.
pub(super) fn camera_behind(position: RVec3, heading: f32, pitch: f32) -> RMat44 {
    let forward = Vec3::new(cos(pitch) * cos(heading), sin(pitch), cos(pitch) * sin(heading));
    RMat44::translation(position + Vec3::new(0.0, HEIGHT_STANDING + RADIUS_STANDING, 0.0) - 5.0 * forward)
}

/// Draws the shape of a character as C++ does before the update.
pub(super) fn draw_character_shape(context: &SampleContext, shape: &Shape, center_of_mass: RMat44) {
    let settings = ShapeDrawSettings {
        color: Color::GREEN,
        use_material_colors: false,
        wireframe: true,
        switches: Default::default(),
    };
    shape.draw(&*context.renderer, center_of_mass, Vec3::one(), &settings);
}

/// `DrawPaddedCharacter`.
pub(super) fn draw_padded_character(context: &SampleContext, shape: &Shape, padding: f32, center_of_mass: RMat44) {
    let renderer = &context.renderer;
    let (grey, off, wire) = (Color::GREY, CastShadow::Off, DrawMode::Wireframe);
    match shape {
        Shape::Capsule(capsule) => {
            let radius = capsule.get_radius() + padding;
            renderer.draw_capsule(center_of_mass, capsule.get_half_height_of_cylinder(), radius, grey, off, wire);
        }
        // Not correct as the edges should be rounded
        Shape::Cylinder(cylinder) => {
            let (half_height, radius) = (cylinder.get_half_height() + padding, cylinder.get_radius() + padding);
            renderer.draw_cylinder(center_of_mass, half_height, radius, grey, off, wire);
        }
        // Not correct as the edges should be rounded
        Shape::Box(_) => {
            let mut bounds: AABox = shape.get_local_bounds();
            bounds.expand_by(Vec3::replicate(padding));
            renderer.draw_wire_box_transformed(center_of_mass, &bounds, grey);
        }
        Shape::RotatedTranslated(shape) => {
            draw_padded_character(context, shape.get_inner_shape(), padding, center_of_mass);
        }
        Shape::StaticCompound(compound) => {
            for sub_shape in compound.get_sub_shapes() {
                let transform: Mat44 = sub_shape.get_local_transform_no_scale(Vec3::one());
                draw_padded_character(context, sub_shape.get_shape(), padding, center_of_mass * transform);
            }
        }
        _ => {}
    }
}

/// A scene of `third_party/JoltPhysics/Assets`, all static.
fn load_scene(context: &SampleContext, name: &str) -> std::result::Result<(), Error> {
    let mut factory = Factory::default();
    for rtti in [
        PhysicsScene::RTTI,
        BodyCreationSettings::RTTI,
        PhysicsMaterialSimple::RTTI,
        BoxShapeSettings::RTTI,
        SphereShapeSettings::RTTI,
        CapsuleShapeSettings::RTTI,
        TaperedCapsuleShapeSettings::RTTI,
        ConvexHullShapeSettings::RTTI,
        StaticCompoundShapeSettings::RTTI,
        RotatedTranslatedShapeSettings::RTTI,
        ScaledShapeSettings::RTTI,
        MeshShapeSettings::RTTI,
        HeightFieldShapeSettings::RTTI,
    ] {
        assert!(factory.register(rtti), "a class is there twice");
    }
    let data = read_asset(&format!("{}.bof", name.to_ascii_lowercase()))?;
    let mut scene = Arc::unwrap_or_clone(read_object_complete::<PhysicsScene>(&data, &factory)?);
    scene.fix_invalid_scales();
    for body in &mut scene.bodies {
        body.object_layer = layers::NON_MOVING;
        body.friction = 0.5;
    }
    Ok(scene.create_bodies(&context.system)?)
}

fn fixed(shape: impl Into<Shape>, position: RVec3, rotation: Quat) -> BodyCreationSettings {
    BodyCreationSettings::new(shape.into(), position, rotation, EMotionType::Static, layers::NON_MOVING)
}

/// A body of 10 kg.
fn dynamic(shape: impl Into<Shape>, position: RVec3, rotation: Quat) -> BodyCreationSettings {
    let mut settings =
        BodyCreationSettings::new(shape.into(), position, rotation, EMotionType::Dynamic, layers::MOVING);
    settings.override_mass_properties = EOverrideMassProperties::CalculateInertia;
    settings.mass_properties_override.mass = 10.0;
    settings
}

fn add(
    context: &SampleContext,
    settings: &BodyCreationSettings,
    activation: EActivation,
) -> std::result::Result<BodyID, Error> {
    Ok(context.body_interface().create_and_add_body(settings, activation)?)
}

fn add_mesh(
    context: &SampleContext,
    mesh: MeshShapeSettings,
    position: RVec3,
    rotation: Quat,
) -> std::result::Result<BodyID, Error> {
    add(context, &fixed(mesh.create()?, position, rotation), EActivation::DontActivate)
}

fn triangle(v1: Vec3, v2: Vec3, v3: Vec3) -> Triangle {
    Triangle::new(v1, v2, v3, 0, 0)
}

fn half_cylinder() -> MeshShapeSettings {
    const POS_SEGMENTS: u32 = 2;
    const ANGLE_SEGMENTS: u32 = 512;
    let length = 2.0;
    let mut vertices = Vec::new();
    let mut triangles = Vec::new();
    for pos in 0..POS_SEGMENTS {
        for angle in 0..ANGLE_SEGMENTS {
            let start = vertices.len() as u32;

            let radius = RADIUS_STANDING + 0.05;
            let angle_rad = (-0.5 + angle as f32 / ANGLE_SEGMENTS as f32) * JPH_PI;
            let (s, c) = (sin(angle_rad), cos(angle_rad));
            let x = length * (-0.5 + pos as f32 / (POS_SEGMENTS - 1) as f32);
            let y = if angle == 0 || angle == ANGLE_SEGMENTS - 1 { 0.5 } else { (1.0 - c) * radius };
            vertices.push(Float3::new(x, y, s * radius));

            if pos > 0 && angle > 0 {
                triangles.push(IndexedTriangle::new(start, start - 1, start - ANGLE_SEGMENTS, 0, 0));
                let previous = start - ANGLE_SEGMENTS;
                triangles.push(IndexedTriangle::new(start - 1, previous - 1, previous, 0, 0));
            }
        }
    }

    // End caps
    let end = ANGLE_SEGMENTS * (POS_SEGMENTS - 1);
    for angle in 0..ANGLE_SEGMENTS - 1 {
        triangles.push(IndexedTriangle::new(0, angle + 1, angle, 0, 0));
        triangles.push(IndexedTriangle::new(end, end + angle, end + angle + 1, 0, 0));
    }

    MeshShapeSettings::from_indexed(vertices, triangles, Vec::new())
}

/// Two vertical walls that meet at `apex` with `corner_angle` between them, the corner opens towards +X.
fn add_corner_walls(triangles: &mut Vec<Triangle>, apex: Vec3, corner_angle: f32) {
    let wall_length = 3.5;
    let (bottom, top) = (apex - Vec3::new(0.0, 1.5, 0.0), apex + Vec3::new(0.0, 3.0, 0.0));
    let half_angle = 0.5 * corner_angle;
    let end = wall_length * Vec3::new(cos(half_angle), 0.0, sin(half_angle));
    triangles.push(triangle(bottom, top, end + top));
    triangles.push(triangle(bottom, end + top, end + bottom));
    let end = end.flip_sign::<1, 1, -1>();
    triangles.push(triangle(bottom, end + top, top));
    triangles.push(triangle(bottom, end + bottom, end + top));
}

/// A box in a compound shape, rotated, with the center of its top surface at `top_center`.
fn add_slab(
    compound: &mut StaticCompoundShapeSettings,
    top_center: Vec3,
    rotation: Quat,
    half_length: f32,
    half_width: f32,
) -> std::result::Result<(), Error> {
    let half_thickness = 0.15;
    let shape = BoxShape::new(Vec3::new(half_length, half_thickness, half_width), 0.0, None)?;
    let position = top_center - half_thickness * (rotation * Vec3::axis_y());
    compound.base.add_shape(position, rotation, Shape::from(shape), 0);
    Ok(())
}

/// A box of triangles that face outwards.
fn add_box(triangles: &mut Vec<Triangle>, min: Vec3, max: Vec3) {
    for axis in 0..3 {
        for side in 0..2 {
            // Pick the tangent axes so that u x v points out of the box
            let (mut u, mut v) = ((axis + 1) % 3, (axis + 2) % 3);
            if side == 0 {
                std::mem::swap(&mut u, &mut v);
            }
            let quad: [Vec3; 4] = std::array::from_fn(|i| {
                let mut p = if side == 0 { min } else { max };
                p.set_component(u, if i == 1 || i == 2 { max[u] } else { min[u] });
                p.set_component(v, if i >= 2 { max[v] } else { min[v] });
                p
            });
            triangles.push(triangle(quad[0], quad[1], quad[2]));
            triangles.push(triangle(quad[0], quad[2], quad[3]));
        }
    }
}

/// A narrow aisle between two benches of multiple segments, with pillars and a console at the far end. The character can
/// walk in from +X.
fn gondola() -> Vec<Triangle> {
    let half_length = 3.0; // From -half_length to half_length along X
    let aisle_half_width = 0.5; // A bit wider than the character
    let bench_depth = 0.5;
    let bench_height = 0.45;
    let bench_start = -1.8; // Benches go from here to half_length along X
    let bench_segment_length = 1.2;
    let wall_thickness = 0.05;
    let wall_height = 1.0;
    let pillar_half_size = 0.04;
    let pillar_top = 2.2;
    let bench_outer = aisle_half_width + bench_depth;

    let mut triangles = Vec::new();
    let vec3 = Vec3::new;

    // Floor
    let outer = bench_outer + wall_thickness;
    add_box(&mut triangles, vec3(-half_length, -0.1, -bench_outer - wall_thickness), vec3(half_length, 0.0, outer));

    for sign in [-1.0, 1.0] {
        // Benches
        let mut x = bench_start;
        while x < half_length - 1.0e-3 {
            let p1 = vec3(x, 0.0, sign * aisle_half_width);
            let p2 = vec3(x + bench_segment_length, bench_height, sign * bench_outer);
            add_box(&mut triangles, Vec3::min(p1, p2), Vec3::max(p1, p2));
            x += bench_segment_length;
        }

        // Side walls
        let w1 = vec3(-half_length, 0.0, sign * bench_outer);
        let w2 = vec3(half_length, wall_height, sign * (bench_outer + wall_thickness));
        add_box(&mut triangles, Vec3::min(w1, w2), Vec3::max(w1, w2));

        // Pillars on top of the side walls
        let mut x = -half_length;
        while x < half_length + 1.0e-3 {
            let clamped = std_min(std_max(x, -half_length + pillar_half_size), half_length - pillar_half_size);
            let center = vec3(clamped, 0.0, sign * (bench_outer + 0.5 * wall_thickness));
            add_box(
                &mut triangles,
                center + vec3(-pillar_half_size, wall_height, -pillar_half_size),
                center + vec3(pillar_half_size, pillar_top, pillar_half_size),
            );
            x += bench_segment_length;
        }
    }

    // Front wall
    add_box(
        &mut triangles,
        vec3(-half_length - wall_thickness, 0.0, -bench_outer - wall_thickness),
        vec3(-half_length, wall_height, bench_outer + wall_thickness),
    );

    // Console against the front wall
    add_box(&mut triangles, vec3(-half_length, 0.0, -0.6), vec3(-half_length + 0.4, 1.0, 0.6));

    // Pole next to the console that goes up to the roof
    add_box(&mut triangles, vec3(-half_length + 0.5, 0.0, -0.6), vec3(-half_length + 0.58, pillar_top, -0.52));

    // Stool in front of the console
    add_box(&mut triangles, vec3(-2.35, 0.0, 0.1), vec3(-2.05, 0.6, 0.4));

    triangles
}
