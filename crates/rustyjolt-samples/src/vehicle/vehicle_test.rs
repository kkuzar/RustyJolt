// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What the vehicle samples have in common. C++: `VehicleTest`.

use crate::assets::read_asset;
use crate::random::Random;
use crate::{CameraState, Error, SampleContext, Setting, Value, layers};
use rustyjolt_debug::{CastShadow, DrawMode};
use rustyjolt_geometry::Triangle;
use rustyjolt_math::{Color, JPH_PI, Quat, RMat44, RVec3, Real, Vec3, Vec4, cos, degrees_to_radians, sin};
use rustyjolt_physics::*;
use rustyjolt_stream::{Factory, HasRTTI, read_object_complete};
use std::sync::Arc;

const SCENES: [&str; 8] =
    ["Flat", "Flat With Slope", "Steep Slope", "Step", "Dynamic Step", "Playground", "Loop", "Terrain1"];

/// Creates some sample geometry for a vehicle.
pub struct VehicleTest {
    scene: usize,
    /// A set of line segments to render a race track
    track: Vec<(RVec3, RVec3)>,
}

impl Default for VehicleTest {
    fn default() -> Self {
        Self { scene: 5, track: Vec::new() }
    }
}

/// Creates a body with a friction of 1 and adds it.
fn add_body(
    context: &SampleContext,
    mut settings: BodyCreationSettings,
    activation: EActivation,
) -> Result<BodyID, Error> {
    settings.friction = 1.0;
    Ok(context.body_interface().create_and_add_body(&settings, activation)?)
}

/// A static box with a friction of 1.
fn add_static_box(context: &SampleContext, half_extent: Vec3, position: RVec3, rotation: Quat) -> Result<(), Error> {
    let shape = BoxShape::new(half_extent, 0.0, None)?;
    let (motion, layer) = (EMotionType::Static, layers::NON_MOVING);
    let settings = BodyCreationSettings::new(shape, position, rotation, motion, layer);
    add_body(context, settings, EActivation::DontActivate)?;
    Ok(())
}

impl VehicleTest {
    pub fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Flat test floor
        let floor = |context: &SampleContext| {
            add_static_box(context, Vec3::new(1000.0, 1.0, 1000.0), RVec3::new(0.0, -1.0, 0.0), Quat::identity())
        };
        match SCENES[self.scene] {
            "Flat" => {
                floor(context)?;

                // Load a race track to have something to assess speed and steering behavior
                self.load_race_track("Racetracks/Zandvoort.csv")?;
            }
            "Flat With Slope" => {
                const SLOPE_START_DISTANCE: f32 = 100.0;
                const SLOPE_LENGTH: f32 = 100.0;
                let slope_angle = degrees_to_radians(30.0);

                floor(context)?;

                for (distance, angle) in [(1.0, -slope_angle), (3.0, slope_angle)] {
                    let position = RVec3::new(
                        0.0,
                        Real::from(SLOPE_LENGTH * sin(slope_angle) - 1.0),
                        Real::from(SLOPE_START_DISTANCE + distance * SLOPE_LENGTH * cos(slope_angle)),
                    );
                    let rotation = Quat::rotation(Vec3::axis_x(), angle);
                    add_static_box(context, Vec3::new(25.0, 1.0, SLOPE_LENGTH), position, rotation)?;
                }
            }
            "Steep Slope" => {
                // Steep slope test floor (20 degrees = 36% grade)
                let rotation = Quat::rotation(Vec3::axis_x(), degrees_to_radians(-20.0));
                add_static_box(context, Vec3::new(1000.0, 1.0, 1000.0), RVec3::new(0.0, -1.0, 0.0), rotation)?;
            }
            "Step" => {
                floor(context)?;

                // A 5cm step rotated under an angle
                const STEP_HEIGHT: f32 = 0.05;
                let position = RVec3::new(-2.0, Real::from(0.5 * STEP_HEIGHT), 60.0);
                let rotation = Quat::rotation(Vec3::axis_y(), -0.3 * JPH_PI);
                add_static_box(context, Vec3::new(5.0, 0.5 * STEP_HEIGHT, 5.0), position, rotation)?;
            }
            "Dynamic Step" => {
                floor(context)?;

                // A dynamic body that acts as a step to test sleeping behavior
                const STEP_HEIGHT: f32 = 0.05;
                let shape = BoxShape::new(Vec3::new(15.0, 0.5 * STEP_HEIGHT, 15.0), 0.0, None)?;
                let position = RVec3::new(-2.0, Real::from(0.5 * STEP_HEIGHT), 30.0);
                let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
                let settings = BodyCreationSettings::new(shape, position, Quat::identity(), motion, layer);
                add_body(context, settings, EActivation::Activate)?;
            }
            "Playground" => {
                // Scene with hilly terrain and some objects to drive into
                let floor = context.create_mesh_terrain()?;
                context.body_interface().set_friction(floor, 1.0);

                create_bridge(context)?;

                create_wall(context)?;

                create_rubble(context)?;
            }
            "Loop" => create_loop(context)?,
            name => load_scene(context, name)?,
        }
        Ok(())
    }

    fn load_race_track(&mut self, file_name: &str) -> Result<(), Error> {
        // Open the track file
        let text = String::from_utf8(read_asset(file_name)?)?;

        // Read coordinates, after the header line
        let mut segments = Vec::new();
        let mut track_center = RVec3::zero();
        for line in text.lines().skip(1) {
            let words: Vec<_> = line.split(',').map(str::trim).collect();
            let [x, y, wl, wr] = words[..] else { break };
            let center = RVec3::new(x.parse()?, 0.0, -y.parse::<Real>()?);
            segments.push((center, wl.parse::<f32>()?, wr.parse::<f32>()?));
            track_center += center;
        }
        if !segments.is_empty() {
            track_center /= Real::from(segments.len() as f32);
        }

        // Convert to line segments
        let (mut prev_tleft, mut prev_tright) = (RVec3::zero(), RVec3::zero());
        for (i, &(center, width_left, width_right)) in segments.iter().enumerate() {
            let next_center = segments[(i + 1) % segments.len()].0;

            // Calculate left and right point of the track
            let fwd = Vec3::from(next_center - center);
            let right = fwd.cross(Vec3::axis_y()).normalized();
            // Put a bit above the floor to avoid z fighting
            let tcenter = center - track_center + Vec3::new(0.0, 0.1, 0.0);
            let tleft = tcenter - right * width_left;
            let tright = tcenter + right * width_right;
            self.track.push((tleft, tright));

            // Connect left and right point with the previous left and right point
            if i > 0 {
                self.track.push((prev_tleft, tleft));
                self.track.push((prev_tright, tright));
            }

            (prev_tleft, prev_tright) = (tleft, tright);
        }
        Ok(())
    }

    pub fn pre_physics_update(&self, context: &SampleContext) {
        // Render the track
        for &(start, end) in &self.track {
            context.renderer.draw_line(start, end, Color::BLACK);
        }
    }

    pub fn setting(&mut self) -> Setting<'_> {
        let value = Value::Choice { value: &mut self.scene, names: &SCENES };
        Setting { name: "Select Scene".into(), value, restart: true }
    }
}

/// A scene of `third_party/JoltPhysics/Assets`, all static.
fn load_scene(context: &SampleContext, name: &str) -> Result<(), Error> {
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
    for body in &mut scene.bodies {
        body.object_layer = layers::NON_MOVING;
    }
    scene.fix_invalid_scales();
    Ok(scene.create_bodies(&context.system)?)
}

fn create_bridge(context: &SampleContext) -> Result<(), Error> {
    const CHAIN_LENGTH: u32 = 20;

    // Build a collision group filter that disables collision between adjacent bodies
    let mut group_filter = GroupFilterTable::new(CHAIN_LENGTH);
    for i in 0..CHAIN_LENGTH - 1 {
        group_filter.disable_collision(i, i + 1);
    }
    let group_filter: Arc<dyn GroupFilter> = Arc::new(group_filter);

    let part_half_size = Vec3::new(2.5, 0.25, 1.0);
    let part_shape = Shape::from(BoxShape::new(part_half_size, DEFAULT_CONVEX_RADIUS, None)?);

    let large_part_half_size = Vec3::new(2.5, 0.25, 22.5);
    let large_part_shape = Shape::from(BoxShape::new(large_part_half_size, DEFAULT_CONVEX_RADIUS, None)?);

    let first_part_rot = Quat::rotation(Vec3::axis_x(), degrees_to_radians(-10.0));

    let mut prev_pos = RVec3::new(-25.0, 7.0, 0.0);
    let mut prev_part = BodyID::default();

    for i in 0..CHAIN_LENGTH {
        let pos = prev_pos + Vec3::new(0.0, 0.0, 2.0 * part_half_size.get_z());

        let mut settings = if i == 0 {
            let offset = Vec3::new(
                0.0,
                large_part_half_size.get_y() - part_half_size.get_y(),
                large_part_half_size.get_z() - part_half_size.get_z(),
            );
            let (position, motion) = (pos - first_part_rot * offset, EMotionType::Static);
            let shape = large_part_shape.clone();
            BodyCreationSettings::new(shape, position, first_part_rot, motion, layers::NON_MOVING)
        } else {
            let (motion, layer) = if i == 19 {
                (EMotionType::Static, layers::NON_MOVING)
            } else {
                (EMotionType::Dynamic, layers::MOVING)
            };
            BodyCreationSettings::new(part_shape.clone(), pos, Quat::identity(), motion, layer)
        };
        settings.collision_group =
            CollisionGroup { group_filter: Some(group_filter.clone()), group_id: 1, sub_group_id: i };
        let part = add_body(context, settings, EActivation::Activate)?;

        if i > 0 {
            for x in [-part_half_size.get_x(), part_half_size.get_x()] {
                let dc = DistanceConstraintSettings {
                    point1: prev_pos + Vec3::new(x, 0.0, part_half_size.get_z()),
                    point2: pos + Vec3::new(x, 0.0, -part_half_size.get_z()),
                    ..Default::default()
                };
                let constraint = context.body_interface().create_constraint(&dc, prev_part, part);
                context.system.add_constraint(constraint.ok_or("no body")?);
            }
        }

        prev_part = part;
        prev_pos = pos;
    }
    Ok(())
}

fn create_wall(context: &SampleContext) -> Result<(), Error> {
    let box_shape = Shape::from(BoxShape::new(Vec3::new(0.5, 0.5, 0.5), DEFAULT_CONVEX_RADIUS, None)?);
    for i in 0..3 {
        for j in i / 2..5 - (i + 1) / 2 {
            let x = 2.0 + j as f32 * 1.0 + if i & 1 != 0 { 0.5 } else { 0.0 };
            let position = RVec3::new(Real::from(x), Real::from(2.0 + i as f32 * 1.0), 10.0);
            let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
            let settings = BodyCreationSettings::new(box_shape.clone(), position, Quat::identity(), motion, layer);
            context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;
        }
    }
    Ok(())
}

fn create_rubble(context: &SampleContext) -> Result<(), Error> {
    let add = |shape: Shape, x: f32, y: f32, z: f32| {
        let position = RVec3::new(Real::from(x), Real::from(y), Real::from(z));
        let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
        let settings = BodyCreationSettings::new(shape, position, Quat::identity(), motion, layer);
        context.body_interface().create_and_add_body(&settings, EActivation::Activate)
    };

    // Flat and light objects
    let box_shape = Shape::from(BoxShape::new(Vec3::new(0.5, 0.1, 0.5), DEFAULT_CONVEX_RADIUS, None)?);
    for i in 0..5 {
        for j in 0..5 {
            add(box_shape.clone(), -5.0 + j as f32, 2.0 + i as f32 * 0.2, 10.0 + 0.5 * i as f32)?;
        }
    }

    // Light convex shapes
    let mut random = Random::default();
    for i in 0..10 {
        for j in 0..10 {
            // Create random points
            let points = (0..20).map(|_| random.range(0.2, 0.4) * Vec3::random(|| random.bits())).collect();

            let shape = ConvexHullShapeSettings::new(points, DEFAULT_CONVEX_RADIUS, None).create()?;
            add(shape, -5.0 + 0.5 * j as f32, 2.0, 15.0 + 0.5 * i as f32)?;
        }
    }
    Ok(())
}

fn create_loop(context: &mut SampleContext) -> Result<(), Error> {
    context.create_floor(200.0)?;

    let mut triangles = Vec::new();
    const NUM_SEGMENTS: i32 = 100;
    const LOOP_WIDTH: f32 = 20.0;
    const LOOP_RADIUS: f32 = 20.0;
    const LOOP_THICKNESS: f32 = 0.5;
    let mut prev_center = Vec3::zero();
    let mut prev_center_bottom = Vec3::zero();
    for i in 0..NUM_SEGMENTS {
        let angle = i as f32 * 2.0 * JPH_PI / (NUM_SEGMENTS - 1) as f32;
        let radial = Vec3::new(0.0, -cos(angle), sin(angle));
        let x = -i as f32 * LOOP_WIDTH / (NUM_SEGMENTS - 1) as f32;
        let center = Vec3::new(x, LOOP_RADIUS, LOOP_RADIUS) + LOOP_RADIUS * radial;
        let half_width = Vec3::new(0.5 * LOOP_WIDTH, 0.0, 0.0);
        let center_bottom = center + LOOP_THICKNESS * radial;
        if i > 0 {
            let mut add = |a, b, c| triangles.push(Triangle::new(a, b, c, 0, 0));
            let (p, c, pb, cb) = (prev_center, center, prev_center_bottom, center_bottom);
            let h = half_width;

            // Top surface
            add(p + h, p - h, c - h);
            add(p + h, c - h, c + h);

            // Bottom surface
            add(pb + h, cb - h, pb - h);
            add(pb + h, cb + h, cb - h);

            // Sides
            add(p + h, c + h, pb + h);
            add(pb + h, c + h, cb + h);
            add(p - h, pb - h, c - h);
            add(pb - h, cb - h, c - h);
        }
        prev_center = center;
        prev_center_bottom = center_bottom;
    }
    let mesh = MeshShapeSettings::new(&triangles, Vec::new()).create()?;
    let (rotation, motion, layer) = (Quat::identity(), EMotionType::Static, layers::NON_MOVING);
    let settings = BodyCreationSettings::new(mesh, RVec3::zero(), rotation, motion, layer);
    add_body(context, settings, EActivation::Activate)?;
    Ok(())
}

/// Creates a vehicle on a body, adds it and its step listener. `setup` runs before it is added.
pub fn add_vehicle(
    context: &SampleContext,
    body: BodyID,
    settings: &VehicleConstraintSettings,
    setup: impl FnOnce(&mut VehicleConstraint),
) -> Result<ConstraintId, Error> {
    let mut vehicle = {
        let lock = context.system.get_body_lock_interface().read(body).ok_or("no body")?;
        VehicleConstraint::new(lock.body(), settings)?
    };
    setup(&mut vehicle);
    let id = context.system.add_constraint(Box::new(vehicle));
    context.system.add_step_listener(Arc::new(VehicleStepListener(id)));
    Ok(id)
}

/// Draws the wheels (this needs to be done in the pre update since we draw the bodies too in the state before the step)
pub fn draw_wheels(context: &SampleContext, vehicle: ConstraintId, body: BodyID) {
    let Some(lock) = context.system.get_body_lock_interface().read(body) else { return };
    context.system.with_constraint_as(vehicle, |c: &mut VehicleConstraint| {
        for w in 0..c.get_wheels().len() as u32 {
            let settings = c.get_wheels()[w as usize].get_settings().base();
            let (half_width, radius) = (0.5 * settings.width, settings.radius);
            // The cylinder we draw is aligned with Y so we specify that as rotational axis
            let transform = c.get_wheel_world_transform(w, Vec3::axis_y(), Vec3::axis_x(), lock.body());
            let (shadow, mode) = (CastShadow::On, DrawMode::Solid);
            context.renderer.draw_cylinder(transform, half_width, radius, Color::GREEN, shadow, mode);
        }
    });
}

/// When overriding gravity is requested, we cast a sphere downwards (opposite to the previous up position) and use the
/// contact normal as the new gravity direction
pub fn override_gravity(context: &SampleContext, vehicle: ConstraintId, body: BodyID) -> Result<(), Error> {
    let sphere = Shape::from(SphereShape::new(0.5, None)?);
    let position = context.body_interface().get_position(body);
    let world_up = context.system.with_constraint_as(vehicle, |c: &mut VehicleConstraint| c.get_world_up());
    let start = RMat44::translation(position);
    let shape_cast = RShapeCast::new(&sphere, Vec3::one(), start, -3.0 * world_up.ok_or("no vehicle")?);
    let mut collector = ClosestHitCollisionCollector::<_, CollisionCollectorTraitsCastShape>::default();
    context.system.get_narrow_phase_query().cast_shape(
        &shape_cast,
        &ShapeCastSettings::default(),
        position,
        &mut collector,
        &SpecifiedBroadPhaseLayerFilter(layers::broad_phase_layers::NON_MOVING),
        &SpecifiedObjectLayerFilter(layers::NON_MOVING),
        &(),
        ShapeFilterArg::default(),
    );
    let mut lock = context.system.get_body_lock_interface().write(body).ok_or("no body")?;
    context.system.with_constraint_as(vehicle, |c: &mut VehicleConstraint| match &collector.hit {
        Some(hit) => c.override_gravity(9.81 * hit.base.penetration_axis.normalized()),
        None => c.reset_gravity_override(lock.body().as_step()),
    });
    Ok(())
}

/// Position camera behind a vehicle
pub fn camera_behind(camera: &mut CameraState) {
    let cam_tgt = RVec3::new(0.0, 0.0, 5.0);
    camera.pos = RVec3::new(0.0, 2.5, -5.0);
    camera.forward = Vec3::from(cam_tgt - camera.pos).normalized();
}

/// Pivot is center of the vehicle and rotates with it around Y axis only
pub fn camera_pivot(context: &SampleContext, body: BodyID) -> RMat44 {
    let bodies = context.body_interface();
    let mut fwd = bodies.get_rotation(body).rotate_axis_z();
    fwd.set_y(0.0);
    let len = fwd.length();
    if len != 0.0 {
        fwd /= len;
    } else {
        fwd = Vec3::axis_z();
    }
    let up = Vec3::axis_y();
    let right = up.cross(fwd);
    let [right, up, fwd] = [right, up, fwd].map(|v| Vec4::from_vec3(v, 0.0));
    RMat44::with_translation(right, up, fwd, bodies.get_position(body))
}

/// The velocity along the body of the vehicle
pub fn local_velocity(context: &SampleContext, body: BodyID) -> f32 {
    let bodies = context.body_interface();
    (bodies.get_rotation(body).conjugated() * bodies.get_linear_velocity(body)).get_z()
}
