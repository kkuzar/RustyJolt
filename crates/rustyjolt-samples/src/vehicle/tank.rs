// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::vehicle_test::*;
use crate::{CameraState, Error, InputParams, Key, PreUpdateParams, Sample, SampleContext, Setting, layers};
use rustyjolt_math::{Color, JPH_PI, Quat, RMat44, RVec3, Vec3, atan2, cos, degrees_to_radians, sin, std_max};
use rustyjolt_physics::*;
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::Result as IoResult;
use std::sync::Arc;

/// Shows how a tank could be made with a vehicle constraint.
pub struct TankTest {
    base: VehicleTest,
    /// The body of the tank
    tank_body: BodyID,
    /// The body of the turret of the tank
    turret_body: BodyID,
    /// The body of the barrel of the tank
    barrel_body: BodyID,
    vehicle: Option<ConstraintId>,
    /// Hinge connecting tank body and turret
    turret_hinge: Option<ConstraintId>,
    /// Hinge connecting tank turret and barrel
    barrel_hinge: Option<ConstraintId>,
    /// How long it still takes to reload the main gun
    reload_time: f32,
    /// The camera pivot, recorded before the physics update to align with the drawn world
    camera_pivot: RVec3,

    // Player input
    forward: f32,
    /// Keeps track of last car direction so we know when to brake and when to accelerate
    previous_forward: f32,
    left_ratio: f32,
    right_ratio: f32,
    brake: f32,
    turret_heading: f32,
    barrel_pitch: f32,
    fire: bool,
}

impl Default for TankTest {
    fn default() -> Self {
        Self {
            base: VehicleTest::default(),
            tank_body: BodyID::default(),
            turret_body: BodyID::default(),
            barrel_body: BodyID::default(),
            vehicle: None,
            turret_hinge: None,
            barrel_hinge: None,
            reload_time: 0.0,
            camera_pivot: RVec3::zero(),
            forward: 0.0,
            previous_forward: 1.0,
            left_ratio: 0.0,
            right_ratio: 0.0,
            brake: 0.0,
            turret_heading: 0.0,
            barrel_pitch: 0.0,
            fire: false,
        }
    }
}

/// Creates a hinge between two bodies and turns its motor to position.
fn add_hinge(context: &SampleContext, settings: &HingeConstraintSettings, bodies: [BodyID; 2]) -> Option<ConstraintId> {
    let constraint = context.body_interface().create_constraint(settings, bodies[0], bodies[1])?;
    let id = context.system.add_constraint(constraint);
    context.system.with_constraint_as(id, |hinge: &mut HingeConstraint| hinge.set_motor_state(EMotorState::Position));
    Some(id)
}

impl Sample for TankTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        self.base.initialize(context)?;

        const WHEEL_RADIUS: f32 = 0.3;
        const WHEEL_WIDTH: f32 = 0.1;
        const HALF_VEHICLE_LENGTH: f32 = 3.2;
        const HALF_VEHICLE_WIDTH: f32 = 1.7;
        const HALF_VEHICLE_HEIGHT: f32 = 0.5;
        const SUSPENSION_MIN_LENGTH: f32 = 0.3;
        const SUSPENSION_MAX_LENGTH: f32 = 0.5;
        const SUSPENSION_FREQUENCY: f32 = 1.0;
        const HALF_TURRET_WIDTH: f32 = 1.4;
        const HALF_TURRET_LENGTH: f32 = 2.0;
        const HALF_TURRET_HEIGHT: f32 = 0.4;
        const HALF_BARREL_LENGTH: f32 = 1.5;
        const BARREL_RADIUS: f32 = 0.1;
        const BARREL_ROTATION_OFFSET: f32 = 0.2;

        let wheel_pos = [
            Vec3::new(0.0, -0.0, 2.95),
            Vec3::new(0.0, -0.3, 2.1),
            Vec3::new(0.0, -0.3, 1.4),
            Vec3::new(0.0, -0.3, 0.7),
            Vec3::new(0.0, -0.3, 0.0),
            Vec3::new(0.0, -0.3, -0.7),
            Vec3::new(0.0, -0.3, -1.4),
            Vec3::new(0.0, -0.3, -2.1),
            Vec3::new(0.0, -0.0, -2.75),
        ];

        // Create filter to prevent body, turret and barrel from colliding
        let filter: Arc<dyn GroupFilter> = Arc::new(GroupFilterTable::new(0));
        let add = |shape: Shape, position, rotation, mass| {
            let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
            let mut settings = BodyCreationSettings::new(shape, position, rotation, motion, layer);
            settings.collision_group =
                CollisionGroup { group_filter: Some(filter.clone()), group_id: 0, sub_group_id: 0 };
            settings.override_mass_properties = EOverrideMassProperties::CalculateInertia;
            settings.mass_properties_override.mass = mass;
            context.body_interface().create_and_add_body(&settings, EActivation::Activate)
        };

        // Create tank body
        let body_position = RVec3::new(0.0, 2.0, 0.0);
        let half_extent = Vec3::new(HALF_VEHICLE_WIDTH, HALF_VEHICLE_HEIGHT, HALF_VEHICLE_LENGTH);
        let box_settings = BoxShapeSettings::new(half_extent, DEFAULT_CONVEX_RADIUS, None);
        let offset = Vec3::new(0.0, -HALF_VEHICLE_HEIGHT, 0.0);
        let tank_body_shape = OffsetCenterOfMassShapeSettings::new(offset, box_settings).create()?;
        self.tank_body = add(tank_body_shape, body_position, Quat::identity(), 4000.0)?;

        // Create vehicle constraint
        let mut vehicle =
            VehicleConstraintSettings { max_pitch_roll_angle: degrees_to_radians(60.0), ..Default::default() };
        vehicle.base.draw_constraint_size = 0.1;

        let mut controller = TrackedVehicleControllerSettings::default();

        for t in 0..2 {
            let track = &mut controller.tracks[t];

            // Last wheel is driven wheel
            track.driven_wheel = (vehicle.wheels.len() + wheel_pos.len() - 1) as u32;

            for (wheel, &position) in wheel_pos.iter().enumerate() {
                let mut w = WheelSettingsTV::default();
                w.base.position = position;
                w.base.position.set_x(if t == 0 { HALF_VEHICLE_WIDTH } else { -HALF_VEHICLE_WIDTH });
                w.base.radius = WHEEL_RADIUS;
                w.base.width = WHEEL_WIDTH;
                w.base.suspension_min_length = SUSPENSION_MIN_LENGTH;
                w.base.suspension_max_length = if wheel == 0 || wheel == wheel_pos.len() - 1 {
                    SUSPENSION_MIN_LENGTH
                } else {
                    SUSPENSION_MAX_LENGTH
                };
                w.base.suspension_spring.frequency = SUSPENSION_FREQUENCY;

                // Add the wheel to the vehicle
                track.wheels.push(vehicle.wheels.len() as u32);
                vehicle.wheels.push(Some(Arc::new(w)));
            }
        }
        vehicle.controller = Some(Arc::new(controller));

        let (up, max_slope_angle) = (Vec3::axis_y(), degrees_to_radians(80.0));
        let tester = Arc::new(VehicleCollisionTesterRay::new(layers::MOVING, up, max_slope_angle));
        self.vehicle = Some(add_vehicle(context, self.tank_body, &vehicle, |vehicle| {
            vehicle.set_vehicle_collision_tester(tester);
            let controller = vehicle.get_controller_as_mut::<TrackedVehicleController>();
            controller.expect("it was made from its settings").set_rpm_meter(Vec3::new(0.0, 2.0, 0.0), 0.5);
        })?);
        // C++ also places the RPM meter of the debug drawing, which the engine does not have

        // Create turret
        let turret_position = body_position + Vec3::new(0.0, HALF_VEHICLE_HEIGHT + HALF_TURRET_HEIGHT, 0.0);
        let half_extent = Vec3::new(HALF_TURRET_WIDTH, HALF_TURRET_HEIGHT, HALF_TURRET_LENGTH);
        let turret_shape = BoxShape::new(half_extent, DEFAULT_CONVEX_RADIUS, None)?;
        self.turret_body = add(turret_shape.into(), turret_position, Quat::identity(), 2000.0)?;

        // Attach turret to body
        let point = body_position + Vec3::new(0.0, HALF_VEHICLE_HEIGHT, 0.0);
        let turret_hinge = HingeConstraintSettings {
            point1: point,
            point2: point,
            hinge_axis1: Vec3::axis_y(),
            hinge_axis2: Vec3::axis_y(),
            normal_axis1: Vec3::axis_z(),
            normal_axis2: Vec3::axis_z(),
            motor_settings: MotorSettings::new(ESpringMode::FrequencyAndDamping, 0.5, 1.0),
            ..Default::default()
        };
        self.turret_hinge = add_hinge(context, &turret_hinge, [self.tank_body, self.turret_body]);

        // Create barrel
        let length = HALF_TURRET_LENGTH + HALF_BARREL_LENGTH - BARREL_ROTATION_OFFSET;
        let barrel_position = turret_position + Vec3::new(0.0, 0.0, length);
        let barrel_shape = CylinderShape::new(HALF_BARREL_LENGTH, BARREL_RADIUS, DEFAULT_CONVEX_RADIUS, None)?;
        let rotation = Quat::rotation(Vec3::axis_x(), 0.5 * JPH_PI);
        self.barrel_body = add(barrel_shape.into(), barrel_position, rotation, 200.0)?;

        // Attach barrel to turret
        let point = barrel_position - Vec3::new(0.0, 0.0, HALF_BARREL_LENGTH);
        let barrel_hinge = HingeConstraintSettings {
            point1: point,
            point2: point,
            hinge_axis1: -Vec3::axis_x(),
            hinge_axis2: -Vec3::axis_x(),
            normal_axis1: Vec3::axis_z(),
            normal_axis2: Vec3::axis_z(),
            limits_min: degrees_to_radians(-10.0),
            limits_max: degrees_to_radians(40.0),
            motor_settings: MotorSettings::new(ESpringMode::FrequencyAndDamping, 10.0, 1.0),
            ..Default::default()
        };
        self.barrel_hinge = add_hinge(context, &barrel_hinge, [self.turret_body, self.barrel_body]);

        // Update camera pivot
        self.camera_pivot = context.body_interface().get_position(self.tank_body);
        Ok(())
    }

    fn process_input(&mut self, context: &mut SampleContext, params: &InputParams) {
        let pressed = |key| params.keyboard.is_key_pressed(key);
        const MIN_VELOCITY_PIVOT_TURN: f32 = 1.0;

        // Determine acceleration and brake
        self.forward = 0.0;
        self.brake = 0.0;
        if pressed(Key::RShift) {
            self.brake = 1.0;
        } else if pressed(Key::Up) {
            self.forward = 1.0;
        } else if pressed(Key::Down) {
            self.forward = -1.0;
        }

        // Steering
        self.left_ratio = 1.0;
        self.right_ratio = 1.0;
        let velocity = local_velocity(context, self.tank_body);
        if pressed(Key::Left) {
            if self.brake == 0.0 && self.forward == 0.0 && velocity.abs() < MIN_VELOCITY_PIVOT_TURN {
                // Pivot turn
                self.left_ratio = -1.0;
                self.forward = 1.0;
            } else {
                self.left_ratio = 0.6;
            }
        } else if pressed(Key::Right) {
            if self.brake == 0.0 && self.forward == 0.0 && velocity.abs() < MIN_VELOCITY_PIVOT_TURN {
                // Pivot turn
                self.right_ratio = -1.0;
                self.forward = 1.0;
            } else {
                self.right_ratio = 0.6;
            }
        }

        // Check if we're reversing direction
        if self.previous_forward * self.forward < 0.0 {
            // Get vehicle velocity in local space to the body of the vehicle
            if (self.forward > 0.0 && velocity < -0.1) || (self.forward < 0.0 && velocity > 0.1) {
                // Brake while we've not stopped yet
                self.forward = 0.0;
                self.brake = 1.0;
            } else {
                // When we've come to a stop, accept the new direction
                self.previous_forward = self.forward;
            }
        }

        // Cast ray to find target
        let ray = RRayCast { origin: params.camera.pos, direction: 1000.0 * params.camera.forward };
        let mut collector = ClosestHitCollisionCollector::<_, CollisionCollectorTraitsCastRay>::default();
        let body_filter = IgnoreMultipleBodiesFilter(vec![self.tank_body, self.turret_body, self.barrel_body]);
        context.system.get_narrow_phase_query().cast_ray_all(
            &ray,
            &RayCastSettings::default(),
            &mut collector,
            &(),
            &(),
            &body_filter,
            ShapeFilterArg::default(),
        );
        let hit_pos = match collector.hit {
            Some(hit) => ray.get_point_on_ray(hit.fraction),
            None => ray.origin + ray.direction,
        };
        context.renderer.draw_marker(hit_pos, Color::GREEN, 1.0);

        // The angle of the hit position in the space of a hinge
        let angle = |body: BodyID, hinge: Option<ConstraintId>| {
            let matrix = context
                .system
                .with_constraint_as(hinge?, |hinge: &mut HingeConstraint| hinge.get_constraint_to_body1_matrix())?;
            let to_world = context.body_interface().get_center_of_mass_transform(body) * matrix;
            let hit_pos = Vec3::from(to_world.inversed_rotation_translation() * hit_pos);
            Some(atan2(hit_pos.get_z(), hit_pos.get_y()))
        };

        // Orient the turret towards the hit position
        self.turret_heading = angle(self.tank_body, self.turret_hinge).unwrap_or(self.turret_heading);

        // Orient barrel towards the hit position
        self.barrel_pitch = angle(self.turret_body, self.barrel_hinge).unwrap_or(self.barrel_pitch);

        // If user wants to fire
        self.fire = pressed(Key::Return);
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        let (Some(id), Some(turret_hinge), Some(barrel_hinge)) = (self.vehicle, self.turret_hinge, self.barrel_hinge)
        else {
            return;
        };
        self.base.pre_physics_update(context);

        const BULLET_RADIUS: f32 = 0.061; // 120 mm
        let bullet_pos = Vec3::new(0.0, 1.6, 0.0);
        // Normal exit velocities are around 1100-1700 m/s, use a lower variable as we have a limit to max velocity (See:
        // https://tanks-encyclopedia.com/coldwar-usa-120mm-gun-tank-m1e1-abrams/)
        let bullet_velocity = Vec3::new(0.0, 400.0, 0.0);
        // Normal projectile weight is around 7 kg, use an increased value so the momentum is more realistic (with the lower
        // exit velocity)
        const BULLET_MASS: f32 = 40.0;
        const BULLET_RELOAD_TIME: f32 = 2.0;

        let bodies = context.body_interface();

        // Update camera pivot
        self.camera_pivot = bodies.get_position(self.tank_body);

        // Assure the tank stays active as we're controlling the turret with the mouse
        bodies.activate_body(self.tank_body);

        // Pass the input on to the constraint
        context.system.with_constraint_as(id, |vehicle: &mut VehicleConstraint| {
            if let Some(controller) = vehicle.get_controller_as_mut::<TrackedVehicleController>() {
                controller.set_driver_input(self.forward, self.left_ratio, self.right_ratio, self.brake);
            }
        });
        context.system.with_constraint_as(turret_hinge, |hinge: &mut HingeConstraint| {
            hinge.set_target_angle(self.turret_heading);
        });
        context.system.with_constraint_as(barrel_hinge, |hinge: &mut HingeConstraint| {
            hinge.set_target_angle(self.barrel_pitch);
        });

        // Update reload time
        self.reload_time = std_max(0.0, self.reload_time - params.delta_time);

        // Shoot bullet
        if self.reload_time == 0.0 && self.fire {
            // Create bullet
            let shape = SphereShape::new(BULLET_RADIUS, None).unwrap_or_else(|e| panic!("{e}"));
            let position = bodies.get_center_of_mass_transform(self.barrel_body) * bullet_pos;
            let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
            let mut settings = BodyCreationSettings::new(shape, position, Quat::identity(), motion, layer);
            settings.motion_quality = EMotionQuality::LinearCast;
            settings.friction = 1.0;
            settings.restitution = 0.0;
            settings.override_mass_properties = EOverrideMassProperties::CalculateInertia;
            settings.mass_properties_override.mass = BULLET_MASS;
            settings.linear_velocity = bodies.get_rotation(self.barrel_body) * bullet_velocity;
            if let Ok(bullet) = bodies.create_and_add_body(&settings, EActivation::Activate) {
                // Start reloading
                self.reload_time = BULLET_RELOAD_TIME;

                // Apply opposite impulse to turret body
                bodies.add_impulse(self.turret_body, -bodies.get_linear_velocity(bullet) * BULLET_MASS);
            }
        }

        draw_wheels(context, id, self.tank_body);
    }

    fn save_state(&self, _: &SampleContext, stream: &mut StateRecorder) -> IoResult<()> {
        self.reload_time.save_binary_state(stream)
    }

    fn restore_state(&mut self, _: &SampleContext, stream: &mut StateRecorder) -> IoResult<()> {
        self.reload_time.restore_binary_state(&mut StreamIn::without_factory(stream))
    }

    fn save_input_state(&self, _: &SampleContext, stream: &mut StateRecorder) -> IoResult<()> {
        for value in [
            self.forward,
            self.previous_forward,
            self.left_ratio,
            self.right_ratio,
            self.brake,
            self.turret_heading,
            self.barrel_pitch,
        ] {
            value.save_binary_state(stream)?;
        }
        self.fire.save_binary_state(stream)?;
        Ok(())
    }

    fn restore_input_state(&mut self, _: &SampleContext, stream: &mut StateRecorder) -> IoResult<()> {
        for value in [
            &mut self.forward,
            &mut self.previous_forward,
            &mut self.left_ratio,
            &mut self.right_ratio,
            &mut self.brake,
            &mut self.turret_heading,
            &mut self.barrel_pitch,
        ] {
            value.restore_binary_state(&mut StreamIn::without_factory(stream))?;
        }
        self.fire.restore_binary_state(&mut StreamIn::without_factory(stream))?;
        Ok(())
    }

    fn get_initial_camera(&self, camera: &mut CameraState) {
        // Position camera behind tank
        camera.pos = RVec3::new(0.0, 4.0, 0.0);
        camera.forward = Vec3::new(0.0, -2.0, 10.0).normalized();
    }

    fn get_camera_pivot(&self, _: &SampleContext, heading: f32, pitch: f32) -> RMat44 {
        // Pivot is center of tank + a distance away from the tank based on the heading and pitch of the camera
        let fwd = Vec3::new(cos(pitch) * cos(heading), sin(pitch), cos(pitch) * sin(heading));
        RMat44::translation(self.camera_pivot - 10.0 * fwd)
    }

    fn settings(&mut self) -> Vec<Setting<'_>> {
        vec![self.base.setting()]
    }
}
