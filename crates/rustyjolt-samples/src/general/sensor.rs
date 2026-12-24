// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::assets::read_asset;
use crate::rig::ragdoll_loader::{self, EConstraintOverride};
use crate::{Error, PreUpdateParams, Sample, SampleContext, layers};
use rustyjolt_math::{Color, Quat, RVec3, Real, Vec3, cos};
use rustyjolt_physics::*;
use rustyjolt_stream::{BinaryState, StreamIn, read_object};
use std::sync::{Arc, Mutex, OnceLock};

/// A static sensor that attracts dynamic bodies that enter its area.
const STATIC_ATTRACTOR: usize = 0;
const NUM_SENSORS: usize = 4;

/// The number of contact points of a body with a sensor.
type BodiesInSensor = Vec<(BodyID, i32)>;

/// What the contacts need.
#[derive(Default)]
struct Sensors {
    ids: OnceLock<[BodyID; NUM_SENSORS]>,
    bodies: Mutex<[BodiesInSensor; NUM_SENSORS]>,
}

/// Different types of sensors.
#[derive(Default)]
pub struct SensorTest {
    sensors: Arc<Sensors>,
    ragdoll: Option<Ragdoll>,
    kinematic_body: BodyID,
    time: f32,
}

impl Sample for SensorTest {
    fn get_world_scale(&self) -> f32 {
        0.2
    }

    fn contact_listener(&self) -> Option<Arc<dyn ContactListener>> {
        Some(self.sensors.clone())
    }

    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(400.0)?;

        let sphere = Shape::from(SphereShape::new(10.0, None)?);
        let cube = Shape::from(BoxShape::new(Vec3::replicate(5.0), DEFAULT_CONVEX_RADIUS, None)?);
        let y = Real::from(5.1_f32);
        let sensors = [
            (
                sphere,
                RVec3::new(0.0, 10.0, 0.0),
                EMotionType::Static,
                layers::SENSOR,
                "Static sensor that attracts dynamic bodies",
            ),
            (
                cube.clone(),
                RVec3::new(-10.0, y, 0.0),
                EMotionType::Static,
                layers::SENSOR,
                "Static sensor that detects active dynamic bodies",
            ),
            (
                cube.clone(),
                RVec3::new(10.0, y, 0.0),
                EMotionType::Kinematic,
                layers::SENSOR,
                "Kinematic sensor that also detects sleeping bodies",
            ),
            (
                cube,
                RVec3::new(25.0, y, 0.0),
                EMotionType::Kinematic,
                layers::MOVING, // Put in a layer that collides with static
                "Kinematic sensor that also detects sleeping and static bodies",
            ),
        ];
        let mut ids = [BodyID::default(); NUM_SENSORS];
        for (i, (shape, position, motion, layer, label)) in sensors.into_iter().enumerate() {
            let mut settings = BodyCreationSettings::new(shape, position, Quat::identity(), motion, layer);
            settings.is_sensor = true;
            settings.collide_kinematic_vs_non_dynamic = i == NUM_SENSORS - 1;
            let dynamic = motion == EMotionType::Kinematic;
            let activation = if dynamic { EActivation::Activate } else { EActivation::DontActivate };
            ids[i] = context.body_interface().create_and_add_body(&settings, activation)?;
            context.set_body_label(ids[i], label);
        }
        _ = self.sensors.ids.set(ids);

        // Dynamic bodies
        for i in 0..15 {
            let shape = BoxShape::new(Vec3::new(0.1, 0.5, 0.2), DEFAULT_CONVEX_RADIUS, None)?;
            let position = RVec3::new(Real::from(-15.0 + i as f32 * 3.0), 25.0, 0.0);
            let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
            let settings = BodyCreationSettings::new(shape, position, Quat::identity(), motion, layer);
            context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;
        }

        // Static bodies
        for x in [-14.0, 6.0, 21.0] {
            let shape = BoxShape::new(Vec3::replicate(0.5), DEFAULT_CONVEX_RADIUS, None)?;
            let (motion, layer) = (EMotionType::Static, layers::NON_MOVING);
            let position = RVec3::new(x, 1.0, 4.0);
            let settings = BodyCreationSettings::new(shape, position, Quat::identity(), motion, layer);
            context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;
        }

        // Load ragdoll
        let ragdoll_settings = ragdoll_loader::load("Human.tof", EMotionType::Dynamic, EConstraintOverride::Ragdoll)?;

        // Load animation
        let mut ragdoll_pose = SkeletonPose::default();
        ragdoll_pose.set_skeleton(ragdoll_settings.skeleton.clone().ok_or("no skeleton")?);
        let data = read_asset("Human/dead_pose1.tof")?;
        read_object::<SkeletalAnimation>(&data, &ragdoll_loader::factory())?.sample(0.0, &mut ragdoll_pose);
        ragdoll_pose.root_offset = RVec3::new(0.0, 30.0, 0.0);
        ragdoll_pose.calculate_joint_matrices();

        // Create ragdoll
        let mut ragdoll = Arc::new(ragdoll_settings).create_ragdoll(1, 0, &context.system)?;
        ragdoll.set_pose(&context.system, &ragdoll_pose);
        ragdoll.add_to_physics_system(&context.system, EActivation::Activate)?;
        self.ragdoll = Some(ragdoll);

        // Create kinematic body
        let shape = BoxShape::new(Vec3::new(0.25, 0.5, 1.0), DEFAULT_CONVEX_RADIUS, None)?;
        let (motion, layer) = (EMotionType::Kinematic, layers::MOVING);
        let position = RVec3::new(-20.0, 10.0, 0.0);
        let settings = BodyCreationSettings::new(shape, position, Quat::identity(), motion, layer);
        self.kinematic_body = context.body_interface().create_and_add_body(&settings, EActivation::Activate)?;
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        // Update time
        self.time += params.delta_time;

        // Update kinematic body
        let kinematic_pos = RVec3::new(Real::from(-20.0 * cos(self.time)), 10.0, 0.0);
        let bodies = context.body_interface();
        bodies.move_kinematic(self.kinematic_body, kinematic_pos, Quat::identity(), params.delta_time);

        // Draw if body is in sensor
        let sensor_color = [Color::RED, Color::GREEN, Color::BLUE, Color::PURPLE];
        let in_sensor = self.sensors.bodies.lock().unwrap();
        for (sensor, list) in in_sensor.iter().enumerate() {
            for &(body_id, _) in list {
                let mut bounds = bodies.get_transformed_shape(body_id).get_world_space_bounds();
                bounds.expand_by(Vec3::replicate(0.01 * sensor as f32));
                context.renderer.draw_wire_box(&bounds, sensor_color[sensor]);
            }
        }

        // Apply forces to dynamic bodies in the sensor
        let center = RVec3::new(0.0, 10.0, 0.0);
        let centrifugal_force = 10.0;
        let gravity = context.system.get_gravity();
        for &(body_id, _) in &in_sensor[STATIC_ATTRACTOR] {
            let Some(mut lock) = context.system.get_body_lock_interface().write(body_id) else { continue };
            let body = lock.body();

            // Ignore kinematic bodies
            if body.as_ref().is_kinematic() {
                continue;
            }

            // Calculate centrifugal acceleration
            let position = body.as_ref().get_position();
            let mut acceleration = Vec3::from(center - position);
            let length = acceleration.length();
            if length > 0.0 {
                acceleration *= centrifugal_force / length;
            } else {
                acceleration = Vec3::zero();
            }

            // Draw acceleration
            let to = position + acceleration;
            context.renderer.draw_arrow(position, to, Color::GREEN, 0.1);

            // Cancel gravity
            acceleration -= gravity;

            // Apply as a force
            let force = acceleration / body.as_ref().get_inverse_mass();
            body.as_step().add_force(force);
        }
    }

    fn save_state(&self, _: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.time.save_binary_state(stream)?;
        for list in self.sensors.bodies.lock().unwrap().iter() {
            (list.len() as u32).save_binary_state(stream)?;
            for (body_id, count) in list {
                body_id.save_binary_state(stream)?;
                count.save_binary_state(stream)?;
            }
        }
        Ok(())
    }

    fn restore_state(&mut self, _: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        let mut input = StreamIn::without_factory(stream);
        self.time.restore_binary_state(&mut input)?;
        for list in self.sensors.bodies.lock().unwrap().iter_mut() {
            let mut len = list.len() as u32;
            len.restore_binary_state(&mut input)?;
            list.resize(len as usize, (BodyID::default(), 0));
            for (body_id, count) in list {
                body_id.restore_binary_state(&mut input)?;
                count.restore_binary_state(&mut input)?;
            }
        }
        Ok(())
    }
}

impl Sensors {
    /// Calls `change` for each sensor of the pair, with the other body.
    fn for_sensors(&self, body1: BodyID, body2: BodyID, mut change: impl FnMut(&mut BodiesInSensor, BodyID) -> bool) {
        for (sensor, &sensor_id) in self.ids.get().unwrap().iter().enumerate() {
            let body_id = if body1 == sensor_id {
                body2
            } else if body2 == sensor_id {
                body1
            } else {
                continue;
            };
            if change(&mut self.bodies.lock().unwrap()[sensor], body_id) {
                return;
            }
        }
    }
}

impl ContactListener for Sensors {
    fn on_contact_added(
        &self,
        _context: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        _manifold: &ContactManifold,
        _settings: &mut ContactSettings,
    ) {
        // Add to list and make sure that the list remains sorted
        self.for_sensors(body1.get_id(), body2.get_id(), |list, body_id| {
            match list.binary_search_by(|b| b.0.cmp(&body_id)) {
                Ok(i) => {
                    // This is the right body, increment reference
                    list[i].1 += 1;
                    true
                }
                Err(i) => {
                    list.insert(i, (body_id, 1));
                    false
                }
            }
        });
    }

    fn on_contact_removed(&self, _context: StepContext, pair: &SubShapeIDPair) {
        self.for_sensors(pair.body1_id, pair.body2_id, |list, body_id| {
            let found = list.binary_search_by(|b| b.0.cmp(&body_id));
            debug_assert!(found.is_ok(), "Body pair not found");
            let Ok(i) = found else { return false };

            // This is the right body, decrement reference
            debug_assert!(list[i].1 > 0);
            list[i].1 -= 1;

            // When last reference remove from the list
            if list[i].1 == 0 {
                list.remove(i);
            }
            true
        });
    }
}
