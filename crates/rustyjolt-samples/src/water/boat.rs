// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::random::Random;
use crate::{CameraState, Error, InputParams, Key, PreUpdateParams, Sample, SampleContext, layers};
use rustyjolt_core::quick_sort;
use rustyjolt_core::sync::{Mutex, MutexGuard};
use rustyjolt_debug::CastShadow;
use rustyjolt_math::{Color, Quat, RMat44, RVec3, Real, Vec3, Vec4, sign, sin};
use rustyjolt_physics::*;
use rustyjolt_stream::{BinaryState, StreamIn};
use std::io::Result as IoResult;
use std::sync::{Arc, OnceLock, PoisonError};

// Configuration
const MAX_WATER_HEIGHT: f32 = 5.0;
const MIN_WATER_HEIGHT: f32 = 3.0;
const WATER_WIDTH: f32 = 100.0;

const HALF_BOAT_LENGTH: f32 = 4.0;
const HALF_BOAT_TOP_WIDTH: f32 = 1.5;
const HALF_BOAT_BOTTOM_WIDTH: f32 = 1.2;
const BOAT_BOW_LENGTH: f32 = 2.0;
const HALF_BOAT_HEIGHT: f32 = 0.75;

const BOAT_MASS: f32 = 1000.0;
const BOAT_BUOYANCY: f32 = 3.0;
const BOAT_LINEAR_DRAG: f32 = 0.5;
const BOAT_ANGULAR_DRAG: f32 = 0.7;

const BARREL_MASS: f32 = 50.0;
const BARREL_BUOYANCY: f32 = 1.5;
const BARREL_LINEAR_DRAG: f32 = 0.5;
const BARREL_ANGULAR_DRAG: f32 = 0.1;

const FORWARD_ACCELERATION: f32 = 15.0;
const STEER_ACCELERATION: f32 = 1.5;

/// Keeps track of which bodies are in the water.
#[derive(Default)]
struct Water {
    /// The sensor that detects objects in the water
    sensor: OnceLock<BodyID>,
    bodies: Mutex<Vec<BodyID>>,
}

impl Water {
    fn bodies(&self) -> MutexGuard<'_, Vec<BodyID>> {
        self.bodies.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// The other body of a contact with the sensor.
    fn in_water(&self, body1: BodyID, body2: BodyID) -> Option<BodyID> {
        let sensor = self.sensor.get().copied();
        if Some(body1) == sensor {
            Some(body2)
        } else if Some(body2) == sensor {
            Some(body1)
        } else {
            None
        }
    }
}

/// Shows how a boat could be constructed and how waves could be simulated.
#[derive(Default)]
pub struct BoatTest {
    water: Arc<Water>,
    boat_body: BodyID,
    /// The camera pivot, recorded before the physics update to align with the drawn world
    camera_pivot: RMat44,
    time: f32,

    // Player input
    forward: f32,
    right: f32,
}

impl BoatTest {
    /// Determines the water surface position at a given XZ position
    #[allow(clippy::unnecessary_cast)]
    fn water_surface_position(&self, xz: RVec3) -> RVec3 {
        let height =
            MIN_WATER_HEIGHT + sin(0.1 * xz.get_z() as f32 + self.time) * (MAX_WATER_HEIGHT - MIN_WATER_HEIGHT);
        RVec3::new(xz.get_x(), Real::from(height), xz.get_z())
    }

    fn update_camera_pivot(&mut self, context: &SampleContext) {
        // Pivot is center of boat and rotates with boat around Y axis only
        let bodies = context.body_interface();
        let mut fwd = bodies.get_rotation(self.boat_body).rotate_axis_z();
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
        self.camera_pivot = RMat44::with_translation(right, up, fwd, bodies.get_position(self.boat_body));
    }
}

impl Sample for BoatTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Create boat
        let (w, b, h, l) = (HALF_BOAT_TOP_WIDTH, HALF_BOAT_BOTTOM_WIDTH, HALF_BOAT_HEIGHT, HALF_BOAT_LENGTH);
        let points = vec![
            Vec3::new(-w, h, -l),
            Vec3::new(w, h, -l),
            Vec3::new(-w, h, l),
            Vec3::new(w, h, l),
            Vec3::new(-b, -h, -l),
            Vec3::new(b, -h, -l),
            Vec3::new(-b, -h, l),
            Vec3::new(b, -h, l),
            Vec3::new(0.0, h, l + BOAT_BOW_LENGTH),
        ];
        // C++ sets only the points of default settings, so the hull has no convex radius
        let boat_hull = ConvexHullShapeSettings::new(points, 0.0, None);
        let com_offset = OffsetCenterOfMassShapeSettings::new(Vec3::new(0.0, -h, 0.0), boat_hull).create()?;
        let bodies = context.body_interface();
        let position = RVec3::new(0.0, Real::from(MAX_WATER_HEIGHT + 2.0), 0.0);
        let (identity, motion, layer) = (Quat::identity(), EMotionType::Dynamic, layers::MOVING);
        let mut boat = BodyCreationSettings::new(com_offset, position, identity, motion, layer);
        boat.override_mass_properties = EOverrideMassProperties::CalculateInertia;
        boat.mass_properties_override.mass = BOAT_MASS;
        self.boat_body = bodies.create_and_add_body(&boat, EActivation::Activate)?;

        // Create water sensor. We use this to detect which bodies entered the water (in this sample we could have assumed
        // everything is in the water)
        let half_extent = Vec3::new(WATER_WIDTH, MAX_WATER_HEIGHT, WATER_WIDTH);
        let shape = BoxShape::new(half_extent, DEFAULT_CONVEX_RADIUS, None)?;
        let (motion, layer) = (EMotionType::Static, layers::SENSOR);
        let mut water_sensor = BodyCreationSettings::new(shape, RVec3::zero(), identity, motion, layer);
        water_sensor.is_sensor = true;
        _ = self.water.sensor.set(bodies.create_and_add_body(&water_sensor, EActivation::Activate)?);

        // Create some barrels to float in the water
        let mut random = Random::default();
        let shape = CylinderShape::new(1.0, 0.7, DEFAULT_CONVEX_RADIUS, None)?;
        let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
        let mut barrel = BodyCreationSettings::new(shape, RVec3::zero(), identity, motion, layer);
        barrel.override_mass_properties = EOverrideMassProperties::CalculateInertia;
        barrel.mass_properties_override.mass = BARREL_MASS;
        for i in 0..10 {
            barrel.position = RVec3::new(Real::from(-10.0 + i as f32 * 2.0), Real::from(MAX_WATER_HEIGHT + 2.0), 10.0);
            barrel.rotation = Quat::random(|| random.bits());
            bodies.create_and_add_body(&barrel, EActivation::Activate)?;
        }

        self.update_camera_pivot(context);
        Ok(())
    }

    fn contact_listener(&self) -> Option<Arc<dyn ContactListener>> {
        Some(self.water.clone())
    }

    fn process_input(&mut self, _: &mut SampleContext, params: &InputParams) {
        let pressed = |key| params.keyboard.is_key_pressed(key);

        // Determine acceleration and brake
        self.forward = 0.0;
        if pressed(Key::Up) {
            self.forward = 1.0;
        } else if pressed(Key::Down) {
            self.forward = -1.0;
        }

        // Steering
        self.right = 0.0;
        if pressed(Key::Left) {
            self.right = -1.0;
        } else if pressed(Key::Right) {
            self.right = 1.0;
        }
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        // Update time
        self.time += params.delta_time;

        // Draw the water surface
        const STEP: f32 = 1.0;
        let mut z = -WATER_WIDTH;
        while z < WATER_WIDTH {
            let at = |x: f32, z: f32| self.water_surface_position(RVec3::new(Real::from(x), 0.0, Real::from(z)));
            let (p1, p2) = (at(-WATER_WIDTH, z), at(-WATER_WIDTH, z + STEP));
            let (p3, p4) = (at(WATER_WIDTH, z), at(WATER_WIDTH, z + STEP));
            context.renderer.draw_triangle([p1, p2, p3], Color::BLUE, CastShadow::Off);
            context.renderer.draw_triangle([p2, p4, p3], Color::BLUE, CastShadow::Off);
            z += STEP;
        }

        // Apply buoyancy to all bodies in the water
        let gravity = context.system.get_gravity();
        for &id in &*self.water.bodies() {
            let Some(mut lock) = context.system.get_body_lock_interface().write(id) else { continue };
            let body = lock.body();
            let body = body.as_step();
            if body.is_active() {
                // Use center of mass position to determine water surface position (you could test multiple points on the
                // actual shape of the boat to get a more accurate result)
                let center = body.get_center_of_mass_position();
                let surface_position = self.water_surface_position(center);

                // Crude way of approximating the surface normal
                let p2 = self.water_surface_position(center + Vec3::new(0.0, 0.0, 1.0));
                let p3 = self.water_surface_position(center + Vec3::new(1.0, 0.0, 0.0));
                #[allow(clippy::useless_conversion)]
                let surface_normal =
                    Vec3::from(p2 - surface_position).cross(Vec3::from(p3 - surface_position)).normalized();

                // Determine buoyancy and drag
                let (buoyancy, linear_drag, angular_drag) = if id == self.boat_body {
                    (BOAT_BUOYANCY, BOAT_LINEAR_DRAG, BOAT_ANGULAR_DRAG)
                } else {
                    (BARREL_BUOYANCY, BARREL_LINEAR_DRAG, BARREL_ANGULAR_DRAG)
                };

                // Apply buoyancy to the body
                body.apply_buoyancy_impulse(
                    surface_position,
                    surface_normal,
                    buoyancy,
                    linear_drag,
                    angular_drag,
                    Vec3::zero(),
                    gravity,
                    params.delta_time,
                );
            }
        }

        // On user input, assure that the boat is active
        if self.right != 0.0 || self.forward != 0.0 {
            context.body_interface().activate_body(self.boat_body);
        }

        // Apply forces to rear of boat where the propeller would be but only when the propeller is under water
        if let Some(mut lock) = context.system.get_body_lock_interface().write(self.boat_body) {
            let body = lock.body();
            let body = body.as_step();
            let propeller_position = body.get_world_transform() * Vec3::new(0.0, -HALF_BOAT_HEIGHT, -HALF_BOAT_LENGTH);
            let propeller_surface_position = self.water_surface_position(propeller_position);
            if propeller_surface_position.get_y() > propeller_position.get_y() {
                let rotation = body.get_rotation();
                let forward = rotation.rotate_axis_z();
                let right = rotation.rotate_axis_x();
                let impulse = (forward * self.forward * FORWARD_ACCELERATION
                    + right * sign(self.forward) * self.right * STEER_ACCELERATION)
                    * BOAT_MASS
                    * params.delta_time;
                body.add_impulse_at(impulse, propeller_position);
            }
        }

        self.update_camera_pivot(context);
    }

    fn save_input_state(&self, _: &SampleContext, stream: &mut StateRecorder) -> IoResult<()> {
        self.forward.save_binary_state(stream)?;
        self.right.save_binary_state(stream)
    }

    fn restore_input_state(&mut self, _: &SampleContext, stream: &mut StateRecorder) -> IoResult<()> {
        self.forward.restore_binary_state(&mut StreamIn::without_factory(stream))?;
        self.right.restore_binary_state(&mut StreamIn::without_factory(stream))
    }

    fn save_state(&self, _: &SampleContext, stream: &mut StateRecorder) -> IoResult<()> {
        self.time.save_binary_state(stream)?;
        self.water.bodies().save_binary_state(stream)
    }

    fn restore_state(&mut self, _: &SampleContext, stream: &mut StateRecorder) -> IoResult<()> {
        self.time.restore_binary_state(&mut StreamIn::without_factory(stream))?;
        self.water.bodies().restore_binary_state(&mut StreamIn::without_factory(stream))
    }

    fn get_initial_camera(&self, camera: &mut CameraState) {
        // Position camera behind boat
        let cam_tgt = RVec3::new(0.0, 0.0, 5.0);
        camera.pos = RVec3::new(0.0, 5.0, -10.0);
        camera.forward = Vec3::from(cam_tgt - camera.pos).normalized();
    }

    fn get_camera_pivot(&self, _: &SampleContext, _heading: f32, _pitch: f32) -> RMat44 {
        self.camera_pivot
    }
}

impl ContactListener for Water {
    fn on_contact_added(
        &self,
        _context: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        _manifold: &ContactManifold,
        _settings: &mut ContactSettings,
    ) {
        // When a body enters the water add it to the list of bodies in the water
        let mut bodies = self.bodies();
        if let Some(id) = self.in_water(body1.get_id(), body2.get_id()) {
            bodies.push(id);
        }
        // Sort to make deterministic (OnContactAdded is called from multiple threads and the order is not guaranteed)
        quick_sort(&mut bodies, |a, b| a < b);
    }

    fn on_contact_removed(&self, _context: StepContext, pair: &SubShapeIDPair) {
        // When a body leaves the water remove it from the list of bodies in the water
        let mut bodies = self.bodies();
        if let Some(id) = self.in_water(pair.body1_id, pair.body2_id)
            && let Some(at) = bodies.iter().position(|&b| b == id)
        {
            bodies.remove(at);
        }
    }
}
