// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The collision testers of wheels in a small world. See `oracle/src/PhysVehicleTester.cpp`.

use rustyjolt_core::{JobSystem, JobSystemSingleThreaded};
use rustyjolt_geometry::{IndexedTriangle, Plane};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_stream::{StreamIn, rtti};
use rustyjolt_testkit::{Golden, Out, Random};
use std::io::{Result, Write};
use std::sync::{Arc, Mutex};

const NUM_BODIES: usize = 6;
const NUM_WHEELS: u32 = 4;
const NUM_QUERIES: u32 = 24;

struct Layers;

impl BroadPhaseLayerInterface for Layers {
    fn get_num_broad_phase_layers(&self) -> u32 {
        2
    }

    fn get_broad_phase_layer(&self, layer: ObjectLayer) -> BroadPhaseLayer {
        BroadPhaseLayer(layer.0 as u8 & 1)
    }
}

impl ObjectVsBroadPhaseLayerFilter for Layers {
    fn should_collide(&self, layer: ObjectLayer, broad_phase_layer: BroadPhaseLayer) -> bool {
        layer.0 != 3 || broad_phase_layer.0 == 0
    }
}

impl ObjectLayerPairFilter for Layers {
    fn should_collide(&self, layer1: ObjectLayer, layer2: ObjectLayer) -> bool {
        (layer1.0 + layer2.0) % 5 != 4
    }
}

/// The filters of the user: a number selects what does not collide.
#[derive(Clone, Copy)]
struct Filter(u32);

impl BroadPhaseLayerFilter for Filter {
    fn should_collide(&self, layer: BroadPhaseLayer) -> bool {
        u32::from(layer.0) != self.0 % 4
    }
}

impl ObjectLayerFilter for Filter {
    fn should_collide(&self, layer: ObjectLayer) -> bool {
        u32::from(layer.0) != (self.0 >> 2) % 8
    }
}

impl BodyFilter for Filter {
    fn should_collide(&self, id: BodyID) -> bool {
        id.get_index() != (self.0 >> 5) % 8
    }

    fn should_collide_locked(&self, body: BodyRef) -> bool {
        body.get_id().get_index() != (self.0 >> 8) % 8
    }
}

/// A controller that does nothing.
#[derive(Clone, Default)]
struct NoController;

rtti!(NoController, "NoController": dyn VehicleControllerSettings {});

impl VehicleControllerSettings for NoController {
    fn construct_controller(
        &self,
        _wheels: &[Arc<dyn WheelSettings>],
    ) -> std::result::Result<Box<dyn VehicleController>, VehicleError> {
        Ok(Box::new(NoController))
    }

    fn save_binary_state(&self, _: &mut dyn Write) -> Result<()> {
        Ok(())
    }

    fn restore_binary_state(&mut self, _: &mut StreamIn) -> Result<()> {
        Ok(())
    }
}

impl VehicleController for NoController {
    fn get_settings(&self, _: &Vehicle) -> Arc<dyn VehicleControllerSettings> {
        Arc::new(NoController)
    }

    fn allow_sleep(&self) -> bool {
        true
    }

    fn pre_collide(&mut self, _: &mut Vehicle, _: &StepListenerContext, _: f32) {}

    fn post_collide(&mut self, _: &mut Vehicle, _: &StepListenerContext, _: f32) {}

    fn solve_longitudinal_and_lateral_constraints(&mut self, _: &mut Vehicle, _: Bodies, _: f32) -> bool {
        false
    }

    fn save_state(&self, _: &mut StateRecorder) -> Result<()> {
        Ok(())
    }

    fn restore_state(&mut self, _: &mut StateRecorder) -> Result<()> {
        Ok(())
    }
}

/// A number below `count`.
fn below(random: &mut Random, count: u32) -> u32 {
    random.bits() % count
}

fn range(random: &mut Random, min: f32, max: f32) -> f32 {
    min + (max - min) * ((random.bits() >> 8) as f32 / 16_777_216.0)
}

fn range3(random: &mut Random, min: f32, max: f32) -> Vec3 {
    let [x, y, z] = [(); 3].map(|()| range(random, min, max));
    Vec3::new(x, y, z)
}

fn random_rotation(random: &mut Random) -> Quat {
    let v = range3(random, -1.0, 1.0);
    Quat::new(v[0], v[1], v[2], 1.0).normalized()
}

/// A convex shape for a compound.
fn child(random: &mut Random) -> Shape {
    if below(random, 2) == 0 {
        return SphereShape::new(range(random, 0.3, 0.8), None).unwrap().into();
    }
    BoxShape::new(range3(random, 0.2, 0.8), DEFAULT_CONVEX_RADIUS, None).unwrap().into()
}

/// The list of shapes. Add new ones at the end, also in `PhysVehicleTester.cpp`.
fn new_shape(random: &mut Random, kind: u32) -> Shape {
    match kind {
        0 => SphereShape::new(range(random, 0.3, 1.2), None).unwrap().into(),
        1 => BoxShape::new(range3(random, 0.3, 1.5), DEFAULT_CONVEX_RADIUS, None).unwrap().into(),
        2 => {
            let (h, r) = (range(random, 0.2, 1.0), range(random, 0.2, 0.8));
            CapsuleShape::new(h, r, None).unwrap().into()
        }
        3 => {
            let (h, r) = (range(random, 0.2, 1.0), range(random, 0.2, 1.0));
            CylinderShape::new(h, r, DEFAULT_CONVEX_RADIUS, None).unwrap().into()
        }
        4 => {
            let points = (0..10).map(|_| range3(random, -1.2, 1.2)).collect();
            ConvexHullShapeSettings::new(points, DEFAULT_CONVEX_RADIUS, None).create().unwrap()
        }
        5 => {
            let (x, z, c) = (range(random, -0.3, 0.3), range(random, -0.3, 0.3), range(random, -0.2, 0.2));
            PlaneShape::new(Plane::new(Vec3::new(x, 1.0, z).normalized(), c), None, 3.0).unwrap().into()
        }
        6 => {
            let v1 = range3(random, -0.3, 0.3) + Vec3::new(-2.0, 0.0, -2.0);
            let v2 = range3(random, -0.3, 0.3) + Vec3::new(0.0, 0.0, 2.0);
            let v3 = range3(random, -0.3, 0.3) + Vec3::new(2.0, 0.0, -2.0);
            TriangleShape::new(v1, v2, v3, 0.0, None).unwrap().into()
        }
        7 => {
            let mut vertices = Vec::new();
            let mut triangles = Vec::new();
            for z in 0..=4 {
                for x in 0..=4 {
                    vertices.push(Float3::new(x as f32 - 2.0, range(random, -0.4, 0.4), z as f32 - 2.0));
                }
            }
            for z in 0..4 {
                for x in 0..4 {
                    let (a, b) = (z * 5 + x, z * 5 + x + 5);
                    triangles.push(IndexedTriangle::new(a, b, a + 1, 0, 0));
                    triangles.push(IndexedTriangle::new(a + 1, b, b + 1, 0, 0));
                }
            }
            MeshShapeSettings::from_indexed(vertices, triangles, Vec::new()).create().unwrap()
        }
        _ => {
            let mut compound = StaticCompoundShapeSettings::default();
            for _ in 0..3 {
                let shape = child(random);
                let position = range3(random, -1.5, 1.5);
                let rotation = random_rotation(random);
                compound.base.add_shape(position, rotation, shape, 0);
            }
            compound.create().unwrap()
        }
    }
}

/// The listener that runs the tests in the step.
struct Test {
    vehicle: VehicleConstraint,
    tester: Arc<dyn VehicleCollisionTester>,
    random: Random,
    base: RVec3,
    positions: [Vec3; NUM_BODIES],
    words: Out,
}

#[cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`
fn put_position(o: &mut Out, v: RVec3) {
    for i in 0..3 {
        #[cfg(feature = "double-precision")]
        o.f64(v[i]);
        #[cfg(not(feature = "double-precision"))]
        o.f32(Vec3::from(v)[i]);
    }
}

fn put_vec3(o: &mut Out, v: Vec3) {
    o.f32s(&[v[0], v[1], v[2]]);
}

struct Listener(Mutex<Test>);

impl PhysicsStepListener for Listener {
    fn on_step(&self, context: &StepListenerContext) {
        let test = &mut *self.0.lock().unwrap();
        let (vehicle, tester, random, o) = (&test.vehicle, &test.tester, &mut test.random, &mut test.words);
        for _ in 0..NUM_QUERIES {
            let wheel = below(random, NUM_WHEELS);
            let r = random.bits();
            let offset = range3(random, -1.2, 1.2);
            let above = range(random, -0.5, 2.5);
            let origin = test.base + test.positions[r as usize % NUM_BODIES] + offset + Vec3::new(0.0, above, 0.0);
            let lean = range3(random, -0.4, 0.4);
            let mut direction = Vec3::new(lean[0], -1.0, lean[2]).normalized();
            if (r >> 3).is_multiple_of(4) {
                direction = Vec3::new(0.0, -1.0, 0.0);
            } else if (r >> 3) % 4 == 1 {
                direction = random_rotation(random) * Vec3::axis_y();
            }

            let hit = tester.collide(context, vehicle, wheel, origin, direction);
            o.bool(hit.is_some());
            if let Some(hit) = &hit {
                o.u32s(&[hit.body.get_index(), hit.sub_shape.get_value()]);
                put_position(o, hit.position);
                put_vec3(o, hit.normal);
                o.f32(hit.suspension_length);
            }

            let shift = range3(random, -0.1, 0.1);
            let turn = range3(random, -0.1, 0.1);
            let new_origin = origin + shift;
            let new_direction = (direction + turn).normalized();

            // Predict from this hit, or from a contact that was made up
            let mut contact = match hit {
                Some(hit) if (r >> 5) % 4 != 0 => hit,
                _ => {
                    let position = origin + range3(random, -1.0, 1.0);
                    let mut normal = random_rotation(random) * Vec3::axis_y();
                    match below(random, 4) {
                        // Almost along the suspension
                        0 => normal = new_direction.get_normalized_perpendicular() - 5.0e-7 * new_direction,
                        // Along the axle of a straight wheel
                        1 => normal = if new_direction[0] > 0.0 { -Vec3::axis_x() } else { Vec3::axis_x() },
                        _ => {}
                    }
                    let body = vehicle.get_vehicle_body();
                    WheelHit { body, sub_shape: Default::default(), position, normal, suspension_length: 0.0 }
                }
            };
            tester.predict_contact_properties(context, vehicle, wheel, new_origin, new_direction, &mut contact);
            put_position(o, contact.position);
            o.f32(contact.suspension_length);
        }
    }
}

/// Makes the world, the vehicle and the tester, runs one step and returns what the listener found.
fn run(seed: u32, kind: u32) -> Out {
    let mut generator = Random::new(seed);
    let random = &mut generator;
    let system = PhysicsSystem::new(PhysicsSystemSettings {
        max_bodies: 32,
        num_body_mutexes: 0,
        max_body_pairs: 64,
        max_contact_constraints: 64,
        broad_phase_layer_interface: Arc::new(Layers),
        object_vs_broad_phase_layer_filter: Arc::new(Layers),
        object_layer_pair_filter: Arc::new(Layers),
    })
    .unwrap();
    let bodies = system.get_body_interface();
    let base = if below(random, 4) == 0 { RVec3::new(1000.0, 0.0, -1000.0) } else { RVec3::zero() };
    let max_angle = [1.396_263_4, 0.785_398_2, 1.2, 0.0][below(random, 4) as usize];
    let up = if below(random, 4) == 0 { Vec3::new(0.1, 1.0, -0.05).normalized() } else { Vec3::axis_y() };

    // The vehicle body
    let height = range(random, 0.3, 2.0);
    let tilt = range3(random, -0.2, 0.2);
    let mut vehicle_rotation = Quat::new(tilt[0], tilt[1], tilt[2], 1.0).normalized();
    if below(random, 2) == 0 {
        vehicle_rotation = Quat::identity();
    }
    let shape: Shape = BoxShape::new(Vec3::new(0.6, 0.25, 1.2), DEFAULT_CONVEX_RADIUS, None).unwrap().into();
    let position = base + Vec3::new(0.0, height, 0.0);
    let layer = ObjectLayer(below(random, 5) as u16);
    let settings = BodyCreationSettings::new(shape, position, vehicle_rotation, EMotionType::Dynamic, layer);
    let vehicle_id = bodies.create_and_add_body(&settings, EActivation::Activate).unwrap();

    // The ground
    let mut positions = [Vec3::zero(); NUM_BODIES];
    let mut last: Option<(u32, Shape, Vec3, Quat)> = None;
    for body_position in &mut positions {
        let mut kind = below(random, 9);
        let mut shape = new_shape(random, kind);
        let offset = range3(random, -2.0, 2.0);
        let mut position = Vec3::new(offset[0], 0.4 * offset[1] - 0.8, offset[2]);
        let mut rotation = Quat::identity();
        let r = random.bits();
        if r % 4 == 1 {
            rotation = random_rotation(random);
        } else if r % 4 == 2 {
            let delta = [-0.01, -1.0e-6, 0.0, 1.0e-6, 0.01][(r >> 3) as usize % 5];
            let axis = if (r >> 2).is_multiple_of(2) { Vec3::axis_x() } else { Vec3::axis_z() };
            rotation = Quat::rotation(axis, max_angle + delta);
        }
        // Twice the same body, so that two hits are equal
        if below(random, 8) == 0
            && let Some(last) = &last
        {
            (kind, shape, position, rotation) = last.clone();
        }
        last = Some((kind, shape.clone(), position, rotation));
        let motion = if (5..=7).contains(&kind) {
            EMotionType::Static
        } else {
            [EMotionType::Static, EMotionType::Kinematic, EMotionType::Dynamic][below(random, 3) as usize]
        };
        let layer = ObjectLayer(below(random, 5) as u16);
        let mut settings = BodyCreationSettings::new(shape, base + position, rotation, motion, layer);
        settings.is_sensor = below(random, 8) == 0;
        let velocity = range3(random, -5.0, 5.0);
        if motion != EMotionType::Static {
            settings.linear_velocity = velocity;
        }
        let activation = if motion == EMotionType::Static { EActivation::DontActivate } else { EActivation::Activate };
        bodies.create_and_add_body(&settings, activation).unwrap();
        *body_position = position;
    }
    if below(random, 2) == 0 {
        system.optimize_broad_phase().unwrap();
    }

    // The vehicle
    let wheels = (0..NUM_WHEELS).map(|_| {
        let mut wheel = WheelSettingsBase::default();
        let r = random.bits();
        let (radius, width, length) = (range(random, 0.05, 0.9), range(random, 0.0, 0.6), range(random, 0.0, 2.0));
        wheel.radius = [1.0e-4, 1.0e-7].get(r as usize % 8).copied().unwrap_or(radius);
        wheel.width = [0.0, 1.0e-4, 1.5].get((r >> 3) as usize % 8).copied().unwrap_or(width);
        wheel.suspension_min_length = 0.0;
        wheel.suspension_max_length = if (r >> 6).is_multiple_of(8) { 0.0 } else { length };
        wheel.position = range3(random, -1.0, 1.0);
        if (r >> 9).is_multiple_of(4) {
            let q = random_rotation(random);
            wheel.steering_axis = q * Vec3::axis_y();
            wheel.wheel_up = q * Vec3::axis_y();
            wheel.wheel_forward = q * Vec3::axis_z();
        }
        Some(Arc::new(wheel) as Arc<dyn WheelSettings>)
    });
    let settings = VehicleConstraintSettings {
        wheels: wheels.collect(),
        controller: Some(Arc::new(NoController)),
        ..Default::default()
    };
    let lock = system.get_body_lock_interface().read(vehicle_id).unwrap();
    let mut vehicle = VehicleConstraint::new(lock.body(), &settings).unwrap();
    drop(lock);
    for wheel in vehicle.get_wheels_mut() {
        let (steer, angle) = (range(random, -4.0, 4.0), range(random, 0.0, 6.0));
        let straight = below(random, 2) == 0;
        wheel.set_steer_angle(if straight { 0.0 } else { steer });
        wheel.set_rotation_angle(if straight { 0.0 } else { angle });
    }

    // The tester
    let layer = ObjectLayer(below(random, 5) as u16);
    let r = random.bits();
    let (random_radius, random_fraction) = (range(random, 0.05, 1.0), range(random, 0.0, 1.0));
    let excluded = Arc::new(Filter(random.bits()));
    let choice = random.bits();
    let filters = |filters: &mut VehicleCollisionTesterFilters| {
        if choice.is_multiple_of(4) {
            filters.broad_phase_layer = Some(excluded.clone());
        }
        if (choice >> 2).is_multiple_of(4) {
            filters.object_layers = Some(excluded.clone());
        }
        if (choice >> 4).is_multiple_of(4) {
            filters.body = Some(excluded.clone());
        }
    };
    let tester: Arc<dyn VehicleCollisionTester> = match kind {
        0 => {
            let mut tester = VehicleCollisionTesterRay::new(layer, up, max_angle);
            filters(&mut tester.filters);
            Arc::new(tester)
        }
        1 => {
            let small = if r.is_multiple_of(8) { 0.0 } else { 1.0e-3 };
            let radius = if r.is_multiple_of(4) { small } else { random_radius };
            let mut tester = VehicleCollisionTesterCastSphere::new(layer, radius, up, max_angle).unwrap();
            filters(&mut tester.filters);
            Arc::new(tester)
        }
        _ => {
            let fraction = [0.0, 1.0].get(r as usize % 4).copied().unwrap_or(random_fraction);
            let mut tester = VehicleCollisionTesterCastCylinder::new(layer, fraction).unwrap();
            filters(&mut tester.filters);
            Arc::new(tester)
        }
    };

    let test = Test { vehicle, tester, random: generator, base, positions, words: Out::default() };
    let listener = Arc::new(Listener(Mutex::new(test)));
    system.add_step_listener(listener.clone());
    let jobs: Arc<dyn JobSystem> = Arc::new(JobSystemSingleThreaded);
    assert_eq!(system.update(1.0 / 60.0, 1, &jobs).0, 0);
    std::mem::take(&mut listener.0.lock().unwrap().words)
}

#[test]
fn invalid_settings_are_errors() {
    let layer = ObjectLayer(0);
    for radius in [-0.0, -1.0, f32::NAN] {
        assert!(VehicleCollisionTesterCastSphere::new(layer, radius, Vec3::axis_y(), 1.0).is_err());
    }
    for fraction in [-0.1, 1.5, f32::NAN] {
        assert!(VehicleCollisionTesterCastCylinder::new(layer, fraction).is_err());
    }
}

#[test]
fn testers() {
    let golden = Golden::load("phys.vehicle_tester");
    for (kind, name) in ["ray", "sphere", "cylinder"].iter().enumerate() {
        golden.check(name, |i, o| {
            *o = run(i.u32(), kind as u32);
        });
    }
    // Two equal hits
    golden.check("equal", |i, o| {
        let cylinder = i.i32() as u32;
        *o = run([36_940_067, 4_149_203_141][cylinder as usize], 1 + cylinder);
    });
}
