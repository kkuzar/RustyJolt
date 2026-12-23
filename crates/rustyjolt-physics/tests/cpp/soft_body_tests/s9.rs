// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::*;
use crate::common::{Approx, assert_approx};
use crate::physics_step_listener_tests::physics_test_context::PhysicsTestContext;
use crate::test_layers::layers;
use rustyjolt_math::{Quat, Vec3, sse_max, sse_min};
use rustyjolt_physics::soft_body::{Face, *};
use rustyjolt_physics::*;
use rustyjolt_stream::{BinaryState, Factory, HasRTTI, StreamIn};
use std::f32::consts::{PI, SQRT_2};
use std::sync::{Arc, Mutex};

/// A soft body in the layer of the moving bodies, not rotated. `change` can change the settings.
fn add_soft_body(
    c: &PhysicsTestContext,
    settings: &Arc<SoftBodySharedSettings>,
    position: RVec3,
    change: impl FnOnce(&mut SoftBodyCreationSettings),
) -> BodyID {
    let mut settings = SoftBodyCreationSettings::new(settings.clone(), position, Quat::identity(), layers::MOVING);
    change(&mut settings);
    c.system.get_body_interface().create_and_add_soft_body(&settings, EActivation::Activate).unwrap()
}

fn motion(c: &PhysicsTestContext, id: BodyID) -> Arc<SoftBodyMotionProperties> {
    c.read(id, |body| body.get_soft_body().unwrap())
}

fn change_motion(c: &PhysicsTestContext, id: BodyID, f: impl FnOnce(&mut SoftBodyMotionProperties)) {
    c.step(id, |body| f(&mut body.get_soft_body_mut().unwrap()));
}

/// Skins a soft body with one joint.
fn skin(c: &PhysicsTestContext, id: BodyID, translation: Vec3, hard_skin_all: bool) {
    c.step(id, |body| {
        let transform = body.get_center_of_mass_transform();
        let joints = [Mat44::translation(translation)];
        body.get_soft_body_mut().unwrap().skin_vertices(transform, &joints, hard_skin_all).unwrap();
    });
}

fn position(vertex: &SoftBodySharedSettingsVertex) -> Vec3 {
    vertex.position.into()
}

/// The distance between two vertices.
fn get_distance(body: BodyRef, vertex1: u32, vertex2: u32) -> f32 {
    (get_vertex_position(body, vertex2) - get_vertex_position(body, vertex1)).length() as f32
}

// CPP: SoftBodyTests::TestBendConstraint
#[test]
fn bend_constraint() {
    // Possible values for x3
    for x3 in [
        Vec3::new(0.0, 0.0, 1.0),   // forming a flat plane
        Vec3::new(0.0, 0.0, -1.0),  // overlapping
        Vec3::new(0.0, 1.0, 0.0),   // 90 degrees concave
        Vec3::new(0.0, -1.0, 0.0),  // 90 degrees convex
        Vec3::new(0.0, 1.0, 1.0),   // 45 degrees concave
        Vec3::new(0.0, -1.0, -1.0), // 135 degrees convex
    ] {
        let c = PhysicsTestContext::default();

        // Two triangles with a shared edge. x3 is free, the rest is locked
        //    x2
        //  e1/  \e3
        //   /    \
        // x0----x1
        //  \ e0 /
        // e2\  /e4
        //    x3
        let mut settings = SoftBodySharedSettings::default();
        settings.vertices.push(vertex(-1.0, 0.0, 0.0, 0.0));
        settings.vertices.push(vertex(1.0, 0.0, 0.0, 0.0));
        settings.vertices.push(vertex(0.0, 0.0, -1.0, 0.0));
        settings.vertices.push(vertex(x3.get_x(), x3.get_y(), x3.get_z(), 1.0));
        settings.add_face(Face::new(0, 1, 2, 0));
        settings.add_face(Face::new(0, 3, 1, 0));

        // Edge and dihedral constraints
        let attributes = VertexAttributes { shear_compliance: f32::MAX, bend_compliance: 0.0, ..Default::default() };
        settings.create_constraints(&[attributes], EBendType::Dihedral, 8.0_f32.to_radians()).unwrap();
        settings.optimize().unwrap();
        let body = add_soft_body(&c, &Arc::new(settings), RVec3::zero(), |s| {
            s.gravity_factor = 0.0;
            s.allow_sleeping = false;
            s.update_position = false;
        });

        // 4 angles, to see if there are singularities: the dot product between the triangles is the same for 2 of them
        for angle in [0.0_f32, 90.0, 180.0, 270.0] {
            let perturbed = 0.5 * (Mat44::rotation_x(angle.to_radians()) * x3);
            change_motion(&c, body, |mp| mp.get_vertex_mut(3).position = perturbed);
            c.simulate(0.25, || {});
            // It returns to the original position
            assert_approx!(motion(&c, body).get_vertex(3).position, x3, 1.0e-3);
        }
    }
}

// CPP: SoftBodyTests::TestApplyForce
#[test]
fn apply_force() {
    let c = PhysicsTestContext::default();
    let bi = c.system.get_body_interface();

    // Soft body cube
    let cube = Arc::new(SoftBodySharedSettings::create_cube(6, 0.2).unwrap());
    let sb_id = add_soft_body(&c, &cube, RVec3::zero(), |s| {
        s.gravity_factor = 0.0;
        s.linear_damping = 0.0;
    });
    const MASS: f32 = 216.0; // 6 * 6 * 6 * 1 kg
    assert_approx!(c.read(sb_id, |body| body.get_inverse_mass()), 1.0 / MASS);

    // Rigid body cube of the same size and mass
    let rb_box_pos = RVec3::new(0.0, 2.0, 0.0);
    let shape = BoxShape::new(Vec3::replicate(0.5), DEFAULT_CONVEX_RADIUS, None).unwrap();
    let mut settings =
        BodyCreationSettings::new(shape, rb_box_pos, Quat::identity(), EMotionType::Dynamic, layers::MOVING);
    settings.gravity_factor = 0.0;
    settings.linear_damping = 0.0;
    settings.override_mass_properties = EOverrideMassProperties::CalculateInertia;
    settings.mass_properties_override.mass = MASS;
    let rb_id = c.create_body(&settings, EActivation::Activate);

    // 3 seconds with the same force
    const NUM_STEPS: u32 = 180;
    let force = Vec3::new(10000.0, 0.0, 0.0);
    for _ in 0..NUM_STEPS {
        bi.add_force(sb_id, force, EActivation::Activate);
        bi.add_force(rb_id, force, EActivation::Activate);
        c.simulate_single_step();
    }

    // The rigid body moved as expected
    let total_time = NUM_STEPS as f32 * c.get_step_delta_time();
    let acceleration = force / MASS;
    let expected_pos = c.predict_position(rb_box_pos, Vec3::zero(), acceleration, total_time);
    assert_approx!(bi.get_position(rb_id), expected_pos);
    let expected_vel = acceleration * total_time;
    assert_approx!(bi.get_linear_velocity(rb_id), expected_vel, 1.0e-3);
    assert_approx!(bi.get_angular_velocity(rb_id), Vec3::zero());

    // The soft body moved within 1% of that
    let expected_pos_sb = expected_pos - rb_box_pos;
    #[cfg_attr(not(feature = "double-precision"), expect(clippy::unnecessary_cast))]
    let length = expected_pos_sb.length() as f32;
    assert_approx!(bi.get_position(sb_id), expected_pos_sb, 0.01 * length);
    assert_approx!(bi.get_linear_velocity(sb_id), expected_vel, 2.0e-3);
    assert_approx!(bi.get_angular_velocity(sb_id), Vec3::zero(), 0.01);
}

// CPP: SoftBodyTests::TestLRAConstraints
#[test]
fn lra_constraints() {
    const NUM_X: u32 = 5;
    const NUM_Z: u32 = 10;
    const SPACING: f32 = 0.1;
    let create = |lra_type| {
        let inv_mass = |_, z| if z == 0 { 0.0 } else { 1.0 };
        let attributes = VertexAttributes::new(1.0e-2, 1.0e-2, f32::MAX, lra_type, 1.0);
        create_cloth(NUM_X, NUM_Z, SPACING, inv_mass, attributes, EBendType::None)
    };

    // Simulates a hanging cloth and returns the largest distance between the top and the bottom row
    let simulate = |settings: SoftBodySharedSettings| {
        let settings = Arc::new(settings);
        let c = PhysicsTestContext::default();
        let body = add_soft_body(&c, &settings, RVec3::zero(), |s| {
            s.rotation = Quat::rotation(Vec3::axis_x(), 0.5 * PI);
            s.allow_sleeping = false;
        });
        c.simulate(2.0, || {});

        c.read(body, |body| {
            for lra in &settings.lra_constraints {
                assert!(get_distance(body, lra.vertex[0], lra.vertex[1]) <= lra.max_distance * 1.001);
            }
            let distances = (0..NUM_X).map(|x| get_distance(body, x, x + (NUM_Z - 1) * NUM_X));
            distances.fold(0.0, sse_max)
        })
    };

    // Without LRA constraints a very stretchy cloth stretches a lot
    let rest_length = SPACING * (NUM_Z - 1) as f32;
    let mut settings = create(ELRAType::None);
    assert!(settings.lra_constraints.is_empty());
    settings.optimize().unwrap();
    assert!(simulate(settings) > 1.5 * rest_length);

    for lra_type in [ELRAType::EuclideanDistance, ELRAType::GeodesicDistance] {
        let mut settings = create(lra_type);

        // Each dynamic vertex is attached to the kinematic vertex above it
        assert_eq!(settings.lra_constraints.len() as u32, NUM_X * (NUM_Z - 1));
        for lra in &settings.lra_constraints {
            let [kinematic, dynamic] = lra.vertex;
            assert_eq!(settings.vertices[kinematic as usize].inv_mass, 0.0);
            assert!(settings.vertices[dynamic as usize].inv_mass > 0.0);
            assert_eq!(kinematic, dynamic % NUM_X);
            assert_approx!(lra.max_distance, SPACING * (dynamic / NUM_X) as f32, 1.0e-5);
        }

        // The lengths with a multiplier
        settings.calculate_lra_lengths(1.1).unwrap();
        for lra in &settings.lra_constraints {
            assert_approx!(lra.max_distance, 1.1 * SPACING * (lra.vertex[1] / NUM_X) as f32, 1.0e-5);
        }
        settings.calculate_lra_lengths(1.0).unwrap();

        // With LRA constraints the cloth does not become longer than its rest length
        settings.optimize().unwrap();
        assert!(simulate(settings) <= rest_length * 1.001);
    }
}

// CPP: SoftBodyTests::TestCosseratRods
#[test]
fn cosserat_rods() {
    let mut settings = create_rod_chain();
    let rods = settings.rod_stretch_shear_constraints.clone();

    // The last rod was flipped, so that it points in the same direction as the one before
    assert_eq!(rods[3].vertex, [3, 4]);

    for r in &rods {
        let [v0, v1] = r.vertex.map(|v| &settings.vertices[v as usize]);
        assert_approx!(r.length, 1.0);
        assert_eq!(r.inv_mass, sse_min(v0.inv_mass, v1.inv_mass));

        // The Z axis of the Bishop frame points along the rod
        let tangent = (position(v1) - position(v0)).normalized();
        assert!(r.bishop.is_normalized(1.0e-5));
        assert_approx!(r.bishop.rotate_axis_z(), tangent, 1.0e-5);
    }

    // The first two rods are aligned, so they have the same Bishop frame
    assert_approx!(rods[0].bishop, rods[1].bishop, 1.0e-5);

    // For the bent rod the frame is rotated around the bend axis, so the axis perpendicular to both rods is the same in
    // both frames
    let bend_axis = Vec3::axis_z();
    assert_approx!(rods[1].bishop.conjugated() * bend_axis, rods[2].bishop.conjugated() * bend_axis, 1.0e-5);

    // The rest rotation between rods
    for bt in &settings.rod_bend_twist_constraints {
        let [a, b] = bt.rod.map(|r| rods[r as usize].bishop);
        assert_approx!(bt.omega0, (a.conjugated() * b).normalized(), 1.0e-5);
    }

    // C++ sees the new order of the rods here
    settings.optimize().unwrap();
    let rods = settings.rod_stretch_shear_constraints.clone();

    // The chain under gravity. The first rod is static because its first vertex is
    let c = PhysicsTestContext::default();
    let body = add_soft_body(&c, &Arc::new(settings), RVec3::zero(), |s| {
        s.allow_sleeping = false;
        s.num_iterations = 20;
    });

    // The initial state of the rods is that of the Bishop frames
    let mp = motion(&c, body);
    for (r, rod) in (0..).zip(&rods) {
        assert_approx!(mp.get_rod_rotation(r), rod.bishop);
        assert_eq!(mp.get_rod_angular_velocity(r), Vec3::zero());
    }

    c.simulate(2.0, || {});

    // The bend twist constraints prevent that the chain droops
    assert_approx!(c.read(body, |body| get_vertex_position(body, 4)), RVec3::new(2.0, -2.0, 0.0), 0.1);

    let mp = motion(&c, body);
    let delta = |a: u32, b: u32| mp.get_vertex(b).position - mp.get_vertex(a).position;
    for (r, rod) in (0..).zip(&rods) {
        // Rods keep their length, and their rotation follows the vertices
        let delta = delta(rod.vertex[0], rod.vertex[1]);
        assert_approx!(delta.length(), 1.0, 1.0e-2);
        assert!(mp.get_rod_rotation(r).rotate_axis_z().dot(delta.normalized()) > 0.99);
    }

    // The bend and twist constraints keep the shape of the chain
    assert_approx!(delta(1, 3).length(), SQRT_2, 0.1);
    assert_approx!(delta(2, 4).length(), 2.0, 0.1);
}

// CPP: SoftBodyTests::TestSkinnedConstraints
#[test]
fn skinned_constraints() {
    const MAX_DISTANCE: f32 = 0.1;
    const BACK_STOP_DISTANCE: f32 = 0.05;

    for use_back_stop in [false, true] {
        let c = PhysicsTestContext::default();

        // A cloth with a kinematic first row
        let inv_mass = |_, z| if z == 0 { 0.0 } else { 1.0 };
        let attributes = VertexAttributes::new(1.0e-3, 1.0e-3, f32::MAX, ELRAType::None, 1.0);
        let mut settings = create_cloth(5, 5, 0.2, inv_mass, attributes, EBendType::Distance);

        // Skin all vertices to one joint
        settings.inv_bind_matrices.push(InvBind::new(0, Mat44::identity()));
        for (v, vertex) in (0..).zip(&settings.vertices) {
            let max_distance = if vertex.inv_mass == 0.0 { 0.0 } else { MAX_DISTANCE };
            let back_stop_distance = if use_back_stop { BACK_STOP_DISTANCE } else { f32::MAX };
            let mut skinned = Skinned::new(v, max_distance, back_stop_distance, 40.0);
            skinned.weights[0] = SkinWeight::new(0, 1.0);
            settings.skinned_constraints.push(skinned);
        }
        settings.calculate_skinned_constraint_normals().unwrap();
        settings.optimize().unwrap();

        // Each vertex has faces around it
        assert!(settings.skinned_constraints.iter().all(|s| s.normal_info >> 24 > 0));

        let settings = Arc::new(settings);
        let body = add_soft_body(&c, &settings, RVec3::zero(), |s| {
            s.allow_sleeping = false;
            s.update_position = false;
        });
        // The differences with the initial positions
        let deltas = |translation: Vec3| -> Vec<Vec3> {
            let mp = motion(&c, body);
            let pairs = mp.get_vertices().iter().zip(&settings.vertices);
            pairs.map(|(v, s)| v.position - (position(s) + translation)).collect()
        };

        // Displace the vertices and hard skin them back
        change_motion(&c, body, |mp| {
            for v in mp.get_vertices_mut() {
                v.position += Vec3::new(0.0, 1.0, 0.0);
                v.velocity = Vec3::new(1.0, 2.0, 3.0);
            }
        });
        skin(&c, body, Vec3::zero(), true);
        for (v, s) in motion(&c, body).get_vertices().iter().zip(&settings.vertices) {
            assert_eq!(v.position, position(s));
            assert_eq!(v.velocity, Vec3::zero());
        }

        // Let the cloth hang under gravity
        for _ in 0..60 {
            skin(&c, body, Vec3::zero(), false);
            c.simulate_single_step();
        }

        // The maximum distance and the back stop limit the vertices
        let mut min_y = f32::MAX;
        for delta in deltas(Vec3::zero()) {
            assert!(delta.length() <= MAX_DISTANCE + 1.0e-3);
            min_y = sse_min(min_y, delta.get_y());
        }
        if use_back_stop {
            // The back stop is a large sphere below the cloth, which stops the vertices before they are down too far
            assert!(min_y >= -BACK_STOP_DISTANCE - 1.0e-3);
            assert!(min_y < -0.5 * BACK_STOP_DISTANCE);
        } else {
            // Without it the vertices hang lower
            assert!(min_y < -0.9 * MAX_DISTANCE);
        }

        // Move the joint up: the cloth follows
        let translation = Vec3::new(0.0, 1.0, 0.0);
        for i in 1..=60 {
            skin(&c, body, translation * sse_min(1.0, i as f32 / 30.0), false);
            c.simulate_single_step();
        }
        for (delta, s) in deltas(translation).into_iter().zip(&settings.vertices) {
            assert!(delta.length() <= if s.inv_mass == 0.0 { 1.0e-5 } else { MAX_DISTANCE + 1.0e-3 });
        }

        // With a multiplier of 0 for the maximum distance all vertices are hard skinned
        change_motion(&c, body, |mp| mp.set_skinned_max_distance_multiplier(0.0));
        assert_eq!(motion(&c, body).get_skinned_max_distance_multiplier(), 0.0);
        skin(&c, body, translation, false);
        c.simulate_single_step();
        assert!(deltas(translation).iter().all(|delta| delta.length() <= 1.0e-5));
        change_motion(&c, body, |mp| mp.set_skinned_max_distance_multiplier(1.0));

        // Without skin constraints, skinning only moves the kinematic vertices
        change_motion(&c, body, |mp| mp.set_enable_skin_constraints(false));
        let before = motion(&c, body);
        assert!(!before.get_enable_skin_constraints());
        let translation2 = Vec3::new(0.0, 2.0, 0.0);
        skin(&c, body, translation2, false);
        let after = motion(&c, body);
        for ((after, before), s) in after.get_vertices().iter().zip(before.get_vertices()).zip(&settings.vertices) {
            let expected = if s.inv_mass == 0.0 { position(s) + translation2 } else { before.position };
            assert_eq!(after.position, expected);
        }
    }
}

// CPP: SoftBodyTests::TestPressure
#[test]
fn pressure() {
    let c = PhysicsTestContext::default();
    c.zero_gravity();

    // A cube without volume constraints and with soft edges
    let mut cube = SoftBodySharedSettings::create_cube(5, 0.25).unwrap();
    cube.volume_constraints.clear();
    cube.edge_constraints.iter_mut().for_each(|e| e.compliance = 1.0e-4);
    cube.optimize().unwrap();
    let cube = Arc::new(cube);

    let bodies = [(0.0, 0.0), (3.0, 1000.0)].map(|(x, pressure)| {
        let body = add_soft_body(&c, &cube, RVec3::new(x, 0.0, 0.0), |s| {
            s.allow_sleeping = false;
            s.pressure = pressure;
        });
        assert_approx!(motion(&c, body).get_volume(), 1.0, 1.0e-5);
        body
    });

    c.simulate(1.0, || {});

    // The volume only increases with pressure
    let [without, with] = bodies.map(|body| motion(&c, body).get_volume());
    assert_approx!(without, 1.0, 1.0e-3);
    assert!(with > 1.05);
}

// CPP: SoftBodyTests::TestSharedSettingsSaveRestore
#[test]
fn shared_settings_save_restore() {
    let mut settings = create_settings_with_all_constraint_types();
    assert!(!settings.edge_constraints.is_empty());
    assert!(!settings.dihedral_bend_constraints.is_empty());
    assert!(!settings.volume_constraints.is_empty());
    assert!(!settings.skinned_constraints.is_empty());
    assert!(!settings.lra_constraints.is_empty());
    assert!(!settings.rod_stretch_shear_constraints.is_empty());
    assert!(!settings.rod_bend_twist_constraints.is_empty());

    // A clone is the same
    check_settings_equal(&settings, &settings.clone());

    // So is the result of save and restore
    let mut data = Vec::new();
    settings.save_binary_state(&mut data).unwrap();
    let mut restored = SoftBodySharedSettings::default();
    restored.restore_binary_state(&mut StreamIn::without_factory(&mut &data[..])).unwrap();
    check_settings_equal(&settings, &restored);

    // With materials. The same settings are stored once
    settings.materials = vec![Some(Arc::new(PhysicsMaterialBase))];
    let settings = Arc::new(settings);
    let mut data = Vec::new();
    let (mut settings_map, mut material_map) = (SharedSettingsToIDMap::default(), MaterialToIDMap::default());
    settings.save_with_materials(&mut data, &mut settings_map, &mut material_map).unwrap();
    settings.save_with_materials(&mut data, &mut settings_map, &mut material_map).unwrap();
    assert_eq!((settings_map.len(), material_map.len()), (1, 1));

    let mut data = &data[..];
    let mut factory = Factory::default();
    assert!(factory.register(PhysicsMaterialBase::RTTI));
    let mut stream = StreamIn::new(&mut data, &factory);
    let (mut id_to_settings, mut id_to_material) = (IDToSharedSettingsMap::default(), IDToMaterialMap::default());
    let mut restore =
        || SoftBodySharedSettings::restore_with_materials(&mut stream, &mut id_to_settings, &mut id_to_material);
    let result1 = restore().unwrap().unwrap();
    let result2 = restore().unwrap().unwrap();
    assert!(Arc::ptr_eq(&result1, &result2));
    check_settings_equal(&settings, &result1);
    assert_eq!(result1.materials.len(), 1);
    assert!(result1.materials[0].is_some());

    // After the end it fails
    assert!(restore().is_err());

    // The original and the restored settings give the same simulation. This also checks the private data
    let [first, second] = [settings, Arc::new(restored)].map(|settings| {
        let c = PhysicsTestContext::default();
        let body = add_soft_body(&c, &settings, RVec3::zero(), |s| s.allow_sleeping = false);
        skin(&c, body, Vec3::zero(), true);
        c.simulate(0.5, || {});
        motion(&c, body).get_vertices().iter().map(|v| v.position).collect::<Vec<_>>()
    });
    assert!(first.iter().all(|position| !position.is_nan()));
    assert_eq!(first, second);
}

// CPP: SoftBodyTests::TestSoftBodySaveRestoreState
#[test]
fn soft_body_save_restore_state() {
    let c = PhysicsTestContext::default();

    // A soft body with all constraint types and a chain of rods
    let mut chain = create_rod_chain();
    chain.optimize().unwrap();
    let bodies = [(0.0, create_settings_with_all_constraint_types()), (5.0, chain)].map(|(x, settings)| {
        add_soft_body(&c, &Arc::new(settings), RVec3::new(x, 0.0, 0.0), |s| s.allow_sleeping = false)
    });
    let skin = |step: u32| skin(&c, bodies[0], Vec3::new(0.0, 0.01 * step as f32, 0.0), step == 0);
    skin(0);

    // Simulate a bit and save the state
    for i in 0..10 {
        skin(i);
        c.simulate_single_step();
    }
    let mut state = StateRecorder::default();
    c.system.save_state(&mut state, EStateRecorderState::ALL, None).unwrap();

    // Simulate more and record the result
    let simulate_and_record = || {
        for i in 10..30 {
            skin(i);
            c.simulate_single_step();
        }
        let mut result = Vec::new();
        for body in bodies {
            let mp = motion(&c, body);
            result.extend(mp.get_vertices().iter().flat_map(|v| [v.position, v.velocity]));
            for r in 0..mp.get_settings().rod_stretch_shear_constraints.len() as u32 {
                result.extend([mp.get_rod_rotation(r).get_xyz(), mp.get_rod_angular_velocity(r)]);
            }
        }
        result
    };
    let expected = simulate_and_record();

    // After a restore the same simulation gives the same result
    c.system.restore_state(&mut state, None).unwrap();
    assert_eq!(simulate_and_record(), expected);
}

/// `LoggingSoftBodyContactListener.h`: the other bodies of the calls.
#[derive(Default)]
struct Listener {
    validated: Mutex<Vec<BodyID>>,
    added: Mutex<Vec<BodyID>>,
}

impl SoftBodyContactListener for Listener {
    fn on_soft_body_contact_validate(
        &self,
        _: Option<StepContext>,
        _: BodyRef,
        other_body: BodyRef,
        _: &mut SoftBodyContactSettings,
    ) -> SoftBodyValidateResult {
        self.validated.lock().unwrap().push(other_body.get_id());
        SoftBodyValidateResult::AcceptContact
    }

    fn on_soft_body_contact_added(&self, _: Option<StepContext>, _: BodyRef, manifold: &SoftBodyManifold) {
        let mut added = self.added.lock().unwrap();
        let contacts = manifold.get_vertices().iter().filter(|v| manifold.has_contact(v));
        added.extend(contacts.map(|v| manifold.get_contact_body_id(v)));
        added.extend((0..manifold.get_num_sensor_contacts()).map(|i| manifold.get_sensor_contact_body_id(i)));
    }
}

// CPP: SoftBodyTests::TestSoftBodyVsSensor
#[test]
fn soft_body_vs_sensor() {
    let c = PhysicsTestContext::default();
    c.zero_gravity();
    let listener = Arc::new(Listener::default());
    c.system.set_soft_body_contact_listener(Some(listener.clone()));

    // A cube around the origin, spans [-0.5, 0.5]
    let cube = Arc::new(SoftBodySharedSettings::create_cube(5, 0.25).unwrap());
    let soft_body = add_soft_body(&c, &cube, RVec3::zero(), |s| s.allow_sleeping = false);

    let add_sensor = |shape: Shape, x| {
        let position = RVec3::new(x, 0.0, 0.0);
        let mut settings =
            BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Static, layers::SENSOR);
        settings.is_sensor = true;
        c.create_body(&settings, EActivation::DontActivate)
    };
    // One sensor overlaps the soft body. The bounding box of the other does too, but it contains no vertices
    let sensor = add_sensor(BoxShape::new(Vec3::replicate(0.3), DEFAULT_CONVEX_RADIUS, None).unwrap().into(), 0.5);
    let sensor2 = add_sensor(SphereShape::new(0.05, None).unwrap().into(), 0.125);

    c.simulate_single_step();

    // Both were validated, but only the first is in contact
    let validated = listener.validated.lock().unwrap();
    assert!(validated.contains(&sensor) && validated.contains(&sensor2));
    let added = listener.added.lock().unwrap();
    assert!(added.contains(&sensor) && !added.contains(&sensor2));

    // Sensors do not change the soft body
    assert!(motion(&c, soft_body).get_vertices().iter().all(|v| v.velocity == Vec3::zero()));
}

// CPP: SoftBodyTests::TestSoftBodyVsConvexHull
#[test]
fn soft_body_vs_convex_hull() {
    let hull = |scale: f32| {
        let sign = |i: u32, bit: u32| if i & bit != 0 { 1.0 } else { -1.0 };
        let point = |i| scale * (Vec3::new(2.5, 0.25, 2.5) * Vec3::new(sign(i, 1), sign(i, 2), sign(i, 4)));
        ConvexHullShapeSettings::new((0..8).map(point).collect(), DEFAULT_CONVEX_RADIUS, None).create().unwrap()
    };
    let scaled = |x: f32| Shape::from(ScaledShape::new(hull(1.0), Vec3::new(x, 2.0, 2.0)).unwrap());

    // A hull of twice the size, a scaled hull and one that is inside out
    for shape in [hull(2.0), scaled(2.0), scaled(-2.0)] {
        let c = PhysicsTestContext::default();

        // The top of the floor is at Y = 0
        let position = RVec3::new(0.0, -0.5, 0.0);
        let settings =
            BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Static, layers::NON_MOVING);
        c.create_body(&settings, EActivation::DontActivate);

        let cube = Arc::new(SoftBodySharedSettings::create_cube(5, 0.25).unwrap());
        let soft_body = add_soft_body(&c, &cube, RVec3::new(0.0, 1.0, 0.0), |_| {});

        c.simulate(2.0, || {});

        // It rests on the floor
        let num_vertices = cube.vertices.len() as u32;
        let min_y = c.read(soft_body, |body| {
            (0..num_vertices).map(|v| get_vertex_position(body, v).get_y() as f32).fold(f32::MAX, sse_min)
        });
        assert_approx!(min_y, 0.0, 1.0e-5);
    }
}
