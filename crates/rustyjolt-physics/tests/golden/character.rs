// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! See `oracle/src/PhysCharacter.cpp`.

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `RVec3` to `Vec3`

use super::{put, vec3};
use rustyjolt_geometry::{IndexedTriangle, Plane};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_testkit::{Golden, In, Out};
use std::sync::Arc;

/// Object layer 0 is for what does not move and 1 for what moves. The broad phase filter of layer 2 allows less than
/// its pair filter, so that the two can be told apart.
struct Layers;

impl BroadPhaseLayerInterface for Layers {
    fn get_num_broad_phase_layers(&self) -> u32 {
        2
    }

    fn get_broad_phase_layer(&self, layer: ObjectLayer) -> BroadPhaseLayer {
        BroadPhaseLayer(u8::from(layer.0 != 0))
    }
}

impl ObjectVsBroadPhaseLayerFilter for Layers {
    fn should_collide(&self, layer1: ObjectLayer, layer2: BroadPhaseLayer) -> bool {
        layer1.0 == 1 || layer2.0 == u8::from(layer1.0 == 0)
    }
}

impl ObjectLayerPairFilter for Layers {
    fn should_collide(&self, layer1: ObjectLayer, layer2: ObjectLayer) -> bool {
        layer1.0 != 0 || layer2.0 != 0
    }
}

fn quat(i: &mut In) -> Quat {
    let [x, y, z, w] = i.f32s();
    Quat::new(x, y, z, w)
}

fn character_shape(i: &mut In) -> Shape {
    let (kind, radius, height) = (i.u32(), i.f32(), i.f32());
    let capsule = || CapsuleShape::new(height, radius, None).unwrap().into();
    match kind {
        0 => capsule(),
        1 => SphereShape::new(radius, None).unwrap().into(),
        2 => BoxShape::new(Vec3::new(radius, height, radius), DEFAULT_CONVEX_RADIUS, None).unwrap().into(),
        3 => {
            let offset = Vec3::new(0.0, height + radius, 0.0);
            let inner: Shape = capsule();
            RotatedTranslatedShape::new(offset, Quat::identity(), inner).unwrap().into()
        }
        _ => {
            let inner: Shape = SphereShape::new(radius, None).unwrap().into();
            OffsetCenterOfMassShape::new(inner, Vec3::new(0.1, -0.2, 0.05)).unwrap().into()
        }
    }
}

fn moved(offset: Vec3, rotation: Quat, shape: Shape) -> Shape {
    RotatedTranslatedShape::new(offset, rotation, shape).unwrap().into()
}

/// A ground whose top is at the origin of the body.
fn ground_shape(kind: u32, material1: &PhysicsMaterialRef, material2: &PhysicsMaterialRef) -> Shape {
    let material = Some(material1.clone());
    match kind {
        0 => {
            let shape = BoxShape::new(Vec3::new(2.0, 0.5, 2.0), DEFAULT_CONVEX_RADIUS, material).unwrap();
            moved(Vec3::new(0.0, -0.5, 0.0), Quat::identity(), shape.into())
        }
        1 => {
            let shape = SphereShape::new(2.0, material).unwrap();
            moved(Vec3::new(0.0, -2.0, 0.0), Quat::identity(), shape.into())
        }
        2 => {
            let points =
                [[-2, 0, -2], [2, 0, -2], [-2, 0, 2], [2, 0, 2], [-1, -1, -1], [1, -1, -1], [-1, -1, 1], [1, -1, 1]];
            let points = points.map(|[x, y, z]| Vec3::new(x as f32, y as f32, z as f32));
            ConvexHullShapeSettings::new(points.to_vec(), DEFAULT_CONVEX_RADIUS, material).create().unwrap()
        }
        3 => PlaneShape::new(Plane::new(Vec3::axis_y(), 0.0), material, 10.0).unwrap().into(),
        4 => {
            let shape = CapsuleShape::new(1.0, 0.5, material).unwrap();
            let rotation = Quat::rotation(Vec3::axis_z(), 0.5 * std::f32::consts::PI);
            moved(Vec3::new(0.0, -0.5, 0.0), rotation, shape.into())
        }
        _ => {
            let vertices = (0..5).flat_map(|z: i32| (0..5).map(move |x: i32| (x, z)));
            let vertices = vertices.map(|(x, z)| {
                let height = 0.3 * (((3 * x + z * z) % 5) as f32 / 4.0) - 0.15;
                Float3::new((x - 2) as f32, height, (z - 2) as f32)
            });
            let squares = (0..4).flat_map(|z| (0..4).map(move |x| 5 * z + x));
            let triangles = squares.flat_map(|v| {
                [IndexedTriangle::new(v, v + 5, v + 6, 0, 0), IndexedTriangle::new(v, v + 6, v + 1, 1, 0)]
            });
            let materials = vec![material, Some(material2.clone())];
            MeshShapeSettings::from_indexed(vertices.collect(), triangles.collect(), materials).create().unwrap()
        }
    }
}

/// Some ground bodies and a character above them.
struct World {
    system: PhysicsSystem,
    origin: RVec3,
    character: Character,
}

impl World {
    fn new(i: &mut In) -> Self {
        let system = PhysicsSystem::new(PhysicsSystemSettings {
            max_bodies: 8,
            num_body_mutexes: 0,
            max_body_pairs: 64,
            max_contact_constraints: 64,
            broad_phase_layer_interface: Arc::new(Layers),
            object_vs_broad_phase_layer_filter: Arc::new(Layers),
            object_layer_pair_filter: Arc::new(Layers),
        })
        .unwrap();
        let bodies = system.get_body_interface();

        let up = if i.u32() == 0 { vec3(i) } else { Vec3::axis_y() };
        let max_slope = i.f32();
        let (mut plane_normal, mut plane_constant) = (Vec3::axis_y(), -1.0e10);
        if i.u32() == 0 {
            i.f32(); // The angle
            plane_normal = quat(i) * Vec3::axis_y();
            plane_constant = i.f32();
        }
        let far: Real = if i.u32() == 0 { 100_000.0 } else { 0.0 };
        let origin = RVec3::new(far, 0.0, -far);

        let materials: [PhysicsMaterialRef; 4] = std::array::from_fn(|n| {
            Arc::new(PhysicsMaterialSimple { debug_name: n.to_string(), ..Default::default() }) as _
        });

        let twins = i.u32() == 0;
        let num_ground = if twins { 2 } else { i.u32() as usize };
        for n in 0..num_ground {
            let kind = if twins { 0 } else { i.u32() };
            let mut rotation = Quat::identity();
            let mut position = Vec3::new(if n == 0 { -0.5 } else { 0.5 }, 0.0, 0.0);
            if !twins {
                i.u32(); // The kind of the tilt
                i.f32(); // The angle
                i.u32(); // The axis
                rotation = quat(i);
                position = vec3(i);
            }
            let motion = if kind == 3 || kind == 5 { 0 } else { i.u32() };
            let motion_type = [EMotionType::Static, EMotionType::Kinematic, EMotionType::Dynamic][motion as usize];
            let shape = ground_shape(kind, &materials[n], &materials[n + 1]);
            let layer = ObjectLayer(if motion == 0 { 0 } else { 1 });
            let mut settings = BodyCreationSettings::new(shape, origin + position, rotation, motion_type, layer);
            settings.is_sensor = i.u32() == 0;
            settings.user_data = i.u32().into();
            if motion != 0 {
                settings.linear_velocity = vec3(i);
                settings.angular_velocity = vec3(i);
            }
            bodies.create_and_add_body(&settings, EActivation::Activate).unwrap();
        }

        let shape = character_shape(i);
        let enhanced = i.u32() != 0;
        let layer = if i.u32() == 0 { i.u32() as u16 } else { 1 };
        let [mass, friction, gravity_factor] = i.f32s();
        let settings = CharacterSettings {
            base: CharacterBaseSettings {
                up,
                supporting_volume: Plane::new(plane_normal, plane_constant),
                max_slope_angle: max_slope,
                enhanced_internal_edge_removal: enhanced,
                shape: Some(shape),
            },
            layer: ObjectLayer(layer),
            mass,
            friction,
            gravity_factor,
            allowed_dofs: EAllowedDOFs((8 * i.u32() + i.u32()) as u8),
        };
        let position = vec3(i);
        if i.u32() == 0 {
            i.f32(); // The angle
        }
        let rotation = quat(i);
        let user_data = i.u32().into();
        let character = Character::new(&settings, origin + position, rotation, user_data, &system).unwrap();
        if i.u32() != 0 {
            let activation = if i.u32() != 0 { EActivation::Activate } else { EActivation::DontActivate };
            character.add_to_physics_system(&system, activation).unwrap();
        }
        let velocity = vec3(i);
        system
            .get_body_lock_interface()
            .write(character.get_body_id())
            .unwrap()
            .body()
            .as_step()
            .set_linear_velocity(velocity);
        Self { system, origin, character }
    }
}

fn put_r(o: &mut Out, v: RVec3) {
    #[cfg(not(feature = "double-precision"))]
    put(o, v);
    #[cfg(feature = "double-precision")]
    o.f64s(&[v[0], v[1], v[2]]);
}

fn put_ground(o: &mut Out, c: &Character) {
    let id = c.get_ground_body_id().get_index_and_sequence_number();
    o.u32s(&[c.get_ground_state() as u32, id, c.get_ground_sub_shape_id().get_value()]);
    put_r(o, c.get_ground_position());
    put(o, c.get_ground_normal());
    put(o, c.get_ground_velocity());
    o.u64(c.get_ground_user_data());
    o.u32(c.get_ground_material().get_debug_name().as_bytes()[0].into());
}

/// The functions that the character passes on to its body.
fn body(i: &mut In, o: &mut Out) {
    let World { system, origin, mut character } = World::new(i);
    let bodies = system.get_body_interface();
    let id = character.get_body_id();
    for _ in 0..8 {
        if i.u32() == 0 {
            bodies.deactivate_body(id);
        }
        let mut operation = i.u32();
        let activation = if i.u32() != 0 { EActivation::Activate } else { EActivation::DontActivate };
        let a = if i.u32() == 0 { Vec3::zero() } else { vec3(i) };
        let b = vec3(i);
        let rotation = quat(i);
        // As the oracle: C++ asserts when a body that is not added is activated
        if !bodies.is_added(id) && (operation < 4 || operation == 7) {
            operation = 4 + operation % 3;
        }
        match operation {
            0 => character.set_linear_and_angular_velocity(&system, a, b),
            1 => character.set_linear_velocity(&system, a),
            2 => character.add_linear_velocity(&system, a),
            3 => character.add_impulse(&system, a),
            4 => character.set_position_and_rotation(&system, origin + a, rotation, activation),
            5 => character.set_position(&system, origin + a, activation),
            6 => character.set_rotation(&system, rotation, activation),
            7 => character.activate(&system),
            8 => {
                if bodies.is_added(id) {
                    character.remove_from_physics_system(&system);
                } else {
                    character.add_to_physics_system(&system, activation).unwrap();
                }
            }
            9 => {
                character.set_max_slope_angle(a[0].abs());
                character.set_up(rotation * Vec3::axis_y());
                character.set_supporting_volume(Plane::new(b.normalized_or(Vec3::axis_y()), a[1]));
            }
            10 => {
                let layer = ObjectLayer(u8::from(activation == EActivation::Activate).into());
                character.set_layer(&system, layer).unwrap();
            }
            _ => {
                let shape = character_shape(i);
                character.set_shape(&system, shape, b[0]);
            }
        }

        let (position, body_rotation) = character.get_position_and_rotation(&system);
        put_r(o, position);
        put4(o, body_rotation);
        put_r(o, character.get_position(&system));
        put4(o, character.get_rotation(&system));
        put_r(o, character.get_center_of_mass_position(&system));
        put_r(o, character.get_world_transform(&system) * Vec3::new(1.0, 2.0, 3.0));
        put(o, character.get_linear_velocity(&system));
        put(o, bodies.get_angular_velocity(id));
        o.bool(bodies.is_active(id));
        o.bool(bodies.is_added(id));
        o.u32s(&[u32::from(character.get_layer().0), u32::from(bodies.get_object_layer(id).0)]);
        let shape = character.get_transformed_shape(&system);
        put_r(o, shape.shape_position_com);
        put4(o, shape.shape_rotation);
        o.u32(shape.shape.unwrap().get_sub_type() as u32);
        o.f32(character.get_cos_max_slope_angle());
        put(o, character.get_up());
        o.bool(character.is_slope_too_steep(b.normalized_or(Vec3::axis_y())));
        put(o, character.get_supporting_volume().get_normal());
        o.f32(character.get_supporting_volume().get_constant());
    }
}

fn put4(o: &mut Out, q: Quat) {
    let v = q.get_xyzw();
    o.f32s(&[v[0], v[1], v[2], v[3]]);
}

#[test]
fn character() {
    let g = Golden::load("phys.character");
    g.check("body", body);
    g.check("ground", |i, o| {
        let World { system, mut character, .. } = World::new(i);
        let max_separation = i.f32();
        character.post_simulation(&system, max_separation);
        put_ground(o, &character);

        // A supporting volume with the ground point exactly on its plane
        if i.u32() == 0 {
            let normal = vec3(i);
            let (position, rotation) = character.get_position_and_rotation(&system);
            let inverse = RMat44::inverse_rotation_translation(rotation, position);
            let local = Vec3::from(inverse * character.get_ground_position());
            character.set_supporting_volume(Plane::new(normal, -local.dot(normal)));
            character.post_simulation(&system, max_separation);
            put_ground(o, &character);
        }

        let s = character.get_character_settings(&system).unwrap();
        put(o, s.base.up);
        put(o, s.base.supporting_volume.get_normal());
        o.f32s(&[s.base.supporting_volume.get_constant(), s.base.max_slope_angle]);
        o.bool(s.base.enhanced_internal_edge_removal);
        o.u32(u32::from(s.layer.0));
        o.f32s(&[s.mass, s.friction, s.gravity_factor]);
        o.u32s(&[s.allowed_dofs.0.into(), s.base.shape.unwrap().get_sub_type() as u32]);

        let layer = i.u32();
        if layer < 3 {
            character.set_layer(&system, ObjectLayer(layer as u16)).unwrap();
        }

        let shape = character_shape(i);
        let max_penetration = match i.u32() {
            0 => f32::MAX,
            1 => 0.0,
            _ => i.f32(),
        };
        o.bool(character.set_shape(&system, shape, max_penetration));
        put_r(o, character.get_position(&system));
        put_r(o, character.get_center_of_mass_position(&system));
        o.u32(character.get_shape().get_sub_type() as u32);
        character.post_simulation(&system, max_separation);
        put_ground(o, &character);

        // The smallest limit that `set_shape` accepts is the depth of the deepest hit, or close to -1 without one
        let other = character_shape(i);
        let current = character.get_shape().clone();
        let (mut refused, mut accepted) = (-1.0_f32, 10.0_f32);
        for _ in 0..60 {
            let limit = 0.5 * (refused + accepted);
            if limit == refused || limit == accepted {
                break;
            }
            if character.set_shape(&system, other.clone(), limit) {
                accepted = limit;
                character.set_shape(&system, current.clone(), f32::MAX);
            } else {
                refused = limit;
            }
        }
        o.f32(accepted);
        character.destroy(&system);
        assert_eq!(system.get_num_bodies() as usize, system.get_bodies().len());
    });
    g.check("collision", |i, o| {
        let World { system, origin, character } = World::new(i);
        let shape = character_shape(i);
        let position = vec3(i);
        let rotation = quat(i);
        let movement = vec3(i);
        let max_separation = i.f32();
        let base_offset = vec3(i);
        let mut collector =
            AllHitCollisionCollector::<CollideShapeResult, CollisionCollectorTraitsCollideShape>::default();
        let (position, base) = (origin + position, origin + base_offset);
        character.check_collision(&system, position, rotation, movement, max_separation, &shape, base, &mut collector);
        o.u32(collector.hits.len() as u32);
        for hit in &collector.hits {
            o.u32s(&[hit.body_id2.get_index_and_sequence_number(), hit.sub_shape_id2.get_value()]);
            put(o, hit.contact_point_on1);
            put(o, hit.contact_point_on2);
            put(o, hit.penetration_axis);
            o.f32(hit.penetration_depth);
        }
    });
}
