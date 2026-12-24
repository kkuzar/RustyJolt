// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Compares the search with C++, see `oracle/src/PhysSoftBodyCollide.cpp`. A unit test, because the search is private.

use super::*;
use crate::soft_body::shared_settings::UpdateGroup;
use crate::soft_body::{SoftBodyCreationSettings, SoftBodySharedSettings, SoftBodySharedSettingsVertex};
use rustyjolt_geometry::{Plane, Triangle};
use rustyjolt_math::{Float3, Quat, RVec3};
use rustyjolt_stream::{binary_state, rtti};
use rustyjolt_testkit::{Golden, In, Out};
use std::sync::{Arc, Mutex};

/// Two broad phase layers; the object layers 0 to 2 use a table of 9 bits.
struct Layers {
    vs_broad_phase: u32,
    pairs: u32,
}

impl BroadPhaseLayerInterface for Layers {
    fn get_num_broad_phase_layers(&self) -> u32 {
        2
    }

    fn get_broad_phase_layer(&self, layer: ObjectLayer) -> BroadPhaseLayer {
        BroadPhaseLayer((layer.0 % 2) as u8)
    }
}

impl ObjectVsBroadPhaseLayerFilter for Layers {
    fn should_collide(&self, layer: ObjectLayer, broad_phase: BroadPhaseLayer) -> bool {
        (self.vs_broad_phase >> (2 * layer.0 as usize + usize::from(broad_phase.0))) & 1 != 0
    }
}

impl ObjectLayerPairFilter for Layers {
    fn should_collide(&self, a: ObjectLayer, b: ObjectLayer) -> bool {
        (self.pairs >> (3 * a.0 as usize + b.0 as usize)) & 1 != 0
    }
}

/// What the listener does with a body.
#[derive(Clone, Copy, Default)]
struct Mode {
    mode: i32,
    scale1: f32,
    scale2: f32,
    inertia_scale2: f32,
}

struct Listener {
    modes: Vec<Mode>,
    log: Mutex<Vec<u32>>,
}

impl SoftBodyContactListener for Listener {
    fn on_soft_body_contact_validate(
        &self,
        context: Option<StepContext>,
        soft_body: BodyRef,
        other_body: BodyRef,
        settings: &mut SoftBodyContactSettings,
    ) -> SoftBodyValidateResult {
        assert!(context.is_none());
        let ids = [soft_body, other_body].map(|b| b.get_id().get_index_and_sequence_number());
        self.log.lock().unwrap().extend([ids[0], ids[1], settings.is_sensor.into()]);
        let mode = self.modes[other_body.get_user_data() as usize];
        match mode.mode {
            1 => (settings.inv_mass_scale2, settings.inv_inertia_scale2) = (mode.scale2, mode.inertia_scale2),
            2 => settings.inv_mass_scale1 = mode.scale1,
            3 => settings.inv_mass_scale2 = 0.0,
            4 => settings.inv_mass_scale1 = 0.0,
            5 => settings.is_sensor = !settings.is_sensor,
            6 => return SoftBodyValidateResult::RejectContact,
            7 => {
                (settings.inv_mass_scale1, settings.inv_mass_scale2) = (0.0, 0.0);
                settings.inv_inertia_scale2 = mode.inertia_scale2;
            }
            _ => {}
        }
        SoftBodyValidateResult::AcceptContact
    }
}

/// A filter that is not symmetric, to see the order of the two groups.
#[derive(Default)]
struct OrderFilter;

rtti!(OrderFilter, "OrderFilter": dyn GroupFilter);
binary_state!(OrderFilter {});

impl GroupFilter for OrderFilter {
    fn can_collide(&self, group1: &CollisionGroup, group2: &CollisionGroup) -> bool {
        !group1.sub_group_id.wrapping_add(group2.sub_group_id.wrapping_mul(2)).is_multiple_of(3)
    }
}

/// Also not symmetric.
fn combine(body1: BodyRef, _: SubShapeID, body2: BodyRef, _: SubShapeID) -> f32 {
    body1.get_friction() + 2.0 * body2.get_restitution()
}

fn combine_restitution(body1: BodyRef, _: SubShapeID, body2: BodyRef, _: SubShapeID) -> f32 {
    body1.get_restitution() + 3.0 * body2.get_friction()
}

/// Rejects shapes by the user data of the body and of the shape.
struct Filter {
    modulus: u64,
    log: Mutex<Vec<u32>>,
}

impl SimShapeFilter for Filter {
    fn should_collide(
        &self,
        body1: BodyRef,
        shape1: &Shape,
        id1: SubShapeID,
        body2: BodyRef,
        shape2: &Shape,
        id2: SubShapeID,
    ) -> bool {
        self.log.lock().unwrap().extend([
            body1.get_id().get_index_and_sequence_number(),
            shape1.get_sub_type() as u32,
            id1.get_value(),
            body2.get_id().get_index_and_sequence_number(),
            shape2.get_sub_type() as u32,
            id2.get_value(),
        ]);
        !(shape2.get_user_data() + body2.get_user_data()).is_multiple_of(self.modulus)
    }
}

fn int(i: &mut In, min: i32, max: i32) -> i32 {
    let value = i.i32();
    assert!((min..=max).contains(&value), "the oracle draws other values");
    value
}

fn vec3(i: &mut In) -> Vec3 {
    let [x, y, z] = i.f32s();
    Vec3::new(x, y, z)
}

fn quat(i: &mut In) -> Quat {
    let [x, y, z, w] = i.f32s();
    Quat::new(x, y, z, w)
}

/// The shape, and if only a static body can have it.
fn shape(i: &mut In) -> (Shape, bool) {
    let mut static_only = false;
    let kind = int(i, 0, 13);
    let shape = match kind {
        0 => SphereShapeSettings::new(i.f32(), None).create(),
        1 => BoxShapeSettings::new(vec3(i), 0.05, None).create(),
        2 => {
            let [half_height, radius] = i.f32s();
            CapsuleShapeSettings::new(half_height, radius, None).create()
        }
        3 => {
            let [half_height, top, bottom] = i.f32s();
            TaperedCapsuleShapeSettings::new(half_height, top, bottom, None).create()
        }
        4 => {
            let [half_height, radius] = i.f32s();
            CylinderShapeSettings::new(half_height, radius, DEFAULT_CONVEX_RADIUS, None).create()
        }
        5 => {
            let [half_height, top, bottom] = i.f32s();
            TaperedCylinderShapeSettings::new(half_height, top, bottom, DEFAULT_CONVEX_RADIUS, None).create()
        }
        6 => {
            let sign = |p: i32, bit: i32| if p & bit != 0 { 1.0 } else { -1.0 };
            let points = (0..8).map(|p| Vec3::new(sign(p, 1), sign(p, 2), sign(p, 4)) * i.f32()).collect();
            ConvexHullShapeSettings::new(points, DEFAULT_CONVEX_RADIUS, None).create()
        }
        7 => {
            static_only = true;
            let (v1, v2, v3) = (vec3(i), vec3(i), vec3(i));
            TriangleShapeSettings::new(v1, v2, v3, 0.0, None).create()
        }
        8 => {
            static_only = true;
            let normal = vec3(i);
            PlaneShapeSettings::new(Plane::new(normal, i.f32()), None, 5.0).create()
        }
        9 => {
            static_only = true;
            let h: [f32; 9] = i.f32s();
            let at = |x: usize, z: usize| Vec3::new((x as f32 - 1.0) * 2.0, h[3 * z + x], (z as f32 - 1.0) * 2.0);
            let mut triangles = Vec::new();
            for x in 0..2 {
                for z in 0..2 {
                    triangles.push(Triangle::new(at(x, z), at(x, z + 1), at(x + 1, z + 1), 0, 0));
                    triangles.push(Triangle::new(at(x, z), at(x + 1, z + 1), at(x + 1, z), 0, 0));
                }
            }
            MeshShapeSettings::new(&triangles, Vec::new()).create()
        }
        10 => {
            let (half_extent, scale) = (vec3(i), vec3(i));
            let inner = BoxShapeSettings::new(half_extent, 0.05, None).create().unwrap();
            ScaledShapeSettings::new(inner, scale).create()
        }
        11 => {
            let (position, rotation) = (vec3(i), quat(i));
            let inner = CapsuleShapeSettings::new(0.5, 0.4, None).create().unwrap();
            RotatedTranslatedShapeSettings::new(position, rotation, inner).create()
        }
        12 => {
            let offset = vec3(i);
            let inner = SphereShapeSettings::new(i.f32(), None).create().unwrap();
            OffsetCenterOfMassShapeSettings::new(offset, inner).create()
        }
        _ => {
            static_only = true;
            EmptyShapeSettings::new(Vec3::zero()).create()
        }
    };
    // The inner shapes keep the user data 0
    let shape = shape.unwrap();
    shape.set_user_data(int(i, 0, 7) as u64);
    (shape, static_only)
}

/// `sCompound` of the oracle.
fn compound(i: &mut In) -> (Shape, bool) {
    let mut compound = StaticCompoundShapeSettings::default();
    for _ in 0..int(i, 2, 6) {
        let position = vec3(i);
        let sphere = SphereShapeSettings::new(i.f32(), None).create().unwrap();
        compound.base.add_shape(position, Quat::identity(), sphere, 0);
    }
    let shape = compound.create().unwrap();
    shape.set_user_data(int(i, 0, 7) as u64);
    (shape, false)
}

/// `sHeightFieldOrMutable` of the oracle.
fn height_field_or_mutable(i: &mut In) -> (Shape, bool) {
    let static_only = int(i, 0, 1) == 0;
    let shape = if static_only {
        let n = int(i, 4, 7) as u32;
        let sample = |i: &mut In| if int(i, 0, 11) == 0 { HeightFieldShape::NO_COLLISION_VALUE } else { i.f32() };
        let samples = (0..n * n).map(|_| sample(i)).collect();
        let scale = vec3(i);
        let offset = -0.5 * (n - 1) as f32;
        let offset = Vec3::new(offset, 0.0, offset) * scale;
        let mut settings = HeightFieldShapeSettings::new(samples, offset, scale, n, Vec::new(), Vec::new());
        settings.block_size = 2;
        settings.create().unwrap()
    } else {
        let mut settings = MutableCompoundShapeSettings::default();
        for _ in 0..4 {
            let (position, half_extent) = (vec3(i), vec3(i));
            let rotation = quat(i);
            let shape = BoxShapeSettings::new(half_extent, 0.05, None).create().unwrap();
            settings.base.add_shape(position, rotation, shape, 0);
        }
        let shape = settings.create().unwrap();
        let compound = shape.as_mutable_compound().unwrap();
        let position = vec3(i);
        compound.modify_shape(1, position, quat(i), None).unwrap();
        compound.remove_shape(0).unwrap();
        shape
    };
    shape.set_user_data(int(i, 0, 7) as u64);
    (shape, static_only)
}

fn mat44(o: &mut Out, m: Mat44) {
    (0..4).for_each(|c| (0..4).for_each(|r| o.f32(m[(r, c)])));
}

fn push3(o: &mut Out, v: Vec3) {
    o.f32s(&[v.get_x(), v.get_y(), v.get_z()]);
}

fn leaves(o: &mut Out, shapes: &[LeafShape]) {
    o.u32(shapes.len() as u32);
    for leaf in shapes {
        mat44(o, leaf.transform);
        push3(o, leaf.scale);
        o.u32(leaf.shape.get_sub_type() as u32);
        o.u32(leaf.shape.get_user_data() as u32);
    }
}

fn collide(i: &mut In, o: &mut Out, dense: bool, in_compounds: bool, shape: fn(&mut In) -> (Shape, bool)) {
    let vs_broad_phase = if int(i, 0, 3) == 0 { int(i, 0, 63) } else { 63 } as u32;
    let pairs = if int(i, 0, 3) == 0 { int(i, 0, 511) } else { 511 } as u32;
    let layers = Arc::new(Layers { vs_broad_phase, pairs });
    let system = PhysicsSystem::new(PhysicsSystemSettings {
        max_bodies: 64,
        num_body_mutexes: 0,
        max_body_pairs: 64,
        max_contact_constraints: 64,
        broad_phase_layer_interface: layers.clone(),
        object_vs_broad_phase_layer_filter: layers.clone(),
        object_layer_pair_filter: layers,
    })
    .unwrap();
    let bodies = system.get_body_interface();
    if int(i, 0, 1) != 0 {
        system.set_combine_friction(combine);
        system.set_combine_restitution(combine_restitution);
    }
    let order_filter: Arc<dyn GroupFilter> = Arc::new(OrderFilter);

    let mut table = GroupFilterTable::new(4);
    let disabled = int(i, 0, 63);
    let pairs_of_groups = (1..4).flat_map(|a| (0..a).map(move |b| (a, b)));
    for ((a, b), bit) in pairs_of_groups.zip(0..) {
        if (disabled >> bit) & 1 != 0 {
            table.disable_collision(a, b);
        }
    }
    let table: Arc<dyn GroupFilter> = Arc::new(table);
    let group = |i: &mut In, group: &mut CollisionGroup| {
        if int(i, 0, if dense { 0 } else { 2 }) == 0 {
            let (id, sub) = (int(i, 0, 1) as u32, int(i, 0, 3) as u32);
            let filter = if int(i, 0, 2) == 0 { &order_filter } else { &table };
            *group = CollisionGroup { group_filter: Some(filter.clone()), group_id: id, sub_group_id: sub };
        }
    };

    let base = if int(i, 0, 3) == 0 { RVec3::new(100_000.0, -100_000.0, 100_000.0) } else { RVec3::zero() };

    let mut shared = SoftBodySharedSettings::default();
    let large = int(i, 0, if dense { 2 } else { 7 }) == 0;
    let num_vertices = if large { int(i, 65, 80) } else { int(i, 2, if dense { 4 } else { 16 }) };
    let all_kinematic = int(i, 0, 5) == 0;
    let first_batch_far = dense || int(i, 0, 1) != 0; // Then only the later batches can touch a body
    for v in 0..num_vertices {
        let mut p = vec3(i);
        if first_batch_far && num_vertices > 64 && v < 64 {
            p += Vec3::replicate(1000.0);
        }
        let mut inv_mass = if int(i, 0, 7) == 0 { 0.0 } else { i.f32() };
        if v == 0 || all_kinematic {
            inv_mass = 0.0; // Then the body has no inertia to decompose
        }
        shared.vertices.push(SoftBodySharedSettingsVertex::new(
            Float3::new(p.get_x(), p.get_y(), p.get_z()),
            Float3::default(),
            inv_mass,
        ));
    }
    shared.update_groups = vec![UpdateGroup::default()]; // As `optimize` without constraints
    let shared = Arc::new(shared);
    let position = vec3(i);
    let rotation = quat(i);
    let layer = ObjectLayer(int(i, 0, 2) as _);
    let mut settings = SoftBodyCreationSettings::new(shared.clone(), base + position, rotation, layer);
    settings.make_rotation_identity = int(i, 0, 1) != 0;
    settings.vertex_radius = if in_compounds || int(i, 0, 1) != 0 { i.f32() } else { 0.0 };
    settings.friction = i.f32();
    settings.restitution = i.f32();
    group(i, &mut settings.collision_group);
    let soft_body = bodies.create_soft_body(&settings).unwrap();
    if int(i, 0, 1) != 0 {
        bodies.add_body(soft_body, EActivation::Activate).unwrap();
    }

    if int(i, 0, 7) == 0 {
        let layer = ObjectLayer(int(i, 0, 2) as _);
        let other = SoftBodyCreationSettings::new(shared, base + position, Quat::identity(), layer);
        bodies.create_and_add_soft_body(&other, EActivation::Activate).unwrap();
    }

    let mut listener = Listener { modes: vec![Mode::default(); 64], log: Mutex::default() };
    let mut ids = Vec::new();
    let num_bodies = match () {
        () if dense => int(i, 8, 12),
        () if int(i, 0, 7) == 0 => int(i, 16, 32),
        () => int(i, 0, 6),
    };
    for b in 0..num_bodies as usize {
        let (shape, static_only) = shape(i);
        let p = vec3(i);
        let q = quat(i);
        let mut motion = [EMotionType::Static, EMotionType::Kinematic, EMotionType::Dynamic][int(i, 0, 2) as usize];
        if static_only {
            motion = EMotionType::Static;
        }
        let layer = ObjectLayer(int(i, 0, 2) as _);
        let mut settings = BodyCreationSettings::new(shape, base + p, q, motion, layer);
        settings.is_sensor = int(i, 0, 3) == 0;
        settings.friction = i.f32();
        settings.restitution = i.f32();
        settings.user_data = b as u64;
        if motion != EMotionType::Static {
            settings.linear_velocity = vec3(i);
            settings.angular_velocity = vec3(i);
            if int(i, 0, 3) == 0 {
                settings.allowed_dofs = EAllowedDOFs(int(i, 1, 63) as u8);
            }
        }
        group(i, &mut settings.collision_group);
        ids.push(bodies.create_and_add_body(&settings, EActivation::Activate).unwrap());

        let mode = int(i, 0, 11);
        let [scale1, scale2, inertia_scale2] = i.f32s();
        listener.modes[b] = Mode { mode, scale1, scale2, inertia_scale2 };
    }
    if int(i, 0, 1) != 0 {
        system.optimize_broad_phase().unwrap();
    }

    for &id in &ids {
        if int(i, 0, 3) == 0 {
            let delta = vec3(i);
            let q = quat(i);
            bodies.set_position_and_rotation(id, bodies.get_position(id) + delta, q, EActivation::DontActivate);
        }
    }

    let locks = system.get_body_lock_interface();
    let (mut motion, center_of_mass_transform, layer) = {
        let lock = locks.read(soft_body).unwrap();
        let body = lock.body();
        let motion = body.get_soft_body().unwrap();
        ((*motion).clone(), body.get_center_of_mass_transform(), body.get_object_layer())
    };
    if int(i, 0, 1) != 0 {
        let delta = vec3(i);
        motion.local_predicted_bounds.translate(delta);
    }

    let filter = Filter { modulus: int(i, 2, 8) as u64, log: Mutex::default() };
    let has_listener = dense || int(i, 0, 2) != 0;
    let has_filter = int(i, 0, 2) == 0;
    let broad_phase_layer_filter = system.get_default_broad_phase_layer_filter(layer);
    let object_layer_filter = system.get_default_layer_filter(layer);
    let search = CollisionSearch {
        context: None,
        center_of_mass_transform,
        broad_phase: system.get_broad_phase_query(),
        broad_phase_layer_filter: &broad_phase_layer_filter,
        object_layer_filter: &object_layer_filter,
        sim_shape_filter: has_filter.then_some(&filter as &dyn SimShapeFilter),
        combine_friction: system.get_combine_friction(),
        combine_restitution: system.get_combine_restitution(),
        listener: has_listener.then_some(&listener as &dyn SoftBodyContactListener),
    };
    let found = determine_colliding_shapes(&search, &motion, &mut |id, f| {
        let ids = [soft_body, id];
        let other = usize::from(id != soft_body);
        let lock = locks.read_multi(&ids[..=other]);
        if let (Some(soft_body), Some(body)) = (lock.body(0), lock.body(other)) {
            f(soft_body, body);
        }
    });

    for log in [&listener.log, &filter.log] {
        let log = log.lock().unwrap();
        o.u32(log.len() as u32);
        o.u32s(&log);
    }

    o.u32(found.shapes.len() as u32);
    for cs in &found.shapes {
        o.u32(cs.body_id.get_index_and_sequence_number());
        mat44(o, cs.center_of_mass_transform);
        leaves(o, &cs.shapes);
        o.u32(cs.motion_type as u32);
        o.f32s(&[cs.friction, cs.restitution, cs.soft_body_inv_mass_scale]);
        o.bool(cs.update_velocities);
        if cs.motion_type == EMotionType::Dynamic {
            o.f32(cs.inv_mass);
            mat44(o, cs.inv_inertia);
            push3(o, cs.linear_velocity);
            push3(o, cs.angular_velocity);
            push3(o, cs.original_linear_velocity);
            push3(o, cs.original_angular_velocity);
        }
    }
    o.u32(found.sensors.len() as u32);
    for cs in &found.sensors {
        o.u32(cs.body_id.get_index_and_sequence_number());
        mat44(o, cs.center_of_mass_transform);
        leaves(o, &cs.shapes);
    }

    let fresh =
        CollideSoftBodyVertex { largest_penetration: -f32::MAX, colliding_shape_index: -1, ..Default::default() };
    let mut planes: Vec<_> = (motion.vertices.iter())
        .map(|v| CollideSoftBodyVertex { position: v.position, inv_mass: v.inv_mass, ..fresh })
        .collect();
    let batch = if int(i, 0, 1) != 0 { 64 } else { int(i, 1, 8) } as usize;
    for vertices in planes.chunks_mut(batch) {
        determine_collision_planes(&found.shapes, vertices);
    }
    for v in &planes {
        push3(o, v.collision_plane.get_normal());
        o.f32s(&[v.collision_plane.get_constant(), v.largest_penetration]);
        o.u32(v.colliding_shape_index as u32);
    }

    for v in &mut motion.vertices {
        if int(i, 0, 7) == 0 {
            v.position = Vec3::new(f32::NAN, v.position.get_y(), v.position.get_z());
        }
    }
    for sensor in &found.sensors {
        o.bool(determine_sensor_collision(sensor, &motion.vertices));
    }
}

#[test]
fn golden_soft_body_collide() {
    let golden = Golden::load("phys.soft_body_collide");
    golden.check("collide", |i, o| collide(i, o, false, false, shape));
    golden.check("dense", |i, o| collide(i, o, true, false, shape));
    golden.check("compounds", |i, o| collide(i, o, false, true, compound));
}

#[test]
fn golden_soft_body_collide_shapes() {
    let golden = Golden::load("phys.soft_body_collide_shapes");
    golden.check("height_fields_and_mutable_compounds", |i, o| {
        collide(i, o, false, false, height_field_or_mutable);
    });
}
