// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Bodies and their settings. See `oracle/src/PhysBody.cpp`.

use super::transformed_shape::{position, probe, put_r, put_transform, put4, quat, shape};
use super::{put, vec3};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_stream::*;
use rustyjolt_testkit::{Golden, In, Out};
use std::sync::Arc;

struct Layers;

impl BroadPhaseLayerInterface for Layers {
    fn get_num_broad_phase_layers(&self) -> u32 {
        4
    }

    fn get_broad_phase_layer(&self, layer: ObjectLayer) -> BroadPhaseLayer {
        BroadPhaseLayer(layer.0 as u8 & 3)
    }
}

fn mass(i: &mut In) -> MassProperties {
    let (size, density) = (vec3(i), i.f32());
    let mut mass = MassProperties::default();
    mass.set_mass_and_inertia_of_solid_box(size, density);
    mass.rotate(Mat44::rotation(quat(i)));
    mass
}

/// All members but the shape.
fn values(i: &mut In) -> BodyCreationSettings {
    let mut s = BodyCreationSettings::default();
    s.position = position(i);
    s.rotation = quat(i);
    s.linear_velocity = vec3(i);
    s.angular_velocity = vec3(i);
    s.user_data = u64::from(i.u32()) << 32 | u64::from(i.u32());
    s.object_layer = ObjectLayer(i.u32() as u16);
    s.collision_group.group_id = i.u32();
    s.collision_group.sub_group_id = i.u32();
    s.motion_type = motion_type(i);
    s.allowed_dofs = match i.u32() {
        0 | 1 => EAllowedDOFs(i.u32() as u8),
        2 => EAllowedDOFs((i.u32() << 3) as u8),
        _ => EAllowedDOFs::ALL,
    };
    let flags = i.u32();
    s.allow_dynamic_or_kinematic = flags & 1 != 0;
    s.is_sensor = flags & 2 != 0;
    s.collide_kinematic_vs_non_dynamic = flags & 4 != 0;
    s.use_manifold_reduction = flags & 8 != 0;
    s.apply_gyroscopic_force = flags & 16 != 0;
    s.motion_quality = if flags & 32 != 0 { EMotionQuality::LinearCast } else { EMotionQuality::Discrete };
    s.enhanced_internal_edge_removal = flags & 64 != 0;
    s.allow_sleeping = flags & 128 != 0;
    s.friction = i.f32();
    s.restitution = i.f32();
    s.linear_damping = i.f32();
    s.angular_damping = i.f32();
    s.max_linear_velocity = i.f32();
    s.max_angular_velocity = i.f32();
    s.gravity_factor = i.f32();
    s.num_velocity_steps_override = i.u32();
    s.num_position_steps_override = i.u32();
    s.override_mass_properties = [
        EOverrideMassProperties::CalculateMassAndInertia,
        EOverrideMassProperties::CalculateInertia,
        EOverrideMassProperties::MassAndInertiaProvided,
    ][i.u32() as usize];
    s.inertia_multiplier = i.f32();
    s.mass_properties_override = mass(i);
    if i.u32() == 0 && s.allowed_dofs.0 & 7 != 0 {
        s.mass_properties_override.inertia = Mat44::zero();
    }
    s
}

fn motion_type(i: &mut In) -> EMotionType {
    [EMotionType::Static, EMotionType::Kinematic, EMotionType::Dynamic][i.u32() as usize]
}

fn settings(i: &mut In) -> BodyCreationSettings {
    let mut s = values(i);
    if i.u32() == 0 {
        s.set_shape(probe(vec3(i)).1);
        s.override_mass_properties = EOverrideMassProperties::MassAndInertiaProvided;
    } else {
        s.set_shape(shape(i).0);
    }
    s
}

fn create(settings: &BodyCreationSettings) -> Body {
    Body::new(settings, &Layers).unwrap()
}

fn dynamic(i: &mut In) -> Body {
    let mut settings = settings(i);
    settings.motion_type = EMotionType::Dynamic;
    create(&settings)
}

fn put_bytes(o: &mut Out, bytes: &[u8]) {
    o.u32(bytes.len() as u32);
    let mut bytes = bytes.to_vec();
    bytes.resize(bytes.len().next_multiple_of(4), 0);
    bytes.as_chunks::<4>().0.iter().for_each(|c| o.u32(u32::from_le_bytes([c[0], c[1], c[2], c[3]])));
}

fn put_state(o: &mut Out, body: &Body) {
    let mut state = StateRecorder::default();
    body.as_ref().save_state(&mut state).unwrap();
    put_bytes(o, state.get_data());
    let bounds = body.as_ref().get_world_space_bounds();
    put(o, bounds.min);
    put(o, bounds.max);
}

fn put_mat(o: &mut Out, m: Mat44) {
    (0..4).for_each(|column| put4(o, m.get_column4(column)));
}

fn put_mass(o: &mut Out, body: &Body) {
    let body = body.as_ref();
    o.f32(body.get_inverse_mass_unchecked());
    put4(o, body.get_inertia_rotation().get_xyzw());
    put_mat(o, body.get_local_space_inverse_inertia_unchecked());
}

fn put_settings(o: &mut Out, settings: &BodyCreationSettings) {
    let mut bytes = Vec::new();
    settings.save_binary_state(&mut bytes).unwrap();
    put_bytes(o, &bytes);
    o.u64(settings.user_data);
}

fn put_velocity(o: &mut Out, body: &Body) {
    put(o, body.as_ref().get_linear_velocity());
    put(o, body.as_ref().get_angular_velocity());
}

fn rotation_step(i: &mut In) -> Vec3 {
    vec3(i) * [1.0, 1.0e-3, 1.0e-7, 1.0e-14, 1.0e-16, 0.0][i.u32() as usize]
}

#[test]
fn motion() {
    let g = Golden::load("physics.motion");
    g.check("create", |i, o| {
        let body = create(&settings(i));
        put_state(o, &body);
        let b = body.as_ref();
        let point = b.get_center_of_mass_position() + vec3(i);
        put_r(o, b.get_position());
        put_transform(o, b.get_world_transform());
        put_transform(o, b.get_center_of_mass_transform());
        put_transform(o, b.get_inverse_center_of_mass_transform());
        put_velocity(o, &body);
        put(o, b.get_point_velocity(point));
        put(o, b.get_world_space_surface_normal(SubShapeID::default(), point));
        o.u32(b.get_broad_phase_layer().0.into());
        let ts = b.get_transformed_shape();
        put_r(o, ts.shape_position_com);
        put4(o, ts.shape_rotation.get_xyzw());
        if b.can_be_kinematic_or_dynamic() {
            put_mass(o, &body);
        }
        if b.is_dynamic() {
            put_mat(o, b.get_inverse_inertia());
            put(o, b.get_inverse_inertia_diagonal());
        }
        let settings = b.get_body_creation_settings();
        put_settings(o, &settings);
        o.bool(settings.get_shape().unwrap().ptr_eq(b.get_shape()));
        let again = create(&settings);
        put_state(o, &again);
        if b.can_be_kinematic_or_dynamic() {
            put_mass(o, &again);
        }
    });
    g.check("inertia", |i, o| {
        let mut body = dynamic(i);
        for _ in 0..2 {
            let (rotation, v) = (quat(i), vec3(i));
            let b = body.as_ref();
            put_mat(o, b.get_inverse_inertia_for_rotation(Mat44::rotation(rotation)));
            put(o, b.multiply_world_space_inverse_inertia_by_vector(rotation, vec3(i)));
            o.u32s(&b.get_linear_dofs_mask().store_int4());
            o.u32s(&b.get_angular_dofs_mask().store_int4());
            put(o, b.lock_translation(v));
            put(o, b.lock_angular(v));

            let mut diagonal = vec3(i);
            diagonal.set_component(i.u32() as usize, 0.0);
            body.as_mut().set_inverse_inertia(diagonal, quat(i));
            body.as_mut().as_step().apply_gyroscopic_force_internal(rotation, i.f32());
            put(o, body.as_ref().get_angular_velocity());
        }
    });
    g.check("steps", |i, o| {
        let mut body = dynamic(i);
        for _ in 0..2 {
            let b = body.as_mut();
            let b = b.as_step();
            b.add_position_step(vec3(i));
            b.add_rotation_step(rotation_step(i));
            b.add_linear_velocity_step(vec3(i));
            b.add_angular_velocity_step(vec3(i));
            put_state(o, &body);
            let b = body.as_mut();
            let b = b.as_step();
            b.sub_position_step(vec3(i));
            b.sub_rotation_step(rotation_step(i));
            b.sub_linear_velocity_step(vec3(i));
            b.sub_angular_velocity_step(vec3(i));
            b.calculate_world_space_bounds_internal();
            put_state(o, &body);
        }
        body.as_mut().as_step().apply_linear_velocity_step(vec3(i));
        body.as_mut().as_step().apply_angular_velocity_step(vec3(i));
        put_velocity(o, &body);
    });
    g.check("forces", |i, o| {
        let mut body = dynamic(i);
        let b = body.as_mut();
        let b = b.as_step();
        let scale = if i.u32() != 0 { 1.0e2 } else { 1.0e5 };
        let com = b.get_center_of_mass_position();
        b.add_force(scale * vec3(i));
        b.add_force_at(scale * vec3(i), com + vec3(i));
        b.add_torque(scale * vec3(i));
        put(o, b.get_accumulated_force());
        put(o, b.get_accumulated_torque());
        for _ in 0..2 {
            let delta_time = if i.u32() != 0 { 1.0 / 60.0 } else { 2.0 };
            b.apply_gyroscopic_force_internal(b.get_rotation(), delta_time);
            put(o, b.get_angular_velocity());
            b.apply_force_torque_and_drag_internal(b.get_rotation(), vec3(i), delta_time);
            put(o, b.get_linear_velocity());
            put(o, b.get_angular_velocity());
        }
        b.add_impulse(scale * vec3(i));
        b.add_impulse_at(scale * vec3(i), com + vec3(i));
        b.add_angular_impulse(scale * vec3(i));
        put_state(o, &body);
        let b = body.as_mut();
        let b = b.as_step();
        b.reset_force();
        put(o, b.get_accumulated_force());
        put(o, b.get_accumulated_torque());
        b.reset_torque();
        put(o, b.get_accumulated_torque());
        b.reset_motion();
        put_state(o, &body);
    });
    g.check("setters", |i, o| {
        let mut body = dynamic(i);
        body.as_mut().as_step().set_linear_velocity_clamped(vec3(i));
        body.as_mut().as_step().set_angular_velocity_clamped(vec3(i));
        put_state(o, &body);
        body.as_mut().as_step().set_max_linear_velocity(5.0);
        body.as_mut().as_step().set_max_angular_velocity(5.0);
        body.as_mut().as_step().clamp_linear_velocity();
        body.as_mut().as_step().clamp_angular_velocity();
        put_state(o, &body);
        body.as_mut().as_step().move_kinematic(position(i), quat(i), i.f32());
        put_state(o, &body);
        let small = Quat::rotation(vec3(i), 0.01);
        let (at, rotation) = (body.as_ref().get_position(), body.as_ref().get_rotation());
        body.as_mut().as_step().move_kinematic(at, (small * rotation).normalized(), i.f32());
        put_state(o, &body);
        if body.as_ref().get_inverse_mass() > 0.0 {
            body.as_mut().scale_to_mass(i.f32());
            put_mass(o, &body);
        }
        body.as_mut().set_position_and_rotation_internal(position(i), quat(i), i.u32() != 0);
        put_state(o, &body);
        body.as_mut().as_step().set_allow_sleeping(i.u32() != 0);
        body.as_mut().update_center_of_mass_internal(vec3(i), false).unwrap();
        put_state(o, &body);
        body.as_mut().set_shape_internal(shape(i).0, i.u32() != 0).unwrap();
        put_state(o, &body);
        put_mass(o, &body);
        body.as_mut().as_step().add_force(Vec3::one());
        body.as_mut().as_step().add_torque(Vec3::one());
        body.as_mut().set_motion_type(motion_type(i));
        put_state(o, &body);
    });
    g.check("members", |i, o| {
        let mut body = dynamic(i);
        let b = body.as_mut();
        let b = b.as_step();
        b.set_user_data(u64::from(i.u32()) << 32 | u64::from(i.u32()));
        b.set_friction(i.f32());
        b.set_restitution(i.f32());
        b.set_linear_damping(i.f32());
        b.set_angular_damping(i.f32());
        b.set_gravity_factor(i.f32());
        body.as_mut().set_num_velocity_steps_override(i.u32());
        body.as_mut().set_num_position_steps_override(i.u32());
        let b = body.as_mut();
        let b = b.as_step();
        let flags = i.u32();
        b.set_is_sensor(flags & 1 != 0);
        b.set_collide_kinematic_vs_non_dynamic(flags & 2 != 0);
        b.set_use_manifold_reduction(flags & 4 != 0);
        b.set_apply_gyroscopic_force(flags & 8 != 0);
        b.set_enhanced_internal_edge_removal(flags & 16 != 0);
        b.set_linear_velocity(vec3(i));
        b.set_angular_velocity(vec3(i));
        put_settings(o, &b.get_body_creation_settings());
        o.bool(b.invalidate_contact_cache_internal());
        o.bool(b.invalidate_contact_cache_internal());
        b.validate_contact_cache_internal();
        o.bool(b.invalidate_contact_cache_internal());

        b.add_force(vec3(i));
        b.add_torque(vec3(i));
        b.reset_motion();
        put_state(o, &body);

        body.as_mut().set_motion_type(EMotionType::Kinematic);
        body.as_mut().set_shape_internal(shape(i).0, true).unwrap();
        put_mass(o, &body);
    });
    g.check("limits", |i, o| {
        let shape = SphereShape::new(1.0, None).unwrap();
        let (position, rotation) = (RVec3::zero(), Quat::identity());
        let mut body =
            create(&BodyCreationSettings::new(shape, position, rotation, EMotionType::Dynamic, ObjectLayer(0)));
        let b = body.as_mut();
        let b = b.as_step();
        b.add_rotation_step(Vec3::new(1.0e-15 * i.f32(), 0.0, 0.0));
        put4(o, b.get_rotation().get_xyzw());
        b.set_linear_velocity(Vec3::new(1.0e-6 * i.f32(), 0.0, 0.0));
        let volume = SubmergedVolume { total_volume: 1.0, submerged_volume: 1.0, ..Default::default() };
        o.bool(b.apply_buoyancy_impulse_volume(&volume, 1.0, 1.0e5, 0.0, Vec3::zero(), Vec3::zero(), 1.0));
        put(o, b.get_linear_velocity());
    });
    g.check("sleep", |i, o| {
        let mut body = dynamic(i);
        let max_movement = i.f32();
        for _ in 0..8 {
            let b = body.as_mut();
            let b = b.as_step();
            b.add_position_step(vec3(i));
            b.add_rotation_step(vec3(i));
            o.bool(b.update_sleep_state_internal(1.0 / 60.0, max_movement, 0.05) == ECanSleep::CanSleep);
        }
        put_state(o, &body);
    });
    g.check("buoyancy", |i, o| {
        let mut settings = values(i);
        settings.set_shape(shape(i).0);
        settings.motion_type = EMotionType::Dynamic;
        settings.allowed_dofs |= EAllowedDOFs::TRANSLATION_X;
        let mut body = create(&settings);
        let b = body.as_mut();
        let b = b.as_step();
        for _ in 0..2 {
            let (surface, normal) = (b.get_center_of_mass_position() + vec3(i), vec3(i));
            let volume = b.get_submerged_volume(surface, normal);
            o.f32s(&[volume.total_volume, volume.submerged_volume]);
            put(o, volume.center_of_buoyancy);
            let [buoyancy, linear_drag, angular_drag] = i.f32s();
            if i.u32() == 0 {
                b.reset_motion();
            }
            let fluid = if i.u32() != 0 { vec3(i) } else { Vec3::zero() };
            let (gravity, time) = (vec3(i), i.f32());
            let result =
                b.apply_buoyancy_impulse(surface, normal, buoyancy, linear_drag, angular_drag, fluid, gravity, time);
            o.bool(result);
            put(o, b.get_linear_velocity());
            put(o, b.get_angular_velocity());
        }
        let dry = SubmergedVolume { total_volume: 1.0, ..Default::default() };
        o.bool(b.apply_buoyancy_impulse_volume(&dry, 1.0, 1.0, 1.0, Vec3::zero(), Vec3::one(), 1.0));
    });
    g.check("restore", |i, o| {
        let mut settings = settings(i);
        let from = create(&settings);
        settings.position = position(i);
        settings.rotation = quat(i);
        (settings.linear_velocity, settings.angular_velocity) = (Vec3::zero(), Vec3::zero());
        settings.allow_sleeping = !settings.allow_sleeping;
        let mut to = create(&settings);
        let mut state = StateRecorder::default();
        from.as_ref().save_state(&mut state).unwrap();
        to.as_mut().restore_state(&mut state).unwrap();
        put_state(o, &to);
    });
}

#[test]
fn body_settings() {
    let g = Golden::load("physics.body_settings");
    g.check("mass_properties", |i, o| {
        let mut s = values(i);
        s.set_shape(shape(i).0);
        o.bool(s.has_mass_properties());
        let mass = s.get_mass_properties().unwrap();
        o.f32(mass.mass);
        put_mat(o, mass.inertia);
    });
    g.check("binary", |i, o| {
        let filter: Arc<dyn GroupFilter> = Arc::new(GroupFilterTable::new(i.u32()));
        let shape = shape(i).0;
        let (with_shapes, with_filters) = (i.u32() != 0, i.u32() != 0);
        let save = |settings: &[BodyCreationSettings]| {
            let (mut shapes, mut materials, mut filters) =
                (ShapeToIDMap::new(), MaterialToIDMap::new(), GroupFilterToIDMap::new());
            let mut bytes = Vec::new();
            for s in settings {
                let (shapes, materials) = (with_shapes.then_some(&mut shapes), with_shapes.then_some(&mut materials));
                s.save_with_children(&mut bytes, shapes, materials, with_filters.then_some(&mut filters)).unwrap();
            }
            bytes
        };
        let settings = [(); 2].map(|()| {
            let mut s = values(i);
            s.set_shape(shape.clone());
            s.collision_group.group_filter = (i.u32() != 0).then(|| filter.clone());
            s
        });
        let bytes = save(&settings);
        put_bytes(o, &bytes);

        let mut factory = Factory::default();
        assert!(factory.register(GroupFilterTable::RTTI));
        let restore = |mut bytes: &[u8]| -> std::io::Result<Vec<BodyCreationSettings>> {
            let mut stream = StreamIn::new(&mut bytes, &factory);
            let (mut shapes, mut materials, mut filters) = Default::default();
            (0..2)
                .map(|_| {
                    BodyCreationSettings::restore_with_children(&mut stream, &mut shapes, &mut materials, &mut filters)
                })
                .collect()
        };
        let restored = restore(&bytes).unwrap();
        if with_shapes {
            assert!(restored[0].get_shape().unwrap().ptr_eq(&restored[1].get_shape().unwrap()));
            assert_eq!(save(&restored), bytes);
        } else {
            assert!(restored[0].get_shape().is_err());
        }
        for length in (0..bytes.len()).step_by(7) {
            assert!(restore(&bytes[..length]).is_err());
        }
    });
    g.check("object_stream", |i, o| {
        let mut s = values(i);
        match i.u32() {
            0 => s.set_shape_settings(Arc::new(SphereShapeSettings::new(i.f32(), None))),
            1 => s.set_shape_settings(Arc::new(BoxShapeSettings::new(vec3(i), DEFAULT_CONVEX_RADIUS, None))),
            _ => (),
        }
        if i.u32() != 0 {
            let mut filter = GroupFilterTable::new(i.u32());
            filter.disable_collision(0, 1);
            s.collision_group.group_filter = Some(Arc::new(filter));
        }
        let mut factory = Factory::default();
        for rtti in
            [BodyCreationSettings::RTTI, GroupFilterTable::RTTI, SphereShapeSettings::RTTI, BoxShapeSettings::RTTI]
        {
            assert!(factory.register(rtti));
        }
        for stream_type in [EStreamType::Text, EStreamType::Binary] {
            let (mut bytes, mut again) = (Vec::new(), Vec::new());
            write_object(&s, stream_type, &mut bytes).unwrap();
            put_bytes(o, &bytes);
            let read = read_object::<BodyCreationSettings>(&bytes, &factory).unwrap();
            write_object(&*read, stream_type, &mut again).unwrap();
            assert_eq!(bytes, again);
        }
    });
}
