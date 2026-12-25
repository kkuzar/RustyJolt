// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Compares with C++. See `oracle/src/PhysicsCollision.cpp` and `oracle/src/PhysicsFilters.cpp`, which has layers of 16 bits.
#![cfg(not(feature = "object-layer-32"))]

#[path = "golden/attributes.rs"]
mod attributes;
#[path = "golden/body.rs"]
mod body;
#[path = "golden/body_interface.rs"]
mod body_interface;
#[path = "golden/body_manager.rs"]
mod body_manager;
#[path = "golden/broad_phase.rs"]
mod broad_phase;
#[path = "golden/constraint_parts.rs"]
mod constraint_parts;
#[path = "golden/constraint_settings.rs"]
mod constraint_settings;
#[path = "golden/constraints_basic.rs"]
mod constraints_basic;
#[path = "golden/constraints_gear.rs"]
mod constraints_gear;
#[path = "golden/constraints_hinge.rs"]
mod constraints_hinge;
#[path = "golden/constraints_path.rs"]
mod constraints_path;
#[path = "golden/constraints_six_dof.rs"]
mod constraints_six_dof;
#[path = "golden/constraints_slider.rs"]
mod constraints_slider;
#[path = "golden/constraints_swing_twist.rs"]
mod constraints_swing_twist;
#[path = "golden/contact_solver.rs"]
mod contact_solver;
#[path = "golden/islands.rs"]
mod islands;
#[path = "golden/manifold.rs"]
mod manifold;
#[path = "golden/mass.rs"]
mod mass;
#[path = "golden/process_pair.rs"]
mod process_pair;
#[path = "golden/quad_tree.rs"]
mod quad_tree;
#[path = "golden/shapes.rs"]
mod shapes;
#[path = "golden/transformed_shape.rs"]
mod transformed_shape;

#[path = "golden/collision_response.rs"]
mod collision_response;
#[path = "golden/decorators.rs"]
mod decorators;
#[cfg(feature = "debug-renderer")]
#[path = "golden/draw_character.rs"]
mod draw_character;
#[cfg(feature = "debug-renderer")]
#[path = "golden/draw_constraints.rs"]
mod draw_constraints;
#[cfg(feature = "debug-renderer")]
#[path = "golden/draw_hair.rs"]
mod draw_hair;
#[cfg(feature = "debug-renderer")]
#[path = "golden/draw_logger.rs"]
mod draw_logger;
#[cfg(feature = "debug-renderer")]
#[path = "golden/draw_shapes.rs"]
mod draw_shapes;
#[cfg(feature = "debug-renderer")]
#[path = "golden/draw_skeleton.rs"]
mod draw_skeleton;
#[cfg(feature = "debug-renderer")]
#[path = "golden/draw_soft_body.rs"]
mod draw_soft_body;
#[cfg(feature = "debug-renderer")]
#[path = "golden/draw_step.rs"]
mod draw_step;
#[cfg(feature = "debug-renderer")]
#[path = "golden/draw_vehicles.rs"]
mod draw_vehicles;
#[path = "golden/golden_gaps.rs"]
mod golden_gaps;
#[path = "golden/height_field.rs"]
mod height_field;
#[path = "golden/height_field_query.rs"]
mod height_field_query;
#[path = "golden/hull.rs"]
mod hull;
#[path = "golden/mesh.rs"]
mod mesh;
#[path = "golden/mutable_compound.rs"]
mod mutable_compound;
#[path = "golden/narrow_phase.rs"]
mod narrow_phase;
#[path = "golden/round_shapes.rs"]
mod round_shapes;
#[path = "golden/scene.rs"]
mod scene;
#[path = "golden/shape_predicates.rs"]
mod shape_predicates;
#[path = "golden/shape_settings.rs"]
mod shape_settings;
#[path = "golden/shape_zoo.rs"]
mod shape_zoo;
#[path = "golden/soft_body_constraints.rs"]
mod soft_body_constraints;
#[path = "golden/soft_body_optimize.rs"]
mod soft_body_optimize;
#[path = "golden/soft_body_shape.rs"]
mod soft_body_shape;
#[path = "golden/soft_body_stream.rs"]
mod soft_body_stream;
#[path = "golden/static_compound.rs"]
mod static_compound;
#[path = "golden/step_listener.rs"]
mod step_listener;
#[path = "golden/triangles.rs"]
mod triangles;

#[path = "golden/character.rs"]
mod character;
#[path = "golden/character_contacts.rs"]
mod character_contacts;
#[path = "golden/character_solve.rs"]
mod character_solve;
#[path = "golden/ragdoll.rs"]
mod ragdoll;
#[path = "golden/skeleton.rs"]
mod skeleton;
#[path = "golden/vehicle.rs"]
mod vehicle;
#[path = "golden/vehicle_drive_train.rs"]
mod vehicle_drive_train;
#[path = "golden/vehicle_motorcycle.rs"]
mod vehicle_motorcycle;
#[path = "golden/vehicle_tester.rs"]
mod vehicle_tester;
#[path = "golden/vehicle_tracked.rs"]
mod vehicle_tracked;
#[path = "golden/vehicle_wheeled.rs"]
mod vehicle_wheeled;

#[path = "golden/hair_init.rs"]
mod hair_init;
#[path = "common/hair_scenes.rs"]
mod hair_scenes;
#[path = "golden/hair_settings.rs"]
mod hair_settings;
#[path = "golden/hair_shaders_grid.rs"]
mod hair_shaders_grid;
#[path = "golden/hair_shaders_pose.rs"]
mod hair_shaders_pose;
#[path = "golden/hair_shaders_solver.rs"]
mod hair_shaders_solver;
#[path = "golden/hair_strands.rs"]
mod hair_strands;
#[path = "golden/hair_update.rs"]
mod hair_update;

use rustyjolt_core::Hash;
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_stream::{BinaryState, HasRTTI, save_object};
use rustyjolt_testkit::{Golden, In, Out};
use std::io::Write;
use std::sync::Arc;

#[path = "golden/manifold_cache.rs"]
mod manifold_cache;

fn vec3(i: &mut In) -> Vec3 {
    let [x, y, z] = i.f32s();
    Vec3::new(x, y, z)
}

fn rvec3(i: &mut In) -> RVec3 {
    let [x, y, z] = i.f64s();
    RVec3::new(x as Real, y as Real, z as Real)
}

fn put(o: &mut Out, v: Vec3) {
    o.f32s(&[v[0], v[1], v[2]]);
}

fn body_id(i: &mut In) -> BodyID {
    let kind = i.u32();
    if kind == 0 {
        return BodyID::INVALID;
    }
    let index = if kind == 1 { i.u32() & BodyID::MAX_BODY_INDEX } else { i.u32() };
    BodyID::with_sequence_number(index, if kind == 2 { i.u32() as u8 } else { 0 })
}

fn sub_shape_id(i: &mut In) -> SubShapeID {
    i.u32();
    SubShapeID::from_value(i.u32())
}

/// Gives the same hits to all collectors, through the trait object that the shapes use.
fn collectors<R: CollisionResult + Clone, T: CollisionCollectorTraits>(
    i: &mut In,
    o: &mut Out,
    make_hit: impl Fn(f32, BodyID) -> R,
    number: impl Fn(&R) -> BodyID,
) {
    let mut all = AllHitCollisionCollector::<R, T>::default();
    let mut closest = ClosestHitCollisionCollector::<R, T>::default();
    let mut per_body = ClosestHitPerBodyCollisionCollector::<R, T>::default();
    let mut any = AnyHitCollisionCollector::<R, T>::default();
    let state = |collectors: &[&mut dyn CollisionCollector<R, T>], o: &mut Out| {
        for c in collectors {
            o.f32s(&[c.get_early_out_fraction(), c.get_positive_early_out_fraction()]);
            o.bool(c.should_early_out());
        }
    };

    let mut collectors: [&mut dyn CollisionCollector<R, T>; 4] = [&mut all, &mut closest, &mut per_body, &mut any];
    let mut count = 0;
    for _ in 0..i.u32() {
        collectors.iter_mut().for_each(|c| c.on_body(Body::fixed_to_world()));
        for _ in 0..i.u32() {
            let v = i.i32();
            let hit = make_hit(if v == 5 { -0.0 } else { 0.25 * v as f32 }, BodyID::new(count));
            count += 1;
            collectors.iter_mut().filter(|c| !c.should_early_out()).for_each(|c| c.add_hit(&hit));
        }
        state(&collectors, o);
        collectors.iter_mut().for_each(|c| c.on_body_end());
    }
    state(&collectors, o);

    [all.had_hit(), closest.had_hit(), per_body.had_hit(), any.had_hit()].into_iter().for_each(|v| o.bool(v));
    let mut put = |hits: &[R]| hits.iter().for_each(|hit| o.u32(number(hit).get_index()));
    put(closest.hit.as_slice());
    put(any.hit.as_slice());
    put(&per_body.hits);
    all.sort();
    per_body.sort();
    put(&all.hits);
    put(&per_body.hits);

    let mut collectors: [&mut dyn CollisionCollector<R, T>; 4] = [&mut all, &mut closest, &mut per_body, &mut any];
    collectors.iter_mut().for_each(|c| c.reset());
    state(&collectors, o);
    [all.had_hit(), closest.had_hit(), per_body.had_hit(), any.had_hit()].into_iter().for_each(|v| o.bool(v));
}

fn cast_collectors<T: CollisionCollectorTraits>(i: &mut In, o: &mut Out) {
    collectors::<_, T>(i, o, |fraction, body_id| BroadPhaseCastResult { body_id, fraction }, |hit| hit.body_id);
}

fn faces(i: &mut In, result: &mut CollideShapeResult) {
    for face in [&mut result.shape1_face, &mut result.shape2_face] {
        (0..i.u32()).for_each(|_| face.push(vec3(i)));
    }
}

fn put_result(o: &mut Out, r: &CollideShapeResult) {
    [r.contact_point_on1, r.contact_point_on2, r.penetration_axis].into_iter().for_each(|v| put(o, v));
    o.f32(r.penetration_depth);
    o.u32s(&[r.sub_shape_id1.get_value(), r.sub_shape_id2.get_value(), r.body_id2.get_index_and_sequence_number()]);
    for face in [&r.shape1_face, &r.shape2_face] {
        o.u32(face.len() as u32);
        face.iter().for_each(|&v| put(o, v));
    }
}

#[test]
fn collision() {
    let g = Golden::load("physics.collision");
    g.check("body_ids", |i, o| {
        let [a, b, c, d] = [(); 4].map(|()| body_id(i));
        o.u32s(&[a.get_index(), a.get_sequence_number().into(), a.get_index_and_sequence_number()]);
        [a.is_invalid(), a == b, a < b, a > b].into_iter().for_each(|v| o.bool(v));
        o.u64(a.get_hash());
        let (p, q) = (BodyPair { body_a: a, body_b: b }, BodyPair { body_a: c, body_b: d });
        [p == q, p < q, q < p].into_iter().for_each(|v| o.bool(v));
        [p, q].into_iter().for_each(|v| o.u64(v.get_hash()));
    });
    g.check("sub_shape_ids", |i, o| {
        let mut creator = SubShapeIDCreator::default();
        let bits = [(); 8].map(|()| {
            let mut bits = 0;
            if creator.get_num_bits_written() < SubShapeID::MAX_BITS {
                i.u32();
                bits = i.u32();
            }
            creator = creator.push_id((u64::from(i.u32()) & ((1 << bits) - 1)) as u32, bits);
            o.u32s(&[creator.get_id().get_value(), creator.get_num_bits_written()]);
            bits
        });
        let mut id = creator.get_id();
        for bits in bits {
            let (value, remainder) = id.pop_id(bits);
            o.u32s(&[value, remainder.get_value(), remainder.is_empty().into()]);
            id = remainder;
        }
    });
    g.check("sub_shape_id_pairs", |i, o| {
        let [a, b] = [(); 2].map(|()| SubShapeIDPair {
            body1_id: body_id(i),
            sub_shape_id1: sub_shape_id(i),
            body2_id: body_id(i),
            sub_shape_id2: sub_shape_id(i),
        });
        [a == b, a < b, b < a].into_iter().for_each(|v| o.bool(v));
        [a, b].into_iter().for_each(|v| o.u64(v.get_hash()));
    });
    g.check("cast_ray_collectors", cast_collectors::<CollisionCollectorTraitsCastRay>);
    g.check("cast_shape_collectors", cast_collectors::<CollisionCollectorTraitsCastShape>);
    g.check("collide_shape_collectors", |i, o| {
        let make_hit = |fraction: f32, body_id2| CollideShapeResult {
            penetration_depth: -fraction,
            body_id2,
            ..Default::default()
        };
        collectors::<_, CollisionCollectorTraitsCollideShape>(i, o, make_hit, |hit| hit.body_id2);
    });
    g.check("rays", |i, o| {
        let [x, y, z, w] = i.f32s();
        let transform = Mat44::rotation_translation(Quat::new(x, y, z, w), vec3(i));
        let ray = RayCast { origin: vec3(i), direction: vec3(i) };
        let (translation, fraction) = (vec3(i), i.f32());
        for ray in [ray.transformed(transform), ray.translated(translation)] {
            put(o, ray.origin);
            put(o, ray.direction);
        }
        put(o, ray.get_point_on_ray(fraction));

        let r_ray = RRayCast { origin: rvec3(i), direction: ray.direction };
        let r_translation = rvec3(i);
        #[cfg(not(feature = "double-precision"))]
        let put_r = put;
        #[cfg(feature = "double-precision")]
        let put_r = |o: &mut Out, v: DVec3| o.f64s(&[v[0], v[1], v[2]]);
        for ray in [r_ray.transformed(RMat44::from(transform)), r_ray.translated(r_translation)] {
            put_r(o, ray.origin);
            put(o, ray.direction);
        }
        put_r(o, r_ray.get_point_on_ray(fraction));
        let narrow = RayCast::from(r_ray);
        put(o, narrow.origin);
        put(o, narrow.direction);
        let wide = RRayCast::from(ray);
        put_r(o, wide.origin);
        put(o, wide.direction);
    });
    g.check("collide_shape_result", |i, o| {
        let (p1, p2, axis, depth) = (vec3(i), vec3(i), vec3(i), i.f32());
        let mut result = CollideShapeResult::new(p1, p2, axis, depth, sub_shape_id(i), sub_shape_id(i), body_id(i));
        faces(i, &mut result);
        o.f32(result.get_early_out_fraction());
        put_result(o, &result.reversed());
    });
    g.check("shape_cast_result", |i, o| {
        let (fraction, p1, p2, axis, direction) = (i.f32(), vec3(i), vec3(i), vec3(i), vec3(i));
        let back = i.u32() != 0;
        let mut result =
            ShapeCastResult::new(fraction, p1, p2, axis, back, sub_shape_id(i), sub_shape_id(i), body_id(i));
        faces(i, &mut result.base);
        let reversed = result.reversed(direction);
        o.f32s(&[result.get_early_out_fraction(), reversed.get_early_out_fraction(), reversed.fraction]);
        o.bool(reversed.is_back_face_hit);
        put_result(o, &result.base);
        put_result(o, &reversed.base);
    });
    g.check("defaults", |_, o| {
        let (ray, collide, cast) =
            (RayCastSettings::default(), CollideShapeSettings::default(), ShapeCastSettings::default());
        o.u32s(&[ray.back_face_mode_triangles as u32, ray.back_face_mode_convex as u32]);
        o.bool(ray.treat_convex_as_solid);
        for base in [collide.base, cast.base] {
            o.u32s(&[base.active_edge_mode as u32, base.collect_faces_mode as u32]);
            o.f32s(&[base.collision_tolerance, base.penetration_tolerance]);
            put(o, base.active_edge_movement_direction);
        }
        o.f32(collide.max_separation_distance);
        o.u32(collide.back_face_mode as u32);
        o.f32s(&[collide.internal_edge_removal_vertex_tolerance_sq, cast.extra_convex_radius]);
        o.u32s(&[cast.back_face_mode_triangles as u32, cast.back_face_mode_convex as u32]);
        o.bool(cast.use_shrunken_shape_and_convex_radius);
        o.bool(cast.return_deepest_point);
        let hit = RayCastResult::default();
        o.f32s(&[BroadPhaseCastResult::default().fraction, hit.fraction]);
        o.bool(hit.body_id.is_invalid());
        o.bool(hit.sub_shape_id2.is_empty());
        o.f32(CollidePointResult::default().get_early_out_fraction());
    });
}

/// The bytes that were recorded, one word for each.
fn put_data(o: &mut Out, recorder: &StateRecorder) {
    o.u32(recorder.get_data().len() as u32);
    recorder.get_data().iter().for_each(|&byte| o.u32(byte.into()));
}

#[test]
fn filters() {
    let g = Golden::load("physics.filters");
    g.check("groups", |i, o| {
        let n = i.u32();
        let mut table = GroupFilterTable::new(n);
        for _ in 0..i.u32() {
            let (a, b, enable) = (i.u32() % n, i.u32() % n, i.u32() == 0);
            if a == b {
                continue;
            }
            if enable { table.enable_collision(a, b) } else { table.disable_collision(a, b) }
        }
        for (a, b) in (0..n).flat_map(|a| (0..n).map(move |b| (a, b))).filter(|(a, b)| a != b) {
            o.bool(table.is_collision_enabled(a, b));
        }
        let filters: [Option<Arc<dyn GroupFilter>>; 3] =
            [None, Some(Arc::new(table.clone())), Some(Arc::new(table.clone()))];
        let groups = [(); 6].map(|()| CollisionGroup {
            group_filter: filters[i.u32() as usize].clone(),
            group_id: i.u32(),
            sub_group_id: i.u32() % n,
        });
        for (a, b) in groups.iter().flat_map(|a| groups.iter().map(move |b| (a, b))) {
            o.bool(a.can_collide(b));
            o.bool(a == b);
        }
        let mut recorder = StateRecorder::default();
        save_object(&table, &mut recorder).unwrap();
        groups[0].save_binary_state(&mut recorder).unwrap();
        put_data(o, &recorder);
    });
    g.check("layer_mask", |i, o| {
        let mut bp = BroadPhaseLayerInterfaceMask::new(i.u32());
        let bp_layers = (0..bp.get_num_broad_phase_layers()).map(|l| BroadPhaseLayer(l as u8));
        for l in bp_layers.clone() {
            let (include, exclude) = (i.u32() & 0xff, i.u32() & i.u32() & 0xff);
            if i.u32() != 0 {
                bp.configure_layer(l, include, exclude);
            }
        }
        let bp = Arc::new(bp);
        let (bp_filter, filter) = (ObjectVsBroadPhaseLayerFilterMask(bp.clone()), ObjectLayerPairFilterMask);
        let layers = [(); 4].map(|()| {
            let l = ObjectLayerPairFilterMask::get_object_layer(i.u32() & i.u32() & 0xff, i.u32() & 0xff);
            let (group, mask) = (ObjectLayerPairFilterMask::get_group(l), ObjectLayerPairFilterMask::get_mask(l));
            o.u32s(&[l.0.into(), group, mask, bp.get_broad_phase_layer(l).0.into()]);
            l
        });
        for a in layers {
            for b in layers {
                o.bool(filter.should_collide(a, b));
                o.bool(DefaultObjectLayerFilter { object_layer_pair_filter: &filter, layer: a }.should_collide(b));
                o.bool(SpecifiedObjectLayerFilter(a).should_collide(b));
            }
            for l in bp_layers.clone() {
                let filter = DefaultBroadPhaseLayerFilter { object_vs_broad_phase_layer_filter: &bp_filter, layer: a };
                o.bool(bp_filter.should_collide(a, l));
                o.bool(filter.should_collide(l));
            }
        }
    });
    g.check("layer_table", |i, o| {
        let (n, num_bp) = (i.u32(), i.u32());
        let mut filter = ObjectLayerPairFilterTable::new(n);
        for _ in 0..i.u32() {
            let (a, b) = (ObjectLayer((i.u32() % n) as u16), ObjectLayer((i.u32() % n) as u16));
            if i.u32() == 0 { filter.disable_collision(a, b) } else { filter.enable_collision(a, b) }
        }
        let mut bp = BroadPhaseLayerInterfaceTable::new(n, num_bp);
        for l in 0..n {
            bp.map_object_to_broad_phase_layer(ObjectLayer(l as u16), BroadPhaseLayer((i.u32() % num_bp) as u8));
        }
        let bp_filter = ObjectVsBroadPhaseLayerFilterTable::new(&bp, num_bp, &filter, n);
        o.u32s(&[
            filter.get_num_object_layers(),
            bp.get_num_broad_phase_layers(),
            bp_filter.get_num_broad_phase_layers(),
        ]);
        for a in (0..n as u16).map(ObjectLayer) {
            (0..n as u16).map(ObjectLayer).for_each(|b| o.bool(filter.should_collide(a, b)));
            (0..num_bp as u8).for_each(|b| o.bool(bp_filter.should_collide(a, BroadPhaseLayer(b))));
        }
    });
    g.check("saved", |i, o| {
        let debug_name = (0..i.u32()).map(|_| char::from(i.u32() as u8)).collect();
        let [r, g, b, a] = i.u32().to_le_bytes();
        let materials: [&dyn PhysicsMaterial; 3] = [
            &PhysicsMaterialBase,
            &PhysicsMaterialSimple { debug_name, debug_color: Color { r, g, b, a } },
            &PhysicsMaterialSimple::default(),
        ];
        let body1_id = BodyID::with_sequence_number(i.u32() & BodyID::MAX_BODY_INDEX, i.u32() as u8);
        let body2_id = BodyID::new(i.u32() & BodyID::MAX_BODY_INDEX);
        let sub_shape_id1 = SubShapeID::from_value(i.u32());
        let motion_type = [EMotionType::Static, EMotionType::Kinematic, EMotionType::Dynamic][i.u32() as usize];
        let quality = [EMotionQuality::Discrete, EMotionQuality::LinearCast][i.u32() as usize];
        let mut dofs = EAllowedDOFs(i.u32() as u8);
        dofs = (dofs ^ EAllowedDOFs::PLANE_2D) | (!dofs & EAllowedDOFs::ROTATION_Y);

        let mut recorder = StateRecorder::default();
        materials.into_iter().for_each(|m| save_object(m, &mut recorder).unwrap());
        let values: [&dyn BinaryState; 8] = [
            &body1_id,
            &BodyID::INVALID,
            &sub_shape_id1,
            &BodyPair { body_a: body1_id, body_b: body2_id },
            &SubShapeIDPair { body1_id, sub_shape_id1, body2_id, sub_shape_id2: SubShapeID::default() },
            &motion_type,
            &quality,
            &dofs,
        ];
        values.into_iter().for_each(|v| v.save_binary_state(&mut recorder).unwrap());
        put_data(o, &recorder);

        let mut data = recorder.get_data().to_vec();
        match i.u32() {
            0 => {}
            1 => {
                let at = i.u32() as usize % data.len();
                data[at] ^= 1;
            }
            _ => data.truncate(data.len() - 1),
        }
        let mut other = StateRecorder::default();
        other.write_all(&data).unwrap();
        o.bool(recorder.is_equal(&other));
    });
    g.check("settings", |_, o| {
        let s = PhysicsSettings::default();
        [s.max_in_flight_body_pairs, s.step_listeners_batch_size, s.step_listener_batches_per_job]
            .into_iter()
            .for_each(|v| o.u32(v as u32));
        o.f32s(&[
            s.baumgarte,
            s.speculative_contact_distance,
            s.penetration_slop,
            s.linear_cast_threshold,
            s.linear_cast_max_penetration,
            s.manifold_tolerance,
            s.max_penetration_distance,
            s.body_pair_cache_max_delta_position_sq,
            s.body_pair_cache_cos_max_delta_rotation_div2,
            s.contact_normal_cos_max_delta_rotation,
            s.contact_point_preserve_lambda_max_dist_sq,
            s.internal_edge_removal_vertex_tolerance_sq,
        ]);
        o.u32s(&[s.num_velocity_steps, s.num_position_steps]);
        o.f32s(&[s.min_velocity_for_restitution, s.time_before_sleep, s.point_velocity_sleep_threshold]);
        [
            s.constraint_warm_start,
            s.use_body_pair_contact_cache,
            s.use_manifold_reduction,
            s.use_large_island_splitter,
            s.allow_sleeping,
            s.check_active_edges,
        ]
        .into_iter()
        .for_each(|v| o.bool(v));
        o.f32s(&[
            DEFAULT_COLLISION_TOLERANCE,
            DEFAULT_PENETRATION_TOLERANCE,
            DEFAULT_CONVEX_RADIUS,
            CAPSULE_PROJECTION_SLOP,
            DEFAULT_INTERNAL_EDGE_REMOVAL_VERTEX_TOLERANCE_SQ,
        ]);
        o.u32s(&[MAX_PHYSICS_JOBS as u32, MAX_PHYSICS_BARRIERS as u32, CollisionGroup::RTTI.get_hash()]);
    });
}
