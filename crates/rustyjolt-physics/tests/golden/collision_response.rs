// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Estimates of collisions. See `oracle/src/PhysCollisionResponse.cpp`.

use super::transformed_shape::quat;
use super::{put, vec3};
use rustyjolt_math::RVec3;
use rustyjolt_physics::*;
use rustyjolt_testkit::Golden;
use std::sync::Arc;

struct Layers;

impl BroadPhaseLayerInterface for Layers {
    fn get_num_broad_phase_layers(&self) -> u32 {
        1
    }

    fn get_broad_phase_layer(&self, _: ObjectLayer) -> BroadPhaseLayer {
        BroadPhaseLayer(0)
    }
}

#[test]
fn collision_response() {
    Golden::load("phys.collision_response").check("estimate", |i, o| {
        let manager = BodyManager::new(2, 0, Arc::new(Layers));
        let is_one_point = i.u32() == 0;
        let base_offset = if i.u32() != 0 { RVec3::new(1000.0, 0.0, -1000.0) } else { RVec3::zero() };
        let ids = [(); 2].map(|()| {
            let shape = BoxShape::new(vec3(i), DEFAULT_CONVEX_RADIUS, None).unwrap();
            let (position, rotation) = (base_offset + vec3(i), quat(i));
            let motion_type =
                [EMotionType::Static, EMotionType::Kinematic, EMotionType::Dynamic][i.u32().min(2) as usize];
            let mut settings = BodyCreationSettings::new(shape, position, rotation, motion_type, ObjectLayer(0));
            if i.u32() == 0 {
                settings.allowed_dofs = EAllowedDOFs(i.u32() as u8);
            }
            let velocities = (vec3(i), vec3(i));
            if motion_type != EMotionType::Static {
                (settings.linear_velocity, settings.angular_velocity) = velocities;
            }
            manager.add_body(Body::new(&settings, &Layers).unwrap()).ok().unwrap()
        });

        let mut manifold = ContactManifold { base_offset, world_space_normal: vec3(i), ..Default::default() };
        let num_points = if is_one_point {
            1
        } else {
            i.u32();
            i.u32()
        };
        for _ in 0..num_points {
            manifold.relative_contact_points_on1.push(vec3(i));
            manifold.relative_contact_points_on2.push(vec3(i));
        }
        let combined_friction = if is_one_point || i.u32() == 0 { 0.0 } else { i.f32() };
        let mut settings = ContactSettings { combined_friction, ..Default::default() };
        if i.u32() != 0 {
            settings.combined_restitution = i.f32();
        }
        if i.u32() != 0 {
            settings.inv_mass_scale1 = i.f32();
            settings.inv_inertia_scale1 = i.f32();
            settings.inv_mass_scale2 = i.f32();
            settings.inv_inertia_scale2 = i.f32();
        }
        settings.is_sensor = i.u32() == 0;
        if i.u32() != 0 {
            settings.relative_linear_surface_velocity = vec3(i);
            settings.relative_angular_surface_velocity = vec3(i);
        }
        let min_velocity = i.f32();
        let num_iterations = if is_one_point && i.u32() == 0 { 0 } else { i.u32() };

        let lock = manager.lock_all_bodies();
        let [body1, body2] = ids.map(|id| lock.bodies().try_get(id).unwrap());
        let r = estimate_collision_response(body1, body2, &manifold, &settings, min_velocity, num_iterations);
        [r.linear_velocity1, r.angular_velocity1, r.linear_velocity2, r.angular_velocity2]
            .into_iter()
            .chain([r.friction_point, r.friction_impulse])
            .for_each(|v| put(o, v));
        o.f32(r.angular_friction_impulse);
        o.u32(r.contact_impulse.len() as u32);
        o.f32s(&r.contact_impulse);
    });
}
