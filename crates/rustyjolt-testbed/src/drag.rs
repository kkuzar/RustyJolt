// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
//! Drags a body with the camera while Space is down.

use crate::probe::{Hit, PROBE_LENGTH};
use rustyjolt_math::{Quat, RVec3, Vec3};
use rustyjolt_physics::*;
use rustyjolt_samples::layers::NON_MOVING;
use rustyjolt_samples::{Error, Runner};

/// What the user drags. C++: the second part of `SamplesApp::UpdateDebug`.
pub(crate) struct Drag {
    body_id: BodyID,
    /// The distance to the camera, as a part of the length of the probe.
    fraction: f32,
    handle: Handle,
}

enum Handle {
    /// A body that is not in the world, so that nothing collides with it, and the constraint between the two.
    Anchor(BodyID, ConstraintId),
    /// A vertex of a soft body, and its mass before.
    Vertex { index: u32, inv_mass: f32 },
}

impl Drag {
    /// Takes the body at `hit`. A body that is not dynamic gives `None`.
    pub(crate) fn start(runner: &Runner, hit: Hit) -> Result<Option<Self>, Error> {
        let Hit { body_id, fraction, position } = hit;
        let (context, bodies) = (runner.context(), runner.context().body_interface());
        let handle = if bodies.get_body_type(body_id) == EBodyType::SoftBody {
            let mut vertex = None;
            change_soft_body(runner, body_id, |body, soft_body| {
                // The closest vertex becomes kinematic
                let position = Vec3::from(body.get_inverse_center_of_mass_transform() * position);
                let (mut index, mut closest) = (0, f32::MAX);
                for (i, vertex) in soft_body.get_vertices().iter().enumerate() {
                    let distance_sq = (vertex.position - position).length_sq();
                    if distance_sq < closest {
                        (index, closest) = (i as u32, distance_sq);
                    }
                }
                let inv_mass = std::mem::take(&mut soft_body.get_vertex_mut(index).inv_mass);
                vertex = Some(Handle::Vertex { index, inv_mass });
            });
            vertex
        } else if bodies.get_motion_type(body_id) == EMotionType::Dynamic {
            let mut settings = DistanceConstraintSettings { point1: position, point2: position, ..Default::default() };
            settings.limits_spring_settings.frequency = 2.0 / context.world_scale;
            settings.limits_spring_settings.damping = 1.0;
            let (shape, rotation) = (SphereShape::new(0.01, None)?, Quat::identity());
            let anchor = BodyCreationSettings::new(shape, position, rotation, EMotionType::Static, NON_MOVING);
            let anchor = bodies.create_body(&anchor)?;
            let constraint = bodies.create_constraint(&settings, anchor, body_id);
            constraint.map(|constraint| Handle::Anchor(anchor, context.system.add_constraint(constraint)))
        } else {
            None
        };
        Ok(handle.map(|handle| Self { body_id, fraction, handle }))
    }

    /// If the sample destroyed the body. An update with the constraint would panic.
    pub(crate) fn is_lost(&self, runner: &Runner) -> bool {
        runner.context().system.get_body_lock_interface().read(self.body_id).is_none()
    }

    /// Pulls the body to where the camera points.
    pub(crate) fn update(&self, runner: &Runner, delta_time: f32) {
        let (bodies, camera) = (runner.context().body_interface(), runner.world_camera());
        let target: RVec3 = camera.pos + PROBE_LENGTH * self.fraction * camera.forward;
        match self.handle {
            Handle::Anchor(anchor, _) => {
                bodies.set_position_and_rotation(anchor, target, Quat::identity(), EActivation::DontActivate);
            }
            Handle::Vertex { index, .. } => change_soft_body(runner, self.body_id, |body, soft_body| {
                let vertex = soft_body.get_vertex_mut(index);
                let way = Vec3::from(target - body.get_center_of_mass_transform() * vertex.position);
                vertex.velocity = body.get_rotation().conjugated() * way / delta_time;
            }),
        }
        bodies.activate_body(self.body_id);
    }

    /// Lets the body go.
    pub(crate) fn release(self, runner: &Runner) {
        match self.handle {
            Handle::Anchor(anchor, constraint) => {
                runner.context().system.remove_constraint(constraint);
                runner.context().body_interface().destroy_body(anchor);
            }
            Handle::Vertex { index, inv_mass } => change_soft_body(runner, self.body_id, |_, soft_body| {
                soft_body.get_vertex_mut(index).inv_mass = inv_mass;
            }),
        }
    }
}

fn change_soft_body(
    runner: &Runner,
    id: BodyID,
    change: impl FnOnce(BodyRef, &mut soft_body::SoftBodyMotionProperties),
) {
    if let Some(mut lock) = runner.context().system.get_body_lock_interface().write(id) {
        let body = lock.body();
        if let Some(mut soft_body) = body.as_step().get_soft_body_mut() {
            change(body.as_ref(), &mut soft_body);
        }
    }
}
