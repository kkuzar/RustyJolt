// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::*;
use rustyjolt_math::{UVec4, Vec3};

/// The velocities of the two bodies of a constraint during one call of the solver. C++ changes them in the bodies.
#[derive(Clone, Copy, Debug)]
pub struct VelocityPair {
    /// The linear velocities; 0 for a static body.
    pub linear: [Vec3; 2],
    /// The angular velocities; 0 for a static body.
    pub angular: [Vec3; 2],
    /// The inverse masses. That of a kinematic body is not 0, that of a static body is.
    pub inverse_mass: [f32; 2],
    /// How the bodies move.
    pub motion_type: [EMotionType; 2],
    linear_dofs_mask: [UVec4; 2],
}

impl VelocityPair {
    /// Reads the velocities.
    pub fn load(bodies: &[BodyStep; 2]) -> Self {
        debug_assert!(bodies[0].get_id().is_invalid() || bodies[0].get_id() != bodies[1].get_id());
        Self {
            linear: bodies.map(|body| body.get_linear_velocity()),
            angular: bodies.map(|body| body.get_angular_velocity()),
            inverse_mass: bodies.map(|body| if body.is_static() { 0.0 } else { body.get_inverse_mass_unchecked() }),
            motion_type: bodies.map(|body| body.get_motion_type()),
            linear_dofs_mask: bodies
                .map(|body| if body.is_dynamic() { body.get_linear_dofs_mask() } else { UVec4::zero() }),
        }
    }

    /// Writes the velocities of the dynamic bodies. Other islands can read a kinematic body at the same time.
    pub fn store(self, bodies: &[BodyStep; 2]) {
        for (i, body) in bodies.iter().enumerate().filter(|(_, body)| body.is_dynamic()) {
            body.apply_linear_velocity_step(self.linear[i]);
            body.apply_angular_velocity_step(self.angular[i]);
        }
    }

    fn apply_linear(&mut self, body: usize, velocity: Vec3) {
        if self.motion_type[body] == EMotionType::Dynamic {
            self.linear[body] = Vec3::and(velocity, self.linear_dofs_mask[body].reinterpret_as_float().into());
        }
    }

    fn apply_angular(&mut self, body: usize, velocity: Vec3) {
        if self.motion_type[body] == EMotionType::Dynamic {
            self.angular[body] = velocity;
        }
    }

    /// Adds to the linear velocity of body 0 or 1, if it is dynamic. The locked directions stay 0.
    pub fn add_linear(&mut self, body: usize, change: Vec3) {
        self.apply_linear(body, self.linear[body] + change);
    }

    /// The opposite of [`add_linear`](Self::add_linear).
    pub fn sub_linear(&mut self, body: usize, change: Vec3) {
        self.apply_linear(body, self.linear[body] - change);
    }

    /// Adds to the angular velocity of body 0 or 1, if it is dynamic. The inverse inertia has the locked axes.
    pub fn add_angular(&mut self, body: usize, change: Vec3) {
        self.apply_angular(body, self.angular[body] + change);
    }

    /// The opposite of [`add_angular`](Self::add_angular).
    pub fn sub_angular(&mut self, body: usize, change: Vec3) {
        self.apply_angular(body, self.angular[body] - change);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rustyjolt_math::{Quat, RVec3};

    struct Layers;

    impl BroadPhaseLayerInterface for Layers {
        fn get_num_broad_phase_layers(&self) -> u32 {
            1
        }

        fn get_broad_phase_layer(&self, _: ObjectLayer) -> BroadPhaseLayer {
            BroadPhaseLayer(0)
        }
    }

    /// The same bits as changing the bodies each time, and only dynamic bodies change.
    #[test]
    fn changes_as_the_bodies_do() {
        const MOTION_TYPES: [EMotionType; 3] = [EMotionType::Static, EMotionType::Kinematic, EMotionType::Dynamic];
        for (motion_type, dofs) in MOTION_TYPES.into_iter().flat_map(|motion_type| {
            [EAllowedDOFs::ALL, EAllowedDOFs::TRANSLATION_X | EAllowedDOFs::ROTATION_Z].map(|dofs| (motion_type, dofs))
        }) {
            let body = || {
                let shape = SphereShape::new(0.5, None).unwrap();
                let (position, rotation) = (RVec3::zero(), Quat::identity());
                let mut settings = BodyCreationSettings::new(shape, position, rotation, motion_type, ObjectLayer(0));
                settings.allowed_dofs = dofs;
                settings.linear_velocity = Vec3::new(0.1, -0.2, 0.3);
                settings.angular_velocity = Vec3::new(-0.0, 0.7, 0.9);
                Body::new(&settings, &Layers).unwrap()
            };
            let (mut a, mut b, mut c, mut d) = (body(), body(), body(), body());
            let (a, b, c, d) = (a.as_mut(), b.as_mut(), c.as_mut(), d.as_mut());
            let (pair, expected) = ([a.as_step(), b.as_step()], [c.as_step(), d.as_step()]);
            let mut velocities = VelocityPair::load(&pair);
            assert_eq!(velocities.motion_type, [motion_type; 2]);
            assert_eq!(velocities.inverse_mass[0] > 0.0, motion_type != EMotionType::Static);
            for i in 0..2 {
                let change = Vec3::new(0.3, -0.0, 1.1) * (i + 1) as f32;
                velocities.add_linear(i, change);
                velocities.sub_linear(i, change * 0.3);
                velocities.add_angular(i, change * 0.7);
                velocities.sub_angular(i, change * 1.3);
                if motion_type == EMotionType::Dynamic {
                    expected[i].add_linear_velocity_step(change);
                    expected[i].sub_linear_velocity_step(change * 0.3);
                    expected[i].add_angular_velocity_step(change * 0.7);
                    expected[i].sub_angular_velocity_step(change * 1.3);
                }
            }
            velocities.store(&pair);
            let bits = |v: Vec3| [0, 1, 2].map(|i| v[i].to_bits());
            for (body, expected) in pair.iter().zip(expected) {
                assert_eq!(bits(body.get_linear_velocity()), bits(expected.get_linear_velocity()));
                assert_eq!(bits(body.get_angular_velocity()), bits(expected.get_angular_velocity()));
            }
        }
    }
}
