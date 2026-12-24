// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::*;

/// What the solver needs of the two bodies of a constraint and what does not change during a step.
#[derive(Clone, Copy, Debug)]
pub struct SolverBodies {
    index: [u32; 2],
    /// How the bodies move.
    pub motion_type: [EMotionType; 2],
    allowed_dofs: [u8; 2],
    /// The inverse masses. That of a kinematic body is not 0, that of a static body is.
    pub inverse_mass: [f32; 2],
    /// A wheel of a vehicle can stand on its own body. C++ then changes one body twice, so both copies change.
    one_body: bool,
}

impl Default for SolverBodies {
    /// Two static bodies.
    fn default() -> Self {
        let (motion_type, one_body) = ([EMotionType::Static; 2], false);
        Self { index: [0; 2], motion_type, allowed_dofs: [0; 2], inverse_mass: [0.0; 2], one_body }
    }
}

impl SolverBodies {
    /// Reads the data of the bodies.
    #[inline(always)]
    pub fn new(bodies: &[BodyStep; 2]) -> Self {
        debug_assert!(bodies[0].get_id().is_invalid() || bodies[0].get_id() != bodies[1].get_id());
        Self::of_wheel(bodies)
    }

    /// As [`new`](Self::new), for a wheel of a vehicle, which can stand on its own body.
    #[inline(always)]
    pub(crate) fn of_wheel(bodies: &[BodyStep; 2]) -> Self {
        let inverse_mass = |i: usize| if bodies[i].is_static() { 0.0 } else { bodies[i].get_inverse_mass_unchecked() };
        Self {
            index: [bodies[0].get_index(), bodies[1].get_index()],
            motion_type: [bodies[0].get_motion_type(), bodies[1].get_motion_type()],
            allowed_dofs: [bodies[0].get_allowed_dofs_unchecked().0, bodies[1].get_allowed_dofs_unchecked().0],
            inverse_mass: [inverse_mass(0), inverse_mass(1)],
            // A world body and a body outside of a system have no ID
            one_body: !bodies[0].get_id().is_invalid() && bodies[0].get_id() == bodies[1].get_id(),
        }
    }

    /// Reads the velocities.
    #[inline(always)]
    pub fn load(self, bodies: Bodies) -> VelocityPair {
        self.load_from([bodies.arrays(); 2])
    }

    /// As [`load`](Self::load), with the velocity of body 0 from the caller. A loop over the wheels of a vehicle keeps that
    /// of the chassis in registers: a read of what was just stored delays each wheel.
    #[inline(always)]
    pub(crate) fn load_with(self, bodies: Bodies, chassis: [Lanes; 2]) -> VelocityPair {
        debug_assert_eq!(chassis.map(<[u64; 2]>::from), self.load_body(bodies.arrays(), 0).map(<[u64; 2]>::from));
        let [v1, w1] = chassis;
        let [v2, w2] = if self.one_body { chassis } else { self.load_body(bodies.arrays(), 1) };
        VelocityPair { linear: [v1, v2], angular: [w1, w2], bodies: self }
    }

    /// The velocities of body 0 or 1, 0 for a static body.
    #[inline(always)]
    pub(crate) fn load_body(self, arrays: &BodyArrays, i: usize) -> [Lanes; 2] {
        if self.motion_type[i] == EMotionType::Static {
            [Lanes::zero(); 2]
        } else {
            arrays.get_velocity_lanes(self.index[i])
        }
    }

    #[inline(always)]
    fn load_from(self, arrays: [&BodyArrays; 2]) -> VelocityPair {
        let ([v1, w1], [v2, w2]) = (self.load_body(arrays[0], 0), self.load_body(arrays[1], 1));
        VelocityPair { linear: [v1, v2], angular: [w1, w2], bodies: self }
    }
}

/// The velocities of the two bodies of a constraint during one call of the solver. C++ changes them in the bodies.
#[derive(Clone, Copy, Debug)]
pub struct VelocityPair {
    /// The linear velocities; 0 for a static body.
    pub(crate) linear: [Lanes; 2],
    /// The angular velocities; 0 for a static body.
    pub(crate) angular: [Lanes; 2],
    /// The bodies.
    pub bodies: SolverBodies,
}

impl VelocityPair {
    /// The velocities of body 0, for [`SolverBodies::load_with`].
    #[inline(always)]
    pub(crate) fn body_0(&self) -> [Lanes; 2] {
        [self.linear[0], self.angular[0]]
    }

    /// Reads the velocities.
    #[inline(always)]
    pub fn load(bodies: &[BodyStep; 2]) -> Self {
        SolverBodies::new(bodies).load_from([bodies[0].arrays(), bodies[1].arrays()])
    }

    /// Writes the velocities of the dynamic bodies. Other islands can read a kinematic body at the same time.
    #[inline(always)]
    pub fn store(self, bodies: &[BodyStep; 2]) {
        self.store_to([bodies[0].arrays(), bodies[1].arrays()]);
    }

    /// As [`store`](Self::store), for [`SolverBodies::load`].
    #[inline(always)]
    pub fn store_all(self, bodies: Bodies) {
        self.store_to([bodies.arrays(); 2]);
    }

    #[inline(always)]
    fn store_to(self, arrays: [&BodyArrays; 2]) {
        for i in 0..2 {
            if self.bodies.motion_type[i] == EMotionType::Dynamic {
                let (v, w) = (self.linear[i], self.angular[i]);
                debug_assert!(!v.is_nan() && !w.is_nan());
                arrays[i].set_velocity_lanes(self.bodies.index[i], [v, w]);
            }
        }
    }

    #[inline(always)]
    fn apply_linear(&mut self, body: usize, velocity: Lanes) {
        if self.bodies.motion_type[body] == EMotionType::Dynamic {
            self.linear[body] = contact_solver::lock_translation(velocity, self.bodies.allowed_dofs[body]);
            if self.bodies.one_body {
                self.linear[1 - body] = self.linear[body];
            }
        }
    }

    #[inline(always)]
    fn apply_angular(&mut self, body: usize, velocity: Lanes) {
        if self.bodies.motion_type[body] == EMotionType::Dynamic {
            self.angular[body] = velocity;
            if self.bodies.one_body {
                self.angular[1 - body] = velocity;
            }
        }
    }

    /// Adds to the linear velocity of body 0 or 1, if it is dynamic. The locked directions stay 0.
    #[inline(always)]
    pub(crate) fn add_linear(&mut self, body: usize, change: Lanes) {
        self.apply_linear(body, self.linear[body] + change);
    }

    /// The opposite of [`add_linear`](Self::add_linear).
    #[inline(always)]
    pub(crate) fn sub_linear(&mut self, body: usize, change: Lanes) {
        self.apply_linear(body, self.linear[body] - change);
    }

    /// Adds to the angular velocity of body 0 or 1, if it is dynamic. The inverse inertia has the locked axes.
    #[inline(always)]
    pub(crate) fn add_angular(&mut self, body: usize, change: Lanes) {
        self.apply_angular(body, self.angular[body] + change);
    }

    /// The opposite of [`add_angular`](Self::add_angular).
    #[inline(always)]
    pub(crate) fn sub_angular(&mut self, body: usize, change: Lanes) {
        self.apply_angular(body, self.angular[body] - change);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rustyjolt_math::{Quat, RVec3, Vec3};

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
            assert_eq!(velocities.bodies.motion_type, [motion_type; 2]);
            assert_eq!(velocities.bodies.inverse_mass[0] > 0.0, motion_type != EMotionType::Static);
            for i in 0..2 {
                let change = Lanes::new(0.3, -0.0, 1.1, 0.0) * (i + 1) as f32;
                velocities.add_linear(i, change);
                velocities.sub_linear(i, change * 0.3);
                velocities.add_angular(i, change * 0.7);
                velocities.sub_angular(i, change * 1.3);
                if motion_type == EMotionType::Dynamic {
                    expected[i].add_linear_velocity_step(change.into());
                    expected[i].sub_linear_velocity_step((change * 0.3).into());
                    expected[i].add_angular_velocity_step((change * 0.7).into());
                    expected[i].sub_angular_velocity_step((change * 1.3).into());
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
