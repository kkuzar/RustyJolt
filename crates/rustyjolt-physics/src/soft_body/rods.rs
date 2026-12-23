// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::soft_body::create_constraints::{check_indices, position};
use crate::soft_body::{SoftBodyError, SoftBodySharedSettings};
use rustyjolt_math::{Mat44, Quat, Vec3, Vec4, asin, std_min};

/// The rotation whose Z axis is the tangent of a rod and whose X axis is the normal.
fn frame(normal: Vec3, tangent: Vec3) -> Quat {
    let binormal = tangent.cross(normal);
    let (x, y, z) = (Vec4::from_vec3(normal, 0.0), Vec4::from_vec3(binormal, 0.0), Vec4::from_vec3(tangent, 0.0));
    Mat44::new(x, y, z, Vec4::new(0.0, 0.0, 0.0, 1.0)).get_quaternion().normalized()
}

impl SoftBodySharedSettings {
    /// Sets the lengths, masses and rotations of the rods. It can swap the vertices of a rod that points against the rod
    /// to which a bend twist constraint connects it.
    pub fn calculate_rod_properties(&mut self) -> Result<(), SoftBodyError> {
        let rods = &mut self.rod_stretch_shear_constraints;
        let vertices = &self.vertices;
        check_indices(rods.iter().flat_map(|r| &r.vertex), vertices.len())?;
        check_indices(self.rod_bend_twist_constraints.iter().flat_map(|c| &c.rod), rods.len())?;

        // The rods that bend twist constraints connect
        let mut connections = vec![Vec::new(); rods.len()];
        for c in &self.rod_bend_twist_constraints {
            debug_assert!(c.rod[0] != c.rod[1]);
            connections[c.rod[1] as usize].push(c.rod[0] as usize);
            connections[c.rod[0] as usize].push(c.rod[1] as usize);
        }

        // The Bishop frames: depth first from the first rod of each set. A stack entry is (from, to).
        let mut stack = Vec::new();
        for r0 in 0..rods.len() {
            // Do not calculate a second time
            if rods[r0].bishop != Quat::zero() {
                continue;
            }
            let r = &mut rods[r0];
            let mut tangent = position(vertices, r.vertex[1]) - position(vertices, r.vertex[0]);
            r.length = tangent.length();
            debug_assert!(r.length > 0.0);
            tangent /= r.length;
            r.bishop = frame(tangent.get_normalized_perpendicular(), tangent);

            let push = |stack: &mut Vec<_>, rods: &[crate::soft_body::RodStretchShear], from: usize| {
                let to = connections[from].iter().filter(|&&to| rods[to].bishop == Quat::zero());
                stack.extend(to.map(|&to| (from, to)));
            };
            push(&mut stack, rods, r0);

            // "Discrete Elastic Rods", M. Bergou et al.
            while let Some((from, to)) = stack.pop() {
                let r1_frame = Mat44::rotation(rods[from].bishop);
                let (tangent1, normal1) = (r1_frame.get_axis_z(), r1_frame.get_axis_x());

                let r2 = &mut rods[to];
                let mut tangent2 = position(vertices, r2.vertex[1]) - position(vertices, r2.vertex[0]);
                if tangent1.dot(tangent2) < 0.0 {
                    r2.vertex.swap(0, 1);
                    tangent2 = -tangent2;
                }
                r2.length = tangent2.length();
                debug_assert!(r2.length > 0.0);
                tangent2 /= r2.length;
                let mut t1_cross_t2 = tangent1.cross(tangent2);
                let sin_angle = t1_cross_t2.length();
                let mut normal2 = normal1;
                if sin_angle > 1.0e-6 {
                    t1_cross_t2 /= sin_angle;
                    normal2 = Quat::rotation(t1_cross_t2, asin(sin_angle)) * normal2;
                }
                r2.bishop = frame(normal2, tangent2);
                push(&mut stack, rods, to);
            }
        }

        // The heaviest vertex gives the mass of a rod
        for r in rods.iter_mut() {
            debug_assert!(r.vertex[0] != r.vertex[1]);
            r.inv_mass = std_min(vertices[r.vertex[0] as usize].inv_mass, vertices[r.vertex[1] as usize].inv_mass);
        }

        // The initial rotation between the rods
        for c in &mut self.rod_bend_twist_constraints {
            let [a, b] = c.rod.map(|r| rods[r as usize].bishop);
            c.omega0 = (a.conjugated() * b).normalized();
        }
        Ok(())
    }
}

#[cfg(all(test, not(loom)))]
mod tests {
    use super::*;
    use crate::soft_body::{RodBendTwist, RodStretchShear, SoftBodySharedSettingsVertex};
    use rustyjolt_math::Float3;

    /// The settings part of `TestCosseratRods`: an L shaped chain of which the last rod points backwards.
    #[test]
    fn rod_chain() {
        let mut settings = SoftBodySharedSettings::default();
        for [x, y] in [[0.0, 0.0], [0.0, -1.0], [0.0, -2.0], [1.0, -2.0], [2.0, -2.0]] {
            let inv_mass = if settings.vertices.is_empty() { 0.0 } else { 1.0 };
            let position = Float3::new(x, y, 0.0);
            settings.vertices.push(SoftBodySharedSettingsVertex::new(position, Float3::default(), inv_mass));
        }
        settings.rod_stretch_shear_constraints =
            [[0, 1], [1, 2], [2, 3], [4, 3]].map(|[a, b]| RodStretchShear::new(a, b, 0.0)).into();
        settings.rod_bend_twist_constraints =
            [[0, 1], [1, 2], [2, 3]].map(|[a, b]| RodBendTwist::new(a, b, 0.0)).into();
        settings.calculate_rod_properties().unwrap();

        let rods = &settings.rod_stretch_shear_constraints;
        assert_eq!(rods[3].vertex, [3, 4]);
        let inv_mass = |v: u32| settings.vertices[v as usize].inv_mass;
        for r in rods {
            assert!((r.length - 1.0).abs() <= 1.0e-5);
            assert_eq!(r.inv_mass, std_min(inv_mass(r.vertex[0]), inv_mass(r.vertex[1])));
            let tangent = position(&settings.vertices, r.vertex[1]) - position(&settings.vertices, r.vertex[0]);
            assert!(r.bishop.is_normalized(1.0e-5));
            assert!(r.bishop.rotate_axis_z().is_close(tangent.normalized(), 1.0e-10));
        }
        assert!(rods[0].bishop.is_close(rods[1].bishop, 1.0e-10));
        let bend_axis = Vec3::axis_z();
        let [a, b] = [rods[1], rods[2]].map(|r| r.bishop.conjugated() * bend_axis);
        assert!(a.is_close(b, 1.0e-10));

        let mut settings = settings.clone();
        settings.rod_bend_twist_constraints[0].rod[1] = 4;
        assert!(settings.calculate_rod_properties().is_err());
    }
}
