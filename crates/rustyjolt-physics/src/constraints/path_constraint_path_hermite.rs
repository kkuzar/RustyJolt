// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::*;
use rustyjolt_math::{Vec3, Vec4, clamp};
use rustyjolt_stream::{BinaryState, StreamIn, rtti};
use std::io::{Error, ErrorKind, Result, Write};

/// A path of Hermite splines.
#[derive(Clone, Debug, Default)]
pub struct PathConstraintPathHermite {
    /// See [`PathConstraintPath::is_looping`]. As in C++, the ObjectStream does not save it.
    pub is_looping: bool,
    /// The points. A path needs at least 2, or 1 when it is a loop. With fewer, C++ reads outside of the array; here such a
    /// path is a point.
    pub points: Vec<PathConstraintPathHermitePoint>,
}

/// A point of a [`PathConstraintPathHermite`]. C++ calls it `PathConstraintPathHermite::Point`.
#[derive(Clone, Copy, Debug, Default)]
pub struct PathConstraintPathHermitePoint {
    /// The position.
    pub position: Vec3,
    /// The tangent, with any length.
    pub tangent: Vec3,
    /// The normal.
    pub normal: Vec3,
}

rtti!(PathConstraintPathHermitePoint, "PathConstraintPathHermite::Point" {
    "mPosition": position, "mTangent": tangent, "mNormal": normal
});
rtti!(PathConstraintPathHermite, "PathConstraintPathHermite": dyn PathConstraintPath { "mPoints": points });

impl PathConstraintPathHermite {
    /// Adds a point at the end.
    pub fn add_point(&mut self, position: Vec3, tangent: Vec3, normal: Vec3) {
        self.points.push(PathConstraintPathHermitePoint { position, tangent, normal });
    }
}

/// The position and the tangent of a segment. In C++ `sCalculatePositionAndTangent`.
#[inline]
fn position_and_tangent(p1: Lanes, m1: Lanes, p2: Lanes, m2: Lanes, t: f32) -> (Lanes, Lanes) {
    let t2 = t * t;
    let t3 = t * t2;
    let h00 = 2.0 * t3 - 3.0 * t2 + 1.0;
    let h10 = t3 - 2.0 * t2 + t;
    let h01 = -2.0 * t3 + 3.0 * t2;
    let h11 = t3 - t2;

    // The derivatives of the factors
    let ddt_h00 = 6.0 * (t2 - t);
    let ddt_h10 = 3.0 * t2 - 4.0 * t + 1.0;
    let ddt_h01 = -ddt_h00;
    let ddt_h11 = 3.0 * t2 - 2.0 * t;

    (h00 * p1 + h10 * m1 + h01 * p2 + h11 * m2, ddt_h00 * p1 + ddt_h10 * m1 + ddt_h01 * p2 + ddt_h11 * m2)
}

/// An interval for the point of a segment that is nearest to the origin, from 4 bisections. Newton Raphson solves a
/// polynomial of the 5th degree, so `[0, 1]` is too large. In C++ `sCalculateClosestPointThroughBisection`.
fn interval_through_bisection(p1: Lanes, m1: Lanes, p2: Lanes, m2: Lanes) -> (f32, f32) {
    // The distance is smallest where P(t) . Tangent(t) = 0
    let ddt_min = p1.dot(m1);
    if ddt_min.abs() < 1.0e-6 {
        return (0.0, 0.0);
    }
    let ddt_min_negative = ddt_min < 0.0;
    let ddt_max = p2.dot(m2);
    if ddt_max.abs() < 1.0e-6 {
        return (1.0, 1.0);
    }
    let (mut t_min, mut t_max) = (0.0, 1.0);
    // Without a change of sign the bisection cannot find the root
    if ddt_min_negative != (ddt_max < 0.0) {
        for _ in 0..4 {
            let t_mid = 0.5 * (t_min + t_max);
            let (position, tangent) = position_and_tangent(p1, m1, p2, m2, t_mid);
            let ddt_mid = position.dot(tangent);
            if ddt_mid.abs() < 1.0e-6 {
                return (t_mid, t_mid);
            }
            if (ddt_mid < 0.0) == ddt_min_negative {
                t_min = t_mid;
            } else {
                t_max = t_mid;
            }
        }
    }
    (t_min, t_max)
}

/// The `t` of the point that is nearest to the origin, and its squared distance. Stops when `t` leaves the interval. In
/// C++ `sCalculateClosestPointThroughNewtonRaphson`.
fn closest_through_newton_raphson(p1: Lanes, m1: Lanes, p2: Lanes, m2: Lanes, t_min: f32, t_max: f32) -> (f32, f32) {
    let mut position = Lanes::zero();
    let interval = t_max - t_min;
    let mut t = 0.5 * (t_min + t_max);
    for _ in 0..10 {
        let tangent;
        (position, tangent) = position_and_tangent(p1, m1, p2, m2, t);
        let ddt = position.dot(tangent);

        let d2dt_h00 = 12.0 * t - 6.0;
        let d2dt_h10 = 6.0 * t - 4.0;
        let d2dt_h01 = -d2dt_h00;
        let d2dt_h11 = 6.0 * t - 2.0;
        let ddt_tangent = d2dt_h00 * p1 + d2dt_h10 * m1 + d2dt_h01 * p2 + d2dt_h11 * m2;
        let d2dt = tangent.dot(tangent) + position.dot(ddt_tangent);

        // A flat curve has many nearest points
        if d2dt == 0.0 {
            break;
        }
        let delta = clamp(-ddt / d2dt, -interval, interval);
        if (t > t_max && delta > 0.0) || (t < t_min && delta < 0.0) {
            break;
        }
        t += delta;
        if delta.abs() < 1.0e-4 {
            break;
        }
    }
    (t, position.dot(position))
}

impl PathConstraintPathHermite {
    /// The segment of a fraction and the place in it.
    fn get_index_and_t(&self, fraction: f32) -> (usize, f32) {
        let num_points = self.points.len() as i32;
        let index = fraction as i32;
        let t = fraction - index as f32;
        if self.is_looping {
            if let [first, .., last] = self.points[..] {
                debug_assert!(!first.position.is_close(last.position, 1.0e-12), "the ends of a loop must differ");
            }
            (index.rem_euclid(num_points) as usize, t)
        } else if index < 0 {
            (0, 0.0)
        } else if index >= num_points - 1 {
            ((num_points - 2).max(0) as usize, 1.0)
        } else {
            (index as usize, t)
        }
    }
}

impl PathConstraintPath for PathConstraintPathHermite {
    fn get_path_max_fraction(&self) -> f32 {
        let num_points = self.points.len();
        (if self.is_looping { num_points } else { num_points.saturating_sub(1) }) as f32
    }

    fn get_closest_point(&self, position: Vec3, _fraction_hint: f32) -> f32 {
        let Some(last) = self.points.last() else { return 0.0 };
        let num_points = self.points.len();
        // In lanes, because this takes most of the time of the constraint
        let position = Lanes::from(position);
        let length_sq = |v: Lanes| v.dot(v);

        // The loop does not visit the last point of an open path
        let mut best_dist_sq = length_sq(Lanes::from(last.position) - position);
        let mut best_t = (num_points - 1) as f32;

        for i in 0..if self.is_looping { num_points } else { num_points - 1 } {
            let (p1, p2) = (&self.points[i], &self.points[(i + 1) % num_points]);
            // The curve relative to the position
            let (p1_pos, p2_pos) = (Lanes::from(p1.position) - position, Lanes::from(p2.position) - position);
            let (m1, m2) = (Lanes::from(p1.tangent), Lanes::from(p2.tangent));

            let dist_sq = length_sq(p1_pos);
            if dist_sq < best_dist_sq {
                (best_t, best_dist_sq) = (i as f32, dist_sq);
            }

            let (t_min, t_max) = interval_through_bisection(p1_pos, m1, p2_pos, m2);
            let (t, dist_sq) = if t_min == t_max {
                let (position, _) = position_and_tangent(p1_pos, m1, p2_pos, m2, t_min);
                (t_min, length_sq(position))
            } else {
                closest_through_newton_raphson(p1_pos, m1, p2_pos, m2, t_min, t_max)
            };
            if (0.0..=1.0).contains(&t) && dist_sq < best_dist_sq {
                (best_t, best_dist_sq) = (i as f32 + t, dist_sq);
            }
        }
        best_t
    }

    fn get_point_on_path(&self, fraction: f32) -> PathPoint {
        if self.points.is_empty() {
            let [tangent, normal, binormal] = [Vec3::axis_x(), Vec3::axis_y(), Vec3::axis_z()];
            return PathPoint { position: Vec3::zero(), tangent, normal, binormal };
        }
        let (index, t) = self.get_index_and_t(fraction);
        let (p1, p2) = (&self.points[index], &self.points[(index + 1) % self.points.len()]);
        let [p1_pos, m1, p2_pos, m2] = [p1.position, p1.tangent, p2.position, p2.tangent].map(Lanes::from);
        let (position, tangent) = position_and_tangent(p1_pos, m1, p2_pos, m2, t);
        let (position, tangent) = (Vec3::from(position), Vec3::from(tangent).normalized());

        // The normal is interpolated linearly and then made perpendicular to the other two
        let normal = (1.0 - t) * p1.normal + t * p2.normal;
        let binormal = normal.cross(tangent).normalized();
        let normal = tangent.cross(binormal);
        debug_assert!(normal.is_normalized(1.0e-6));
        PathPoint { position, tangent, normal, binormal }
    }

    fn is_looping(&self) -> bool {
        self.is_looping
    }
}

/// The 48 bytes of C++, with the W of each `Vec3`, which is Z.
impl BinaryState for PathConstraintPathHermitePoint {
    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        [self.position, self.tangent, self.normal]
            .iter()
            .try_for_each(|v| Vec4::from_vec3(*v, v.get_z()).save_binary_state(stream))
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        for v in [&mut self.position, &mut self.tangent, &mut self.normal] {
            let mut read = Vec4::zero();
            read.restore_binary_state(stream)?;
            *v = Vec3::from(read);
        }
        Ok(())
    }
}

impl BinaryState for PathConstraintPathHermite {
    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.is_looping.save_binary_state(stream)?;
        self.points.save_binary_state(stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.is_looping.restore_binary_state(stream)?;
        self.points.restore_binary_state(stream)?;
        if self.points.len() < if self.is_looping { 1 } else { 2 } {
            return Err(Error::new(ErrorKind::InvalidData, "A path has too few points"));
        }
        Ok(())
    }
}
