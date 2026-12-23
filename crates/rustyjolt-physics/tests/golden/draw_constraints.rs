// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What the constraints draw. See `oracle/src/PhysDrawConstraints.cpp`.

#![cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))] // `Vec3` to `RVec3`

use crate::constraints_basic::offset_shape;
use crate::constraints_hinge::{Layers, quat};
use crate::vec3;
use rustyjolt_core::{HASH_SEED, hash_bytes};
use rustyjolt_debug::*;
use rustyjolt_geometry::AABox;
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_stream::*;
use rustyjolt_testkit::{Golden, In, Out};
use std::collections::BTreeMap;
use std::io::{Result, Write};
use std::sync::{Arc, Mutex};

/// The minimum and maximum of NEON order -0 before 0, those of SSE do not.
fn no_negative_zero(b: &AABox) -> AABox {
    AABox { min: b.min + Vec3::zero(), max: b.max + Vec3::zero() }
}

/// The `Logger` of the oracle: a recorder, and beside its bytes what it does not record.
struct Logger {
    base: DebugRendererBase,
    recorder: DebugRendererRecorder,
    extra: Mutex<Vec<u32>>,
    /// The geometries with their normalized bounds, by the number of the original one.
    geometries: Mutex<BTreeMap<u64, GeometryRef>>,
}

impl Logger {
    fn new() -> Self {
        let logger = Self {
            base: DebugRendererBase::default(),
            recorder: DebugRendererRecorder::new(),
            extra: Mutex::default(),
            geometries: Mutex::default(),
        };
        logger.dynamic().initialize();
        logger.recorder.take_bytes();
        logger
    }

    fn dynamic(&self) -> &(dyn DebugRenderer + 'static) {
        self
    }

    fn push(&self, words: impl IntoIterator<Item = u32>) {
        self.extra.lock().unwrap().extend(words);
    }

    fn push_f32(&self, values: &[f32]) {
        self.push(values.iter().map(|v| if v.is_nan() { 0x7fc0_0000 } else { v.to_bits() }));
    }

    fn result(&self, o: &mut Out) {
        self.recorder.end_frame();
        let bytes = self.recorder.take_bytes();
        o.u32(bytes.len() as u32);
        o.u64(hash_bytes(&bytes, HASH_SEED));
        let words = std::mem::take(&mut *self.extra.lock().unwrap());
        let extra: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
        o.u64(hash_bytes(&extra, HASH_SEED));
    }
}

impl DebugRenderer for Logger {
    fn base(&self) -> &DebugRendererBase {
        &self.base
    }

    fn draw_line(&self, from: RVec3, to: RVec3, color: Color) {
        self.recorder.draw_line(from, to, color);
    }

    fn draw_triangle(&self, vertices: [RVec3; 3], color: Color, cast_shadow: CastShadow) {
        self.recorder.draw_triangle(vertices, color, cast_shadow);
    }

    fn create_triangle_batch(&self, triangles: &[Triangle]) -> Batch {
        self.recorder.create_triangle_batch(triangles)
    }

    fn create_indexed_batch(&self, vertices: &[Vertex], indices: &[u32]) -> Batch {
        self.recorder.create_indexed_batch(vertices, indices)
    }

    fn draw_geometry_with_bounds(&self, instance: &GeometryInstance, geometry: &GeometryRef) {
        let normalized = self
            .geometries
            .lock()
            .unwrap()
            .entry(geometry.id())
            .or_insert_with(|| {
                let mut normalized = Geometry::new(no_negative_zero(&geometry.bounds));
                normalized.lods.clone_from(&geometry.lods);
                GeometryRef::new(normalized)
            })
            .clone();
        let world = no_negative_zero(&instance.world_space_bounds);
        for v in [world.min, world.max] {
            self.push_f32(&[v.get_x(), v.get_y(), v.get_z()]);
        }
        self.push_f32(&[instance.lod_scale_sq]);
        self.recorder.draw_geometry_with_bounds(instance, &normalized);
    }

    fn draw_text_3d(&self, position: RVec3, text: &str, color: Color, height: f32) {
        #[cfg(not(feature = "double-precision"))]
        self.push_f32(&[position[0], position[1], position[2]]);
        #[cfg(feature = "double-precision")]
        for i in 0..3 {
            let bits = position[i].to_bits();
            self.push([bits as u32, (bits >> 32) as u32]);
        }
        self.push([color.get_u32()]);
        self.push_f32(&[height]);
        self.push(text.bytes().map(u32::from));
    }
}

fn body_settings(i: &mut In) -> BodyCreationSettings {
    let kind = i.u32();
    let half_extent = vec3(i);
    let (position, rotation) = (vec3(i), quat(i));
    let (linear, angular) = (vec3(i), vec3(i));
    let shape = offset_shape(kind, half_extent);
    let mut b = BodyCreationSettings::new(shape, position.into(), rotation, EMotionType::Dynamic, ObjectLayer(0));
    (b.linear_velocity, b.angular_velocity) = (linear, angular);
    b
}

fn body(i: &mut In) -> Body {
    Body::new(&body_settings(i), &Layers).unwrap()
}

fn point(i: &mut In) -> RVec3 {
    vec3(i).into()
}

fn axes(i: &mut In) -> (Vec3, Vec3) {
    let axis = vec3(i);
    (axis, axis.get_normalized_perpendicular())
}

fn space(i: &mut In) -> EConstraintSpace {
    [EConstraintSpace::LocalToBodyCOM, EConstraintSpace::WorldSpace][i.u32() as usize]
}

fn motor_state(i: &mut In) -> EMotorState {
    use EMotorState::*;
    [Off, Velocity, Position, PositionAndVelocity][i.u32() as usize]
}

fn swing_type(i: &mut In) -> ESwingType {
    [ESwingType::Cone, ESwingType::Pyramid][i.u32() as usize]
}

fn half(i: &mut In) -> f32 {
    0.5 * i.u32() as f32
}

fn draw<C: TwoBodyConstraint, S: TwoBodyConstraintSettings>(
    i: &mut In,
    o: &mut Out,
    fill: impl Fn(&mut In) -> S,
    create: impl Fn(BodyRef, BodyRef, &S) -> C,
    set_up: impl Fn(&mut In, &mut C),
) {
    let manager = BodyManager::new(2, 0, Arc::new(Layers));
    let fixed = i.u32();
    let ids = [1, 2].map(|side| if fixed == side { BodyID::INVALID } else { manager.add_body(body(i)).ok().unwrap() });
    let mut settings = fill(i);
    settings.base_mut().draw_constraint_size = i.f32();
    let lock = manager.lock_all_bodies();
    let all = lock.bodies();
    let [body1, body2] = ids.map(|id| all.get_or_fixed_to_world(id));
    let mut c = create(*body1, *body2, &settings);
    set_up(i, &mut c);
    c.setup_velocity_constraint(all, 1.0 / 60.0);
    frames(o, &c, all);
}

/// Two frames, so that the caches of the renderer are used.
fn frames(o: &mut Out, c: &impl TwoBodyConstraint, all: Bodies) {
    let logger = Logger::new();
    let renderer = logger.dynamic();
    c.draw_constraint(renderer, all);
    c.draw_constraint_limits(renderer, all);
    c.draw_constraint_reference_frame(renderer, all);
    logger.result(o);
    renderer.next_frame();
    c.draw_constraint_limits(renderer, all);
    c.draw_constraint(renderer, all);
    logger.result(o);
}

fn point_case(i: &mut In, o: &mut Out) {
    let fill = |i: &mut In| {
        let space = space(i);
        let (point1, point2) = (point(i), point(i));
        PointConstraintSettings { space, point1, point2, ..Default::default() }
    };
    draw(i, o, fill, PointConstraint::new, |_, _| {});
}

fn fixed_case(i: &mut In, o: &mut Out) {
    let fill = |i: &mut In| {
        let space = space(i);
        let (point1, point2) = (point(i), point(i));
        let ((axis_x1, axis_y1), (axis_x2, axis_y2)) = (axes(i), axes(i));
        let base = Default::default();
        let auto_detect_point = false;
        FixedConstraintSettings { base, space, auto_detect_point, point1, axis_x1, axis_y1, point2, axis_x2, axis_y2 }
    };
    draw(i, o, fill, FixedConstraint::new, |_, _| {});
}

fn cone_case(i: &mut In, o: &mut Out) {
    let fill = |i: &mut In| {
        let space = space(i);
        let (point1, point2) = (point(i), point(i));
        let (twist_axis1, twist_axis2) = (vec3(i), vec3(i));
        let base = Default::default();
        let half_cone_angle = i.f32();
        ConeConstraintSettings { base, space, point1, twist_axis1, point2, twist_axis2, half_cone_angle }
    };
    draw(i, o, fill, ConeConstraint::new, |_, _| {});
}

fn distance_case(i: &mut In, o: &mut Out) {
    let fill = |i: &mut In| {
        let space = space(i);
        let (point1, point2) = (point(i), point(i));
        let min_distance = i.f32();
        let max_distance = min_distance + i.f32();
        DistanceConstraintSettings { space, point1, point2, min_distance, max_distance, ..Default::default() }
    };
    draw(i, o, fill, DistanceConstraint::new, |_, _| {});
}

fn pulley_case(i: &mut In, o: &mut Out) {
    let fill = |i: &mut In| {
        let space = space(i);
        let (body_point1, body_point2) = (point(i), point(i));
        let (fixed_point1, fixed_point2) = (point(i), point(i));
        let ratio = i.f32();
        let min_length = i.f32();
        let max_length = min_length + i.f32();
        PulleyConstraintSettings {
            space,
            body_point1,
            fixed_point1,
            body_point2,
            fixed_point2,
            ratio,
            min_length,
            max_length,
            ..Default::default()
        }
    };
    draw(i, o, fill, PulleyConstraint::new, |_, _| {});
}

fn gear_case(i: &mut In, o: &mut Out) {
    let fill = |i: &mut In| {
        let space = space(i);
        let (hinge_axis1, hinge_axis2) = (vec3(i), vec3(i));
        let ratio = i.f32();
        GearConstraintSettings { space, hinge_axis1, hinge_axis2, ratio, ..Default::default() }
    };
    draw(i, o, fill, GearConstraint::new, |_, _| {});
}

fn rack_and_pinion_case(i: &mut In, o: &mut Out) {
    let fill = |i: &mut In| {
        let space = space(i);
        let (hinge_axis, slider_axis) = (vec3(i), vec3(i));
        let ratio = i.f32();
        RackAndPinionConstraintSettings { space, hinge_axis, slider_axis, ratio, ..Default::default() }
    };
    draw(i, o, fill, RackAndPinionConstraint::new, |_, _| {});
}

fn hinge_case(i: &mut In, o: &mut Out) {
    let fill = |i: &mut In| {
        let space = space(i);
        let (point1, point2) = (point(i), point(i));
        let ((hinge_axis1, normal_axis1), (hinge_axis2, normal_axis2)) = (axes(i), axes(i));
        let limits_min = -0.5 * i.u32() as f32;
        let limits_max = half(i);
        HingeConstraintSettings {
            space,
            point1,
            hinge_axis1,
            normal_axis1,
            point2,
            hinge_axis2,
            normal_axis2,
            limits_min,
            limits_max,
            ..Default::default()
        }
    };
    draw(i, o, fill, HingeConstraint::new, |_, _| {});
}

fn slider_case(i: &mut In, o: &mut Out) {
    let fill = |i: &mut In| {
        let space = space(i);
        let (point1, point2) = (point(i), point(i));
        let ((slider_axis1, normal_axis1), (slider_axis2, normal_axis2)) = (axes(i), axes(i));
        let mut s = SliderConstraintSettings {
            space,
            point1,
            slider_axis1,
            normal_axis1,
            point2,
            slider_axis2,
            normal_axis2,
            ..Default::default()
        };
        if i.u32() == 0 {
            s.limits_min = -i.f32();
            s.limits_max = i.f32();
        }
        s
    };
    draw(i, o, fill, SliderConstraint::new, |i, c| {
        c.set_motor_state(motor_state(i));
        c.set_target_position(i.f32());
        c.set_target_velocity(i.f32());
    });
}

fn swing_twist_case(i: &mut In, o: &mut Out) {
    let fill = |i: &mut In| {
        let space = space(i);
        let (position1, position2) = (point(i), point(i));
        let ((twist_axis1, plane_axis1), (twist_axis2, plane_axis2)) = (axes(i), axes(i));
        let swing_type = swing_type(i);
        let normal_half_cone_angle = half(i);
        let plane_half_cone_angle = half(i);
        let twist_min_angle = -0.5 * i.u32() as f32;
        let twist_max_angle = half(i);
        SwingTwistConstraintSettings {
            space,
            position1,
            twist_axis1,
            plane_axis1,
            position2,
            twist_axis2,
            plane_axis2,
            swing_type,
            normal_half_cone_angle,
            plane_half_cone_angle,
            twist_min_angle,
            twist_max_angle,
            ..Default::default()
        }
    };
    draw(i, o, fill, SwingTwistConstraint::new, |i, c| {
        c.set_swing_motor_state(motor_state(i));
        c.set_twist_motor_state(motor_state(i));
        c.set_target_angular_velocity_cs(vec3(i));
        c.set_target_orientation_cs(quat(i));
    });
}

const AXES: [EAxis; EAxis::NUM] = [
    EAxis::TranslationX,
    EAxis::TranslationY,
    EAxis::TranslationZ,
    EAxis::RotationX,
    EAxis::RotationY,
    EAxis::RotationZ,
];

fn six_dof_case(i: &mut In, o: &mut Out) {
    let fill = |i: &mut In| {
        let space = space(i);
        let (position1, position2) = (point(i), point(i));
        let ((axis_x1, axis_y1), (axis_x2, axis_y2)) = (axes(i), axes(i));
        let mut s = SixDOFConstraintSettings {
            space,
            position1,
            axis_x1,
            axis_y1,
            position2,
            axis_x2,
            axis_y2,
            swing_type: swing_type(i),
            ..Default::default()
        };
        for axis in AXES {
            let kind = i.u32();
            let min = -0.5 * i.u32() as f32;
            let max = half(i);
            match kind {
                1 => s.make_fixed_axis(axis),
                2 => s.set_limited_axis(axis, min, max),
                _ => {}
            }
        }
        s
    };
    draw(i, o, fill, SixDOFConstraint::new, |i, c| {
        for axis in AXES {
            c.set_motor_state(axis, motor_state(i));
        }
        let mut velocity = vec3(i);
        if i.u32() == 0 {
            velocity = Vec3::zero();
        }
        c.set_target_angular_velocity_cs(velocity);
        c.set_target_orientation_cs(quat(i));
    });
}

fn path_case(i: &mut In, o: &mut Out) {
    let fill = |i: &mut In| {
        let mut path = PathConstraintPathHermite { is_looping: i.u32() != 0, ..Default::default() };
        let num_points = if path.is_looping { 4 } else { i.u32() };
        let circle = [Vec3::axis_x(), Vec3::axis_z(), -Vec3::axis_x(), -Vec3::axis_z()];
        for n in 0..num_points as usize {
            let jitter = vec3(i);
            let position = if path.is_looping { 2.0 * circle[n] } else { Vec3::new(1.5 * n as f32, 0.0, 0.0) };
            let tangent = if path.is_looping { circle[(n + 1) % 4] } else { Vec3::axis_x() };
            let tangent = (tangent + jitter).normalized();
            let normal = (Vec3::axis_y() - tangent.get_y() * tangent).normalized();
            path.add_point(position + jitter, tangent, normal);
        }
        let path_position = vec3(i);
        let path_rotation = quat(i);
        let path_fraction = i.f32();
        PathConstraintSettings {
            path: Some(Arc::new(path)),
            path_position,
            path_rotation,
            path_fraction,
            ..Default::default()
        }
    };
    draw(i, o, fill, PathConstraint::new, |i, c| {
        c.set_position_motor_state(motor_state(i));
        c.set_target_path_fraction(i.f32());
        c.set_target_velocity(i.f32());
    });
}

/// Friction and velocity motors without a position motor, on a free and on a limited rotation.
fn six_dof_motors_case(i: &mut In, o: &mut Out) {
    let fill = |i: &mut In| {
        let space = space(i);
        let (position1, position2) = (point(i), point(i));
        let mut s = SixDOFConstraintSettings { space, position1, position2, ..Default::default() };
        let limited = i.u32() != 0;
        for axis in &AXES[3..] {
            if limited {
                s.set_limited_axis(*axis, -1.0, 1.0);
            }
            s.max_friction[*axis as usize] = i.u32() as f32;
        }
        s
    };
    draw(i, o, fill, SixDOFConstraint::new, |i, c| {
        for axis in &AXES[3..] {
            c.set_motor_state(*axis, motor_state(i));
        }
        c.set_target_angular_velocity_cs(vec3(i));
        c.set_target_orientation_cs(quat(i));
    });
}

/// Two equal bodies and points, so that the length is 0, the same as a limit or below it.
fn distance_edges_case(i: &mut In, o: &mut Out) {
    let manager = BodyManager::new(2, 0, Arc::new(Layers));
    let b = body_settings(i);
    let ids = [(); 2].map(|()| manager.add_body(Body::new(&b, &Layers).unwrap()).ok().unwrap());
    let min_distance = i.u32() as f32;
    let max_distance = min_distance + i.u32() as f32;
    let space = EConstraintSpace::LocalToBodyCOM;
    let settings = DistanceConstraintSettings { space, min_distance, max_distance, ..Default::default() };
    let lock = manager.lock_all_bodies();
    let all = lock.bodies();
    let [body1, body2] = ids.map(|id| all.get_or_fixed_to_world(id));
    let mut c = DistanceConstraint::new(*body1, *body2, &settings);
    c.setup_velocity_constraint(all, 1.0 / 60.0);
    frames(o, &c, all);
}

/// The length is the minimum or the maximum length.
fn pulley_edges_case(i: &mut In, o: &mut Out) {
    let fill = |i: &mut In| {
        let space = EConstraintSpace::LocalToBodyCOM;
        let (body_point1, body_point2) = (point(i), point(i));
        let (fixed_point1, fixed_point2) = (point(i), point(i));
        PulleyConstraintSettings { space, body_point1, fixed_point1, body_point2, fixed_point2, ..Default::default() }
    };
    draw(i, o, fill, PulleyConstraint::new, |i, c| {
        let length = c.get_current_length();
        let kind = i.u32();
        let min = if kind == 2 { 0.0 } else { length };
        c.set_length(min, if kind == 0 { length + 1.0 } else { length });
    });
}

/// Limits of a full turn are no limits.
fn hinge_edges_case(i: &mut In, o: &mut Out) {
    let fill = |i: &mut In| {
        let space = space(i);
        let (point1, point2) = (point(i), point(i));
        let ((hinge_axis1, normal_axis1), (hinge_axis2, normal_axis2)) = (axes(i), axes(i));
        let limits_min = if i.u32() != 0 { -core::f32::consts::PI } else { -1.0 };
        let limits_max = if i.u32() != 0 { core::f32::consts::PI } else { 1.0 };
        HingeConstraintSettings {
            space,
            point1,
            hinge_axis1,
            normal_axis1,
            point2,
            hinge_axis2,
            normal_axis2,
            limits_min,
            limits_max,
            ..Default::default()
        }
    };
    draw(i, o, fill, HingeConstraint::new, |_, _| {});
}

/// A line along the x axis whose end is a sum of the steps of `draw_path`, or whose closest point is not a number.
#[derive(Default)]
struct LinePath {
    end: f32,
    nan: bool,
}

rtti!(LinePath, "LinePath": dyn PathConstraintPath {});

impl BinaryState for LinePath {
    fn save_binary_state(&self, _: &mut dyn Write) -> Result<()> {
        Ok(())
    }

    fn restore_binary_state(&mut self, _: &mut StreamIn) -> Result<()> {
        Ok(())
    }
}

impl PathConstraintPath for LinePath {
    fn get_path_max_fraction(&self) -> f32 {
        self.end
    }

    fn get_closest_point(&self, _: Vec3, _: f32) -> f32 {
        if self.nan { f32::NAN } else { 0.0 }
    }

    fn get_point_on_path(&self, fraction: f32) -> PathPoint {
        let [tangent, normal, binormal] = [Vec3::axis_x(), Vec3::axis_y(), Vec3::axis_z()];
        PathPoint { position: Vec3::new(fraction, 0.0, 0.0), tangent, normal, binormal }
    }

    fn is_looping(&self) -> bool {
        false
    }
}

fn path_edges_case(i: &mut In, o: &mut Out) {
    let fill = |i: &mut In| {
        let steps = i.u32();
        let end = (0..steps).fold(0.0, |sum, _| sum + 0.1);
        let path = LinePath { end, nan: i.u32() != 0 };
        let path_position = vec3(i);
        let path_rotation = quat(i);
        PathConstraintSettings { path: Some(Arc::new(path)), path_position, path_rotation, ..Default::default() }
    };
    draw(i, o, fill, PathConstraint::new, |_, _| {});
}

#[test]
fn draw_constraints() {
    let golden = Golden::load("phys.draw_constraints");
    golden.check("point", point_case);
    golden.check("fixed", fixed_case);
    golden.check("cone", cone_case);
    golden.check("distance", distance_case);
    golden.check("pulley", pulley_case);
    golden.check("gear", gear_case);
    golden.check("rack_and_pinion", rack_and_pinion_case);
    golden.check("hinge", hinge_case);
    golden.check("slider", slider_case);
    golden.check("swing_twist", swing_twist_case);
    golden.check("six_dof", six_dof_case);
    golden.check("path", path_case);
    golden.check("six_dof_motors", six_dof_motors_case);
    golden.check("distance_edges", distance_edges_case);
    golden.check("pulley_edges", pulley_edges_case);
    golden.check("hinge_edges", hinge_edges_case);
    golden.check("path_edges", path_edges_case);
}
