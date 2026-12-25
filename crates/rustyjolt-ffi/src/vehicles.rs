// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Vehicles: cars, motorcycles and vehicles with tracks.

use crate::constraints::{Spring, axis, is_good, movement, spring};
use crate::types::*;
use crate::world::World;
use rustyjolt::math;
use rustyjolt::physics as jolt;
use rustyjolt::physics::{BodyID, BodyRef};
use rustyjolt::stream::{LinearCurve, LinearCurvePoint};
use std::any::Any;
use std::collections::BTreeSet;
use std::f32::consts::PI;
use std::ops::RangeInclusive;
use std::sync::Arc;

/// For radii and widths (m).
const SIZES: RangeInclusive<f32> = 0.01..=100.0;
/// For the lengths of a suspension (m).
const LENGTHS: RangeInclusive<f32> = 0.0..=100.0;
/// For the moments of inertia of an engine, a wheel or a track (kg m²).
const INERTIAS: RangeInclusive<f32> = 1.0e-3..=1.0e6;
/// For torques (N m) and the springs of a vehicle.
const TORQUES: RangeInclusive<f32> = 0.0..=1.0e8;
/// For damping (1/s) and times (s).
const DAMPINGS: RangeInclusive<f32> = 0.0..=1.0e3;
/// For gears and differentials.
const RATIOS: RangeInclusive<f32> = 0.01..=100.0;
/// For limited slip.
const SLIP_RATIOS: RangeInclusive<f32> = 1.001..=f32::MAX;
const MAX_WHEELS: usize = 100;
const RPMS: RangeInclusive<f32> = 1.0..=1.0e6;

/// A point of a curve, which is straight between two points, and constant before the first and after the last one.
#[derive(Clone, Copy, Debug, uniffi::Record)]
#[allow(missing_docs)]
pub struct CurvePoint {
    /// Larger than that of the last point, from 0 to 1e3.
    pub x: f32,
    pub y: f32,
}

/// The arguments of [`World::add_vehicle`]. In the space of the body, forward is +Z, up is +Y, left is +X and right is -X.
#[derive(Clone, Debug, uniffi::Record)]
pub struct VehicleSettings {
    /// The dynamic body that has the wheels. It must be in the world.
    pub body: u64,
    /// From 1 to 100.
    pub wheels: Vec<WheelSettings>,
    /// What moves it.
    pub drive: VehicleDrive,
    /// How the wheels find the ground.
    pub wheel_test: WheelTest,
    /// Springs between two wheels against the roll in curves.
    #[uniffi(default = [])]
    pub anti_roll_bars: Vec<AntiRollBar>,
    /// The largest angle (rad, to π) between its Y and up. By default it has no limit.
    #[uniffi(default)]
    pub max_tilt: Option<f32>,
}

/// How a wheel finds the ground, in the object layer of the body of the vehicle. It ignores collision groups, so a wheel also
/// stands on a body that the chassis does not touch. It also ignores soft bodies: a wheel stands on the ground below a cloth.
#[derive(Clone, Copy, Debug, uniffi::Enum)]
pub enum WheelTest {
    /// With a ray: fast, but the wheel falls into small gaps. Ground that is steeper than 80° is a wall, and up is
    /// always +Y of the world.
    Ray,
    /// With a sphere that is not larger than a wheel. Steep ground is a wall as for `Ray`.
    Sphere {
        /// For example half the width of a wheel.
        radius: f32,
    },
    /// With a cylinder of the size of the wheel: slower, and the best one.
    Cylinder,
}

/// A wheel with its suspension.
#[derive(Clone, Debug, uniffi::Record)]
pub struct WheelSettings {
    /// Where the suspension begins, relative to the origin of the body.
    pub position: Vec3,
    /// Down, with length 1 and at most 60° from -Y, which is the default. The wheel steers around it.
    #[uniffi(default)]
    pub suspension_direction: Option<Vec3>,
    /// The length when it is fully pressed (m, to 100).
    #[uniffi(default = 0.3)]
    pub suspension_min_length: f32,
    /// The length without load (m, to 100).
    #[uniffi(default = 0.5)]
    pub suspension_max_length: f32,
    /// By default 1.5 Hz with a damping of 0.5.
    #[uniffi(default)]
    pub suspension_spring: Option<Spring>,
    /// In m, from 0.01 to 100.
    #[uniffi(default = 0.3)]
    pub radius: f32,
    /// In m, from 0.01 to 100.
    #[uniffi(default = 0.1)]
    pub width: f32,
    /// How far it can steer (rad, to π/2). By default 0, not the 70° of Jolt, so give it to the front wheels. This and all
    /// below are not for tracks.
    #[uniffi(default = 0.0)]
    pub max_steer_angle: f32,
    /// In kg m², from 1e-3 to 1e6.
    #[uniffi(default = 0.9)]
    pub inertia: f32,
    /// How fast it stops to turn (1/s, to 1e3).
    #[uniffi(default = 0.2)]
    pub angular_damping: f32,
    /// In N m, to 1e8.
    #[uniffi(default = 1500.0)]
    pub max_brake_torque: f32,
    /// In N m, to 1e8. 0 for a wheel without a hand brake.
    #[uniffi(default = 4000.0)]
    pub max_hand_brake_torque: f32,
    /// The friction along the wheel (Y, to 10) for the slip (X): the difference of the speeds of tire and ground, divided by
    /// that of the ground. By default that of a normal tire.
    #[uniffi(default = [])]
    pub longitudinal_friction: Vec<CurvePoint>,
    /// The friction sideways (Y, to 10) for the angle of the slip in degrees (X).
    #[uniffi(default = [])]
    pub lateral_friction: Vec<CurvePoint>,
}

/// See [`VehicleSettings::anti_roll_bars`].
#[derive(Clone, Copy, Debug, uniffi::Record)]
#[allow(missing_docs)]
pub struct AntiRollBar {
    /// The one at +X.
    pub left_wheel: u32,
    pub right_wheel: u32,
    /// In N/m, to 1e8.
    #[uniffi(default = 1000.0)]
    pub stiffness: f32,
}

/// The kinds of vehicles.
#[derive(Clone, Debug, uniffi::Enum)]
pub enum VehicleDrive {
    /// A car or a motorcycle.
    Wheels(WheelDrive),
    /// A tank.
    Tracks(TrackDrive),
}

/// The drive of a car or a motorcycle.
#[derive(Clone, Debug, uniffi::Record)]
#[allow(missing_docs)]
pub struct WheelDrive {
    /// Which wheels the engine turns, at most 16. Without any it only rolls.
    #[uniffi(default = [])]
    pub differentials: Vec<Differential>,
    /// When a differential is this times faster than another one, all torque goes to the slower one. More than 1.
    #[uniffi(default = 1.4)]
    pub limited_slip_ratio: f32,
    #[uniffi(default)]
    pub engine: Option<EngineSettings>,
    #[uniffi(default)]
    pub transmission: Option<TransmissionSettings>,
    /// Makes it a motorcycle, which leans into curves and does not fall over.
    #[uniffi(default)]
    pub lean: Option<LeanSettings>,
}

/// The drive of a tank. Each wheel must be in a track.
#[derive(Clone, Debug, uniffi::Record)]
#[allow(missing_docs)]
pub struct TrackDrive {
    /// The one at +X.
    pub left: TrackSettings,
    pub right: TrackSettings,
    /// By default with 500 to 4000 RPM.
    #[uniffi(default)]
    pub engine: Option<EngineSettings>,
    /// By default with the gears 4, 3, 2, 1, -4 and -3, and shifts at 1000 and 3500 RPM.
    #[uniffi(default)]
    pub transmission: Option<TransmissionSettings>,
}

/// It gives the torque of the engine to one or two wheels.
#[derive(Clone, Copy, Debug, uniffi::Record)]
#[allow(missing_docs)]
pub struct Differential {
    /// The one at +X.
    pub left_wheel: Option<u32>,
    pub right_wheel: Option<u32>,
    /// How much faster the gear box turns than the wheels, from 0.01 to 100.
    #[uniffi(default = 3.42)]
    pub ratio: f32,
    /// 0 gives all torque to the left wheel, 1 to the right one.
    #[uniffi(default = 0.5)]
    pub left_right_split: f32,
    /// When a wheel is this times faster than the other one, all torque goes to the slower one. More than 1.
    #[uniffi(default = 1.4)]
    pub limited_slip_ratio: f32,
    /// Its part of the torque. The sum over all differentials is 1.
    #[uniffi(default = 1.0)]
    pub engine_torque_ratio: f32,
}

/// An engine. The defaults are for a car.
#[derive(Clone, Debug, uniffi::Record)]
pub struct EngineSettings {
    /// In N m, to 1e8.
    #[uniffi(default = 500.0)]
    pub max_torque: f32,
    /// The RPM without gas, at least 1.
    #[uniffi(default = 1000.0)]
    pub min_rpm: f32,
    /// To 1e6.
    #[uniffi(default = 6000.0)]
    pub max_rpm: f32,
    /// The part of `max_torque` (Y) for the RPM divided by `max_rpm` (X). By default 0.8 to 1.
    #[uniffi(default = [])]
    pub torque_curve: Vec<CurvePoint>,
    /// In kg m², from 1e-3 to 1e6.
    #[uniffi(default = 0.5)]
    pub inertia: f32,
    /// How fast it stops to turn (1/s, to 1e3).
    #[uniffi(default = 0.2)]
    pub angular_damping: f32,
}

/// A gear box. The defaults are for a car. The times (s, to 1e3) and RPMs are for an automatic one.
#[derive(Clone, Debug, uniffi::Record)]
pub struct TransmissionSettings {
    /// If [`World::set_gear`] shifts.
    #[uniffi(default = false)]
    pub is_manual: bool,
    /// How much faster the engine turns, from 0.01 to 100. By default 2.66, 1.78, 1.3, 1 and 0.74.
    #[uniffi(default = [])]
    pub gear_ratios: Vec<f32>,
    /// The same for the reverse gears, but negative. By default -2.9.
    #[uniffi(default = [])]
    pub reverse_gear_ratios: Vec<f32>,
    /// How long a shift takes.
    #[uniffi(default = 0.5)]
    pub switch_time: f32,
    /// How long the clutch then needs.
    #[uniffi(default = 0.3)]
    pub clutch_release_time: f32,
    /// The time until the next shift.
    #[uniffi(default = 0.5)]
    pub switch_latency: f32,
    /// Below `max_rpm` of the engine.
    #[uniffi(default = 4000.0)]
    pub shift_up_rpm: f32,
    /// Below `shift_up_rpm`.
    #[uniffi(default = 2000.0)]
    pub shift_down_rpm: f32,
    /// The torque of the clutch for a difference of 1 rad/s, from 0.01 to 1e3.
    #[uniffi(default = 10.0)]
    pub clutch_strength: f32,
}

/// How a motorcycle leans.
#[derive(Clone, Copy, Debug, uniffi::Record)]
pub struct LeanSettings {
    /// In rad, to 1.5.
    #[uniffi(default = 0.7853982)]
    pub max_angle: f32,
    /// The spring that turns it to the right angle (N m/rad, to 1e8).
    #[uniffi(default = 5000.0)]
    pub stiffness: f32,
    /// In N m s/rad, to 1e8. Times the time of a collision step, it must be less than 0.8 times the inertia of the body
    /// around its forward axis, else the motorcycle spins. The default needs 21 kg m² with 1/60 s.
    #[uniffi(default = 1000.0)]
    pub damping: f32,
    /// From 0, the angle changes at once, to 1, it never changes.
    #[uniffi(default = 0.8)]
    pub smoothing: f32,
}

/// A track of a tank.
#[derive(Clone, Debug, uniffi::Record)]
pub struct TrackSettings {
    /// The wheel that the engine turns.
    pub driven_wheel: u32,
    /// All wheels of this track.
    pub wheels: Vec<u32>,
    /// Of the track with its wheels (kg m², from 1e-3 to 1e6).
    #[uniffi(default = 10.0)]
    pub inertia: f32,
    /// How fast it stops to turn (1/s, to 1e3).
    #[uniffi(default = 0.5)]
    pub angular_damping: f32,
    /// In N m, to 1e8.
    #[uniffi(default = 15000.0)]
    pub max_brake_torque: f32,
    /// How much faster the gear box turns than the driven wheel, from 0.01 to 100.
    #[uniffi(default = 6.0)]
    pub ratio: f32,
    /// To 10.
    #[uniffi(default = 4.0)]
    pub longitudinal_friction: f32,
    /// To 10.
    #[uniffi(default = 2.0)]
    pub lateral_friction: f32,
}

/// What the driver does.
#[derive(Clone, Copy, Debug, uniffi::Record)]
pub struct DriverInput {
    /// The gas pedal and the direction, from -1 to 1. With a manual gear box the gear has the direction.
    #[uniffi(default = 0.0)]
    pub forward: f32,
    /// Where a car steers to, from -1, left (+X), to 1, right (-X).
    #[uniffi(default = 0.0)]
    pub right: f32,
    /// From 0 to 1.
    #[uniffi(default = 0.0)]
    pub brake: f32,
    /// From 0 to 1, not for a tank.
    #[uniffi(default = 0.0)]
    pub hand_brake: f32,
    /// A tank steers with the speeds of its tracks: a factor from -1 to -0.01 or from 0.01 to 1.
    #[uniffi(default = 1.0)]
    pub left_track: f32,
    /// The same for the right track.
    #[uniffi(default = 1.0)]
    pub right_track: f32,
}

/// What a vehicle is doing.
#[derive(Clone, Debug, PartialEq, uniffi::Record)]
#[allow(missing_docs)]
pub struct VehicleState {
    pub engine_rpm: f32,
    /// 0 is neutral, 1 the first gear and -1 the first reverse gear.
    pub gear: i32,
    pub wheels: Vec<WheelState>,
}

/// What a wheel is doing.
#[derive(Clone, Copy, Debug, PartialEq, uniffi::Record)]
pub struct WheelState {
    /// The center of the wheel in the world.
    pub position: RVec3,
    /// For a model of the wheel in the axes of the body: its axle is X, and up is Y.
    pub rotation: Quat,
    /// The body that it touched in the last step.
    pub contact_body: Option<u64>,
    /// In m.
    pub suspension_length: f32,
    /// In rad/s.
    pub angular_velocity: f32,
}

fn curve(curve: &mut LinearCurve, points: &[CurvePoint]) -> Result<()> {
    if points.is_empty() {
        return Ok(());
    }
    curve.points.clear();
    let mut min = 0.0;
    for &CurvePoint { x, y } in points {
        check_range(x, min..=1.0e3, "x of a curve")?;
        curve.points.push(LinearCurvePoint { x, y: check_range(y, 0.0..=MAX_FACTOR, "y of a curve")? });
        // The engine divides by the difference
        min = x + 1.0e-3;
    }
    Ok(())
}

/// The engine has -1 for no wheel. It checks if the wheel exists.
fn wheel(index: Option<u32>) -> Result<i32> {
    index.map_or(Ok(-1), |i| i32::try_from(i).map_err(|_| invalid("there is no such wheel")))
}

impl WheelSettings {
    fn base(&self) -> Result<jolt::WheelSettingsBase> {
        let mut base = jolt::WheelSettingsBase {
            position: self.position.checked(100.0, "the position of a wheel")?,
            suspension_min_length: check_range(self.suspension_min_length, LENGTHS, "suspension_min_length")?,
            suspension_max_length: check_range(
                self.suspension_max_length,
                self.suspension_min_length..=*LENGTHS.end(),
                "suspension_max_length",
            )?,
            radius: check_range(self.radius, SIZES, "the radius of a wheel")?,
            width: check_range(self.width, SIZES, "the width of a wheel")?,
            ..Default::default()
        };
        if let Some(direction) = self.suspension_direction {
            base.suspension_direction = axis(direction)?;
            base.steering_axis = -base.suspension_direction;
            check(base.steering_axis.get_y() >= 0.5, "a suspension does not go down")?;
        }
        if self.suspension_spring.is_some() {
            base.suspension_spring = spring(self.suspension_spring)?;
            check(base.suspension_spring.has_stiffness(), "a suspension needs a stiffness")?;
        }
        Ok(base)
    }

    fn of_car(&self) -> Result<Arc<dyn jolt::WheelSettings>> {
        let mut settings = jolt::WheelSettingsWV {
            base: self.base()?,
            inertia: check_range(self.inertia, INERTIAS, "the inertia of a wheel")?,
            angular_damping: check_range(self.angular_damping, DAMPINGS, "the damping of a wheel")?,
            max_steer_angle: check_range(self.max_steer_angle, 0.0..=0.5 * PI, "max_steer_angle")?,
            max_brake_torque: check_range(self.max_brake_torque, TORQUES, "max_brake_torque")?,
            max_hand_brake_torque: check_range(self.max_hand_brake_torque, TORQUES, "max_hand_brake_torque")?,
            ..Default::default()
        };
        curve(&mut settings.longitudinal_friction, &self.longitudinal_friction)?;
        curve(&mut settings.lateral_friction, &self.lateral_friction)?;
        Ok(Arc::new(settings))
    }
}

impl EngineSettings {
    fn checked(&self) -> Result<jolt::VehicleEngineSettings> {
        let mut settings = jolt::VehicleEngineSettings {
            max_torque: check_range(self.max_torque, TORQUES, "max_torque")?,
            min_rpm: check_range(self.min_rpm, RPMS, "min_rpm")?,
            max_rpm: check_range(self.max_rpm, self.min_rpm..=*RPMS.end(), "max_rpm")?,
            inertia: check_range(self.inertia, INERTIAS, "the inertia of the engine")?,
            angular_damping: check_range(self.angular_damping, DAMPINGS, "the damping of the engine")?,
            ..Default::default()
        };
        curve(&mut settings.normalized_torque, &self.torque_curve)?;
        Ok(settings)
    }
}

impl TransmissionSettings {
    fn checked(&self) -> Result<jolt::VehicleTransmissionSettings> {
        let default = jolt::VehicleTransmissionSettings::default();
        let gears = |ratios: &[f32], sign: f32, default| {
            if ratios.is_empty() {
                return Ok(default);
            }
            check(ratios.len() <= 100, "a gear box has more than 100 gears")?;
            ratios.iter().map(|&r| check_range(sign * r, RATIOS, "a gear").map(|_| r)).collect::<Result<Vec<_>>>()
        };
        let time = |time, name| check_range(time, DAMPINGS, name);
        Ok(jolt::VehicleTransmissionSettings {
            mode: if self.is_manual { jolt::ETransmissionMode::Manual } else { jolt::ETransmissionMode::Auto },
            gear_ratios: gears(&self.gear_ratios, 1.0, default.gear_ratios)?,
            reverse_gear_ratios: gears(&self.reverse_gear_ratios, -1.0, default.reverse_gear_ratios)?,
            switch_time: time(self.switch_time, "switch_time")?,
            clutch_release_time: time(self.clutch_release_time, "clutch_release_time")?,
            switch_latency: time(self.switch_latency, "switch_latency")?,
            shift_up_rpm: check_range(self.shift_up_rpm, RPMS, "shift_up_rpm")?,
            shift_down_rpm: check_range(self.shift_down_rpm, RPMS, "shift_down_rpm")?,
            clutch_strength: check_range(self.clutch_strength, 0.01..=1.0e3, "clutch_strength")?,
        })
    }
}

/// Replaces the engine and the gear box where there are settings.
fn drive(
    engine: &mut jolt::VehicleEngineSettings,
    transmission: &mut jolt::VehicleTransmissionSettings,
    new_engine: Option<&EngineSettings>,
    new_transmission: Option<&TransmissionSettings>,
) -> Result<()> {
    if let Some(settings) = new_engine {
        *engine = settings.checked()?;
    }
    if let Some(settings) = new_transmission {
        *transmission = settings.checked()?;
    }
    let t = transmission;
    let is_below_max = t.mode == jolt::ETransmissionMode::Manual || t.shift_up_rpm < engine.max_rpm;
    check(t.shift_down_rpm < t.shift_up_rpm && is_below_max, "not shift_down_rpm < shift_up_rpm < max_rpm")
}

impl WheelDrive {
    fn checked(&self) -> Result<Arc<dyn jolt::VehicleControllerSettings>> {
        let slip = |ratio| check_range(ratio, SLIP_RATIOS, "limited_slip_ratio");
        let mut settings = jolt::WheeledVehicleControllerSettings {
            differential_limited_slip_ratio: slip(self.limited_slip_ratio)?,
            ..Default::default()
        };
        drive(&mut settings.engine, &mut settings.transmission, self.engine.as_ref(), self.transmission.as_ref())?;
        let sum: f32 = self.differentials.iter().map(|d| d.engine_torque_ratio).sum();
        let is_valid = self.differentials.is_empty() || (sum - 1.0).abs() <= 1.0e-3;
        check(is_valid && self.differentials.len() <= 16, "the sum of engine_torque_ratio is not 1")?;
        let mut driven = BTreeSet::new();
        for d in &self.differentials {
            let wheels: Vec<_> = d.left_wheel.into_iter().chain(d.right_wheel).collect();
            check(!wheels.is_empty(), "a differential has no wheel")?;
            // The speeds of the wheel become infinite
            check(wheels.into_iter().all(|wheel| driven.insert(wheel)), "a wheel is in two differentials")?;
            settings.differentials.push(jolt::VehicleDifferentialSettings {
                left_wheel: wheel(d.left_wheel)?,
                right_wheel: wheel(d.right_wheel)?,
                differential_ratio: check_range(d.ratio, RATIOS, "the ratio of a differential")?,
                left_right_split: check_range(d.left_right_split, 0.0..=1.0, "left_right_split")?,
                limited_slip_ratio: slip(d.limited_slip_ratio)?,
                // The engine needs a more exact sum
                engine_torque_ratio: check_range(d.engine_torque_ratio, 0.0..=1.01, "engine_torque_ratio")? / sum,
            });
        }
        let Some(lean) = self.lean else { return Ok(Arc::new(settings)) };
        Ok(Arc::new(jolt::MotorcycleControllerSettings {
            base: settings,
            max_lean_angle: check_range(lean.max_angle, 0.0..=1.5, "max_angle")?,
            lean_spring_constant: check_range(lean.stiffness, TORQUES, "stiffness")?,
            lean_spring_damping: check_range(lean.damping, TORQUES, "damping")?,
            lean_smoothing_factor: check_range(lean.smoothing, 0.0..=1.0, "smoothing")?,
            ..Default::default()
        }))
    }
}

impl TrackSettings {
    fn checked(&self) -> Result<jolt::VehicleTrackSettings> {
        check(self.wheels.len() <= MAX_WHEELS, "a track has more than 100 wheels")?;
        check(self.wheels.contains(&self.driven_wheel), "driven_wheel is not in the track")?;
        Ok(jolt::VehicleTrackSettings {
            driven_wheel: self.driven_wheel,
            wheels: self.wheels.clone(),
            inertia: check_range(self.inertia, INERTIAS, "the inertia of a track")?,
            angular_damping: check_range(self.angular_damping, DAMPINGS, "the damping of a track")?,
            max_brake_torque: check_range(self.max_brake_torque, TORQUES, "max_brake_torque")?,
            differential_ratio: check_range(self.ratio, RATIOS, "the ratio of a track")?,
        })
    }
}

impl TrackDrive {
    fn checked(&self) -> Result<Arc<dyn jolt::VehicleControllerSettings>> {
        let mut settings = jolt::TrackedVehicleControllerSettings {
            tracks: [self.left.checked()?, self.right.checked()?],
            ..Default::default()
        };
        drive(&mut settings.engine, &mut settings.transmission, self.engine.as_ref(), self.transmission.as_ref())?;
        Ok(Arc::new(settings))
    }

    /// The engine has the friction of a track in its wheels, and refuses a wheel without a track.
    fn wheel(&self, index: usize, wheel: &WheelSettings) -> Result<Arc<dyn jolt::WheelSettings>> {
        let is_left = self.left.wheels.iter().any(|&i| i as usize == index);
        let track = if is_left { &self.left } else { &self.right };
        let friction = |friction| check_range(friction, 0.0..=MAX_FACTOR, "the friction of a track");
        Ok(Arc::new(jolt::WheelSettingsTV {
            base: wheel.base()?,
            longitudinal_friction: friction(track.longitudinal_friction)?,
            lateral_friction: friction(track.lateral_friction)?,
        }))
    }
}

impl VehicleSettings {
    fn checked(&self) -> Result<jolt::VehicleConstraintSettings> {
        check(self.wheels.len() <= MAX_WHEELS, "a vehicle has more than 100 wheels")?;
        let (wheels, controller): (Result<Vec<_>>, _) = match &self.drive {
            VehicleDrive::Wheels(drive) => {
                (self.wheels.iter().map(|wheel| wheel.of_car().map(Some)).collect(), drive.checked()?)
            }
            VehicleDrive::Tracks(drive) => {
                let wheels = self.wheels.iter().enumerate();
                (wheels.map(|(i, wheel)| drive.wheel(i, wheel).map(Some)).collect(), drive.checked()?)
            }
        };
        let bar = |bar: &AntiRollBar| {
            Ok(jolt::VehicleAntiRollBar {
                left_wheel: wheel(Some(bar.left_wheel))?,
                right_wheel: wheel(Some(bar.right_wheel))?,
                stiffness: check_range(bar.stiffness, TORQUES, "the stiffness of an anti-roll bar")?,
            })
        };
        Ok(jolt::VehicleConstraintSettings {
            wheels: wheels?,
            anti_roll_bars: self.anti_roll_bars.iter().map(bar).collect::<Result<_>>()?,
            controller: Some(controller),
            max_pitch_roll_angle: check_range(self.max_tilt.unwrap_or(PI), 0.0..=PI, "max_tilt")?,
            ..Default::default()
        })
    }

    fn wheel_test(&self, layer: jolt::ObjectLayer, body: BodyID) -> Result<Arc<dyn jolt::VehicleCollisionTester>> {
        let (up, max_slope) = (math::Vec3::axis_y(), 80.0 / 180.0 * PI);
        let filter = Some(Arc::new(WheelFilter(body)) as _);
        Ok(match self.wheel_test {
            WheelTest::Ray => {
                let mut test = jolt::VehicleCollisionTesterRay::new(layer, up, max_slope);
                test.filters.body = filter;
                Arc::new(test)
            }
            WheelTest::Sphere { radius } => {
                let is_valid = self.wheels.iter().all(|wheel| radius <= wheel.radius);
                check(is_valid && SIZES.contains(&radius), "the sphere is larger than a wheel, or below 1 cm")?;
                let mut test = jolt::VehicleCollisionTesterCastSphere::new(layer, radius, up, max_slope)?;
                test.filters.body = filter;
                Arc::new(test)
            }
            WheelTest::Cylinder => {
                let mut test = jolt::VehicleCollisionTesterCastCylinder::new(layer, 0.1)?;
                test.filters.body = filter;
                Arc::new(test)
            }
        })
    }
}

/// Not the chassis, and no soft body: the engine would treat it as a rigid one, which would not feel the wheel, and asserts
/// that it is rigid.
struct WheelFilter(BodyID);

impl jolt::BodyFilter for WheelFilter {
    fn should_collide(&self, id: BodyID) -> bool {
        id != self.0
    }

    fn should_collide_locked(&self, body: BodyRef) -> bool {
        !body.is_soft_body()
    }
}

/// A wheeled controller, also that of a motorcycle.
fn wheeled(vehicle: &mut jolt::VehicleConstraint) -> Option<&mut jolt::WheeledVehicleController> {
    if vehicle.get_controller_as::<jolt::MotorcycleController>().is_some() {
        return vehicle.get_controller_as_mut::<jolt::MotorcycleController>().map(|controller| &mut **controller);
    }
    vehicle.get_controller_as_mut()
}

#[uniffi::export]
impl World {
    /// Makes a vehicle of a body and returns its ID. It is a constraint: `remove_constraint` ends it, and
    /// `set_constraint_enabled` stops its suspension and its engine.
    pub fn add_vehicle(&self, settings: VehicleSettings) -> Result<u64> {
        let system = self.system()?;
        let checked = settings.checked()?;
        let id = self.body_id(settings.body)?;
        let _changes = self.lock_changes();
        let lock = system.get_body_lock_interface().read(id).ok_or(JoltError::NoSuchBody)?;
        let body = lock.body();
        check(!body.is_soft_body(), "a soft body cannot be a vehicle")?;
        check(body.is_dynamic() && body.is_in_broad_phase(), "the body is not dynamic, or not in the world")?;
        check(body.get_inverse_mass() <= 1.0e3, "the mass of the body of a vehicle is less than 1 g")?;
        for wheel in checked.wheels.iter().flatten().map(|wheel| wheel.base()) {
            let length = wheel.suspension_max_length + wheel.radius;
            let arm = wheel.position + wheel.suspension_direction * length - body.get_shape().get_center_of_mass();
            // Stricter than for a constraint, because the wheels push from several sides
            let matrix = movement(body, body.get_rotation() * arm);
            let is_valid = is_good(body.get_inverse_inertia(), false, 1.0) && is_good(matrix, true, 0.01);
            check(is_valid, "the body is too small or too large for a vehicle, or a wheel is too far from it")?;
        }
        let mut vehicle = jolt::VehicleConstraint::new(body, &checked).map_err(invalid)?;
        vehicle.set_vehicle_collision_tester(settings.wheel_test(body.get_object_layer(), id)?);
        drop(lock);
        let bodies = [BodyID::INVALID, id, BodyID::INVALID, BodyID::INVALID];
        self.insert_constraint(Box::new(vehicle), bodies, true, |id| Arc::new(jolt::VehicleStepListener(id)))
    }

    /// Drives a vehicle, until the next call. It wakes the body up when an input changes, or `forward` or `right` is not 0.
    pub fn set_driver_input(&self, id: u64, input: DriverInput) -> Result<()> {
        let DriverInput { forward, right, brake, hand_brake, left_track, right_track } = input;
        for (value, range) in [(forward, -1.0..=1.0), (right, -1.0..=1.0), (brake, 0.0..=1.0), (hand_brake, 0.0..=1.0)]
        {
            check_range(value, range, "an input")?;
        }
        for ratio in [left_track, right_track] {
            check_range(ratio.abs(), 0.01..=1.0, "a ratio of a track")?;
        }
        let (body, is_changed) = self.with_vehicle(id, |vehicle| {
            let mut is_changed = false;
            if let Some(controller) = wheeled(vehicle) {
                let (forward_now, right_now) = (controller.get_forward_input(), controller.get_right_input());
                let brakes = [controller.get_brake_input(), controller.get_hand_brake_input()];
                is_changed = [forward_now, right_now] != [forward, right] || brakes != [brake, hand_brake];
                controller.set_driver_input(forward, right, brake, hand_brake);
            } else if let Some(controller) = vehicle.get_controller_as_mut::<jolt::TrackedVehicleController>() {
                let tracks = [controller.get_left_ratio(), controller.get_right_ratio()];
                let pedals = [controller.get_forward_input(), controller.get_brake_input()];
                is_changed = pedals != [forward, brake] || tracks != [left_track, right_track];
                controller.set_driver_input(forward, left_track, right_track, brake);
            }
            Ok((vehicle.get_vehicle_body(), is_changed))
        })?;
        if is_changed || forward != 0.0 || right != 0.0 {
            self.activate_body(self.user_id(body))?;
        }
        Ok(())
    }

    /// Shifts a manual gear box: 0 is neutral, 1 the first gear and -1 the first reverse gear. `clutch` from 0, the engine is
    /// free, to 1.
    #[uniffi::method(default(clutch = 1.0))]
    pub fn set_gear(&self, id: u64, gear: i32, clutch: f32) -> Result<()> {
        check_range(clutch, 0.0..=1.0, "clutch")?;
        self.with_vehicle(id, |vehicle| {
            // Not with `if let`: the borrow checker would keep the first borrow
            let transmission = if vehicle.get_controller_as::<jolt::TrackedVehicleController>().is_some() {
                vehicle.get_controller_as_mut().map(jolt::TrackedVehicleController::get_transmission_mut)
            } else {
                wheeled(vehicle).map(jolt::WheeledVehicleController::get_transmission_mut)
            };
            let transmission = transmission.ok_or_else(|| invalid("no gear box"))?;
            let settings = &transmission.settings;
            check(settings.mode == jolt::ETransmissionMode::Manual, "the gear box is automatic")?;
            let gears = if gear < 0 { &settings.reverse_gear_ratios } else { &settings.gear_ratios };
            check(gear.unsigned_abs() as usize <= gears.len(), "there is no such gear")?;
            transmission.set(gear, clutch);
            Ok(())
        })
    }

    /// What a vehicle is doing.
    pub fn vehicle_state(&self, id: u64) -> Result<VehicleState> {
        self.with_bodies(self.constraint(id)?, |constraint, [_, body]| {
            let vehicle = as_vehicle(constraint)?;
            let (engine_rpm, gear) = if let Some(c) = wheeled(vehicle) {
                (c.get_engine().get_current_rpm(), c.get_transmission().get_current_gear())
            } else if let Some(c) = vehicle.get_controller_as::<jolt::TrackedVehicleController>() {
                (c.get_engine().get_current_rpm(), c.get_transmission().get_current_gear())
            } else {
                return Err(invalid("no controller"));
            };
            let wheel = |(i, wheel): (u32, &jolt::Wheel)| {
                // Right is -X
                let transform = vehicle.get_wheel_world_transform(i, -math::Vec3::axis_x(), math::Vec3::axis_y(), body);
                WheelState {
                    position: transform.get_translation().into(),
                    rotation: transform.get_quaternion().into(),
                    contact_body: wheel.has_contact().then(|| self.user_id(wheel.get_contact_body_id())),
                    suspension_length: wheel.get_suspension_length(),
                    angular_velocity: wheel.get_angular_velocity(),
                }
            };
            let wheels = (0..).zip(vehicle.get_wheels()).map(wheel).collect();
            Ok(VehicleState { engine_rpm, gear, wheels })
        })?
    }
}

fn as_vehicle(constraint: &mut dyn jolt::Constraint) -> Result<&mut jolt::VehicleConstraint> {
    (constraint as &mut dyn Any).downcast_mut().ok_or_else(|| invalid("this constraint is not a vehicle"))
}

impl World {
    fn with_vehicle<R>(&self, id: u64, f: impl FnOnce(&mut jolt::VehicleConstraint) -> Result<R>) -> Result<R> {
        self.with(id, |constraint| f(as_vehicle(constraint)?))
    }
}
