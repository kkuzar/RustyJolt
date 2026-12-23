// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `VehicleConstraintSettings`.

use crate::*;
use rustyjolt_math::{JPH_PI, Vec3};
use rustyjolt_stream::{BinaryState, SerializableObject, StreamIn, dynamic_cast, rtti};
use std::io::{Error, ErrorKind, Read, Result, Write};
use std::sync::Arc;

/// Settings of a [`VehicleConstraint`].
#[derive(Clone)]
pub struct VehicleConstraintSettings {
    /// The base class of C++.
    pub base: ConstraintSettingsBase,
    /// The up direction in the space of the body.
    pub up: Vec3,
    /// The forward direction in the space of the body.
    pub forward: Vec3,
    /// The largest angle (rad) between `up` and the world up direction. Pi turns the limit off.
    pub max_pitch_roll_angle: f32,
    /// The wheels. As in C++ a file can have null ones, which [`VehicleConstraint::new`] does not accept.
    pub wheels: Vec<Option<Arc<dyn WheelSettings>>>,
    /// The anti-roll bars.
    pub anti_roll_bars: VehicleAntiRollBars,
    /// The controller. A vehicle needs one.
    pub controller: Option<Arc<dyn VehicleControllerSettings>>,
}

impl Default for VehicleConstraintSettings {
    fn default() -> Self {
        Self {
            base: Default::default(),
            up: Vec3::axis_y(),
            forward: Vec3::axis_z(),
            max_pitch_roll_angle: JPH_PI,
            wheels: Vec::new(),
            anti_roll_bars: Vec::new(),
            controller: None,
        }
    }
}

rtti!(VehicleConstraintSettings, "VehicleConstraintSettings": dyn ConstraintSettings {
    ..base,
    "mUp": up,
    "mForward": forward,
    "mMaxPitchRollAngle": max_pitch_roll_angle,
    "mWheels": wheels,
    "mAntiRollBars": anti_roll_bars,
    "mController": controller,
});

impl ConstraintSettings for VehicleConstraintSettings {
    fn base(&self) -> &ConstraintSettingsBase {
        &self.base
    }

    fn base_mut(&mut self) -> &mut ConstraintSettingsBase {
        &mut self.base
    }

    /// `Err` without controller or with a null wheel, where C++ crashes.
    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.base.save_binary_state(self.get_rtti().get_hash(), stream)?;
        self.up.save_binary_state(stream)?;
        self.forward.save_binary_state(stream)?;
        self.max_pitch_roll_angle.save_binary_state(stream)?;
        self.anti_roll_bars.save_binary_state(stream)?;
        (self.wheels.len() as u32).save_binary_state(stream)?;
        for wheel in &self.wheels {
            wheel.as_ref().ok_or_else(|| invalid("A wheel is missing"))?.save_binary_state(stream)?;
        }
        self.controller.as_ref().ok_or_else(|| invalid("The controller is missing"))?.save_binary_state(stream)
    }

    /// C++ saves the wheels without their class (and crashes when it restores them). The class is the one of Jolt with
    /// which all wheels can be read and the hash of a registered controller follows. Wheel classes of the application
    /// cannot be restored.
    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.base.restore_binary_state(stream)?;
        self.up.restore_binary_state(stream)?;
        self.forward.restore_binary_state(stream)?;
        self.max_pitch_roll_angle.restore_binary_state(stream)?;
        self.anti_roll_bars.restore_binary_state(stream)?;
        let mut num_wheels = 0_u32;
        num_wheels.restore_binary_state(stream)?;

        // The smallest class first: a wrong one then does not read more than the right one
        let factory = stream.factory();
        let mut replay = Replay { stream, bytes: Vec::new(), at: 0 };
        let found = ["WheelSettings", "WheelSettingsTV", "WheelSettingsWV"].iter().find_map(|class| {
            replay.at = 0;
            wheels_and_controller_class(&mut StreamIn::new(&mut replay, factory), class, num_wheels).ok()
        });
        let (wheels, mut controller) = found.ok_or_else(|| invalid("Not wheels and a class of controller settings"))?;
        let stream = replay.stream;
        let new = Arc::get_mut(&mut controller).expect("a new object is not shared");
        stream.nested(|stream| new.restore_binary_state(stream))?;
        self.wheels = wheels;
        self.controller = Some(controller);
        Ok(())
    }
}

/// Keeps what it reads, so that the next class of wheel can be tried on the same bytes.
struct Replay<'s, 'a> {
    stream: &'s mut StreamIn<'a>,
    bytes: Vec<u8>,
    at: usize,
}

impl Read for Replay<'_, '_> {
    fn read(&mut self, out: &mut [u8]) -> Result<usize> {
        if self.at == self.bytes.len() {
            let mut new = vec![0; out.len()];
            self.stream.read_bytes(&mut new)?;
            self.bytes.extend(new);
        }
        let length = out.len().min(self.bytes.len() - self.at);
        out[..length].copy_from_slice(&self.bytes[self.at..self.at + length]);
        self.at += length;
        Ok(length)
    }
}

type WheelsAndController = (Vec<Option<Arc<dyn WheelSettings>>>, Arc<dyn VehicleControllerSettings>);

/// `num_wheels` wheels of `class` and a new controller of the class whose hash follows. The memory grows with what
/// was read, so that a wrong number costs nothing.
fn wheels_and_controller_class(stream: &mut StreamIn, class: &str, num_wheels: u32) -> Result<WheelsAndController> {
    let mut wheels = Vec::new();
    for _ in 0..num_wheels {
        let mut wheel = stream
            .factory()
            .find(class)
            .and_then(|rtti| rtti.create)
            .and_then(|create| dynamic_cast::<dyn WheelSettings>(create()))
            .ok_or_else(|| invalid("Not a registered class of wheel settings"))?;
        Arc::get_mut(&mut wheel).expect("a new object is not shared").restore_binary_state(stream)?;
        wheels.push(Some(wheel));
    }
    let mut hash = 0_u32;
    hash.restore_binary_state(stream)?;
    let controller = stream
        .factory()
        .find_hash(hash)
        .and_then(|rtti| rtti.create)
        .and_then(|create| dynamic_cast::<dyn VehicleControllerSettings>(create()))
        .ok_or_else(|| invalid("Not a class of controller settings"))?;
    Ok((wheels, controller))
}

fn invalid(message: &'static str) -> Error {
    Error::new(ErrorKind::InvalidData, message)
}
