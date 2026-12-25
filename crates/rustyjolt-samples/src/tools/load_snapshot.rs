// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! It reads `snapshot.bin` from the current folder. [`check::write_snapshot`](crate::check::write_snapshot) makes one.

use crate::{Error, Sample, SampleContext, Setting, Value, layers};
use rustyjolt_math::{JPH_PI, Quat, RMat44, Vec3};
use rustyjolt_physics::*;
use rustyjolt_stream::StreamIn;

/// Loads a binary snapshot of a scene.
pub struct LoadSnapshotTest {
    override_layers: bool,
    /// 0 = x, 1 = y, 2 = z
    up_axis: usize,
}

impl Default for LoadSnapshotTest {
    fn default() -> Self {
        Self { override_layers: false, up_axis: 1 }
    }
}

impl Sample for LoadSnapshotTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        let file = std::fs::File::open("snapshot.bin").map_err(|error| Error(format!("snapshot.bin: {error}")))?;
        let mut file = std::io::BufReader::new(file);
        let mut scene = PhysicsScene::restore_from_binary_state(&mut StreamIn::without_factory(&mut file))?;

        let up_rotation = match self.up_axis {
            0 => Quat::rotation(Vec3::axis_z(), 0.5 * JPH_PI),
            2 => Quat::rotation(Vec3::axis_x(), -0.5 * JPH_PI),
            _ => Quat::identity(),
        };

        // A scene has no soft bodies yet
        let override_layers =
            self.override_layers || scene.bodies.iter().any(|settings| settings.object_layer.0 > layers::SENSOR.0);

        for settings in &mut scene.bodies {
            if override_layers {
                settings.object_layer =
                    if settings.motion_type == EMotionType::Static { layers::NON_MOVING } else { layers::MOVING };
            }

            settings.position = RMat44::rotation(up_rotation) * settings.position;
            settings.rotation = up_rotation * settings.rotation;
        }

        Ok(scene.create_bodies(&context.system)?)
    }

    fn settings(&mut self) -> Vec<Setting<'_>> {
        let up_axis = Value::Choice { value: &mut self.up_axis, names: &["X", "Y", "Z"] };
        let override_layers = Value::Bool(&mut self.override_layers);
        vec![
            Setting { name: "Up Axis".into(), value: up_axis, restart: true },
            Setting { name: "Override Object Layers".into(), value: override_layers, restart: true },
        ]
    }
}
