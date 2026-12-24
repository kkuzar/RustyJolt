// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Shows the bodies of a sample. [`Picture`] draws one into any texture; the program adds the window.

#![cfg_attr(not(feature = "double-precision"), allow(clippy::useless_conversion))] // `RVec3` to `Vec3`

mod picture;

pub use picture::{BACKGROUND, Picture, body_color};

use rustyjolt_core::JobSystem;
use rustyjolt_debug::{CastShadow, DebugRendererSimple, SimpleOutput};
use rustyjolt_math::{Color, Quat, RVec3, Vec3, clamp, cos, sin};
use rustyjolt_physics::*;
use rustyjolt_samples::{CameraState, Create, Error, Runner, Sample, SampleContext, find, layers};
use std::sync::Arc;

/// `HelloWorld` of Jolt: a sphere falls on a floor.
struct HelloWorld;

impl Sample for HelloWorld {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        context.create_floor(200.0)?;
        let (position, rotation) = (RVec3::new(0.0, 2.0, 0.0), Quat::identity());
        let shape = SphereShape::new(0.5, None)?;
        let mut sphere = BodyCreationSettings::new(shape, position, rotation, EMotionType::Dynamic, layers::MOVING);
        sphere.linear_velocity = Vec3::new(0.0, -5.0, 0.0);
        context.body_interface().create_and_add_body(&sphere, EActivation::Activate)?;
        Ok(())
    }

    fn get_initial_camera(&self, camera: &mut CameraState) {
        camera.pos = RVec3::new(5.0, 2.5, 5.0);
        camera.forward = -Vec3::from(camera.pos).normalized();
    }
}

/// `HelloWorld`, `Pyramid`, or a sample by the name of its class.
pub fn find_scene(name: &str) -> Option<Create> {
    match name {
        "HelloWorld" => Some(|| Box::new(HelloWorld)),
        "Pyramid" => find_scene("PyramidTest"),
        _ => find(name)?.create(),
    }
}

/// Does not show the lines and texts of a sample.
struct NoOutput;

impl SimpleOutput for NoOutput {
    fn draw_line(&self, _: RVec3, _: RVec3, _: Color) {}
    fn draw_triangle(&self, _: [RVec3; 3], _: Color, _: CastShadow) {}
    fn draw_text_3d(&self, _: RVec3, _: &str, _: Color, _: f32) {}
}

/// Starts a scene.
pub fn start(scene: Create, jobs: Arc<dyn JobSystem>) -> Result<Runner, Error> {
    Runner::new(scene, jobs, Arc::new(DebugRendererSimple::new(NoOutput)))
}

/// Turns the camera around the origin of the scene, at which it then looks. The angles are in radians, `zoom` is a factor for
/// the distance.
pub fn turn(camera: &mut CameraState, right: f32, up: f32, zoom: f32) {
    let distance = clamp(zoom * Vec3::from(camera.pos).length(), 1.0, 500.0);
    let (heading, pitch) = camera.heading_and_pitch();
    let (heading, pitch) = (heading + right, clamp(pitch + up, -1.5, 1.5));
    camera.forward = Vec3::new(cos(heading) * cos(pitch), sin(pitch), sin(heading) * cos(pitch));
    camera.pos = RVec3::from(-distance * camera.forward);
}
