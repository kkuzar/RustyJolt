// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Shows a sample. [`Scene`] runs it, and [`Picture`] draws it into any texture; the program adds the window.

#![cfg_attr(not(feature = "double-precision"), allow(clippy::useless_conversion))] // `RVec3` to `Vec3`

mod drawing;
mod picture;

pub use drawing::Drawing;
pub use picture::{BACKGROUND, Picture};

use rustyjolt_core::JobSystem;
use rustyjolt_debug::DebugRenderer;
use rustyjolt_math::{Quat, RMat44, RVec3, Vec3, clamp, cos, sin};
use rustyjolt_physics::*;
use rustyjolt_samples::{CameraState, Create, Error, Keyboard, Runner, Sample, SampleContext, find, layers};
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

/// A sample and what it drew.
pub struct Scene {
    /// The sample.
    pub runner: Runner,
    drawing: Arc<Drawing>,
}

/// Draws the bodies, as `SamplesApp` does with its default settings, and the axes at the origin, as `Application` does.
fn draw_world(context: &SampleContext) {
    let renderer = &*context.renderer;
    context.system.draw_bodies(&BodyDrawSettings::default(), renderer, None);
    renderer.draw_coordinate_system(RMat44::identity(), 1.0);
}

impl Scene {
    /// Starts a sample.
    pub fn new(create: Create, jobs: Arc<dyn JobSystem>) -> Result<Self, Error> {
        let drawing = Arc::new(Drawing::default());
        (&*drawing as &dyn DebugRenderer).initialize();
        let runner = Runner::new(create, jobs, drawing.clone())?;
        draw_world(runner.context());
        Ok(Self { runner, drawing })
    }

    /// Runs a frame. As in C++, the bodies are drawn as they were before it.
    pub fn step(&mut self) -> EPhysicsUpdateError {
        self.drawing.clear();
        self.runner.step(Keyboard::default(), draw_world)
    }

    /// Draws the last frame again, as the camera sees it now. A scene belongs to the device of the first `picture`.
    pub fn draw(&self, picture: &mut Picture, target: &wgpu::Texture) {
        let (camera, center) = (self.runner.world_camera(), self.runner.sample().get_draw_offset());
        picture.draw(target, &self.drawing, &camera, center, self.runner.context().world_scale);
    }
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
