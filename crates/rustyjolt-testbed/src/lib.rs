// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Shows the samples. [`Testbed`] runs them with a menu and keys, [`Viewer`] plays a recording, and [`Picture`] draws
//! both into any texture; the program adds the window.

#![cfg_attr(not(feature = "double-precision"), allow(clippy::useless_conversion))] // `RVec3` to `Vec3`

mod contacts;
mod drag;
mod drawing;
mod menu;
mod picture;
mod playback;
mod probe;
mod screen;
mod testbed;
mod triangles;
mod viewer;

pub use drawing::Drawing;
pub use menu::MenuPicture;
pub use picture::{BACKGROUND, Picture};
pub use screen::Screen;
pub use testbed::{Testbed, look, turn};
pub use viewer::Viewer;

use contacts::{Contact, Contacts};
use drag::Drag;
use rustyjolt_core::JobSystem;
use rustyjolt_debug::DebugRenderer;
use rustyjolt_math::{Color, Quat, RMat44, RVec3, Vec3};
use rustyjolt_physics::*;
use rustyjolt_samples::{
    CameraState, Create, Entry, Error, Keyboard, Port, Runner, Sample, SampleContext, WorldSettings, find, layers,
};
use std::sync::Arc;
use triangles::ShapeTriangles;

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

static HELLO_WORLD: Entry = Entry {
    class: "HelloWorld",
    title: "Hello World",
    port: Port::NoGolden(Some(|| Box::new(HelloWorld)), "not a sample of C++"),
    description: "A sphere falls on a floor.",
};

/// `HelloWorld`, `Pyramid`, or a sample by the name of its class.
pub fn find_scene(name: &str) -> Option<&'static Entry> {
    match name {
        "HelloWorld" => Some(&HELLO_WORLD),
        "Pyramid" => find("PyramidTest"),
        _ => find(name),
    }
}

/// What a scene draws beside the sample's own drawing. The defaults are those of `SamplesApp`.
#[derive(Clone, Copy, Debug, Default)]
pub struct DrawOptions {
    /// The bodies. Its `switches` are for the steps and the characters too.
    pub bodies: BodyDrawSettings,
    /// The bodies again, with the triangles of `Shape::get_triangles_start`.
    pub get_triangles: bool,
    /// The constraints.
    pub constraints: bool,
    /// The limits of the constraints.
    pub constraint_limits: bool,
    /// The reference frames of the constraints.
    pub constraint_reference_frame: bool,
    /// The bounds of all bodies.
    pub broad_phase_bounds: bool,
    /// The poses of rigs.
    pub pose: SkeletonPoseDrawSettings,
}

impl DrawOptions {
    /// C++: `SamplesApp::DrawPhysics`, and the axes at the origin of `Application`.
    fn draw(&self, context: &SampleContext, triangles: &mut ShapeTriangles) {
        let (system, renderer) = (&context.system, &*context.renderer);
        system.draw_bodies(&self.bodies, renderer, None);
        if self.constraints {
            system.draw_constraints(renderer);
        }
        if self.constraint_limits {
            system.draw_constraint_limits(renderer);
        }
        if self.constraint_reference_frame {
            system.draw_constraint_reference_frame(renderer);
        }
        if self.broad_phase_bounds {
            renderer.draw_wire_box(&system.get_bounds(), Color::GREEN);
        }
        if self.get_triangles {
            triangles.draw(context);
        } else {
            *triangles = Default::default();
        }
        renderer.draw_coordinate_system(RMat44::identity(), 1.0);
    }
}

/// A sample and what it drew.
pub struct Scene {
    /// The sample.
    pub runner: Runner,
    drawing: Arc<Drawing>,
    triangles: ShapeTriangles,
    contacts: Option<Arc<Contacts>>,
    /// What the user drags. It can end in any frame.
    drag: Option<Drag>,
}

/// What a frame changes, without the keys.
#[derive(Default)]
struct State {
    stream: StateRecorder,
    contacts: Vec<Contact>,
}

impl Scene {
    /// Starts a sample.
    pub fn new(
        create: Create,
        jobs: Arc<dyn JobSystem>,
        options: &DrawOptions,
        world: WorldSettings,
    ) -> Result<Self, Error> {
        let drawing = Arc::new(Drawing::default());
        (&*drawing as &dyn DebugRenderer).initialize();
        let runner = Runner::with_world(create, jobs, drawing.clone(), world)?;
        Ok(Self::start(runner, drawing, options))
    }

    /// Starts the sample again with its settings.
    pub fn restart(self, options: &DrawOptions) -> Result<Self, Error> {
        self.drawing.clear();
        let runner = self.runner.restart()?;
        Ok(Self::start(runner, self.drawing, options))
    }

    fn start(runner: Runner, drawing: Arc<Drawing>, options: &DrawOptions) -> Self {
        let mut triangles = Default::default();
        options.draw(runner.context(), &mut triangles);
        Self { runner, drawing, triangles, contacts: None, drag: None }
    }

    /// Installs the contact listener of the window until the next start.
    pub(crate) fn listen(&mut self) {
        self.contacts = Some(Contacts::install(&self.runner.context().system, self.drawing.clone()));
    }

    /// Runs a frame. As in C++, the bodies are drawn as they were before it.
    pub fn step(&mut self, keyboard: Keyboard, options: &DrawOptions) -> EPhysicsUpdateError {
        self.drawing.clear();
        let camera = self.runner.world_camera();
        self.runner.process_input(keyboard, camera);
        self.simulate(camera, options)
    }

    /// The last part of `step`, after the keys. It keeps what is drawn.
    pub(crate) fn simulate(&mut self, camera: CameraState, options: &DrawOptions) -> EPhysicsUpdateError {
        let switches = options.bodies.switches;
        (self.runner.draw_switches, self.runner.pose_draw_settings) = (switches, options.pose);
        self.runner.context().system.set_debug_renderer(Some(self.drawing.clone()), switches);
        options.draw(self.runner.context(), &mut self.triangles);
        self.runner.context().draw_body_labels();
        let error = self.update(camera);
        self.contacts.iter().for_each(|contacts| contacts.draw());
        error
    }

    /// Runs the sample, without the drawing of the world. A body that the sample destroys is no longer dragged.
    pub(crate) fn update(&mut self, camera: CameraState) -> EPhysicsUpdateError {
        self.runner.pre_update(camera);
        if let Some(drag) = self.drag.take_if(|drag| drag.is_lost(&self.runner)) {
            drag.release(&self.runner);
        }
        self.runner.update()
    }

    pub(crate) fn save_state(&self) -> Result<State, String> {
        let (context, mut stream) = (self.runner.context(), StateRecorder::default());
        self.runner
            .sample()
            .save_state(context, &mut stream)
            .and_then(|()| context.system.save_state(&mut stream, EStateRecorderState::ALL, None))
            .map_err(|error| format!("Cannot save the state: {error}"))?;
        Ok(State { stream, contacts: self.contacts.as_ref().map_or_else(Vec::new, |contacts| contacts.save()) })
    }

    /// The sample is first, because it can change a shape, which moves the body.
    pub(crate) fn restore_state(&mut self, state: &mut State) -> Result<(), String> {
        let State { stream, contacts } = state;
        stream.rewind();
        if let Some(listener) = &self.contacts {
            listener.restore(contacts);
        }
        let (sample, context) = self.runner.sample_mut();
        sample
            .restore_state(context, stream)
            .and_then(|()| context.system.restore_state(stream, None))
            .map_err(|error| format!("Cannot restore the state: {error}"))
    }

    pub(crate) fn save_input(&self) -> Result<StateRecorder, String> {
        let mut stream = StateRecorder::default();
        let result = self.runner.sample().save_input_state(self.runner.context(), &mut stream);
        result.map(|()| stream).map_err(|error| format!("Cannot save the keys: {error}"))
    }

    pub(crate) fn restore_input(&mut self, stream: &mut StateRecorder) -> Result<(), String> {
        stream.rewind();
        let (sample, context) = self.runner.sample_mut();
        sample.restore_input_state(context, stream).map_err(|error| format!("Cannot restore the keys: {error}"))
    }

    /// Draws the last frame again, as the camera sees it now. A scene belongs to the device of the first `picture`.
    pub fn draw(&self, picture: &mut Picture, target: &wgpu::Texture) {
        let (camera, center) = (self.runner.world_camera(), self.runner.sample().get_draw_offset());
        picture.draw(target, &self.drawing, &camera, center, self.runner.context().world_scale);
    }
}
