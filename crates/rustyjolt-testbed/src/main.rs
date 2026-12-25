// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The window. `cargo run --release -p rustyjolt-testbed -- Pyramid`
//!
//! Drag to turn the camera, scroll to change the distance. P: pause, O: one step, R: start again, Esc: end.

use rustyjolt_core::{JobSystem, JobSystemThreadPool};
use rustyjolt_math::exp;
use rustyjolt_physics::EPhysicsUpdateError;
use rustyjolt_samples::{Create, DELTA_TIME, Keyboard, Runner};
use rustyjolt_testbed::{Picture, find_scene, start, turn};
use std::error::Error;
use std::sync::Arc;
use std::time::{Duration, Instant};
use wgpu::{CurrentSurfaceTexture, Instance, PresentMode, RequestAdapterOptions, Surface, SurfaceConfiguration};
use winit::application::ApplicationHandler;
use winit::event::{DeviceEvent, DeviceId, ElementState, MouseScrollDelta, StartCause, WindowEvent};
use winit::event_loop::{ActiveEventLoop, ControlFlow, EventLoop};
use winit::window::{Window, WindowId};

/// The window and what draws into it.
struct View {
    window: Arc<Window>,
    surface: Surface<'static>,
    config: SurfaceConfiguration,
    picture: Picture,
}

impl View {
    fn new(event_loop: &ActiveEventLoop, title: &str) -> Result<Self, Box<dyn Error>> {
        let window = Arc::new(event_loop.create_window(Window::default_attributes().with_title(title))?);
        let instance = Instance::default();
        let surface = instance.create_surface(window.clone())?;
        let options = RequestAdapterOptions { compatible_surface: Some(&surface), ..Default::default() };
        let adapter = pollster::block_on(instance.request_adapter(&options))?;
        let mut config = surface.get_default_config(&adapter, 0, 0).ok_or("the adapter cannot draw into the window")?;
        config.present_mode = PresentMode::AutoVsync;
        // The shader calculates the final colors, as in C++
        let formats = surface.get_capabilities(&adapter).formats;
        config.format = formats.into_iter().find(|format| !format.is_srgb()).unwrap_or(config.format);
        let picture = Picture::new(&adapter, config.format)?;
        let mut view = Self { window, surface, config, picture };
        view.resize();
        Ok(view)
    }

    fn resize(&mut self) {
        let size = self.window.inner_size();
        (self.config.width, self.config.height) = (size.width, size.height);
        if size.width > 0 && size.height > 0 {
            self.surface.configure(&self.picture.device, &self.config);
        }
    }

    /// The error says that no other picture can follow. Other errors of `wgpu` are a panic with a message.
    fn draw(&mut self, runner: &Runner) -> Result<(), &'static str> {
        if self.config.width == 0 || self.config.height == 0 {
            return Ok(());
        }
        match self.surface.get_current_texture() {
            CurrentSurfaceTexture::Success(frame) | CurrentSurfaceTexture::Suboptimal(frame) => {
                self.picture.draw(&frame.texture, runner);
                self.window.pre_present_notify();
                self.picture.queue.present(frame);
            }
            CurrentSurfaceTexture::Outdated => self.resize(),
            // For example when another window covers this one
            CurrentSurfaceTexture::Timeout | CurrentSurfaceTexture::Occluded => {}
            // `wgpu` gives `Validation` for a lost device
            CurrentSurfaceTexture::Lost | CurrentSurfaceTexture::Validation => {
                return Err("the graphics device is lost");
            }
        }
        Ok(())
    }
}

struct App {
    name: String,
    scene: Create,
    jobs: Arc<dyn JobSystem>,
    runner: Runner,
    view: Option<View>,
    /// The time of the next frame.
    next: Instant,
    paused: bool,
    dragging: bool,
    /// Why the program ends.
    result: Result<(), Box<dyn Error>>,
}

impl App {
    fn step(&mut self) {
        let error = self.runner.step(Keyboard::default(), |_| {});
        if error != EPhysicsUpdateError::NONE {
            eprintln!("{error:?}");
            self.pause(true);
        }
    }

    fn pause(&mut self, paused: bool) {
        self.paused = paused;
        if let Some(view) = &self.view {
            view.window.set_title(&format!("{}{}", self.name, if paused { " (paused)" } else { "" }));
        }
    }

    fn fail(&mut self, event_loop: &ActiveEventLoop, error: Box<dyn Error>) {
        self.result = Err(error);
        event_loop.exit();
    }

    fn key(&mut self, event_loop: &ActiveEventLoop, key: &str, repeat: bool) {
        match key {
            "p" if !repeat => self.pause(!self.paused),
            "o" => {
                self.pause(true);
                self.step();
            }
            "r" if !repeat => match start(self.scene, self.jobs.clone()) {
                Ok(runner) => self.runner = runner,
                Err(error) => self.fail(event_loop, error.to_string().into()),
            },
            "\u{1b}" => event_loop.exit(),
            _ => {}
        }
    }
}

impl ApplicationHandler for App {
    fn resumed(&mut self, event_loop: &ActiveEventLoop) {
        match View::new(event_loop, &self.name) {
            Ok(view) => self.view = Some(view),
            Err(error) => self.fail(event_loop, error),
        }
    }

    /// A frame of the samples: at most one step, then a picture. A slow machine shows the simulation slower.
    fn new_events(&mut self, event_loop: &ActiveEventLoop, cause: StartCause) {
        if !matches!(cause, StartCause::Init | StartCause::ResumeTimeReached { .. }) {
            return;
        }
        self.next = Instant::now().max(self.next + Duration::from_secs_f32(DELTA_TIME));
        event_loop.set_control_flow(ControlFlow::WaitUntil(self.next));
        if let Some(window) = self.view.as_ref().map(|view| view.window.clone()) {
            if !self.paused {
                self.step();
            }
            window.request_redraw();
        }
    }

    fn window_event(&mut self, event_loop: &ActiveEventLoop, _: WindowId, event: WindowEvent) {
        let Some(view) = &mut self.view else { return };
        match event {
            WindowEvent::CloseRequested => event_loop.exit(),
            WindowEvent::Resized(_) => view.resize(),
            WindowEvent::RedrawRequested => {
                if let Err(error) = view.draw(&self.runner) {
                    self.fail(event_loop, error.into());
                }
            }
            WindowEvent::MouseInput { state, .. } => self.dragging = state == ElementState::Pressed,
            WindowEvent::MouseWheel { delta, .. } => {
                let lines = match delta {
                    MouseScrollDelta::LineDelta(_, y) => y,
                    MouseScrollDelta::PixelDelta(position) => position.y as f32 / 20.0,
                };
                turn(&mut self.runner.camera, 0.0, 0.0, exp(-0.05 * lines));
            }
            WindowEvent::KeyboardInput { event, .. } if event.state == ElementState::Pressed => {
                self.key(event_loop, &event.logical_key.to_text().unwrap_or("").to_lowercase(), event.repeat);
            }
            _ => {}
        }
    }

    fn device_event(&mut self, _: &ActiveEventLoop, _: DeviceId, event: DeviceEvent) {
        if let DeviceEvent::MouseMotion { delta: (x, y) } = event
            && self.dragging
        {
            turn(&mut self.runner.camera, 0.005 * x as f32, -0.005 * y as f32, 1.0);
        }
    }
}

fn main() -> Result<(), Box<dyn Error>> {
    let name = std::env::args().nth(1).unwrap_or("HelloWorld".into());
    let scene = find_scene(&name).ok_or("unknown scene: use HelloWorld, Pyramid or the class of a sample")?;
    let pool = JobSystemThreadPool::new(None)?;
    let jobs = pool.job_system();
    let runner = start(scene, jobs.clone()).map_err(|error| error.to_string())?;
    let next = Instant::now();
    let mut app = App { name, scene, jobs, runner, view: None, next, paused: false, dragging: false, result: Ok(()) };
    EventLoop::new()?.run_app(&mut app)?;
    app.result
}
