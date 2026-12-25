// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The window. `cargo run --release -p rustyjolt-testbed -- Pyramid`
//!
//! With `view <file.jor>` it plays a recording of the debug renderer.
//!
//! The menu shows the keys. They are those of the C++ samples, but the mouse looks around only without the menu.

use egui_winit::State;
use rustyjolt_core::JobSystemThreadPool;
use rustyjolt_math::exp;
use rustyjolt_testbed::{Drawing, MenuPicture, Picture, Screen, Testbed, Viewer, find_scene, look, turn};
use std::error::Error;
use std::fs::File;
use std::io::BufReader;
use std::sync::Arc;
use std::time::{Duration, Instant};
use wgpu::{CurrentSurfaceTexture, Instance, PresentMode, RequestAdapterOptions, Surface, SurfaceConfiguration};
use winit::application::ApplicationHandler;
use winit::event::{DeviceEvent, DeviceId, MouseButton, MouseScrollDelta, StartCause, WindowEvent};
use winit::event_loop::{ActiveEventLoop, ControlFlow, EventLoop};
use winit::keyboard::PhysicalKey;
use winit::window::{CursorGrabMode, Window, WindowId};

/// The window and what draws into it.
struct View {
    window: Arc<Window>,
    surface: Surface<'static>,
    config: SurfaceConfiguration,
    picture: Picture,
    menu: MenuPicture,
    /// The input of the menu.
    input: State,
}

impl View {
    fn new(event_loop: &ActiveEventLoop) -> Result<Self, Box<dyn Error>> {
        let window = Arc::new(event_loop.create_window(Window::default_attributes().with_title("RustyJolt"))?);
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
        let menu = MenuPicture::new(&picture, config.format);
        let max_size = Some(picture.device.limits().max_texture_dimension_2d as usize);
        let context = egui::Context::default();
        let input = State::new(context, egui::ViewportId::ROOT, &*window, None, None, max_size);
        let mut view = Self { window, surface, config, picture, menu, input };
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
    fn draw(&mut self, screen: &mut dyn Screen, is_grabbed: bool) -> Result<(), &'static str> {
        if self.config.width == 0 || self.config.height == 0 {
            return Ok(());
        }
        match self.surface.get_current_texture() {
            CurrentSurfaceTexture::Success(frame) | CurrentSurfaceTexture::Suboptimal(frame) => {
                let (input, context) = (self.input.take_egui_input(&self.window), self.input.egui_ctx().clone());
                let mut output = context.run_ui(input, |ui| screen.menu(ui));
                let mut for_window = std::mem::take(&mut output.platform_output);
                if is_grabbed {
                    for_window.cursor_icon = egui::CursorIcon::None; // Another icon shows the pointer again
                }
                self.input.handle_platform_output(&self.window, for_window);
                screen.draw(&mut self.picture, &frame.texture);
                self.menu.draw(&self.picture, &frame.texture, &context, output);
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

/// Writes how long the parts of the first frame after the key T took.
#[cfg(feature = "profile")]
fn write_profile() {
    let frame = rustyjolt_core::profiler::next_frame();
    if !frame.threads.is_empty() {
        rustyjolt_core::profiler::stop();
        match std::fs::write("profile.json", frame.to_json()) {
            Ok(()) => println!("wrote profile.json, open it with https://ui.perfetto.dev"),
            Err(error) => eprintln!("profile.json: {error}"),
        }
    }
}

struct App<'a> {
    screen: Box<dyn Screen + 'a>,
    view: Option<View>,
    /// The time of the next frame.
    next: Instant,
    /// The button of the mouse that is down.
    button: Option<MouseButton>,
    /// If the mouse only looks around, because there is no menu.
    is_grabbed: bool,
    /// Why the program ends.
    result: Result<(), Box<dyn Error>>,
}

impl App<'_> {
    fn fail(&mut self, event_loop: &ActiveEventLoop, error: Box<dyn Error>) {
        self.result = Err(error);
        event_loop.exit();
    }

    /// Hides the pointer when the menu is hidden, and holds it in the window.
    fn grab(&mut self) {
        let Some(view) = &self.view else { return };
        let must_grab = !self.screen.has_menu() && view.window.has_focus();
        if must_grab != self.is_grabbed {
            // Not each system has both modes. Without them the pointer stays, and only a drag turns the camera
            let grab = |mode| view.window.set_cursor_grab(mode).is_ok();
            self.is_grabbed = must_grab && (grab(CursorGrabMode::Locked) || grab(CursorGrabMode::Confined));
            if !must_grab {
                grab(CursorGrabMode::None);
            }
            view.window.set_cursor_visible(!self.is_grabbed);
        }
    }
}

impl ApplicationHandler for App<'_> {
    fn resumed(&mut self, event_loop: &ActiveEventLoop) {
        match View::new(event_loop) {
            Ok(view) => self.view = Some(view),
            Err(error) => self.fail(event_loop, error),
        }
    }

    /// A frame: at most one step, then a picture. A slow machine shows the simulation slower.
    fn new_events(&mut self, event_loop: &ActiveEventLoop, cause: StartCause) {
        if !matches!(cause, StartCause::Init | StartCause::ResumeTimeReached { .. }) {
            return;
        }
        self.next = Instant::now().max(self.next + Duration::from_secs_f32(self.screen.delta_time()));
        event_loop.set_control_flow(ControlFlow::WaitUntil(self.next));
        self.grab();
        if let Some(view) = &self.view {
            self.screen.frame();
            view.window.request_redraw();
            #[cfg(feature = "profile")]
            write_profile();
        }
    }

    fn window_event(&mut self, event_loop: &ActiveEventLoop, _: WindowId, event: WindowEvent) {
        let Some(view) = &mut self.view else { return };
        let is_for_menu = view.input.on_window_event(&view.window, &event).consumed;
        match event {
            WindowEvent::CloseRequested => event_loop.exit(),
            WindowEvent::Resized(_) => view.resize(),
            WindowEvent::Focused(false) => {
                self.screen.release_keys();
                self.button = None;
            }
            WindowEvent::RedrawRequested => {
                if let Err(error) = view.draw(&mut *self.screen, self.is_grabbed) {
                    self.fail(event_loop, error.into());
                }
            }
            WindowEvent::MouseInput { state, button, .. } => {
                self.button = (state.is_pressed() && !is_for_menu).then_some(button);
            }
            WindowEvent::MouseWheel { delta, .. } if !is_for_menu => {
                let lines = match delta {
                    MouseScrollDelta::LineDelta(_, y) => y,
                    MouseScrollDelta::PixelDelta(position) => position.y as f32 / 20.0,
                };
                if let Some((camera, world_scale)) = self.screen.camera() {
                    turn(camera, 0.0, 0.0, exp(-0.05 * lines), world_scale);
                }
            }
            WindowEvent::KeyboardInput { event, is_synthetic, .. } => {
                let is_down = event.state.is_pressed();
                // A key that goes up is also for the sample if the menu takes it, or it would stay down
                if let PhysicalKey::Code(key) = event.physical_key
                    && !(is_down && is_for_menu)
                {
                    self.screen.key(key, is_down, event.repeat, is_synthetic);
                }
            }
            _ => {}
        }
    }

    fn device_event(&mut self, _: &ActiveEventLoop, _: DeviceId, event: DeviceEvent) {
        if let DeviceEvent::MouseMotion { delta: (x, y) } = event
            && let Some((camera, _)) = self.screen.camera()
        {
            let (x, y) = (x as f32, y as f32);
            match self.button {
                Some(MouseButton::Left) => turn(camera, 0.005 * x, -0.005 * y, 1.0, 1.0),
                Some(MouseButton::Right) => look(camera, x, y),
                _ if self.is_grabbed => look(camera, x, y),
                _ => {}
            }
        }
    }
}

fn main() -> Result<(), Box<dyn Error>> {
    let arguments: Vec<String> = std::env::args().skip(1).collect();
    let arguments: Vec<&str> = arguments.iter().map(String::as_str).collect();
    let drawing = Drawing::default();
    let screen: Box<dyn Screen> = match arguments[..] {
        ["view", path] => {
            let file = File::open(path).map_err(|error| format!("{path}: {error}"))?;
            Box::new(Viewer::new(&drawing, &mut BufReader::new(file)).map_err(|error| {
                format!(
                    "{path}: {error}. A file of the other precision cannot be read, see `--features double-precision`"
                )
            })?)
        }
        ["view", ..] => return Err("usage: rustyjolt-testbed view <file.jor>".into()),
        _ => {
            let name = arguments.first().unwrap_or(&"HelloWorld");
            let entry = find_scene(name).ok_or("unknown scene: use HelloWorld, Pyramid or the class of a sample")?;
            let pool = JobSystemThreadPool::new(None)?;
            Box::new(Testbed::new(entry, pool).map_err(|error| error.to_string())?)
        }
    };
    let next = Instant::now();
    let mut app = App { screen, view: None, next, button: None, is_grabbed: false, result: Ok(()) };
    EventLoop::new()?.run_app(&mut app)?;
    app.result
}
