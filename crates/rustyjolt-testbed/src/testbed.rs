// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
use crate::drag::Drag;
use crate::playback::{NOT_DETERMINISTIC, Playback};
use crate::probe::{Probe, Shot};
use crate::{DrawOptions, Drawing, Picture, Scene};
use rustyjolt_core::JobSystemThreadPool;
use rustyjolt_math::{JPH_PI, RVec3, Vec3, clamp, cos, degrees_to_radians, sin, std_max, std_min};
use rustyjolt_samples::{CATEGORIES, CameraState, Entry, Error, Key, Keyboard, WorldSettings};
use winit::keyboard::KeyCode;

/// The samples with the keys and the menu of C++, without a window. C++: `Application` and `SamplesApp`.
pub struct Testbed {
    /// The camera can change at any time.
    pub scene: Option<Scene>,
    /// What the scene draws, from the next frame on.
    pub options: DrawOptions,
    /// If only `step` runs a frame.
    pub paused: bool,
    /// If the menu is there.
    pub show_menu: bool,
    pub(crate) entry: &'static Entry,
    pub(crate) message: String,
    /// A number changed that needs a new start. The sample waits until the edit ends.
    pub(crate) must_restart: bool,
    pub(crate) world: WorldSettings,
    pub(crate) probe: Probe,
    pub(crate) shot: Shot,
    pub(crate) playback: Playback,
    /// The check box "Install Contact Listener".
    pub(crate) must_listen: bool,
    /// While all samples run: the seconds until the next one, counted in frames.
    pub(crate) time_left: Option<f32>,
    /// The samples of this run that had a message.
    failed: Vec<&'static str>,
    pub(crate) pool: JobSystemThreadPool,
    /// The keys that are down.
    keys: Vec<KeyCode>,
}

/// The direction for angles in radians.
fn direction(heading: f32, pitch: f32) -> Vec3 {
    Vec3::new(cos(heading) * cos(pitch), sin(pitch), sin(heading) * cos(pitch))
}

/// Turns the camera around the point in front of it that is as far away as the origin of the scene. The angles are in
/// radians, `zoom` is a factor for the distance: it stops at 1 m and 500 m in a world with scale 1.
pub fn turn(camera: &mut CameraState, right: f32, up: f32, zoom: f32, world_scale: f32) {
    let distance = Vec3::from(camera.pos).length();
    let point = camera.pos + distance * camera.forward;
    let (heading, pitch) = camera.heading_and_pitch();
    camera.forward = direction(heading + right, clamp(pitch + up, -1.5, 1.5));
    // A camera that is already outside of the limits does not jump to them
    let limited = clamp(zoom * distance, world_scale, 500.0 * world_scale);
    let distance = if zoom < 1.0 {
        std_min(limited, distance)
    } else if zoom > 1.0 {
        std_max(limited, distance)
    } else {
        distance
    };
    camera.pos = point - distance * camera.forward;
}

/// Turns the camera for a movement of the mouse, as in C++.
pub fn look(camera: &mut CameraState, dx: f32, dy: f32) {
    let (heading, pitch) = camera.heading_and_pitch();
    let pitch = clamp(pitch - degrees_to_radians(0.5 * dy), -0.49 * JPH_PI, 0.49 * JPH_PI);
    camera.forward = direction(heading + degrees_to_radians(0.5 * dx), pitch);
}

/// The key for the samples. As for all keys here, its place on the keyboard counts, not the letter on it.
fn sample_key(key: KeyCode) -> Option<Key> {
    Some(match key {
        KeyCode::ArrowUp => Key::Up,
        KeyCode::ArrowDown => Key::Down,
        KeyCode::ArrowLeft => Key::Left,
        KeyCode::ArrowRight => Key::Right,
        KeyCode::ControlRight => Key::RControl,
        KeyCode::ShiftRight => Key::RShift,
        KeyCode::KeyZ => Key::Z,
        KeyCode::KeyX => Key::X,
        KeyCode::KeyC => Key::C,
        KeyCode::Enter => Key::Return,
        _ => return None,
    })
}

impl Testbed {
    /// Starts a sample. It runs and has the menu. C++ starts with a pause and without the menu.
    pub fn new(entry: &'static Entry, pool: JobSystemThreadPool) -> Result<Self, Error> {
        let options = DrawOptions::default();
        let mut testbed = Self {
            scene: None,
            options,
            paused: false,
            show_menu: true,
            entry,
            message: String::new(),
            must_restart: false,
            world: WorldSettings::default(),
            probe: Probe::default(),
            shot: Shot::default(),
            playback: Playback::default(),
            must_listen: false,
            time_left: None,
            failed: Vec::new(),
            pool,
            keys: Vec::new(),
        };
        testbed.start(entry);
        if testbed.scene.is_none() { Err(testbed.message.into()) } else { Ok(testbed) }
    }

    /// Starts another sample. If it cannot start, there is no scene, and the menu shows why.
    pub fn start(&mut self, entry: &'static Entry) {
        self.entry = entry;
        self.scene = None; // Before the new one: only one can have characters
        let create = entry.create().ok_or_else(|| Error::from("not ported"));
        let scene = create.and_then(|create| Scene::new(create, self.pool.job_system(), &self.options, self.world));
        self.set_scene(scene);
    }

    /// Starts the sample again with its settings.
    pub fn restart(&mut self) {
        match self.scene.take() {
            Some(scene) => {
                let scene = scene.restart(&self.options);
                self.set_scene(scene);
            }
            None => self.start(self.entry),
        }
    }

    fn set_scene(&mut self, scene: Result<Scene, Error>) {
        self.must_restart = false;
        self.playback.clear();
        self.message = scene.as_ref().err().map_or_else(String::new, |error| format!("Cannot start: {error}"));
        self.scene = scene.ok();
        if self.must_listen {
            self.scene.iter_mut().for_each(Scene::listen);
        }
        if let Some(time_left) = &mut self.time_left {
            *time_left = 10.0;
            self.paused = false;
        }
    }

    /// Runs each sample for 10 s, from the first one on.
    pub(crate) fn run_all(&mut self) {
        self.time_left = Some(10.0);
        self.failed.clear();
        self.start(&CATEGORIES[0].samples[0]);
    }

    /// Starts the next sample of the menu, and after the last the first one, or none if all samples ran.
    pub fn next(&mut self) {
        if self.time_left.is_some() && !self.message.is_empty() {
            self.failed.push(self.entry.class);
        }
        let samples: Vec<_> = CATEGORIES.iter().flat_map(|category| category.samples).collect();
        let index = samples.iter().position(|entry| entry.class == self.entry.class).map_or(0, |i| i + 1);
        if index == samples.len() && self.time_left.take().is_some() {
            self.message = "Test run complete!".into();
            if !self.failed.is_empty() {
                self.message += &format!(" With errors: {}", self.failed.join(", "));
            }
        } else {
            self.start(samples[index % samples.len()]);
        }
    }

    /// The keys that are down, for the sample.
    pub fn keyboard(&self) -> Keyboard {
        let mut keyboard = Keyboard::default();
        self.keys.iter().filter_map(|key| sample_key(*key)).for_each(|key| keyboard.press(key));
        keyboard
    }

    /// Runs a frame of the sample, or the current one again while an old state is there.
    pub fn step(&mut self) {
        if self.must_restart {
            self.restart();
        }
        if self.playback.is_replay() {
            return self.replay(true);
        }
        let (keyboard, delta_time) = (self.keyboard(), self.delta_time());
        if let Some(scene) = &mut self.scene {
            scene.drawing.clear();
            let is_down = self.keys.contains(&KeyCode::Space);
            let drag = match scene.drag.take() {
                Some(drag) if is_down => {
                    drag.update(&scene.runner, delta_time);
                    Ok(Some(drag))
                }
                Some(drag) => {
                    drag.release(&scene.runner);
                    Ok(None)
                }
                // The threads of that sample can destroy a body at any time
                None => match self.probe.cast(&scene.runner) {
                    Ok(Some(hit)) if is_down && self.entry.class != "MultithreadedTest" => {
                        Drag::start(&scene.runner, hit)
                    }
                    result => result.map(|_| None),
                },
            };
            match drag {
                Ok(drag) => scene.drag = drag,
                Err(error) => self.message = error.to_string(),
            }
            let result = self.playback.step(scene, keyboard, &self.options);
            self.paused |= result.is_err();
            self.report(result);
        }
    }

    /// Shows the frame that comma and period select.
    fn replay(&mut self, is_step: bool) {
        self.paused = true;
        if let Some(scene) = &mut self.scene
            && let Some(result) = self.playback.replay(scene, &self.options, is_step)
        {
            self.report(result);
        }
    }

    /// Shows an error. A frame without an error ends that of the check.
    fn report(&mut self, result: Result<(), String>) {
        match result {
            Err(message) => self.message = message,
            Ok(()) if self.message.starts_with(NOT_DETERMINISTIC) => self.message.clear(),
            Ok(()) => {}
        }
    }

    /// Changes the settings of the world, also for the next samples.
    pub(crate) fn set_world(&mut self, world: WorldSettings) {
        self.world = world;
        if let Some(scene) = &mut self.scene {
            scene.runner.set_world(world);
        }
    }

    /// Runs the jobs in this thread and in `num_threads` others.
    pub(crate) fn set_threads(&mut self, num_threads: usize) {
        match JobSystemThreadPool::new(Some(num_threads)) {
            Ok(pool) => {
                if let Some(scene) = &mut self.scene {
                    scene.runner.set_jobs(pool.job_system());
                }
                self.pool = pool;
            }
            Err(error) => self.message = error.to_string(),
        }
    }

    /// The time between two calls of `frame`.
    pub fn delta_time(&self) -> f32 {
        self.world.delta_time()
    }

    /// What happens each 1/60 s, or as the menu says: the camera moves, and the sample runs if there is no pause.
    pub fn frame(&mut self) {
        let delta_time = self.delta_time();
        if let Some(time_left) = &mut self.time_left {
            *time_left -= delta_time;
            if *time_left < 0.0 {
                self.next();
            }
        }
        self.move_camera();
        if self.must_restart {
            // The sample waits
        } else if self.playback.is_replay() {
            self.replay(!self.paused);
        } else if !self.paused {
            self.step();
        }
    }

    fn is_down(&self, keys: [KeyCode; 2]) -> bool {
        keys.iter().any(|key| self.keys.contains(key))
    }

    /// C++: `Application::UpdateCamera`.
    fn move_camera(&mut self) {
        let is_down = |key| if self.keys.contains(&key) { 1.0 } else { 0.0 };
        let forward = is_down(KeyCode::KeyW) - is_down(KeyCode::KeyS);
        let right = is_down(KeyCode::KeyD) - is_down(KeyCode::KeyA);
        let factor = if self.is_down([KeyCode::ShiftLeft, KeyCode::ShiftRight]) {
            10.0
        } else if self.is_down([KeyCode::ControlLeft, KeyCode::ControlRight]) {
            1.0 / 25.0
        } else if self.is_down([KeyCode::AltLeft, KeyCode::AltRight]) {
            0.0
        } else {
            1.0
        };
        let delta_time = self.delta_time();
        if let Some(Scene { runner, .. }) = &mut self.scene {
            let speed = 20.0 * factor * runner.context().world_scale * delta_time;
            let camera = &mut runner.camera;
            camera.pos += speed * (forward * camera.forward + right * camera.forward.cross(camera.up));
        }
    }

    /// Shoots an object from the camera, but not into an old state.
    pub fn shoot(&mut self) {
        if let Some(scene) = &self.scene
            && !self.playback.is_replay()
            && let Err(error) = self.shot.shoot(&scene.runner)
        {
            self.message = error.to_string();
        }
    }

    /// Saves the world to `snapshot.bin` in the current folder. Then `reload` starts the sample that loads it.
    pub(crate) fn take_snapshot(&mut self, reload: bool) {
        let Some(Scene { runner, .. }) = &self.scene else { return };
        match rustyjolt_samples::check::save_snapshot(&runner.context().system) {
            Err(error) => self.message = error,
            Ok(()) if reload => crate::find_scene("LoadSnapshotTest").into_iter().for_each(|entry| self.start(entry)),
            Ok(()) => {
                let path = std::path::absolute("snapshot.bin").unwrap_or_default();
                self.message = format!("Saved {}", path.display());
            }
        }
    }

    /// Releases all keys, for a window that is no longer active.
    pub fn release_keys(&mut self) {
        self.keys.clear();
    }

    /// Reads a key that goes down or up. `is_repeated` and `is_synthetic` are from the event of `winit`: the key stays
    /// down, or it was already down when the window became active.
    pub fn key(&mut self, key: KeyCode, is_down: bool, is_repeated: bool, is_synthetic: bool) {
        const SUPER: [KeyCode; 2] = [KeyCode::SuperLeft, KeyCode::SuperRight];
        if !is_down {
            self.keys.retain(|down| *down != key);
            return;
        }
        if SUPER.contains(&key) {
            self.keys.clear(); // macOS does not say when they go up
        }
        // With Cmd a key is for the system
        if is_synthetic || self.is_down(SUPER) {
            return;
        }
        if key == KeyCode::KeyO {
            self.paused = true;
            self.step();
        }
        if is_repeated {
            return;
        }
        self.keys.push(key);
        let shift = self.is_down([KeyCode::ShiftLeft, KeyCode::ShiftRight]);
        let alt = self.is_down([KeyCode::AltLeft, KeyCode::AltRight]);
        let options = &mut self.options;
        let switches = &mut options.bodies.switches;
        let option = match key {
            KeyCode::Escape => &mut self.show_menu,
            KeyCode::KeyP => &mut self.paused,
            KeyCode::KeyR => return self.restart(),
            KeyCode::KeyN => return self.next(),
            KeyCode::KeyB => return self.shoot(),
            KeyCode::KeyH if shift => &mut options.bodies.draw_get_support_function,
            KeyCode::Comma => return self.playback.back(shift),
            KeyCode::Period => return self.playback.forward(shift),
            KeyCode::KeyH if alt => &mut options.get_triangles,
            KeyCode::KeyH => &mut options.bodies.draw_shape,
            KeyCode::KeyF if shift => &mut options.bodies.draw_get_supporting_face,
            KeyCode::KeyI => &mut options.bodies.draw_mass_and_inertia,
            KeyCode::KeyW if alt => &mut options.bodies.draw_shape_wireframe,
            KeyCode::KeyC => &mut options.constraints,
            KeyCode::KeyL => &mut options.constraint_limits,
            KeyCode::Digit1 => &mut switches.contact_point,
            KeyCode::Digit2 => &mut switches.supporting_faces,
            KeyCode::Digit3 => &mut switches.contact_point_reduction,
            KeyCode::KeyM => &mut switches.contact_manifolds,
            _ => return,
        };
        *option = !*option;
    }

    /// Draws the last frame.
    pub fn draw(&self, picture: &mut Picture, target: &wgpu::Texture) {
        match &self.scene {
            Some(scene) => scene.draw(picture, target),
            None => picture.draw(target, &Drawing::default(), &CameraState::default(), RVec3::zero(), 1.0),
        }
    }
}
