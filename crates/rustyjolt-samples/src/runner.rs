// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::layers::Layers;
use crate::{CameraState, Create, Error, InputParams, Keyboard, PreUpdateParams, Sample, SampleContext, Setting};
use rustyjolt_core::JobSystem;
use rustyjolt_debug::{DebugRenderer, DrawSwitches};
use rustyjolt_math::{RVec3, Real, Vec3};
use rustyjolt_physics::*;
use std::io::Result;
use std::sync::Arc;

/// The time of a frame, if [`WorldSettings::update_frequency`] does not change it.
pub const DELTA_TIME: f32 = 1.0 / 60.0;

/// What the menu "Physics Settings" of C++ changes, for all samples.
#[derive(Clone, Copy, Debug)]
pub struct WorldSettings {
    /// The settings of the world.
    pub physics: PhysicsSettings,
    /// The gravity.
    pub gravity: Vec3,
    /// The number of frames in a second.
    pub update_frequency: f32,
    /// The number of collision steps in a frame.
    pub collision_steps: u32,
}

impl Default for WorldSettings {
    fn default() -> Self {
        Self {
            physics: PhysicsSettings::default(),
            gravity: Vec3::new(0.0, -9.81, 0.0),
            update_frequency: 60.0,
            collision_steps: 1,
        }
    }
}

impl WorldSettings {
    /// The time of a frame.
    pub fn delta_time(&self) -> f32 {
        1.0 / self.update_frequency
    }
}

/// Runs a sample as `SamplesApp` does, frame by frame.
///
/// The numbers of the characters start at 1 for each runner, so only one in a process can have characters.
pub struct Runner {
    /// The camera relative to the pivot of the sample. The golden files are for the camera of the start.
    pub camera: CameraState,
    /// What the characters draw while they move. `restart` keeps it.
    pub draw_switches: DrawSwitches,
    /// How the samples of rigs draw a pose. `restart` keeps it.
    pub pose_draw_settings: SkeletonPoseDrawSettings,
    world: WorldSettings,
    create: Create,
    // Before the world, so that it is dropped first
    sample: Box<dyn Sample>,
    context: SampleContext,
}

impl Runner {
    /// Makes the world and the sample.
    pub fn new(
        create: Create,
        jobs: Arc<dyn JobSystem>,
        renderer: Arc<dyn DebugRenderer>,
    ) -> std::result::Result<Self, Error> {
        Self::with_world(create, jobs, renderer, WorldSettings::default())
    }

    /// As `new`, with other settings for the world. `restart` keeps them.
    pub fn with_world(
        create: Create,
        jobs: Arc<dyn JobSystem>,
        renderer: Arc<dyn DebugRenderer>,
        world: WorldSettings,
    ) -> std::result::Result<Self, Error> {
        Self::with_settings(create, jobs, renderer, world, &[])
    }

    fn with_settings(
        create: Create,
        jobs: Arc<dyn JobSystem>,
        renderer: Arc<dyn DebugRenderer>,
        world: WorldSettings,
        values: &[(String, f64)],
    ) -> std::result::Result<Self, Error> {
        CharacterID::set_next_character_id(1);
        let layers = Arc::new(Layers);
        let system = PhysicsSystem::new(PhysicsSystemSettings {
            max_bodies: 10240,
            num_body_mutexes: 0,
            max_body_pairs: 65536,
            max_contact_constraints: 20480,
            broad_phase_layer_interface: layers.clone(),
            object_vs_broad_phase_layer_filter: layers.clone(),
            object_layer_pair_filter: layers,
        })?;
        let context = SampleContext::new(system, jobs, renderer);
        let mut runner = Self {
            camera: CameraState::default(),
            draw_switches: DrawSwitches::default(),
            pose_draw_settings: SkeletonPoseDrawSettings::default(),
            world,
            create,
            sample: create(),
            context,
        };
        runner.set_world(world);
        let (sample, context) = (&mut runner.sample, &mut runner.context);
        let mut settings = sample.settings();
        for (i, setting) in settings.iter().enumerate() {
            if settings[..i].iter().any(|other| other.name == setting.name) {
                return Err(Error(format!("two settings have the name {}", setting.name)));
            }
        }
        for setting in &mut settings {
            if let Some((_, value)) = values.iter().find(|(name, _)| *name == setting.name) {
                setting.value.set(*value);
            }
        }
        drop(settings);
        context.world_scale = sample.get_world_scale();
        context.system.set_contact_listener(sample.contact_listener());
        sample.initialize(context)?;
        context.system.optimize_broad_phase()?;

        runner.camera.pos = RVec3::new(30.0, 10.0, 30.0) * Real::from(context.world_scale);
        runner.camera.forward = -Vec3::from(runner.camera.pos).normalized();
        sample.get_initial_camera(&mut runner.camera);
        Ok(runner)
    }

    /// Starts the sample again with its current settings. In C++ they are static variables.
    pub fn restart(mut self) -> std::result::Result<Self, Error> {
        let values: Vec<_> =
            self.sample.settings().into_iter().filter_map(|s| Some((s.name, s.value.get()?))).collect();
        let (draw_switches, pose_draw_settings) = (self.draw_switches, self.pose_draw_settings);
        let (world, create, jobs, renderer) =
            (self.world, self.create, self.context.jobs.clone(), self.context.renderer.clone());
        drop(self);
        let mut runner = Self::with_settings(create, jobs, renderer, world, &values)?;
        (runner.draw_switches, runner.pose_draw_settings) = (draw_switches, pose_draw_settings);
        Ok(runner)
    }

    /// Changes the settings of the world.
    pub fn set_world(&mut self, world: WorldSettings) {
        self.context.system.set_physics_settings(world.physics);
        self.context.system.set_gravity(world.gravity);
        self.world = world;
    }

    /// Uses other threads from the next frame on.
    pub fn set_jobs(&mut self, jobs: Arc<dyn JobSystem>) {
        self.context.jobs = jobs;
    }

    /// The world.
    pub fn context(&self) -> &SampleContext {
        &self.context
    }

    /// The sample.
    pub fn sample(&self) -> &dyn Sample {
        &*self.sample
    }

    /// The sample, to restore its state, and the world.
    pub fn sample_mut(&mut self) -> (&mut dyn Sample, &SampleContext) {
        (&mut *self.sample, &self.context)
    }

    /// The menu. After a change call `settings_changed` or `restart`.
    pub fn settings(&mut self) -> Vec<Setting<'_>> {
        self.sample.settings()
    }

    /// Gives a changed setting to the world.
    pub fn settings_changed(&mut self) {
        self.sample.settings_changed(&mut self.context);
    }

    /// The camera in the world.
    pub fn world_camera(&self) -> CameraState {
        let (heading, pitch) = self.camera.heading_and_pitch();
        self.camera.transformed(self.sample.get_camera_pivot(&self.context, heading, pitch))
    }

    /// Runs a frame. `draw_world` draws the bodies and the constraints before the update, after the keys. The renderer is
    /// not told about the end of the frame.
    pub fn step(&mut self, keyboard: Keyboard, draw_world: impl FnOnce(&SampleContext)) -> EPhysicsUpdateError {
        let camera = self.world_camera();
        self.process_input(keyboard, camera);
        draw_world(&self.context);
        self.context.draw_body_labels();
        self.simulate(camera)
    }

    /// The first part of `step`: gives the keys to the sample. `camera` is `world_camera` at the start of the frame.
    pub fn process_input(&mut self, keyboard: Keyboard, camera: CameraState) {
        let delta_time = self.world.delta_time();
        self.sample.process_input(&mut self.context, &InputParams { delta_time, keyboard, camera });
    }

    /// The last part of `step`: the update, without the drawing of the world. C++: `StepPhysics`.
    pub fn simulate(&mut self, camera: CameraState) -> EPhysicsUpdateError {
        self.pre_update(camera);
        self.update()
    }

    /// The first part of `simulate`: the sample can change the world.
    pub fn pre_update(&mut self, camera: CameraState) {
        let (draw_switches, pose_draw_settings) = (self.draw_switches, self.pose_draw_settings);
        let params = PreUpdateParams { delta_time: self.world.delta_time(), camera, pose_draw_settings, draw_switches };
        self.sample.pre_physics_update(&mut self.context, &params);
    }

    /// The last part of `simulate`.
    pub fn update(&mut self) -> EPhysicsUpdateError {
        let delta_time = self.world.delta_time();
        let (sample, context) = (&mut self.sample, &mut self.context);
        let error = context.system.update(delta_time, self.world.collision_steps, &context.jobs);
        sample.post_physics_update(context, delta_time);
        error
    }

    /// Saves the state of the world, then the keys and the state of the sample.
    pub fn save_state(&self, stream: &mut StateRecorder) -> Result<()> {
        self.context.system.save_state(stream, EStateRecorderState::ALL, None)?;
        self.sample.save_input_state(&self.context, stream)?;
        self.sample.save_state(&self.context, stream)
    }

    /// Restores what `save_state` saved.
    pub fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        self.context.system.restore_state(stream, None)?;
        self.sample.restore_input_state(&self.context, stream)?;
        self.sample.restore_state(&self.context, stream)
    }
}

/// The listeners can have an `Arc` of something that the sample shares.
impl Drop for Runner {
    fn drop(&mut self) {
        self.context.system.set_contact_listener(None);
        self.context.system.set_body_activation_listener(None);
    }
}
