// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
//! Records the states of a sample to show them again, and checks that a state always gives the same next state.

use crate::{DrawOptions, Scene, State};
use rustyjolt_core::JobSystemSingleThreaded;
use rustyjolt_physics::{EPhysicsUpdateError, StateRecorder};
use rustyjolt_samples::{CameraState, Keyboard};
use std::sync::Arc;

/// The start of the message of the check.
pub(crate) const NOT_DETERMINISTIC: &str = "Not deterministic";

/// C++: `EPlaybackMode`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Mode {
    /// The sample runs, no old state is there.
    #[default]
    Play,
    Stop,
    StepBack,
    Rewind,
    StepForward,
    FastForward,
}

/// What a frame started from.
struct Frame {
    state: State,
    input: StateRecorder,
}

/// The recorded frames, and the one that is there now.
#[derive(Default)]
pub(crate) struct Playback {
    /// The check box "Record State For Playback".
    pub(crate) must_record: bool,
    /// The check box "Check Determinism".
    pub(crate) must_check: bool,
    frames: Vec<Frame>,
    mode: Mode,
    /// Only for the other modes than `Play`.
    current: usize,
}

impl Playback {
    /// Forgets the frames.
    pub(crate) fn clear(&mut self) {
        self.frames.clear();
        self.mode = Mode::Play;
    }

    /// If an old state is there, or will be in the next frame.
    pub(crate) fn is_replay(&self) -> bool {
        self.mode != Mode::Play
    }

    /// The key comma.
    pub(crate) fn back(&mut self, is_fast: bool) {
        if self.frames.len() > 1 {
            if self.mode == Mode::Play {
                self.current = self.frames.len() - 1;
            }
            self.mode = if is_fast { Mode::Rewind } else { Mode::StepBack };
        }
    }

    /// The key period.
    pub(crate) fn forward(&mut self, is_fast: bool) {
        if self.is_replay() {
            self.mode = if is_fast { Mode::FastForward } else { Mode::StepForward };
        }
    }

    /// Runs a new frame. Records it, and with the check also runs it again in one thread.
    pub(crate) fn step(&mut self, scene: &mut Scene, keyboard: Keyboard, options: &DrawOptions) -> Result<(), String> {
        let camera = scene.runner.world_camera();
        scene.runner.process_input(keyboard, camera);
        let must_check = self.must_check && scene.runner.sample().is_deterministic();
        if !self.must_record && !must_check {
            return simulate(scene, camera, options);
        }
        let mut frame = Frame { state: scene.save_state()?, input: scene.save_input()? };
        let mut result = simulate(scene, camera, options);
        if must_check && result.is_ok() {
            result = check(scene, camera, &mut frame);
        }
        if self.must_record {
            self.frames.push(frame);
        }
        result
    }

    /// Goes to another frame if the mode says so, and shows it. `is_step` shows the frame also if it is the same. `None`
    /// if it shows nothing new.
    pub(crate) fn replay(
        &mut self,
        scene: &mut Scene,
        options: &DrawOptions,
        is_step: bool,
    ) -> Option<Result<(), String>> {
        let (last, from) = (self.frames.len() - 1, self.current);
        match self.mode {
            Mode::StepBack | Mode::Rewind => self.current = from.saturating_sub(1),
            Mode::StepForward | Mode::FastForward => self.current = last.min(from + 1),
            Mode::Stop | Mode::Play => {}
        }
        let result = (is_step || self.current != from).then(|| self.show(scene, options));
        if self.current == last {
            self.mode = Mode::Play;
        } else if self.current == 0
            || matches!(result, Some(Err(_)))
            || matches!(self.mode, Mode::StepBack | Mode::StepForward)
        {
            self.mode = Mode::Stop;
        }
        result
    }

    /// Runs the current frame again.
    fn show(&mut self, scene: &mut Scene, options: &DrawOptions) -> Result<(), String> {
        scene.drawing.clear();
        let camera = scene.runner.world_camera();
        let Frame { state, input } = &mut self.frames[self.current];
        scene.restore_state(state)?;
        scene.restore_input(input)?;
        simulate(scene, camera, options)?;
        match self.frames.get_mut(self.current + 1) {
            Some(next) if self.must_check && scene.runner.sample().is_deterministic() => {
                validate(scene, &mut next.state)
            }
            _ => Ok(()),
        }
    }
}

fn simulate(scene: &mut Scene, camera: CameraState, options: &DrawOptions) -> Result<(), String> {
    let error = scene.simulate(camera, options);
    if error != EPhysicsUpdateError::NONE {
        return Err(format!("{error:?}"));
    }
    scene.contacts.as_ref().and_then(|contacts| contacts.take_error()).map_or(Ok(()), |error| Err(error.into()))
}

/// Runs the last frame again in one thread, which must give the same state.
fn check(scene: &mut Scene, camera: CameraState, frame: &mut Frame) -> Result<(), String> {
    let mut expected = scene.save_state()?;
    scene.restore_state(&mut frame.state)?;
    scene.restore_input(&mut frame.input)?;
    let jobs = scene.runner.context().jobs.clone();
    scene.runner.set_jobs(Arc::new(JobSystemSingleThreaded));
    scene.update(camera);
    scene.runner.set_jobs(jobs);
    validate(scene, &mut expected)
}

/// Compares the state. If it differs, the scene gets the expected one, and the error says what the first difference is.
/// C++: `ValidateState`, which stops in the debugger.
fn validate(scene: &mut Scene, expected: &mut State) -> Result<(), String> {
    let state = scene.save_state()?;
    if state.stream.is_equal(&expected.stream) && state.contacts == expected.contacts {
        return Ok(());
    }
    expected.stream.is_validating = true;
    let difference = scene.restore_state(expected).err().unwrap_or("The contacts differ".into());
    expected.stream.is_validating = false;
    scene.restore_state(expected)?;
    Err(format!("{NOT_DETERMINISTIC}. {difference}"))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::find_scene;
    use rustyjolt_core::JobSystemThreadPool;
    use rustyjolt_math::Vec3;
    use rustyjolt_samples::{Error, PreUpdateParams, Sample, SampleContext, WorldSettings};

    /// A state that does not follow from the state before it.
    #[test]
    fn not_deterministic() {
        let options = DrawOptions::default();
        let jobs = JobSystemThreadPool::new(Some(2)).unwrap().job_system();
        let create = find_scene("HelloWorld").unwrap().create().unwrap();
        let mut scene = Scene::new(create, jobs, &options, WorldSettings::default()).ok().unwrap();
        let mut playback = Playback { must_record: true, must_check: true, ..Default::default() };
        for _ in 0..5 {
            playback.step(&mut scene, Keyboard::default(), &options).unwrap();
        }
        assert!(scene.runner.context().jobs.max_concurrency() > 1);

        playback.frames.swap(1, 4);
        playback.back(false);
        let error = playback.replay(&mut scene, &options, false).unwrap().unwrap_err();
        assert!(error.starts_with("Not deterministic. Cannot restore the state: Mismatch reading"), "{error}");
        // The scene has the expected state
        assert!(scene.save_state().unwrap().stream.is_equal(&playback.frames[4].state.stream));
        // Without the check nobody sees it
        playback.must_check = false;
        playback.replay(&mut scene, &options, true).unwrap().unwrap();
    }

    /// Counts the frames, and does not save it.
    struct Counter(u32);

    impl Sample for Counter {
        fn initialize(&mut self, _: &mut SampleContext) -> Result<(), Error> {
            Ok(())
        }

        fn pre_physics_update(&mut self, context: &mut SampleContext, _: &PreUpdateParams) {
            self.0 += 1;
            context.system.set_gravity(self.0 as f32 * Vec3::axis_y());
        }
    }

    /// The second run of a frame gives another state. The scene keeps the first one.
    #[test]
    fn unsaved_state() {
        let options = DrawOptions::default();
        let jobs = JobSystemThreadPool::new(Some(0)).unwrap().job_system();
        let mut scene = Scene::new(|| Box::new(Counter(0)), jobs, &options, WorldSettings::default()).ok().unwrap();
        let mut playback = Playback::default();
        playback.step(&mut scene, Keyboard::default(), &options).unwrap();
        playback.must_check = true;
        let error = playback.step(&mut scene, Keyboard::default(), &options).unwrap_err();
        assert!(error.starts_with(NOT_DETERMINISTIC), "{error}");
        assert_eq!(scene.runner.context().system.get_gravity(), 2.0 * Vec3::axis_y());
    }
}
