// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The samples of the menu "Hair". They simulate on the CPU backend of the compute system, which each sample makes for
//! itself; C++ gets it from the application.

mod face;
mod groom_file;
mod hair_collision_test;
mod hair_gravity_preload_test;
mod hair_test;

use crate::registry::{Entry, Port};
use crate::{Error, SampleContext};
pub(crate) use groom_file::use_test_grooms;
use rustyjolt_compute::cpu::ComputeSystemCPU;
use rustyjolt_compute::{ComputeQueue, ComputeSystem};
use rustyjolt_math::{Mat44, Quat, RVec3};
use rustyjolt_physics::hair::{
    Hair, HairDrawSettings, HairError, HairSettings, HairShaders, Material, hair_register_shaders,
};
use rustyjolt_physics::{ObjectLayer, PhysicsSystem, StateRecorder};
use std::sync::Arc;

/// One hair and what updates it. C++: `mHair`, `mHairShaders`, `mComputeSystem` and `mComputeQueue`.
struct Simulation {
    system: ComputeSystemCPU,
    queue: Box<dyn ComputeQueue>,
    shaders: HairShaders,
    hair: Hair,
    /// Why the last update failed. C++ has no errors here.
    error: Option<HairError>,
}

impl Simulation {
    /// Makes the hair of `settings`, which `init` has prepared.
    fn new(settings: HairSettings, position: RVec3, rotation: Quat, layer: ObjectLayer) -> Result<Self, Error> {
        let mut system = ComputeSystemCPU::default();
        hair_register_shaders(&mut system);
        let shaders = HairShaders::new(&system)?;
        let groom = Arc::new(settings).init_compute(&system)?;
        let mut hair = Hair::new(groom, position, rotation, layer);
        hair.init(&system)?;
        let queue = system.create_compute_queue()?;
        Ok(Self { system, queue, shaders, hair, error: None })
    }

    /// `Hair::Update`, the queue and `ReadBackGPUState`.
    fn update(
        &mut self,
        delta_time: f32,
        joint_to_hair: Mat44,
        joints: Option<&[Mat44]>,
        world: &PhysicsSystem,
    ) -> Result<(), HairError> {
        let Self { system, queue, shaders, hair, .. } = self;
        hair.update(delta_time, joint_to_hair, joints, world, shaders, system, &mut **queue)?;
        queue.execute_and_wait()?;
        hair.read_back_gpu_state(&mut **queue)
    }

    /// An update of a frame: an error stops nothing and is shown in the status.
    fn step(&mut self, delta_time: f32, joint_to_hair: Mat44, joints: Option<&[Mat44]>, world: &PhysicsSystem) {
        self.error = self.update(delta_time, joint_to_hair, joints, world).err();
    }

    /// `Hair::Draw` of the hair as the last update left it.
    fn draw(&self, settings: &HairDrawSettings, context: &SampleContext) {
        self.hair.draw(settings, &*context.renderer);
    }

    fn status(&self) -> String {
        self.error.as_ref().map_or_else(String::new, ToString::to_string)
    }

    /// The strands for the golden state, `HairState` in `Main.cpp`.
    fn record(&self, stream: &mut StateRecorder) -> std::io::Result<()> {
        let hair = &self.hair;
        let mut values = Vec::new();
        let mut floats = |v: &[f32]| v.iter().for_each(|f| values.extend_from_slice(&f.to_le_bytes()));
        for p in hair.get_positions() {
            floats(&[p.x, p.y, p.z]);
        }
        for q in hair.get_rotations() {
            floats(&[q.get_x(), q.get_y(), q.get_z(), q.get_w()]);
        }
        for v in hair.get_velocities() {
            let (linear, angular) = (v.velocity, v.angular_velocity);
            floats(&[linear.x, linear.y, linear.z, angular.x, angular.y, angular.z]);
        }
        for p in hair.get_render_positions().iter().chain(hair.get_scalp_vertices()) {
            floats(&[p.x, p.y, p.z]);
        }
        // Without a grid its buffer is never written, and in C++ it has no defined content
        if hair.get_materials().iter().any(Material::needs_grid) {
            for c in hair.get_grid_velocity_and_density() {
                floats(&[c.x, c.y, c.z, c.w]);
            }
        }
        rustyjolt_stream::BinaryState::save_elements(&values, stream)
    }
}

pub(crate) const SAMPLES: &[Entry] = &[
    Entry::new("HairTest", "Hair", Port::Equal(|| Box::<hair_test::HairTest>::default()), "Hair demo."),
    Entry::new(
        "HairCollisionTest",
        "Hair Collision",
        Port::Equal(|| Box::<hair_collision_test::HairCollisionTest>::default()),
        "Hair collision demo.",
    ),
    Entry::new(
        "HairGravityPreloadTest",
        "Hair Gravity Preload",
        Port::Equal(|| Box::<hair_gravity_preload_test::HairGravityPreloadTest>::default()),
        "Hair gravity preloading demo. This prevents the hair from sagging at the start of the simulation.\nNote: Not fully functional!",
    ),
];

/// What no golden file sees: the choices of the menus, and files that are not what `HairTest` expects. One test, because
/// the folder of the grooms is one for the process.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Keyboard, Runner, Value, find};
    use rustyjolt_core::JobSystemThreadPool;
    use rustyjolt_debug::DebugRendererRecorder;

    fn start(class: &str) -> Result<Runner, Error> {
        let pool = JobSystemThreadPool::new(Some(0))?;
        let create = find(class).and_then(Entry::create).expect("ported");
        Runner::new(create, pool.job_system(), Arc::new(DebugRendererRecorder::new()))
    }

    fn run(runner: &mut Runner, frames: u32) {
        (0..frames).for_each(|_| {
            runner.step(Keyboard::default(), |_| ());
        });
        assert_eq!(runner.sample().get_status_string(), "");
    }

    /// Sets a value of the menu and does what a window does after it.
    fn set(mut runner: Runner, name: &str, number: f64) -> Result<Runner, Error> {
        let mut settings = runner.settings();
        let setting = settings.iter_mut().find(|setting| setting.name == name).expect(name);
        setting.value.set(number);
        let restart = setting.restart;
        drop(settings);
        if restart {
            return runner.restart();
        }
        runner.settings_changed();
        Ok(runner)
    }

    fn value(runner: &mut Runner, name: &str) -> f64 {
        runner.settings().iter().find(|setting| setting.name == name).and_then(|s| s.value.get()).expect(name)
    }

    /// The state with the strands, as a golden file has it.
    fn strands(runner: &Runner) -> StateRecorder {
        let mut stream = StateRecorder::default();
        runner.sample().record_state(&mut stream).unwrap();
        stream
    }

    /// Each value of each menu, one after the other, at the ends of its range.
    fn try_menu(class: &str) {
        let mut runner = start(class).ok().unwrap();
        run(&mut runner, 3);
        let lines: Vec<_> = runner
            .settings()
            .iter()
            .map(|setting| {
                let ends = match &setting.value {
                    Value::Float { min, max, .. } => [f64::from(*min), f64::from(*max)],
                    Value::Int { min, max, .. } => [f64::from(*min), f64::from(*max)],
                    Value::Choice { names, .. } => [(names.len() - 1) as f64, 1.0],
                    Value::Bool(value) => [f64::from(!**value), f64::from(**value)],
                    Value::Button(_) => unreachable!("the samples of hair have none"),
                };
                (setting.name.clone(), ends)
            })
            .collect();
        for (name, ends) in lines {
            let before = value(&mut runner, &name);
            for end in ends.into_iter().chain([before]) {
                runner = set(runner, &name, end).unwrap_or_else(|e| panic!("{class}, {name} = {end}: {e}"));
                run(&mut runner, 2);
            }
        }
    }

    fn missing_and_hostile_grooms(folder: &std::path::Path) {
        use_test_grooms(folder).unwrap();
        let path = folder.join("wStraight.hair");
        let good = std::fs::read(&path).unwrap();
        std::fs::remove_file(&path).unwrap();
        let error = start("HairTest").err().expect("no file").to_string();
        assert!(error.contains("wStraight.hair not found") && error.contains("cemyuksel.com"), "{error}");

        // The points of the file with 40 strands start after the list of segments
        let points = 128 + 2 * 40;
        let with_point = |number: usize, x: f32| {
            let mut data = good.clone();
            data[points + 12 * number..][..4].copy_from_slice(&x.to_le_bytes());
            data
        };
        let mut all_nan = good.clone();
        all_nan[points..].chunks_mut(4).for_each(|f| f.copy_from_slice(&f32::NAN.to_le_bytes()));
        let mut no_strands = good.clone();
        no_strands[4..8].fill(0);
        let mut huge_counts = good.clone();
        huge_counts[4..12].fill(0xff);
        let hostile =
            [with_point(1, f32::NAN), with_point(0, f32::INFINITY), with_point(3, 1e38), all_nan, huge_counts];
        for data in hostile.into_iter().chain([no_strands, b"HAIR".to_vec()]) {
            std::fs::write(&path, data).unwrap();
            // An error or a run, and no panic
            if let Ok(mut runner) = start("HairTest") {
                (0..3).for_each(|_| {
                    runner.step(Keyboard::default(), |_| ());
                });
            }
        }
        std::fs::write(&path, &good).unwrap();
    }

    #[test]
    fn menus_and_files() {
        let folder = std::env::temp_dir().join(format!("rustyjolt-grooms-{}", std::process::id()));
        std::fs::create_dir_all(&folder).unwrap();
        missing_and_hostile_grooms(&folder);
        SAMPLES.iter().for_each(|entry| try_menu(entry.class));

        // As C++, a restart keeps the first strand to draw
        let runner = set(start("HairTest").ok().unwrap(), "Draw Simulation Strand Begin", 2.0).ok().unwrap();
        let mut runner = runner.restart().ok().unwrap();
        assert_eq!(value(&mut runner, "Draw Simulation Strand Begin"), 2.0);

        // A slider changes the running hair, and a scene starts it again
        let collide = |iterations| {
            let mut runner =
                set(start("HairTest").ok().unwrap(), "Num Solver Iterations Per Second", iterations).ok().unwrap();
            run(&mut runner, 10);
            strands(&runner)
        };
        assert!(!collide(60.0).is_equal(&collide(360.0)));
        let scene =
            |scene| strands(&set(start("HairGravityPreloadTest").ok().unwrap(), "Select Scene", scene).ok().unwrap());
        assert!(!scene(0.0).is_equal(&scene(1.0)) && !scene(1.0).is_equal(&scene(2.0)));
        std::fs::remove_dir_all(folder).unwrap();
    }
}
