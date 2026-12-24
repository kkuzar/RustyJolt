// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::assets::read_asset;
use crate::layers::{self, broad_phase_layers};
use crate::random::{Random, uniform_int};
use crate::rig::ragdoll_loader::{self, EConstraintOverride};
use crate::{Error, Sample, SampleContext};
use rustyjolt_core::{Barrier, JobSystem};
use rustyjolt_debug::DebugRenderer;
use rustyjolt_math::{Color, Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;
use rustyjolt_stream::read_object;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, mpsc};
use std::thread::{self, JoinHandle};
use std::time::Duration;

/// What the threads need.
struct Shared {
    system: Arc<PhysicsSystem>,
    jobs: Arc<dyn JobSystem>,
    renderer: Arc<dyn DebugRenderer>,
    is_quitting: AtomicBool,
}

/// Threads that add, remove and cast rays while the world is updated.
#[derive(Default)]
pub struct MultithreadedTest {
    shared: Option<Arc<Shared>>,
    threads: Vec<JoinHandle<()>>,
}

impl Drop for MultithreadedTest {
    fn drop(&mut self) {
        if let Some(shared) = &self.shared {
            shared.is_quitting.store(true, Ordering::Relaxed);
        }
        for thread in self.threads.drain(..) {
            thread.join().unwrap();
        }
    }
}

impl Sample for MultithreadedTest {
    fn get_world_scale(&self) -> f32 {
        0.2
    }

    fn is_deterministic(&self) -> bool {
        false
    }

    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;

        // Load ragdoll
        let ragdoll_settings = ragdoll_loader::load("Human.tof", EMotionType::Dynamic, EConstraintOverride::Ragdoll)?;

        // Load animation
        let mut ragdoll_pose = SkeletonPose::default();
        ragdoll_pose.set_skeleton(ragdoll_settings.skeleton.clone().ok_or("no skeleton")?);
        let data = read_asset("Human/dead_pose1.tof")?;
        read_object::<SkeletalAnimation>(&data, &ragdoll_loader::factory())?.sample(0.0, &mut ragdoll_pose);
        let ragdoll_settings = Arc::new(ragdoll_settings);

        let shared = Arc::new(Shared {
            system: context.system.clone(),
            jobs: context.jobs.clone(),
            renderer: context.renderer.clone(),
            is_quitting: AtomicBool::new(false),
        });
        self.shared = Some(shared.clone());

        // Start threads
        let spawner = shared.clone();
        self.threads.push(thread::spawn(move || spawner.box_spawner()));
        let spawner = shared.clone();
        self.threads.push(thread::spawn(move || spawner.ragdoll_spawner(&ragdoll_settings, ragdoll_pose)));
        self.threads.push(thread::spawn(move || shared.caster_main()));
        Ok(())
    }
}

/// A position above the floor.
fn position(random: &mut Random) -> RVec3 {
    let x = random.range(-5.0, 5.0);
    let y = 1.0 + random.range(0.0, 10.0);
    let z = random.range(-5.0, 5.0);
    RVec3::new(Real::from(x), Real::from(y), Real::from(z))
}

impl Shared {
    fn is_quitting(&self) -> bool {
        self.is_quitting.load(Ordering::Relaxed)
    }

    /// Runs a function in a job or on this thread.
    fn execute<T: Send + 'static>(
        &self,
        random: &mut Random,
        name: &'static str,
        function: impl FnOnce() -> T + Send + 'static,
    ) -> T {
        if random.range(0.0, 1.0) < 0.5 {
            let (send, receive) = mpsc::channel();
            let barrier = Barrier::new(&self.jobs);
            barrier.create_job(name, 0, move |_| _ = send.send(function()));
            barrier.wait().unwrap();
            receive.recv().unwrap()
        } else {
            function()
        }
    }

    fn box_spawner(&self) {
        const MAX_OBJECTS: usize = 1000;

        let mut random = Random::default();
        let mut bodies: Vec<BodyID> = Vec::new();
        let remove_and_destroy = |system: &PhysicsSystem, body_id| {
            system.get_body_interface().remove_body(body_id);
            system.get_body_interface().destroy_body(body_id);
        };

        while !self.is_quitting() {
            if bodies.len() < MAX_OBJECTS {
                let system = self.system.clone();
                // C++ lends the engine of the thread to its jobs. Here a job owns what it uses, so each job has an engine with a
                // seed from it. The numbers of this sample are not compared.
                let mut job_random = Random::new(random.bits());
                let body_id = self.execute(&mut random, "AddBody", move || {
                    let position = position(&mut job_random);
                    let orientation = Quat::random(|| job_random.bits());
                    let velocity = Vec3::random(|| job_random.bits());
                    let shape = BoxShape::new(Vec3::new(0.5, 0.2, 0.3), DEFAULT_CONVEX_RADIUS, None).unwrap();
                    let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
                    let mut settings = BodyCreationSettings::new(shape, position, orientation, motion, layer);
                    settings.linear_velocity = velocity;
                    system.get_body_interface().create_and_add_body(&settings, EActivation::Activate).unwrap()
                });

                let system = self.system.clone();
                self.execute(&mut random, "Remove/AddBody", move || {
                    system.get_body_interface().remove_body(body_id);
                    system.get_body_interface().add_body(body_id, EActivation::Activate).unwrap();
                });

                bodies.push(body_id);
            }

            if !bodies.is_empty() && random.range(0.0, 1.0) < 0.5 {
                let index = uniform_int(&mut random, 0, bodies.len() as i32 - 1) as usize;
                let body_id = bodies.remove(index);

                let system = self.system.clone();
                self.execute(&mut random, "Remove/DestroyBody", move || remove_and_destroy(&system, body_id));
            }

            thread::sleep(Duration::from_millis(1));
        }

        // C++ leaves the boxes to the end of the world
        for body_id in bodies {
            remove_and_destroy(&self.system, body_id);
        }
    }

    fn ragdoll_spawner(&self, settings: &Arc<RagdollSettings>, mut pose: SkeletonPose) {
        const MAX_RAGDOLLS: usize = 50;

        let mut random = Random::default();
        let mut group_id = 1;
        let mut ragdolls: Vec<Ragdoll> = Vec::new();

        while !self.is_quitting() {
            if ragdolls.len() < MAX_RAGDOLLS {
                let mut ragdoll = settings.create_ragdoll(group_id, 0, &self.system).unwrap();
                group_id += 1;

                pose.joints[0].rotation = Quat::random(|| random.bits());
                pose.root_offset = position(&mut random);
                pose.calculate_joint_matrices();

                ragdoll.set_pose(&self.system, &pose);
                ragdoll.drive_to_pose_using_motors(&self.system, &pose);

                let system = self.system.clone();
                let mut ragdoll = self.execute(&mut random, "Activate", move || {
                    ragdoll.add_to_physics_system(&system, EActivation::Activate).unwrap();
                    ragdoll
                });

                let system = self.system.clone();
                let ragdoll = self.execute(&mut random, "Deactivate/Activate", move || {
                    ragdoll.remove_from_physics_system(&system);
                    ragdoll.add_to_physics_system(&system, EActivation::Activate).unwrap();
                    ragdoll
                });

                ragdolls.push(ragdoll);
            }

            if !ragdolls.is_empty() && random.range(0.0, 1.0) < 0.1 {
                let index = uniform_int(&mut random, 0, ragdolls.len() as i32 - 1) as usize;
                let mut ragdoll = ragdolls.remove(index);

                let system = self.system.clone();
                self.execute(&mut random, "Deactivate", move || {
                    ragdoll.remove_from_physics_system(&system);
                    ragdoll.destroy(&system);
                });
            }

            thread::sleep(Duration::from_millis(1));
        }

        for mut ragdoll in ragdolls {
            ragdoll.remove_from_physics_system(&self.system);
            ragdoll.destroy(&self.system);
        }
    }

    fn caster_main(self: &Arc<Self>) {
        let mut random = Random::default();

        while !self.is_quitting() {
            let shared = self.clone();
            let mut job_random = Random::new(random.bits());
            self.execute(&mut random, "CastRay", move || shared.cast_ray(&mut job_random));
        }
    }

    fn cast_ray(&self, random: &mut Random) {
        let mut point = || {
            let x = random.range(-5.0, 5.0);
            let y = random.range(0.0, 10.0);
            let z = random.range(-5.0, 5.0);
            RVec3::new(Real::from(x), Real::from(y), Real::from(z))
        };
        let from = point();
        let to = point();
        let ray = RRayCast { origin: from, direction: Vec3::from(to - from) };
        let hit = self.system.get_narrow_phase_query().cast_ray(
            &ray,
            RayCastResult::default().fraction,
            &SpecifiedBroadPhaseLayerFilter(broad_phase_layers::MOVING),
            &SpecifiedObjectLayerFilter(layers::MOVING),
            &(),
        );
        let Some(hit) = hit else { return };

        let hit_position_world = ray.get_point_on_ray(hit.fraction);
        self.renderer.draw_marker(hit_position_world, Color::YELLOW, 0.2);

        if let Some(lock) = self.system.get_body_lock_interface().read(hit.body_id) {
            let hit_body = lock.body();
            if !hit_body.is_in_broad_phase() {
                return;
            }
            let inv_com = hit_body.get_inverse_center_of_mass_transform();
            let local = Vec3::from(inv_com * hit_position_world);
            let surface_normal = hit_body.get_shape().get_surface_normal(hit.sub_shape_id2, local);
            let normal = inv_com.multiply_3x3_transposed(surface_normal).normalized();
            let to = hit_position_world + normal;
            self.renderer.draw_arrow(hit_position_world, to, Color::GREEN, 0.1);
        }
    }
}
