// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::large_triangle_floor::TRIANGLES;
use crate::{Error, layers, perlin_noise3};
use rustyjolt_core::sync::{Mutex, lock};
use rustyjolt_core::{JobSystem, UnorderedMap};
use rustyjolt_debug::DebugRenderer;
use rustyjolt_geometry::Triangle;
use rustyjolt_math::{Color, Quat, RVec3, Vec3};
use rustyjolt_physics::*;
use std::sync::Arc;

/// The world of a sample, and the functions that the C++ samples inherit from `Test`. The compute system and its queue
/// become fields with the simulation of hair.
pub struct SampleContext {
    /// The world. Something that the world owns, as a listener, must not hold this `Arc`: use a `Weak`.
    pub system: Arc<PhysicsSystem>,
    /// The threads of the update.
    pub jobs: Arc<dyn JobSystem>,
    /// Draws. Several threads can use it, but then the order is not fixed.
    pub renderer: Arc<dyn DebugRenderer>,
    /// [`Sample::get_world_scale`](crate::Sample::get_world_scale).
    pub world_scale: f32,
    /// A lock, because `restore_state` of a sample sets labels too.
    body_labels: Mutex<UnorderedMap<BodyID, String>>,
}

impl SampleContext {
    pub(crate) fn new(system: PhysicsSystem, jobs: Arc<dyn JobSystem>, renderer: Arc<dyn DebugRenderer>) -> Self {
        Self { system: Arc::new(system), jobs, renderer, world_scale: 1.0, body_labels: Mutex::default() }
    }

    /// Creates, moves and destroys bodies. C++: `mBodyInterface`.
    pub fn body_interface(&self) -> BodyInterface<'_> {
        self.system.get_body_interface()
    }

    fn add_floor(
        &self,
        settings: impl FnOnce(Quat, EMotionType, ObjectLayer) -> BodyCreationSettings,
    ) -> Result<BodyID, Error> {
        let settings = settings(Quat::identity(), EMotionType::Static, layers::NON_MOVING);
        Ok(self.body_interface().create_and_add_body(&settings, EActivation::DontActivate)?)
    }

    /// Creates a square floor with its top at y = 0. C++ has a size of 200 by default.
    pub fn create_floor(&self, size: f32) -> Result<BodyID, Error> {
        let scale = self.world_scale;
        let shape = BoxShape::new(scale * Vec3::new(0.5 * size, 1.0, 0.5 * size), 0.0, None)?;
        let position = RVec3::from(scale * Vec3::new(0.0, -1.0, 0.0));
        self.add_floor(|rotation, motion, layer| BodyCreationSettings::new(shape, position, rotation, motion, layer))
    }

    /// Creates a floor of very large triangles.
    pub fn create_large_triangle_floor(&self) -> Result<BodyID, Error> {
        let triangles = TRIANGLES.map(|t| triangle(t.map(|[x, y, z]| Vec3::new(x, y, z))));
        self.create_mesh_floor(&triangles, RVec3::new(-256.0, 0.0, 256.0))
    }

    /// Creates a terrain of triangles.
    pub fn create_mesh_terrain(&self) -> Result<BodyID, Error> {
        const N: usize = 100;
        let cell_size = self.world_scale * 1.0;
        let max_height = self.world_scale * 3.0;
        let center = N as f32 * cell_size / 2.0;
        let height = |x: usize, z: usize| max_height * noise(x, z, N);
        let mut triangles = Vec::with_capacity(2 * N * N);
        for x in 0..N {
            for z in 0..N {
                let x1 = cell_size * x as f32 - center;
                let z1 = cell_size * z as f32 - center;
                let (x2, z2) = (x1 + cell_size, z1 + cell_size);

                let v1 = Vec3::new(x1, height(x, z), z1);
                let v2 = Vec3::new(x2, height(x + 1, z), z1);
                let v3 = Vec3::new(x1, height(x, z + 1), z2);
                let v4 = Vec3::new(x2, height(x + 1, z + 1), z2);
                triangles.push(triangle([v1, v3, v4]));
                triangles.push(triangle([v1, v4, v2]));
            }
        }
        self.create_mesh_floor(&triangles, RVec3::zero())
    }

    fn create_mesh_floor(&self, triangles: &[Triangle], position: RVec3) -> Result<BodyID, Error> {
        let mesh = Arc::new(MeshShapeSettings::new(triangles, Vec::new()));
        self.add_floor(|rotation, motion, layer| {
            BodyCreationSettings::with_shape_settings(mesh, position, rotation, motion, layer)
        })
    }

    /// Creates a terrain that is a height field.
    pub fn create_height_field_terrain(&self) -> Result<BodyID, Error> {
        const N: usize = 128;
        let cell_size = self.world_scale * 1.0;
        let max_height = self.world_scale * 5.0;
        let heights = (0..N * N).map(|i| max_height * noise(i % N, i / N, N)).collect();
        let offset = -0.5 * cell_size * N as f32;
        let height_field = Arc::new(HeightFieldShapeSettings::new(
            heights,
            Vec3::new(offset, 0.0, offset),
            Vec3::new(cell_size, 1.0, cell_size),
            N as u32,
            Vec::new(),
            Vec::new(),
        ));
        self.add_floor(|rotation, motion, layer| {
            BodyCreationSettings::with_shape_settings(height_field, RVec3::zero(), rotation, motion, layer)
        })
    }

    /// Shows a text at a body.
    pub fn set_body_label(&self, body: BodyID, label: impl Into<String>) {
        let label = label.into();
        let mut labels = lock(&self.body_labels);
        if let Some(old) = labels.find_mut(&body) {
            *old = label;
        } else {
            labels.try_emplace(body, label);
        }
    }

    /// Draws the labels. C++: `Test::DrawBodyLabels`.
    pub fn draw_body_labels(&self) {
        for (id, label) in lock(&self.body_labels).iter() {
            let position = self.system.get_body_lock_interface().read(*id).map(|lock| lock.body().get_position());
            if let Some(position) = position {
                self.renderer.draw_text_3d(position, label, Color::WHITE, self.world_scale * 0.5);
            }
        }
    }
}

fn triangle([v1, v2, v3]: [Vec3; 3]) -> Triangle {
    Triangle::new(v1, v2, v3, 0, 0)
}

fn noise(x: usize, z: usize, n: usize) -> f32 {
    let position = |i: usize| i as f32 * 8.0 / n as f32;
    perlin_noise3(position(x), 0.0, position(z), 256, 256, 256)
}
