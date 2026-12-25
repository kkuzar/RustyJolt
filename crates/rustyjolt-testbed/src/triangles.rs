// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
//! Draws the bodies with the triangles of `Shape::get_triangles_start`.

use rustyjolt_core::UnorderedMap;
use rustyjolt_debug::{CastShadow, CullMode, DebugRenderer, DrawMode, Geometry, GeometryRef, Triangle};
use rustyjolt_geometry::AABox;
use rustyjolt_math::{Color, Float3, Quat, Vec3};
use rustyjolt_physics::*;
use rustyjolt_samples::SampleContext;

/// The geometries of the last frame, by the address of the shape. It cannot be used again as long as the shape is here.
#[derive(Default)]
pub(crate) struct ShapeTriangles(UnorderedMap<u64, (Shape, GeometryRef)>);

impl ShapeTriangles {
    /// C++: the second part of `SamplesApp::DrawPhysics`.
    pub(crate) fn draw(&mut self, context: &SampleContext) {
        let renderer = &*context.renderer;
        let mut used = UnorderedMap::<u64, (Shape, GeometryRef)>::default();
        for id in context.system.get_bodies() {
            let Some(lock) = context.system.get_body_lock_interface().read(id) else { continue };
            let body = lock.body();
            if !body.is_in_broad_phase() {
                continue;
            }
            let color = match body.get_motion_type() {
                EMotionType::Static => Color::GREY,
                EMotionType::Kinematic => Color::GREEN,
                EMotionType::Dynamic => Color::get_distinct_color(id.get_index() as usize),
            };
            let draw_mode = if body.is_sensor() { DrawMode::Wireframe } else { DrawMode::Solid };
            let (mut shapes, filter) = (AllHitCollisionCollector::default(), ShapeFilterArg::default());
            body.get_transformed_shape().collect_transformed_shapes(
                &body.get_world_space_bounds(),
                &mut shapes,
                filter,
            );
            for ts in &shapes.hits {
                let Some(shape) = &ts.shape else { continue };
                let key = shape.as_ptr() as u64;
                let old = self.0.find(&key).or_else(|| used.find(&key)).map(|entry| entry.1.1.clone());
                let geometry = old.unwrap_or_else(|| new_geometry(shape, renderer));
                let scale = ts.get_shape_scale();
                let is_inside_out = scale.get_x() * scale.get_y() * scale.get_z() < 0.0;
                let cull_mode = if is_inside_out { CullMode::CullFrontFace } else { CullMode::CullBackFace };
                let transform = ts.get_center_of_mass_transform().pre_scaled(scale);
                renderer.draw_geometry(transform, color, &geometry, cull_mode, CastShadow::On, draw_mode);
                // The shape of a soft body changes in each frame
                if !body.is_soft_body() {
                    used.try_emplace(key, (shape.clone(), geometry));
                }
            }
        }
        self.0 = used;
    }
}

fn new_geometry(shape: &Shape, renderer: &dyn DebugRenderer) -> GeometryRef {
    const MAX: usize = 1000;
    let mut vertices = vec![Float3::default(); 3 * MAX];
    let mut triangles = Vec::new();
    let mut context = shape.get_triangles_start(&AABox::biggest(), Vec3::zero(), Quat::identity(), Vec3::one());
    loop {
        let count = context.get_triangles_next(MAX, &mut vertices, None);
        if count == 0 {
            break;
        }
        triangles.extend(vertices.as_chunks::<3>().0[..count].iter().map(|triangle| {
            let [v1, v2, v3] = triangle.map(Vec3::from);
            Triangle::new(v1, v2, v3, Color::WHITE)
        }));
    }
    Geometry::with_batch(renderer.create_triangle_batch(&triangles), shape.get_local_bounds()).into()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{DrawOptions, Scene, find_scene};
    use rustyjolt_core::JobSystemThreadPool;
    use rustyjolt_samples::{Keyboard, WorldSettings};

    /// The geometries of a frame: the numbers, the colors, and if the front faces are culled.
    fn draw(scene: &mut Scene, options: &DrawOptions) -> Vec<(u64, Color, bool)> {
        scene.step(Keyboard::default(), options);
        let frame = scene.drawing.frame();
        let is_front = |mode| mode == CullMode::CullFrontFace;
        frame.geometries.iter().map(|(i, geometry)| (geometry.id(), i.model_color, is_front(i.cull_mode))).collect()
    }

    #[test]
    fn triangles_of_the_bodies() {
        let jobs = JobSystemThreadPool::new(Some(0)).unwrap().job_system();
        let mut options = DrawOptions { get_triangles: true, ..Default::default() };
        options.bodies.draw_shape = false;
        let new = |name| {
            let create = find_scene(name).unwrap().create().unwrap();
            Scene::new(create, jobs.clone(), &options, WorldSettings::default()).ok().unwrap()
        };
        let mut scene = new("HelloWorld");
        let first = draw(&mut scene, &options);
        assert_eq!(first.iter().map(|g| g.1).collect::<Vec<_>>(), [Color::GREY, Color::get_distinct_color(1)]);
        // The geometries stay while the option is on
        assert_eq!(draw(&mut scene, &options), first);
        let bounds: Vec<_> = scene.drawing.frame().geometries.iter().map(|g| g.0.world_space_bounds).collect();
        assert!((bounds[1].max.get_y() - bounds[1].min.get_y() - 1.0).abs() < 1.0e-3, "{bounds:?}");
        assert_eq!(scene.triangles.0.len(), 2);
        assert!(draw(&mut scene, &DrawOptions::default()).len() == 2 && scene.triangles.0.is_empty());

        // The parts of a compound, a shape that is inside out, and a soft body, whose triangles change
        let mut scene = new("StaticCompoundShapeTest");
        assert!(draw(&mut scene, &options).len() > scene.runner.context().system.get_bodies().len());
        assert!(draw(&mut new("ScaledMeshShapeTest"), &options).iter().any(|g| g.2));
        let mut scene = new("SoftBodyShapesTest");
        let first = draw(&mut scene, &options);
        let second = draw(&mut scene, &options);
        let system = &scene.runner.context().system;
        let is_soft = |id| system.get_body_lock_interface().read(id).unwrap().body().is_soft_body();
        let num_soft = system.get_bodies().into_iter().filter(|id| is_soft(*id)).count();
        assert!(first.len() == second.len() && num_soft > 0);
        assert_eq!(first.iter().zip(&second).filter(|(a, b)| a.0 != b.0).count(), num_soft);
    }
}
