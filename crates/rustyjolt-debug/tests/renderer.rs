// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! What the golden file cannot show: threads, a renderer that panics or draws from a drop, and the limits.

use rustyjolt_debug::*;
use rustyjolt_geometry::AABox;
use rustyjolt_math::*;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::atomic::{AtomicU32, Ordering::Relaxed};
use std::sync::{Arc, Barrier, Mutex, OnceLock, Weak, mpsc};
use std::time::Duration;

#[derive(Default)]
struct Renderer {
    base: DebugRendererBase,
    /// The number of draw calls.
    draws: AtomicU32,
    /// So many of the next batches panic.
    panics: AtomicU32,
    /// Each batch waits here.
    barrier: OnceLock<Arc<Barrier>>,
    /// Batches made now draw when they are dropped.
    draw_on_drop: Mutex<Option<Weak<Renderer>>>,
}

struct Data(Option<Weak<Renderer>>);

impl Drop for Data {
    fn drop(&mut self) {
        if let Some(renderer) = self.0.as_ref().and_then(Weak::upgrade) {
            pie(&*renderer, 1.0);
        }
    }
}

impl DebugRenderer for Renderer {
    fn base(&self) -> &DebugRendererBase {
        &self.base
    }

    fn draw_line(&self, _: RVec3, _: RVec3, _: Color) {}

    fn draw_triangle(&self, _: [RVec3; 3], _: Color, _: CastShadow) {}

    fn create_triangle_batch(&self, _: &[Triangle]) -> Batch {
        Batch::new(())
    }

    fn create_indexed_batch(&self, _: &[Vertex], _: &[u32]) -> Batch {
        // `try_update` needs Rust 1.95, the oldest supported version is 1.93
        #[allow(deprecated)]
        let left = self.panics.fetch_update(Relaxed, Relaxed, |n| n.checked_sub(1));
        assert!(left.is_err(), "the renderer panics");
        if let Some(barrier) = self.barrier.get() {
            barrier.wait();
        }
        Batch::new(Data(self.draw_on_drop.lock().unwrap().clone()))
    }

    fn draw_geometry_with_bounds(&self, _: &GeometryInstance, _: &GeometryRef) {
        self.draws.fetch_add(1, Relaxed);
    }

    fn draw_text_3d(&self, _: RVec3, _: &str, _: Color, _: f32) {}
}

fn pie(renderer: &dyn DebugRenderer, angle: f32) {
    let (normal, axis) = (Vec3::axis_y(), Vec3::axis_x());
    renderer.draw_pie(RVec3::zero(), 1.0, normal, axis, 0.0, angle, Color::RED, CastShadow::On, DrawMode::Solid);
}

/// A predefined shape and one of each cache.
fn draw(renderer: &dyn DebugRenderer, size: f32) {
    let b = AABox::new(Vec3::zero(), Vec3::replicate(1.0));
    let (m, red, on, solid) = (RMat44::identity(), Color::RED, CastShadow::On, DrawMode::Solid);
    renderer.draw_box(&b, red, on, solid);
    pie(renderer, size);
    renderer.draw_tapered_cylinder(m, size, 0.0, 1.0, 1.0, red, on, solid);
    renderer.draw_swing_cone_limits(m, size, 0.5, 1.0, red, on, solid);
    renderer.draw_swing_pyramid_limits(m, -size, size, 0.0, 0.5, 1.0, red, on, solid);
    renderer.next_frame();
}

/// Fails when `f` does not come to an end.
fn in_time(f: impl FnOnce() + Send + 'static) {
    let (sender, receiver) = mpsc::channel();
    let thread = std::thread::spawn(move || {
        f();
        sender.send(()).unwrap();
    });
    assert_ne!(receiver.recv_timeout(Duration::from_secs(60)), Err(mpsc::RecvTimeoutError::Timeout), "deadlock");
    thread.join().unwrap();
}

#[test]
fn several_threads_draw() {
    in_time(|| {
        let renderer = Renderer::default();
        let renderer: &dyn DebugRenderer = &renderer;
        std::thread::scope(|scope| {
            for thread in 0..8 {
                scope.spawn(move || (0..100).for_each(|i| draw(renderer, 0.1 + ((i + thread) % 3) as f32)));
            }
        });
    });
}

#[test]
fn a_renderer_that_panics_can_draw_again() {
    in_time(|| {
        let renderer = Renderer::default();
        for _ in 0..3 {
            renderer.panics.store(1, Relaxed);
            assert!(catch_unwind(AssertUnwindSafe(|| draw(&renderer, 1.0))).is_err());
        }
        draw(&renderer, 1.0);
        assert_eq!(renderer.draws.load(Relaxed), 5);
        renderer.panics.store(1, Relaxed);
        assert!(catch_unwind(AssertUnwindSafe(|| pie(&renderer, 2.0))).is_err());
        pie(&renderer, 2.0);
        assert_eq!(renderer.draws.load(Relaxed), 6);
    });
}

/// Two threads make the same pie at the same time. The batch of the loser is dropped, and its drop draws.
#[test]
fn the_geometry_that_loses_is_dropped_without_a_lock() {
    in_time(|| {
        let renderer = Arc::new(Renderer::default());
        *renderer.draw_on_drop.lock().unwrap() = Some(Arc::downgrade(&renderer));
        renderer.barrier.set(Arc::new(Barrier::new(2))).unwrap();
        std::thread::scope(|scope| {
            for _ in 0..2 {
                scope.spawn(|| pie(&*renderer, 1.0));
            }
        });
        assert_eq!(renderer.draws.load(Relaxed), 3);
    });
}

#[test]
fn a_pie_of_too_many_turns_draws_nothing() {
    let renderer = Renderer::default();
    for (turns, draws) in [(999.0, 1), (1001.0, 1), (f32::NAN, 1), (f32::INFINITY, 1), (-1.0, 1)] {
        pie(&renderer, turns * 2.0 * std::f32::consts::PI);
        assert_eq!(renderer.draws.load(Relaxed), draws, "{turns}");
    }
}

#[test]
fn every_base_has_its_own_id() {
    let first = DebugRendererBase::default().id();
    let renderer = Renderer::default();
    assert_ne!(renderer.base().id(), first);
    assert_ne!(DebugRendererBase::default().id(), renderer.base().id());
    assert_eq!(renderer.base().id(), renderer.base().id());
}

/// The minimum and maximum of SSE take the second value when both are zero.
#[test]
fn the_bounds_have_the_zeros_of_sse() {
    for (first, second) in [(0.0f32, -0.0f32), (-0.0, 0.0)] {
        let triangle = |x: f32| {
            let p = Vec3::new(x, 0.0, 0.0);
            Triangle::new(p, p, p, Color::WHITE)
        };
        let bounds = Triangle::calculate_bounds(&[triangle(first), triangle(second)]);
        assert_eq!(bounds.min.get_x().to_bits(), second.to_bits());
        assert_eq!(bounds.max.get_x().to_bits(), second.to_bits());
    }
}

#[test]
fn the_last_level_serves_every_distance() {
    let bounds = AABox::new(Vec3::zero(), Vec3::zero());
    let mut geometry = Geometry::new(bounds);
    let far = Vec3::new(1000.0, 0.0, 0.0);
    assert!(geometry.get_lod(far, &bounds, 1.0).is_none());
    geometry.lods = [5.0, 10.0].map(|distance| Lod { batch: Batch::new(()), distance }).into();
    assert_eq!(geometry.get_lod(far, &bounds, 1.0).unwrap().distance, 10.0);
    assert_eq!(geometry.get_lod(Vec3::zero(), &bounds, 1.0).unwrap().distance, 5.0);
}
