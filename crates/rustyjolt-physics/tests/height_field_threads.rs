// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Queries while another thread changes the heights: they can see old and new heights, but each hit is a height that the
//! field had, or between them.

use rustyjolt_math::{Mat44, Vec3};
use rustyjolt_physics::*;
use std::io::Write;
use std::sync::atomic::{AtomicBool, Ordering::Relaxed};
use std::sync::mpsc;
use std::time::Duration;

#[test]
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
fn queries_during_edits() {
    let settings = HeightFieldShapeSettings {
        min_height_value: -1.0,
        max_height_value: 5.0,
        block_size: 2,
        sample_count: 20,
        height_samples: vec![0.0; 400],
        ..Default::default()
    };
    let shape: Shape = settings.create().unwrap();
    let field = shape.as_height_field().unwrap();
    let sphere: Shape = SphereShape::new(6.0, None).unwrap().into();
    let done = AtomicBool::new(false);
    std::thread::scope(|scope| {
        for _ in 0..3 {
            scope.spawn(|| {
                while !done.load(Relaxed) {
                    let ray = RayCast { origin: Vec3::new(9.3, 10.0, 9.6), direction: Vec3::new(0.0, -20.0, 0.0) };
                    let mut hit = RayCastResult::default();
                    if shape.cast_ray(&ray, SubShapeIDCreator::default(), &mut hit) {
                        let height = ray.get_point_on_ray(hit.fraction).get_y();
                        assert!((-1.1..=5.1).contains(&height), "{height}");
                    }
                    let mut collector = AllHitCollisionCollector::<CollideShapeResult, _>::default();
                    CollisionDispatch::collide_shape_vs_shape(
                        &sphere,
                        &shape,
                        Vec3::one(),
                        Vec3::one(),
                        &Mat44::translation(Vec3::new(9.5, 2.0, 9.5)),
                        &Mat44::identity(),
                        SubShapeIDCreator::default(),
                        SubShapeIDCreator::default(),
                        &CollideShapeSettings::default(),
                        &mut collector,
                        ShapeFilterArg::default(),
                    );
                    for hit in collector.hits {
                        let height = hit.contact_point_on2.get_y();
                        assert!((-1.1..=5.1).contains(&height), "{height}");
                    }
                }
            });
        }
        for i in 0..2000_u32 {
            let heights = [(i % 5) as f32; 16];
            field.set_heights(2 * (i % 9), 2 * (i % 8), 4, 4, &heights, 4, 0.9).unwrap();
        }
        done.store(true, Relaxed);
    });
}

/// Changes the materials on another thread in each write, and waits for it.
struct SetsMaterials(Shape);

impl Write for SetsMaterials {
    fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
        let (shape, (done, wait)) = (self.0.clone(), mpsc::channel());
        std::thread::spawn(move || {
            let field = shape.as_height_field().unwrap();
            field.set_materials(0, 0, 1, 1, &[0], 1, Some(&[None])).unwrap();
            let _ = done.send(());
        });
        wait.recv_timeout(Duration::from_secs(20)).expect("the save holds the lock of the materials");
        Ok(bytes.len())
    }

    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

/// A save calls the writer without a lock of the shape.
#[test]
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
fn a_writer_can_wait_for_an_edit() {
    let settings = HeightFieldShapeSettings {
        block_size: 2,
        sample_count: 4,
        height_samples: vec![0.0; 16],
        ..Default::default()
    };
    let shape: Shape = settings.create().unwrap();
    shape.save_binary_state(&mut SetsMaterials(shape.clone())).unwrap();
}
