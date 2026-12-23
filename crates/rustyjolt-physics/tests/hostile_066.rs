// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Bad input for height fields, and reading while another thread changes one.

use rustyjolt_math::{Mat44, Vec3};
use rustyjolt_physics::*;
use rustyjolt_stream::{Factory, StreamIn};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering::Relaxed};

const NO_COLLISION: f32 = HeightFieldShape::NO_COLLISION_VALUE;

fn material() -> Option<PhysicsMaterialRef> {
    Some(Arc::new(PhysicsMaterialSimple::default()))
}

/// 10 samples in blocks of 4, so the field is rounded to 12, with a hole and 3 materials.
fn settings() -> HeightFieldShapeSettings {
    let mut samples: Vec<f32> = (0..100).map(|i| ((i * 7) % 11) as f32).collect();
    samples[23] = NO_COLLISION;
    let mut settings = HeightFieldShapeSettings::new(
        samples,
        Vec3::new(1.0, 2.0, 3.0),
        Vec3::new(1.0, 0.5, 2.0),
        10,
        (0..81).map(|i| i % 3).collect(),
        vec![material(), material(), material()],
    );
    settings.block_size = 4;
    settings.bits_per_sample = 5;
    settings
}

fn saved(shape: &HeightFieldShape) -> Vec<u8> {
    let mut bytes = Vec::new();
    shape.save_binary_state(&mut bytes).unwrap();
    bytes
}

fn restore(bytes: &[u8]) -> std::io::Result<Shape> {
    let factory = Factory::new();
    let mut reader = bytes;
    Shape::restore_from_binary_state(&mut StreamIn::new(&mut reader, &factory))
}

/// Calls everything that reads the shape, at the corners and in the middle.
fn read(shape: &HeightFieldShape) {
    let count = shape.get_sample_count();
    let block = shape.get_block_size();
    shape.get_local_bounds();
    shape.get_stats();
    let bits = shape.get_sub_shape_id_bits_recursive();
    for (x, y) in [(0, 0), (count - 1, count - 1), (count / 2, 1), (1, count - 2)] {
        shape.is_no_collision(x, y);
        shape.project_onto_surface(shape.get_position(x, y));
        let (x, y) = (x.min(count - 2), y.min(count - 2));
        shape.get_material_at(x, y);
        // Also IDs of squares that the field does not have
        for value in [(x + y * count) * 2 + 1, (1 << bits.min(31)) - 1] {
            let id = SubShapeIDCreator::default().push_id(value, bits).get_id();
            shape.get_material(id);
            shape.get_surface_normal(id, Vec3::zero());
            shape.get_supporting_face(id, Vec3::zero(), Vec3::one(), Mat44::identity(), &mut Face::default());
        }
    }
    let mut heights = vec![0.0; (block * block) as usize];
    for start in [0, count - block] {
        shape.get_heights(start, start, block, block, &mut heights, block as isize).unwrap();
    }
    let mut indices = [0; 4];
    shape.get_materials(count - 3, count - 3, 2, 2, &mut indices, 2).unwrap();
}

#[test]
fn cut_and_changed_bytes() {
    let shape = HeightFieldShape::from_settings(&settings()).unwrap();
    let bytes = saved(&shape);
    for length in 0..bytes.len() {
        assert!(restore(&bytes[..length]).is_err(), "{length}");
    }
    for i in 0..bytes.len() {
        for flip in [0x01, 0x80, 0xff] {
            let mut changed = bytes.clone();
            changed[i] ^= flip;
            let Ok(restored) = restore(&changed) else { continue };
            let Some(restored) = restored.as_height_field() else { continue };
            read(restored);
            // Without materials the indices of the shape are read
            if restored.get_stats().num_triangles > 0 && restored.get_sample_count() <= 64 {
                let block = restored.get_block_size();
                let heights = vec![1.0; (block * block) as usize];
                restored.set_heights(block, block, block, block, &heights, block as isize, 0.9).unwrap();
                restored.set_materials(0, 0, 2, 2, &[0; 4], 2, Some(&[material()])).unwrap();
                read(restored);
            }
        }
    }
}

#[test]
fn bad_settings() {
    let is_error = |s: HeightFieldShapeSettings| HeightFieldShape::from_settings(&s).is_err();
    assert!(!is_error(settings()));
    for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        let mut s = settings();
        s.height_samples[5] = bad;
        assert!(is_error(s));
        assert!(is_error(HeightFieldShapeSettings { offset: Vec3::new(0.0, bad, 0.0), ..settings() }));
        assert!(is_error(HeightFieldShapeSettings { scale: Vec3::new(1.0, bad, 1.0), ..settings() }));
    }
    assert!(is_error(HeightFieldShapeSettings { min_height_value: f32::NAN, ..settings() }));
    assert!(is_error(HeightFieldShapeSettings {
        min_height_value: -f32::MAX,
        max_height_value: f32::MAX,
        ..settings()
    }));
    assert!(is_error(HeightFieldShapeSettings { height_samples: vec![0.0; 99], ..settings() }));
    assert!(is_error(HeightFieldShapeSettings { material_indices: vec![0; 80], ..settings() }));
    assert!(is_error(HeightFieldShapeSettings { materials_capacity: 257, ..settings() }));
    let many: Vec<_> = (0..257).map(|_| material()).collect();
    assert!(is_error(HeightFieldShapeSettings { materials: many.clone(), ..settings() }));
    assert!(HeightFieldShape::from_settings(&settings()).unwrap().restore_material_state(&many).is_err());
    let materials = vec![material(), material()];
    assert!(is_error(HeightFieldShapeSettings { materials, material_indices: vec![0; 80], ..settings() }));
    // 16385 blocks, which is one more than the sub shape ID can hold, with few bits
    let error = HeightFieldShape::from_settings(&HeightFieldShapeSettings {
        sample_count: 2 * ((1 << 14) + 1),
        block_size: 2,
        bits_per_sample: 1,
        ..Default::default()
    });
    assert_eq!(error.err().unwrap().0, "HeightFieldShape: Sample count too high!");
    // A flat field has no error at 1 bit
    let flat = HeightFieldShapeSettings { height_samples: vec![0.0; 100], ..settings() };
    assert_eq!(flat.calculate_bits_per_sample_for_error(0.0), 1);
    // Two flat halves: the range of the blocks in the middle includes the first sample of the next block
    let step = HeightFieldShapeSettings {
        height_samples: (0..64).map(|i| if i % 8 < 4 { 0.0 } else { 100.0 }).collect(),
        sample_count: 8,
        ..settings()
    };
    assert_eq!(step.calculate_bits_per_sample_for_error(1.0), 6);
    // C++ calculates the size of 32768 * 32768 samples of 16 bits in 32 bits
    let error = HeightFieldShape::from_settings(&HeightFieldShapeSettings {
        sample_count: 32768,
        block_size: 8,
        bits_per_sample: 16,
        ..Default::default()
    });
    assert_eq!(error.err().unwrap().0, "HeightFieldShape: Sample count too high!");
    // And for the number of bits
    assert_eq!(HeightFieldShapeSettings { block_size: 0, ..settings() }.calculate_bits_per_sample_for_error(0.0), 16);
    assert_eq!(
        HeightFieldShapeSettings { sample_count: 11, ..settings() }.calculate_bits_per_sample_for_error(0.0),
        16
    );
}

#[test]
fn bad_edits() {
    let shape = HeightFieldShape::from_settings(&settings()).unwrap();
    let before = saved(&shape);
    let mut heights = [0.0; 16];
    let mut indices = [0; 4];
    for (x, y, size) in [(1, 0, 4), (0, 2, 4), (12, 0, 4), (0, 0, 3), (8, 8, 8), (u32::MAX - 3, 0, 4)] {
        assert!(shape.get_heights(x, y, size, 4, &mut heights, 4).is_err());
        assert!(shape.set_heights(x, y, size, 4, &heights, 4, 0.9).is_err());
    }
    for stride in [5, -5, isize::MAX, isize::MIN] {
        assert!(shape.get_heights(0, 0, 4, 4, &mut heights, stride).is_err());
        assert!(shape.set_heights(0, 0, 4, 4, &heights, stride, 0.9).is_err());
    }
    assert!(shape.set_heights(0, 0, 4, 4, &[f32::NAN; 16], 4, 0.9).is_err());
    for (x, size) in [(11, 1), (0, 12), (u32::MAX, 1)] {
        assert!(shape.get_materials(x, 0, size, 1, &mut indices, 2).is_err());
        assert!(shape.set_materials(x, 0, size, 1, &indices, 2, None).is_err());
    }
    assert!(shape.set_materials(0, 0, 2, 2, &[0, 0, 0, 3], 2, None).is_err());
    assert!(shape.set_materials(0, 0, 2, 2, &[0, 0, 0, 1], 2, Some(&[material()])).is_err());
    assert_eq!(saved(&shape), before);
    // Empty regions change nothing, wherever they are
    shape.set_heights(99, 99, 0, 4, &[], 0, 0.9).unwrap();
    assert_eq!(shape.set_materials(99, 99, 4, 0, &[], 0, None), Ok(true));

    // A height far outside of the range is clamped; in C++ the cast to `int` is undefined
    for (height, expected) in [(1.0e30, true), (f32::INFINITY, true), (-1.0e30, false), (f32::NEG_INFINITY, false)] {
        shape.set_heights(4, 4, 4, 4, &[height; 16], 4, 0.9).unwrap();
        shape.get_heights(4, 4, 4, 4, &mut heights, 4).unwrap();
        let middle = 0.5 * (shape.get_min_height_value() + shape.get_max_height_value());
        assert!(heights.iter().all(|&h| h.is_finite() && (h > middle) == expected), "{height} {heights:?}");
    }

    let empty = HeightFieldShape::from_settings(&HeightFieldShapeSettings {
        height_samples: vec![NO_COLLISION; 100],
        ..settings()
    })
    .unwrap();
    assert!(empty.set_heights(0, 0, 4, 4, &[0.0; 16], 4, 0.9).is_err());
    read(&empty);
}

#[test]
fn too_many_materials_after_one() {
    let first = material();
    let mut one = settings();
    one.materials = vec![first.clone()];
    one.material_indices.clear();
    let shape = HeightFieldShape::from_settings(&one).unwrap();
    let list: Vec<_> = (0..256).map(|_| material()).collect();
    // C++ leaves a list of 256 materials without indices, so that `GetMaterial` reads a null pointer
    assert_eq!(shape.set_materials(0, 0, 2, 2, &[5; 4], 2, Some(&list)), Ok(false));
    assert_eq!(shape.get_material_list().len(), 256);
    assert!(Arc::ptr_eq(&shape.get_material_at(1, 1), first.as_ref().unwrap()));
    let mut indices = [7; 4];
    shape.get_materials(0, 0, 2, 2, &mut indices, 2).unwrap();
    assert_eq!(indices, [0; 4]);
    read(restore(&saved(&shape)).unwrap().as_height_field().unwrap());
    assert_eq!(shape.set_materials(0, 0, 2, 2, &[255; 4], 2, None), Ok(true));
    shape.get_materials(0, 0, 2, 2, &mut indices, 2).unwrap();
    assert_eq!(indices, [255; 4]);
}

#[test]
fn read_during_edits() {
    let shape = HeightFieldShape::from_settings(&HeightFieldShapeSettings {
        min_height_value: -10.0,
        max_height_value: 20.0,
        ..settings()
    })
    .unwrap();
    let done = AtomicBool::new(false);
    std::thread::scope(|scope| {
        for _ in 0..3 {
            scope.spawn(|| {
                while !done.load(Relaxed) {
                    read(&shape);
                    read(&shape.clone_shape());
                    saved(&shape);
                }
            });
        }
        let mut list = vec![material()];
        for i in 0..400_u32 {
            let start = 4 * (i % 2);
            let heights: Vec<f32> =
                (0..16).map(|k| if (i + k) % 9 == 0 { NO_COLLISION } else { (k + i % 7) as f32 }).collect();
            shape.set_heights(start, 4 * (i % 3), 4, 4, &heights, 4, 0.9).unwrap();
            if i % 4 == 0 && list.len() < 40 {
                list.push(material());
                assert_eq!(shape.set_materials(0, 0, 11, 11, &[list.len() as u8 - 1; 121], 11, Some(&list)), Ok(true));
            }
        }
        done.store(true, Relaxed);
    });
}
