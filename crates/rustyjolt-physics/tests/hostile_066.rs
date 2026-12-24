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
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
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

/// A file, a clone and the heights are from before or after an edit. Each edit changes the whole field, so that its
/// result depends only on the new heights.
#[test]
#[cfg_attr(target_family = "wasm", ignore = "needs threads")]
fn copies_during_edits() {
    let shape = HeightFieldShape::from_settings(&HeightFieldShapeSettings {
        height_samples: vec![0.0; 64 * 64],
        sample_count: 64,
        min_height_value: 0.0,
        max_height_value: 20.0,
        ..Default::default()
    })
    .unwrap();
    let states = [1, 2].map(|k| (0..64 * 64).map(|i| ((i * k) % 13) as f32).collect::<Vec<_>>());
    let edit = |k: usize| shape.set_heights(0, 0, 64, 64, &states[k], 64, 0.9).unwrap();
    let read = |shape: &HeightFieldShape| {
        let mut heights = vec![0.0; 64 * 64];
        shape.get_heights(0, 0, 64, 64, &mut heights, 64).unwrap();
        heights
    };
    let results = [0, 1].map(|k| {
        edit(k);
        (saved(&shape), read(&shape))
    });
    let done = AtomicBool::new(false);
    std::thread::scope(|scope| {
        scope.spawn(|| {
            for i in 0..600 {
                edit(i % 2);
            }
            done.store(true, Relaxed);
        });
        // Apart from the other copies, which wait for the edit and so would also make this one wait
        scope.spawn(|| {
            while !done.load(Relaxed) {
                let heights = read(&shape);
                assert!(results.iter().any(|(_, expected)| *expected == heights), "a mix of two edits");
            }
        });
        while !done.load(Relaxed) {
            for copy in [saved(&shape), saved(&shape.clone_shape())] {
                assert!(results.iter().any(|(bytes, _)| *bytes == copy), "a mix of two edits");
            }
        }
    });
}

#[test]
fn large_materials_capacity() {
    let materials = vec![material(), material()];
    for capacity in [257, 1000, 1 << 20, u32::MAX] {
        let shape = HeightFieldShape::from_settings(&HeightFieldShapeSettings {
            materials: materials.clone(),
            material_indices: vec![1; 81],
            materials_capacity: capacity,
            ..settings()
        })
        .unwrap();
        assert_eq!(shape.set_materials(0, 0, 2, 2, &[0; 4], 2, None), Ok(true));
        let mut restored = restore(&saved(&shape)).unwrap();
        restored.restore_material_state(&materials).unwrap();
        for shape in [&shape, restored.as_height_field().unwrap()] {
            let mut indices = [7; 9];
            shape.get_materials(0, 0, 3, 3, &mut indices, 3).unwrap();
            assert_eq!(indices, [0, 0, 1, 0, 0, 1, 1, 1, 1], "{capacity}");
        }
    }
}

#[test]
fn clone_keeps_the_user_data() {
    let mut settings = settings();
    settings.base.user_data = 0x1234_5678_9abc;
    let shape = HeightFieldShape::from_settings(&settings).unwrap();
    assert_eq!(saved(&shape.clone_shape()), saved(&shape));
    assert_eq!(shape.clone_shape().base.get_user_data(), 0x1234_5678_9abc);
}

#[test]
fn two_materials_that_are_not_set() {
    let mut settings = settings();
    settings.materials = vec![None, material()];
    settings.material_indices = vec![0; 81];
    let shape = HeightFieldShape::from_settings(&settings).unwrap();
    assert_eq!(shape.set_materials(0, 0, 2, 2, &[0; 4], 2, Some(&[None])), Ok(true));
    assert_eq!(shape.get_material_list().len(), 2);
}

#[test]
fn border_and_sign_of_the_error() {
    // As the step along x above, along y
    let step = HeightFieldShapeSettings {
        height_samples: (0..64).map(|i| if i / 8 < 4 { 0.0 } else { 100.0 }).collect(),
        sample_count: 8,
        ..settings()
    };
    assert_eq!(step.calculate_bits_per_sample_for_error(1.0), 6);
    // The own samples of a block are at the top of its range, so that all of them are stored too low
    let down = HeightFieldShapeSettings {
        height_samples: (0..64).map(|i| if i % 8 < 4 { 100.0 } else { 0.0 }).collect(),
        sample_count: 8,
        ..settings()
    };
    assert_eq!(down.calculate_bits_per_sample_for_error(1.0), 6);
    // The largest number of bits below the maximum that an error can need
    assert_eq!(down.calculate_bits_per_sample_for_error(0.001), 15);
    assert_eq!(down.calculate_bits_per_sample_for_error(-1.0), 16);
}

#[test]
fn bad_values_in_a_file() {
    let bytes = saved(&HeightFieldShape::from_settings(&settings()).unwrap());
    // The type and the user data, then offset, scale, sample count, block size, bits and range, then the indices
    let (offset, scale, indices) = (9, 21, 46);
    assert_eq!(bytes[offset..offset + 4], 1.0_f32.to_le_bytes());
    assert_eq!(bytes[scale + 8..scale + 12], 2.0_f32.to_le_bytes());
    assert_eq!(bytes[indices..indices + 4], 32_u32.to_le_bytes());
    for at in [offset, scale] {
        let mut changed = bytes.clone();
        changed[at..at + 4].copy_from_slice(&f32::NAN.to_le_bytes());
        assert!(restore(&changed).is_err(), "{at}");
    }
    // The indices of 121 squares, with the length that the number of bits needs
    let with_indices = |length: u32, bits: u32| {
        let mut changed = bytes[..indices].to_vec();
        changed.extend(length.to_le_bytes());
        changed.resize(changed.len() + length as usize, 0);
        changed.extend(bits.to_le_bytes());
        changed.extend(&bytes[indices + 4 + 32 + 4..]);
        restore(&changed)
    };
    assert!(with_indices(32, 2).is_ok());
    assert!(with_indices(31, 2).is_err());
    assert!(with_indices(33, 2).is_err());
    assert!(with_indices(485, 32).is_ok());
    assert!(with_indices(501, 33).is_err());
}

/// With 32 bits per material the size of the indices does not fit in the `usize` of a 32-bit system.
#[test]
fn material_indices_of_a_large_field() {
    let mut bytes = saved(&HeightFieldShape::from_settings(&settings()).unwrap());
    let sample_count = 33;
    assert_eq!(bytes[sample_count..sample_count + 4], 12_u32.to_le_bytes());
    bytes.truncate(sample_count);
    bytes.extend([1 << 14, 2_u32].iter().flat_map(|v| v.to_le_bytes()));
    bytes.extend([1, 0, 0, 0, 0]); // 1 bit per sample, and the range
    bytes.extend([0, 32_u32].iter().flat_map(|v| v.to_le_bytes())); // No indices, but 32 bits for each
    bytes.push(0);
    assert!(restore(&bytes).is_err_and(|e| e.to_string().contains("material indices")));
    // Here the heights do not fit either
    bytes[sample_count..sample_count + 4].copy_from_slice(&(1_u32 << 15).to_le_bytes());
    assert!(restore(&bytes).is_err());
}
