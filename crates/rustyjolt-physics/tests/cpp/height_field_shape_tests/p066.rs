// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Creating, reading and changing a height field.

use crate::common::{Approx, assert_approx};
use rustyjolt_math::{Color, Vec3, cos, sin};
use rustyjolt_physics::*;
use rustyjolt_testkit::Random;
use std::sync::Arc;

const NO_COLLISION: f32 = HeightFieldShape::NO_COLLISION_VALUE;

fn material(i: u32) -> Option<PhysicsMaterialRef> {
    let material = PhysicsMaterialSimple {
        debug_name: format!("Material {i}"),
        debug_color: Color::get_distinct_color(i as usize),
    };
    Some(Arc::new(material))
}

fn is_same(a: &Option<PhysicsMaterialRef>, b: &Option<PhysicsMaterialRef>) -> bool {
    matches!((a, b), (Some(a), Some(b)) if Arc::ptr_eq(a, b))
}

pub(super) fn create(settings: &HeightFieldShapeSettings) -> Arc<HeightFieldShape> {
    Arc::new(HeightFieldShape::from_settings(settings).unwrap())
}

fn random_heights(count: u32, min: f32, max: f32, random: &mut Random) -> Vec<f32> {
    (0..count * count).map(|_| random.range(min, max)).collect()
}

/// Smooth height field with a hole, used to test queries against triangles where the expected result can be calculated
/// analytically.
pub(super) struct SinCosHeightField {
    #[allow(dead_code, reason = "p067.rs reads it")]
    pub(super) settings: HeightFieldShapeSettings,
    pub(super) shape: Arc<HeightFieldShape>,
}

impl SinCosHeightField {
    pub(super) const HOLE_X: u32 = 10;
    pub(super) const HOLE_Y: u32 = 13;

    pub(super) fn new(sample_count: u32, block_size: u32) -> Self {
        let mut settings = HeightFieldShapeSettings {
            offset: Vec3::new(-20.0, 3.0, -15.0),
            scale: Vec3::new(1.5, 2.0, 1.25),
            sample_count,
            block_size,
            // Minimize quantization error so we can compare with the analytic surface
            bits_per_sample: HeightFieldShape::MAX_BITS_PER_SAMPLE,
            ..Default::default()
        };
        for y in 0..sample_count {
            for x in 0..sample_count {
                settings.height_samples.push(if Self::is_hole(x, y) { NO_COLLISION } else { Self::height(x, y) });
            }
        }
        let shape = create(&settings);
        Self { settings, shape }
    }

    /// Analytic height function.
    pub(super) fn height(x: u32, y: u32) -> f32 {
        sin(0.3 * x as f32) * cos(0.25 * y as f32)
    }

    /// Check if a sample is the hole.
    pub(super) fn is_hole(x: u32, y: u32) -> bool {
        x == Self::HOLE_X && y == Self::HOLE_Y
    }
}

// CPP: HeightFieldShapeTests::TestHeightFieldCreateErrors
#[test]
fn test_height_field_create_errors() {
    // Creates valid settings that can be modified to trigger an error
    let make_settings = || HeightFieldShapeSettings {
        sample_count: 32,
        block_size: 2,
        bits_per_sample: 8,
        height_samples: vec![0.0; 32 * 32],
        ..Default::default()
    };
    let has_error = |settings: HeightFieldShapeSettings| settings.create().is_err();

    // Sanity check that the unmodified settings are valid
    assert!(!has_error(make_settings()));

    // Block size out of range
    for block_size in [0, 1, 9] {
        assert!(has_error(HeightFieldShapeSettings { block_size, ..make_settings() }));
    }

    // Bits per sample out of range
    for bits_per_sample in [0, HeightFieldShape::MAX_BITS_PER_SAMPLE + 1] {
        assert!(has_error(HeightFieldShapeSettings { bits_per_sample, ..make_settings() }));
    }

    // Sample count too low, we need at least 2 blocks
    assert!(has_error(HeightFieldShapeSettings { sample_count: 2, height_samples: vec![0.0; 4], ..make_settings() }));

    // Sample count too high, the number of blocks doesn't fit in the properties of a range block
    // Samples are not actually read before error and allocating them causes WASM to go out of memory
    assert!(has_error(HeightFieldShapeSettings { sample_count: 2 * ((1 << 14) + 1), ..make_settings() }));

    // Sample count too high to fit the X and Y coordinates in a sub shape ID.
    // With a block size of 8, the number of blocks is still small enough to fit in the range block properties.
    // 1 bit for triangle, equal amount of bits for X and Y
    let sample_count = (1 << ((SubShapeID::MAX_BITS - 1) / 2)) + 8;
    assert!(has_error(HeightFieldShapeSettings { block_size: 8, sample_count, ..make_settings() }));

    // Too many materials
    let materials = (0..257).map(material).collect();
    assert!(has_error(HeightFieldShapeSettings { materials, ..make_settings() }));

    // Material index beyond the material list
    let mut settings = make_settings();
    settings.materials.push(material(0));
    settings.material_indices.resize(31 * 31, 0);
    settings.material_indices[10] = 1;
    assert!(has_error(settings));

    // Material indices without materials
    assert!(has_error(HeightFieldShapeSettings { material_indices: vec![0; 31 * 31], ..make_settings() }));
}

// CPP: HeightFieldShapeTests::TestGetHeights
#[test]
fn test_get_heights() {
    const MIN_HEIGHT: f32 = -5.0;
    const MAX_HEIGHT: f32 = 10.0;
    const SAMPLE_COUNT: u32 = 32;
    const NO_COLLISION_INDEX: usize = 10;

    let mut random = Random::default();

    // Create height field with random samples
    let mut settings = HeightFieldShapeSettings {
        offset: Vec3::new(0.3, 0.5, 0.7),
        scale: Vec3::new(1.1, 1.2, 1.3),
        sample_count: SAMPLE_COUNT,
        bits_per_sample: 8,
        block_size: 4,
        height_samples: random_heights(SAMPLE_COUNT, MIN_HEIGHT, MAX_HEIGHT, &mut random),
        ..Default::default()
    };

    // Add 1 sample that has no collision
    settings.height_samples[NO_COLLISION_INDEX] = NO_COLLISION;

    let height_field = create(&settings);
    let original = |i: usize| settings.offset.get_y() + settings.scale.get_y() * settings.height_samples[i];

    // Check that the GetHeights function returns the same values as the original height samples
    let size = (SAMPLE_COUNT * SAMPLE_COUNT) as usize;
    let mut sampled_heights = vec![0.0; size];
    height_field.get_heights(0, 0, SAMPLE_COUNT, SAMPLE_COUNT, &mut sampled_heights, SAMPLE_COUNT as isize).unwrap();
    for (i, &h) in sampled_heights.iter().enumerate() {
        if i == NO_COLLISION_INDEX {
            assert_eq!(h, NO_COLLISION);
        } else {
            assert_approx!(h, original(i), 0.05);
        }
    }

    // With a random height field the max error is going to be limited by the amount of bits we have per sample as we
    // will not get any benefit from a reduced range per block
    let tolerance = (MAX_HEIGHT - MIN_HEIGHT) / ((1 << settings.bits_per_sample) - 2) as f32;

    // Check a sub rect of the height field
    let (sx, sy, cx, cy) = (4, 8, 16, 8);
    let mut sampled_heights = vec![0.0; (cx * cy) as usize];
    height_field.get_heights(sx, sy, cx, cy, &mut sampled_heights, cx as isize).unwrap();
    for y in 0..cy {
        for x in 0..cx {
            let i = ((sy + y) * SAMPLE_COUNT + sx + x) as usize;
            assert_approx!(sampled_heights[(y * cx + x) as usize], original(i), tolerance);
        }
    }
}

// CPP: HeightFieldShapeTests::TestSetHeights
#[test]
fn test_set_heights() {
    const MIN_HEIGHT: f32 = -5.0;
    const MAX_HEIGHT: f32 = 10.0;
    const SAMPLE_COUNT: u32 = 32;
    const BLOCK_SIZE: u32 = 4;

    let mut random = Random::default();

    // Create height field with random samples
    let settings = HeightFieldShapeSettings {
        offset: Vec3::new(0.3, 0.5, 0.7),
        scale: Vec3::new(1.1, 1.2, 1.3),
        sample_count: SAMPLE_COUNT,
        bits_per_sample: 8,
        block_size: BLOCK_SIZE,
        height_samples: random_heights(SAMPLE_COUNT, MIN_HEIGHT, MAX_HEIGHT, &mut random),
        min_height_value: MIN_HEIGHT,
        max_height_value: MAX_HEIGHT,
        ..Default::default()
    };
    let height_field = create(&settings);

    // Get the original (quantized) heights
    let size = (SAMPLE_COUNT * SAMPLE_COUNT) as usize;
    let all_heights = || {
        let mut heights = vec![0.0; size];
        height_field.get_heights(0, 0, SAMPLE_COUNT, SAMPLE_COUNT, &mut heights, SAMPLE_COUNT as isize).unwrap();
        heights
    };
    let original_heights = all_heights();

    // Create new data for height field
    let (sx, sy, cx, cy) = (4, 16, 16, 8);
    let mut patched_heights = random_heights(16, MIN_HEIGHT, MAX_HEIGHT, &mut random);
    patched_heights.truncate((cx * cy) as usize);

    // Add 1 sample that has no collision
    let no_collision_idx = (sy + 1) * SAMPLE_COUNT + sx + 2;
    patched_heights[(cx + 2) as usize] = NO_COLLISION;

    // Update the height field
    height_field.set_heights(sx, sy, cx, cy, &patched_heights, cx as isize, 0.996195).unwrap();

    // With a random height field the max error is going to be limited by the amount of bits we have per sample as we
    // will not get any benefit from a reduced range per block
    let tolerance = (MAX_HEIGHT - MIN_HEIGHT) / ((1 << settings.bits_per_sample) - 2) as f32;

    // Check a sub rect of the height field
    let verify_heights = all_heights();
    for y in 0..SAMPLE_COUNT {
        for x in 0..SAMPLE_COUNT {
            let idx = y * SAMPLE_COUNT + x;
            let (height, original) = (verify_heights[idx as usize], original_heights[idx as usize]);
            if idx == no_collision_idx {
                assert_eq!(height, NO_COLLISION);
            } else if x >= sx && x < sx + cx && y >= sy && y < sy + cy {
                assert_approx!(height, patched_heights[((y - sy) * cx + x - sx) as usize], tolerance);
            } else if x >= sx - BLOCK_SIZE && x < sx + cx && y >= sy - BLOCK_SIZE && y < sy + cy {
                // We didn't modify this but it has been quantized again
                assert_approx!(height, original, tolerance);
            } else {
                // We didn't modify this and it is outside of the affected range
                assert_eq!(height, original);
            }
        }
    }
}

// CPP: HeightFieldShapeTests::TestSetMaterials
#[test]
fn test_set_materials() {
    const SAMPLE_COUNT: u32 = 32;
    let squares = (SAMPLE_COUNT - 1) as usize;

    let m: [_; 6] = std::array::from_fn(|i| material(i as u32));

    // Create height field with a single material
    let settings = HeightFieldShapeSettings {
        sample_count: SAMPLE_COUNT,
        bits_per_sample: 8,
        block_size: 4,
        height_samples: vec![0.0; (SAMPLE_COUNT * SAMPLE_COUNT) as usize],
        materials: vec![m[0].clone()],
        material_indices: vec![0; squares * squares],
        ..Default::default()
    };

    // Store the current state
    let mut current_state = vec![m[0].clone(); squares * squares];

    let height_field = create(&settings);

    // Check that the material is set
    let check_materials = |current_state: &[Option<PhysicsMaterialRef>]| {
        let material_list = height_field.get_material_list();
        let count = height_field.get_sample_count() - 1;
        let mut material_indices = vec![0; (count * count) as usize];
        height_field.get_materials(0, 0, count, count, &mut material_indices, count as isize).unwrap();
        for (state, &index) in current_state.iter().zip(&material_indices) {
            assert!(is_same(state, &material_list[usize::from(index)]));
        }
    };
    check_materials(&current_state);

    // Function to randomize materials
    let update_materials = |current_state: &mut [Option<PhysicsMaterialRef>],
                            [start_x, start_y, size_x, size_y]: [u32; 4],
                            list: Option<&[Option<PhysicsMaterialRef>]>| {
        let material_list = list.map_or_else(|| height_field.get_material_list(), <[_]>::to_vec);
        let mut random = Random::default();
        let count = height_field.get_sample_count() - 1;
        let mut patched_materials = vec![0; (size_x * size_y) as usize];
        for y in 0..size_y {
            for x in 0..size_x {
                // Initialize the patch
                let index = random.bits() as usize % material_list.len();
                patched_materials[(y * size_x + x) as usize] = index as u8;

                // Update reference state
                current_state[((start_y + y) * count + start_x + x) as usize] = material_list[index].clone();
            }
        }
        let stride = size_x as isize;
        let result = height_field.set_materials(start_x, start_y, size_x, size_y, &patched_materials, stride, list);
        assert_eq!(result, Ok(true));
        check_materials(current_state);
    };

    let list = |indices: &[usize]| indices.iter().map(|&i| m[i].clone()).collect::<Vec<_>>();
    // Add material 1
    update_materials(&mut current_state, [4, 16, 16, 8], Some(&list(&[1, 0])));
    // Add material 2
    update_materials(&mut current_state, [8, 16, 16, 8], Some(&list(&[0, 2])));
    // Add material 3
    update_materials(&mut current_state, [8, 8, 16, 8], Some(&list(&[0, 1, 2, 3])));
    // Add material 4
    update_materials(&mut current_state, [0, 0, 30, 30], Some(&list(&[0, 1, 4, 2, 3])));
    // Add material 5
    update_materials(&mut current_state, [1, 1, 30, 30], Some(&list(&[4, 3, 0, 1, 2, 5])));
    // Update materials without new material list
    update_materials(&mut current_state, [2, 5, 10, 15], None);

    // Check materials using GetMaterial call
    for y in 0..SAMPLE_COUNT - 1 {
        for x in 0..SAMPLE_COUNT - 1 {
            let expected = &current_state[(y * (SAMPLE_COUNT - 1) + x) as usize];
            assert!(is_same(&Some(height_field.get_material_at(x, y)), expected));
        }
    }
}

// CPP: HeightFieldShapeTests::TestHeightFieldClone
#[test]
fn test_height_field_clone() {
    // Test power of 2 and non-power of 2 sample counts
    for sample_count in [32, 33] {
        let height_field = SinCosHeightField::new(sample_count, 2);
        let original = &height_field.shape;

        let clone = Arc::new(original.clone_shape());
        assert!(!Arc::ptr_eq(&clone, original));
        assert_eq!(clone.get_sample_count(), original.get_sample_count());
        assert_eq!(clone.get_block_size(), original.get_block_size());

        // Check that all positions and holes match (also the padding for the non-power of 2 sample count)
        for y in 0..original.get_sample_count() {
            for x in 0..original.get_sample_count() {
                let no_collision = original.is_no_collision(x, y);
                assert_eq!(clone.is_no_collision(x, y), no_collision);
                if !no_collision {
                    assert_eq!(clone.get_position(x, y), original.get_position(x, y));
                }
            }
        }
    }
}
