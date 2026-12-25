// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! See `oracle/src/PhysHeightField.cpp`.

use super::{put, vec3};
use rustyjolt_core::{HASH_SEED, hash_bytes};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_stream::StreamIn;
use rustyjolt_testkit::{Golden, In, Out};
use std::array::from_fn;
use std::sync::{Arc, OnceLock};

const NO_COLLISION: f32 = HeightFieldShape::NO_COLLISION_VALUE;

fn pool() -> &'static [Option<PhysicsMaterialRef>] {
    static POOL: OnceLock<Vec<Option<PhysicsMaterialRef>>> = OnceLock::new();
    POOL.get_or_init(|| {
        let material =
            |i| PhysicsMaterialSimple { debug_name: "Material".into(), debug_color: Color::get_distinct_color(i) };
        (0..12).map(|i| Some(Arc::new(material(i)) as PhysicsMaterialRef)).collect()
    })
}

fn pool_index(material: Option<&PhysicsMaterialRef>) -> u32 {
    let found = |m: &PhysicsMaterialRef| pool().iter().position(|p| Arc::ptr_eq(p.as_ref().unwrap(), m));
    material.and_then(found).map_or(100, |i| i as u32)
}

fn hash(bytes: &[u8]) -> u64 {
    hash_bytes(bytes, HASH_SEED)
}

fn hash_words(words: &[u32]) -> u64 {
    hash(&words.iter().flat_map(|w| w.to_le_bytes()).collect::<Vec<_>>())
}

fn saved(shape: &HeightFieldShape) -> Vec<u8> {
    let mut bytes = Vec::new();
    shape.save_binary_state(&mut bytes).unwrap();
    bytes
}

/// The positions and holes of all samples.
fn positions(shape: &HeightFieldShape) -> u64 {
    let mut words = Vec::new();
    for y in 0..shape.get_sample_count() {
        for x in 0..shape.get_sample_count() {
            words.push(shape.is_no_collision(x, y).into());
            let v = shape.get_position(x, y);
            words.extend([0, 1, 2].map(|i| v[i].to_bits()));
        }
    }
    hash_words(&words)
}

fn height(i: &mut In) -> f32 {
    if i.u32() == 0 { NO_COLLISION } else { i.f32() }
}

/// `sHeight` of the oracle records the value of the hole test and then the height.
fn settings(i: &mut In) -> (HeightFieldShapeSettings, f32) {
    let block_size = i.u32();
    let n = block_size + i.u32();
    let mut settings = HeightFieldShapeSettings { sample_count: n, block_size, ..Default::default() };
    settings.bits_per_sample = i.u32();
    settings.offset = vec3(i);
    let scale = vec3(i);
    let flip = i.u32() == 0;
    settings.scale = Vec3::new(scale.get_x(), if flip { -scale.get_y() } else { scale.get_y() }, scale.get_z());
    let range = if i.u32() == 0 { 0.0 } else { i.f32() };
    let all_holes = i.u32() == 0;
    settings.height_samples = (0..n * n).map(|_| if all_holes { NO_COLLISION } else { height(i) }).collect();
    if i.u32() == 0 {
        settings.min_height_value = i.f32();
        settings.max_height_value = i.f32();
    }
    let materials = i.u32();
    settings.materials = pool()[..materials as usize].to_vec();
    if materials > 0 {
        settings.material_indices = (0..(n - 1) * (n - 1)).map(|_| i.u32() as u8).collect();
    }
    if i.u32() == 0 {
        settings.materials_capacity = i.u32();
    }
    if i.u32() == 0 {
        settings.active_edge_cos_threshold_angle = i.f32();
    }
    (settings, range)
}

fn queries(i: &mut In, o: &mut Out, shape: &HeightFieldShape) {
    let bounds = shape.get_local_bounds();
    put(o, bounds.min);
    put(o, bounds.max);
    o.u64(positions(shape));
    let count = shape.get_sample_count();
    for _ in 0..8 {
        let (mut x, y, mut z) = (i.f32(), i.f32(), i.f32());
        if i.u32() == 0 {
            (x, z) = (x.floor(), z.floor());
        }
        let point = shape.get_position(0, 0);
        let step = shape.get_position(count - 1, count - 1) - point;
        let position = Vec3::new(
            point.get_x() + x * step.get_x() / (count - 1) as f32,
            y,
            point.get_z() + z * step.get_z() / (count - 1) as f32,
        );
        let hit = shape.project_onto_surface(position);
        o.bool(hit.is_some());
        if let Some((surface, id)) = hit {
            put(o, surface);
            o.u32(id.get_value());
        }
    }
    for _ in 0..4 {
        let (x, y, t) = (i.u32(), i.u32(), i.u32());
        let bits = shape.get_sub_shape_id_bits_recursive();
        let id = SubShapeIDCreator::default().push_id((x + y * count) * 2 + t, bits).get_id();
        let (out_x, out_y, out_t) = shape.get_sub_shape_coordinates(id);
        o.u32s(&[out_x, out_y, out_t]);
        o.u32(pool_index(Some(&shape.get_material(id))));
        o.u32(pool_index(Some(&shape.get_material_at(x, y))));
        put(o, shape.get_surface_normal(id, Vec3::zero()));
        let scale = vec3(i);
        let [a, b, c, d] = i.f32s();
        let transform = Mat44::rotation_translation(Quat::new(a, b, c, d), vec3(i));
        let mut face = Face::default();
        shape.get_supporting_face(id, Vec3::zero(), scale, transform, &mut face);
        face.iter().for_each(|&v| put(o, v));
    }
}

fn material_state(o: &mut Out, shape: &HeightFieldShape) {
    let list = shape.get_material_list();
    o.u32(list.len() as u32);
    list.iter().for_each(|m| o.u32(pool_index(m.as_ref())));
}

/// The bytes give the same shape again.
fn restored(bytes: &[u8]) -> Vec<u8> {
    let factory = rustyjolt_stream::Factory::new();
    let mut reader = bytes;
    let shape = Shape::restore_from_binary_state(&mut StreamIn::new(&mut reader, &factory)).unwrap();
    assert!(reader.is_empty());
    saved(shape.as_height_field().unwrap())
}

fn create(i: &mut In, o: &mut Out) {
    let (settings, _) = settings(i);
    let (min, max, scale) = settings.determine_min_and_max_sample();
    o.f32s(&[min, max, scale]);
    i.u32(); // The limit
    let max_error = i.f32();
    o.u32(settings.calculate_bits_per_sample_for_error(max_error));
    let shape = HeightFieldShape::from_settings(&settings).unwrap();
    let bytes = saved(&shape);
    o.u32(bytes.len() as u32);
    for chunk in bytes.chunks(4) {
        let mut word = [0; 4];
        word[..chunk.len()].copy_from_slice(chunk);
        o.u32(u32::from_le_bytes(word));
    }
    o.u32(shape.get_sample_count());
    o.u32(shape.get_stats().num_triangles);
    o.u32(shape.get_sub_shape_id_bits_recursive());
    o.f32(shape.get_min_height_value());
    o.f32(shape.get_max_height_value());
    material_state(o, &shape);
    queries(i, o, &shape);
    assert_eq!(restored(&bytes), bytes);
}

fn edit(i: &mut In, o: &mut Out) {
    let (settings, _) = settings(i);
    let shape = HeightFieldShape::from_settings(&settings).unwrap();
    let n = shape.get_sample_count();
    let block = shape.get_block_size();
    for _ in 0..6 {
        let kind = i.u32();
        let (low, high) = (shape.get_min_height_value(), shape.get_max_height_value());
        if kind < 2 && shape.get_stats().num_triangles > 0 && (high - low).abs() > 0.1 {
            let [bx, by, blocks_x, blocks_y] = from_fn(|_| i.u32());
            let (sx, sy) = (block * blocks_x, block * blocks_y);
            let stride = sx + i.u32();
            let flip = i.u32() == 0;
            let mut heights = vec![0.0; (stride * sy + 1) as usize];
            let all_holes = i.u32() == 0;
            for y in 0..sy {
                for x in 0..sx {
                    let part = if all_holes { NO_COLLISION } else { height(i) };
                    heights[(y * stride + x) as usize] =
                        if part == NO_COLLISION { part } else { low + (0.5 + part) * (high - low) };
                }
            }
            let threshold = if i.u32() == 0 { i.f32() } else { 0.996195 };
            let stride = if flip { -(stride as isize) } else { stride as isize };
            shape.set_heights(block * bx, block * by, sx, sy, &heights, stride, threshold).unwrap();
        } else if kind == 2 {
            let [x, y, sx, sy] = from_fn(|_| i.u32());
            let list: Vec<_> = if i.u32() == 0 {
                Vec::new()
            } else {
                i.u32(); // The limit of the number
                (0..i.u32()).map(|_| pool()[i.u32() as usize].clone()).collect()
            };
            let list = (!list.is_empty()).then_some(list.as_slice());
            let size = list.map_or_else(|| shape.get_material_list().len(), <[_]>::len);
            if size > 0 {
                let stride = sx + i.u32();
                let mut indices = vec![0; (stride * sy + 1) as usize];
                for v in 0..sy {
                    for u in 0..sx {
                        indices[(v * stride + u) as usize] = i.u32() as u8;
                    }
                }
                o.bool(shape.set_materials(x, y, sx, sy, &indices, stride as isize, list).unwrap());
                let mut result = vec![0; (sx * sy + 1) as usize];
                shape.get_materials(x, y, sx, sy, &mut result, sx as isize).unwrap();
                result[..(sx * sy) as usize].iter().for_each(|&v| o.u32(v.into()));
            }
        }
        o.u64(hash(&saved(&shape)));
        material_state(o, &shape);
        let [bx, by, blocks_x, blocks_y] = from_fn(|_| i.u32());
        let (sx, sy) = (block * blocks_x, block * blocks_y);
        let mut heights = vec![0.0_f32; (sx * sy + 1) as usize];
        shape.get_heights(block * bx, block * by, sx, sy, &mut heights, sx as isize).unwrap();
        o.u64(hash_words(&heights[..(sx * sy) as usize].iter().map(|h| h.to_bits()).collect::<Vec<_>>()));
    }
    assert!(n >= 4);
    queries(i, o, &shape);
    let clone = shape.clone_shape();
    o.u64(hash(&saved(&clone)));
    o.u64(positions(&clone));
}

/// The terrain of the samples of C++, only for the first records.
fn asset(i: &mut In, o: &mut Out) {
    if i.u32() == 0 {
        return;
    }
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../third_party/JoltPhysics/Assets/heightfield1.bin");
    let bytes = std::fs::read(path).unwrap();
    let samples = bytes.as_chunks::<4>().0.iter().map(|c| f32::from_le_bytes(*c)).collect();
    let (offset, scale) = (Vec3::new(-256.0, 0.0, -256.0), Vec3::new(0.5, 1.0, 0.5));
    let mut settings = HeightFieldShapeSettings::new(samples, offset, scale, 1024, Vec::new(), Vec::new());
    settings.block_size = i.u32();
    settings.bits_per_sample = i.u32();
    o.u32(settings.calculate_bits_per_sample_for_error(0.05));
    let shape = HeightFieldShape::from_settings(&settings).unwrap();
    o.u64(hash(&saved(&shape)));
    put(o, shape.get_local_bounds().min);
    put(o, shape.get_local_bounds().max);
    o.u64(positions(&shape));

    let block = shape.get_block_size();
    let blocks = shape.get_sample_count() / block;
    for edit in 0..2 {
        let size = 100 / block;
        let mut bx = if edit == 0 { i.u32() } else { blocks - size };
        let by = if edit == 0 { i.u32() } else { blocks - size };
        bx *= block;
        let width = (size * block) as usize;
        let mut heights = vec![0.0; width * width];
        shape.get_heights(bx, by * block, size * block, size * block, &mut heights, width as isize).unwrap();
        let raise = i.f32();
        heights.iter_mut().filter(|h| **h != NO_COLLISION).for_each(|h| *h += raise);
        shape.set_heights(bx, by * block, size * block, size * block, &heights, width as isize, 0.996195).unwrap();
        o.u64(hash(&saved(&shape)));
    }
}

#[test]
fn golden_height_field() {
    let golden = Golden::load("phys.height_field");
    golden.check("create", create);
    golden.check("edit", edit);
    golden.check("asset", asset);
}
