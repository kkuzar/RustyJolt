// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Compares the gradients, the samplers and the streams of hair with C++. See `oracle/src/PhysHairSettings.cpp`.

use rustyjolt_geometry::AABox;
use rustyjolt_math::*;
use rustyjolt_physics::hair::{Gradient, GradientSampler, GridSampler, HairSettings, Material, SStrand, SVertex};
use rustyjolt_stream::{BinaryState, EStreamType, Factory, HasRTTI, StreamIn, read_object, write_object};
use rustyjolt_testkit::{Golden, In, Out};

/// The bytes of the oracle: their number, then the words.
fn read_bytes(i: &mut In) -> Vec<u8> {
    let length = i.u32() as usize;
    let mut bytes: Vec<u8> = (0..length.div_ceil(4)).flat_map(|_| i.u32().to_le_bytes()).collect();
    bytes.truncate(length);
    bytes
}

fn write_bytes(o: &mut Out, bytes: &[u8]) {
    o.u32(bytes.len() as u32);
    for chunk in bytes.chunks(4) {
        let mut word = [0; 4];
        word[..chunk.len()].copy_from_slice(chunk);
        o.u32(u32::from_le_bytes(word));
    }
}

fn save(settings: &HairSettings) -> Vec<u8> {
    let mut bytes = Vec::new();
    settings.save_binary_state(&mut bytes).unwrap();
    bytes
}

fn object_stream(settings: &HairSettings, kind: EStreamType) -> Vec<u8> {
    let mut bytes = Vec::new();
    write_object(settings, kind, &mut bytes).unwrap();
    bytes
}

/// The members that the object stream does not have.
fn calculated(o: &mut Out, settings: &HairSettings) {
    for v in &settings.sim_vertices {
        let (b, w) = (v.bishop, v.omega0);
        o.f32s(&[v.length, v.strand_fraction, b.x, b.y, b.z, b.w, w.x, w.y, w.z, w.w]);
    }
    for p in &settings.skin_points {
        o.u32(p.triangle_index);
        o.f32s(&[p.u, p.v]);
        o.u32(p.to_bishop);
    }
    for v in [settings.simulation_bounds.min, settings.simulation_bounds.max] {
        o.f32s(&[v.get_x(), v.get_y(), v.get_z()]);
    }
    o.f32(settings.density_scale);
    o.u32(settings.max_vertices_per_strand);
    o.f32s(&settings.neutral_density);
}

/// Restores the settings from the bytes of C++, and compares all that is written from them.
fn streams(i: &mut In, o: &mut Out) {
    let bytes = read_bytes(i);
    let mut settings = HairSettings::default();
    let mut reader = bytes.as_slice();
    settings.restore_binary_state(&mut StreamIn::without_factory(&mut reader)).unwrap();
    assert!(reader.is_empty());
    assert_eq!(save(&settings), bytes);
    calculated(o, &settings);

    let mut factory = Factory::default();
    assert!(factory.register(HairSettings::RTTI));
    let text = i.u32() == 0;
    for kind in [EStreamType::Text, EStreamType::Binary] {
        let stream = object_stream(&settings, kind);
        // And back, to the same bytes
        let restored = read_object::<HairSettings>(&stream, &factory).unwrap();
        assert_eq!(object_stream(&restored, kind), stream);
        match kind {
            EStreamType::Text if text => write_bytes(o, &stream),
            EStreamType::Text => {}
            EStreamType::Binary => {
                o.u32(stream.len() as u32);
                o.u32(stream.iter().fold(0x811c_9dc5, |hash, &b| (hash ^ u32::from(b)).wrapping_mul(0x0100_0193)));
            }
        }
    }
}

fn gradient(i: &mut In, o: &mut Out) {
    let [a, b, c, d] = i.f32s();
    let g = Gradient::with_fractions(a, b, c, d);
    let sampler = GradientSampler::new(&g);
    let f = sampler.to_float4();
    o.f32s(&[f.x, f.y, f.z, f.w]);
    for _ in 0..4 {
        o.f32(sampler.sample(i.f32()));
    }
    let [start, count] = i.u32s();
    let strand = SStrand::new(start, start + count, 0);
    o.f32(sampler.sample_strand(&strand, start.wrapping_add(i.u32())));
    for ratio in [0.0, 1.0] {
        let g = g.make_step_dependent(ratio);
        o.f32s(&[g.min, g.max, g.min_fraction, g.max_fraction]);
    }
}

fn material(i: &mut In, o: &mut Out) {
    let enable_collision = i.u32() != 0;
    let values: [f32; 5] = std::array::from_fn(|_| if i.u32() == 0 { i.i32() as f32 } else { i.f32() });
    let bend_compliance = i.f32();
    let [x, y, z, w] = i.f32s();
    let m = Material {
        enable_collision,
        grid_velocity_factor: Gradient::new(values[0], values[1]),
        grid_density_force_factor: values[2],
        global_pose: Gradient::new(values[3], values[4]),
        bend_compliance,
        bend_compliance_multiplier: Float4::new(x, y, z, w),
        ..Default::default()
    };
    let fraction = if i.u32() == 0 { i.i32() as f32 / 3.0 } else { i.f32() };
    o.bool(m.needs_grid());
    o.bool(m.global_pose_only());
    o.f32(m.get_bend_compliance(fraction));
}

fn grid(i: &mut In, o: &mut Out) {
    let [x, y, z] = i.u32s();
    let mut s = HairSettings { grid_size: UVec4::new(x, y, z, 0), ..Default::default() };
    let min = Vec3::from(Float3::new(i.f32(), i.f32(), i.f32()));
    s.simulation_bounds = AABox::new(min, min + Vec3::new(i.f32(), i.f32(), i.f32()));
    s.neutral_density = (0..x * y * z).map(|_| i.f32()).collect();
    let [a, b, c] = i.u32s();
    o.f32(s.get_neutral_density(a, b, c));
    let sampler = GridSampler::new(&s);
    for _ in 0..3 {
        i.u32(); // Which kind of position
        let [px, py, pz] = i.f32s();
        let position = Vec3::new(px, py, pz);
        let (index, fraction) = sampler.position_to_index_and_fraction(position);
        o.u32s(&[index.get_x(), index.get_y(), index.get_z()]);
        o.f32s(&[fraction.get_x(), fraction.get_y(), fraction.get_z()]);
        sampler.sample(position, |index, weight| {
            o.u32(index);
            o.f32(weight);
        });
    }
}

#[test]
fn hair_settings() {
    let golden = Golden::load("phys.hair_settings");
    golden.check("gradient", gradient);
    golden.check("material", material);
    golden.check("measure_length", |i, o| {
        let vertices: Vec<_> =
            (0..i.u32()).map(|_| SVertex::new(Float3::new(i.f32(), i.f32(), i.f32()), 1.0)).collect();
        let [end, start] = i.u32s();
        o.f32(SStrand::new(start, end, 0).measure_length(&vertices));
    });
    golden.check("grid", grid);
    for function in ["lists", "init"] {
        golden.check(function, |i, o| {
            i.u32(); // The seed of the oracle
            streams(i, o);
        });
    }
}
