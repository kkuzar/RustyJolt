// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Draws scenes without a window. A ray of the physics engine says which body each pixel must show.

use rustyjolt_core::JobSystemThreadPool;
use rustyjolt_math::{Color, tan};
use rustyjolt_physics::*;
use rustyjolt_samples::{Keyboard, Runner};
use rustyjolt_testbed::{BACKGROUND, Picture, body_color, find_scene, start, turn};
use wgpu::*;

// A row has a multiple of 256 bytes, as a copy needs
const SIZE: Extent3d = Extent3d { width: 1280, height: 720, depth_or_array_layers: 1 };

/// Draws into a texture and reads it.
fn draw(picture: &mut Picture, runner: &Runner) -> Vec<u8> {
    let texture = picture.device.create_texture(&TextureDescriptor {
        label: None,
        size: SIZE,
        mip_level_count: 1,
        sample_count: 1,
        dimension: TextureDimension::D2,
        format: TextureFormat::Rgba8Unorm,
        usage: TextureUsages::RENDER_ATTACHMENT | TextureUsages::COPY_SRC,
        view_formats: &[],
    });
    picture.draw(&texture, runner);
    let buffer = picture.device.create_buffer(&BufferDescriptor {
        label: None,
        size: u64::from(4 * SIZE.width * SIZE.height),
        usage: BufferUsages::COPY_DST | BufferUsages::MAP_READ,
        mapped_at_creation: false,
    });
    let layout = TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(4 * SIZE.width), rows_per_image: None };
    let mut encoder = picture.device.create_command_encoder(&CommandEncoderDescriptor::default());
    encoder.copy_texture_to_buffer(texture.as_image_copy(), TexelCopyBufferInfo { buffer: &buffer, layout }, SIZE);
    picture.queue.submit([encoder.finish()]);
    buffer.map_async(MapMode::Read, .., Result::unwrap);
    picture.device.poll(PollType::wait_indefinitely()).unwrap();
    buffer.get_mapped_range(..).unwrap().to_vec()
}

/// If a pixel has this color, with any light.
fn is_lit(pixel: &[u8], Color { r, g, b, .. }: Color) -> bool {
    let color = [r, g, b].map(f32::from);
    let light = f32::from(*pixel[..3].iter().max().unwrap()) / f32::from(r.max(g).max(b));
    light > 0.1 && color.iter().zip(pixel).all(|(c, p)| (light * c - f32::from(*p)).abs() <= 2.0)
}

/// Compares some pixels with rays, of which `max_wrong` can be different: round shapes are drawn with flat faces, so their
/// edge is a little to one side. Returns the number of pixels of each body.
fn check(runner: &Runner, pixels: &[u8], max_wrong: usize) -> Vec<usize> {
    let (system, camera) = (&runner.context().system, runner.world_camera());
    let bodies = system.get_body_interface();
    let right = camera.forward.cross(camera.up).normalized();
    let up = right.cross(camera.forward);
    let (width, height) = (SIZE.width as usize, SIZE.height as usize);
    let half = tan(0.5 * camera.fov_y);
    let mut counts = vec![0; system.get_bodies().len()];
    let (mut wrong, mut total) = (0, 0);
    for y in (0..height).step_by(4) {
        for x in (0..width).step_by(4) {
            // The center of the picture is 0, its upper side 1
            let place = |i: usize, size: usize| (2.0 * i as f32 + 1.0 - size as f32) / height as f32;
            let direction = camera.forward + half * (place(x, width) * right - place(y, height) * up);
            let ray = RRayCast { origin: camera.pos, direction: 999.0 * direction };
            let pixel = &pixels[4 * (y * width + x)..][..4];
            total += 1;
            wrong += usize::from(!match system.get_narrow_phase_query().cast_ray(&ray, 1.0, &(), &(), &()) {
                Some(hit) => {
                    counts[hit.body_id.get_index() as usize] += 1;
                    is_lit(pixel, body_color(&bodies, hit.body_id))
                }
                None => pixel.iter().zip(BACKGROUND).all(|(p, b)| (f64::from(*p) - 255.0 * b).abs() < 1.0),
            });
        }
    }
    println!("{wrong} of {total} pixels are different, {} bodies", counts.iter().filter(|n| **n > 0).count());
    assert!(wrong <= max_wrong);
    counts
}

/// Draws a scene for a second, and compares its state with that of a world that nobody draws.
fn run(name: &str, max_wrong: usize) -> [Vec<usize>; 3] {
    let adapter = pollster::block_on(Instance::default().request_adapter(&RequestAdapterOptions::default())).unwrap();
    println!("{name}: {:?}", adapter.get_info());
    let mut picture = Picture::new(&adapter, TextureFormat::Rgba8Unorm).unwrap();
    let pool = JobSystemThreadPool::new(Some(2)).unwrap();
    let open = || start(find_scene(name).unwrap(), pool.job_system()).unwrap_or_else(|error| panic!("{error}"));
    let (mut drawn, mut other) = (open(), open());
    let first = check(&drawn, &draw(&mut picture, &drawn), max_wrong);

    let mut pixels = Vec::new();
    for _ in 0..60 {
        for runner in [&mut drawn, &mut other] {
            assert_eq!(runner.step(Keyboard::default(), |_| {}), EPhysicsUpdateError::NONE);
        }
        pixels = draw(&mut picture, &drawn);
    }
    let states = [&drawn, &other].map(|runner| {
        let mut state = StateRecorder::default();
        runner.save_state(&mut state).unwrap();
        state.get_data().to_vec()
    });
    assert!(states[0] == states[1]);
    let last = check(&drawn, &pixels, max_wrong);

    let mut file = format!("P6 {} {} 255\n", SIZE.width, SIZE.height).into_bytes();
    file.extend(pixels.chunks(4).flat_map(|pixel| &pixel[..3]));
    let path = format!("{}/{name}.ppm", env!("CARGO_TARGET_TMPDIR"));
    std::fs::write(&path, file).unwrap();
    println!("{path}");

    turn(&mut drawn.camera, 1.0, -0.3, 0.7);
    let turned = check(&drawn, &draw(&mut picture, &drawn), max_wrong);
    [first, last, turned]
}

#[test]
#[ignore = "needs a graphics adapter: a GPU, or lavapipe on Linux"]
fn hello_world() {
    for [_floor, sphere] in run("HelloWorld", 50).map(|counts| <[usize; 2]>::try_from(counts).unwrap()) {
        assert!(sphere > 100, "{sphere}");
    }
}

#[test]
#[ignore = "needs a graphics adapter: a GPU, or lavapipe on Linux"]
fn pyramid() {
    for counts in run("Pyramid", 10) {
        assert_eq!(counts.len(), 1241);
        // 2 sides
        assert!(counts.iter().filter(|n| **n > 0).count() > 100);
    }
}

#[test]
#[ignore = "needs a graphics adapter: a GPU, or lavapipe on Linux"]
fn scene_without_bodies() {
    assert!(run("EPATest", 0).iter().all(Vec::is_empty));
}

#[test]
#[ignore = "needs a graphics adapter: a GPU, or lavapipe on Linux"]
fn compound_shapes() {
    for counts in run("StaticCompoundShapeTest", 300) {
        assert!(counts.iter().filter(|n| **n > 0).count() > 8);
    }
}
