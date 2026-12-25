// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Draws without a window, with a GPU or with lavapipe on Linux. Rays of the physics engine say which body each
//! pixel must show, and if it is in the shadow.

#![cfg_attr(not(feature = "double-precision"), allow(clippy::useless_conversion))] // `RVec3` to `Vec3`

use rustyjolt_core::JobSystemThreadPool;
use rustyjolt_debug::{CastShadow, CullMode, DebugRenderer, DrawMode, Geometry, GeometryRef, Triangle};
use rustyjolt_geometry::AABox;
use rustyjolt_math::{Color, RMat44, RVec3, Vec3, tan};
use rustyjolt_physics::*;
use rustyjolt_samples::{CameraState, Keyboard, Runner};
use rustyjolt_testbed::{BACKGROUND, Drawing, Picture, Scene, find_scene, turn};
use wgpu::*;

// A row has a multiple of 256 bytes, as a copy needs
const SIZE: Extent3d = Extent3d { width: 1280, height: 720, depth_or_array_layers: 1 };

fn new_picture() -> Picture {
    let adapter = pollster::block_on(Instance::default().request_adapter(&RequestAdapterOptions::default())).unwrap();
    println!("{:?}", adapter.get_info());
    Picture::new(&adapter, TextureFormat::Rgba8Unorm).unwrap()
}

fn open(name: &str, pool: &JobSystemThreadPool) -> Scene {
    Scene::new(find_scene(name).unwrap(), pool.job_system()).unwrap_or_else(|error| panic!("{error}"))
}

/// Draws into a texture and reads it.
fn read(picture: &mut Picture, draw: impl FnOnce(&mut Picture, &Texture)) -> Vec<u8> {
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
    draw(picture, &texture);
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

fn draw(picture: &mut Picture, scene: &Scene) -> Vec<u8> {
    read(picture, |picture, texture| scene.draw(picture, texture))
}

/// If a pixel has this color, with a light from `min` to `max` in percent and any white reflection.
fn is_lit(pixel: &[u8], Color { r, g, b, .. }: Color, [min, max]: [i32; 2]) -> bool {
    let channels = [(r, pixel[0]), (g, pixel[1]), (b, pixel[2])].map(|(c, p)| (i32::from(c), i32::from(p)));
    (min..=max).any(|light| {
        // What a channel has more than the color. Of a channel at the maximum only the smallest value is known
        let white = channels.map(|(c, p)| (p - light * c / 100, p == 255));
        let mut exact = white.iter().filter(|(_, is_full)| !is_full).map(|(white, _)| *white);
        let Some(reflection) = exact.next() else { return true };
        reflection > -4
            && exact.all(|white| (white - reflection).abs() < 4)
            && white.iter().all(|(white, _)| *white < reflection + 4)
    })
}

/// The color of a body without light. The defaults of `BodyDrawSettings`.
fn body_color(bodies: &BodyInterface, id: BodyID) -> Color {
    match bodies.get_motion_type(id) {
        EMotionType::Static => Color::GREY,
        EMotionType::Kinematic => Color::GREEN,
        EMotionType::Dynamic => Color::get_distinct_color(id.get_index() as usize),
    }
}

/// Compares some pixels with rays. Round shapes are drawn with flat faces and the sides of shadows are soft, so
/// `max_edge` pixels can show what is at most `EDGE` pixels beside them. Returns the number of pixels of each body, and
/// then of those that must be in the shadow.
fn check(runner: &Runner, pixels: &[u8], max_edge: usize) -> Vec<usize> {
    const EDGE: i32 = 6;
    let (system, camera) = (&runner.context().system, runner.world_camera());
    let bodies = system.get_body_interface();
    let right = camera.forward.cross(camera.up).normalized();
    let up = right.cross(camera.forward);
    let (width, height) = (SIZE.width as i32, SIZE.height as i32);
    let half = tan(0.5 * camera.fov_y);
    let cast_ray = |origin, direction| {
        let ray = RRayCast { origin, direction };
        let hit = system.get_narrow_phase_query().cast_ray(&ray, 1.0, &(), &(), &())?;
        Some((hit.body_id, ray.get_point_on_ray(hit.fraction), hit.sub_shape_id2))
    };
    // The body that a pixel shows, its light, and if it is in the shadow
    let expected_at = |x: i32, y: i32| {
        // The center of the picture is 0, its upper side 1
        let place = |i: i32, size: i32| (2 * i + 1 - size) as f32 / height as f32;
        let direction = camera.forward + half * (place(x, width) * right - place(y, height) * up);
        let (id, position, sub_shape) = cast_ray(camera.pos, 999.0 * direction)?;
        let shape = bodies.get_transformed_shape(id);
        let normal = shape.get_world_space_surface_normal(sub_shape, position);
        let to_light = Vec3::from(RVec3::new(250.0, 250.0, 250.0) - position);
        let diffuse = normal.dot(to_light.normalized());
        let is_dark = diffuse > 0.0 && cast_ray(position + 0.01 * normal, to_light).is_some();
        // The checkerboard can halve the light. The shadow of a side that is nearly parallel to the light is not exact,
        // and small gaps between bodies take some light away
        let light = match (diffuse > 0.5, is_dark) {
            (true, true) => [14, 31],
            (true, false) => [(50.0 * (0.3 + 0.7 * diffuse)) as i32, 131],
            _ => [14, 131],
        };
        Some((id, light, is_dark))
    };
    let mut counts = vec![0; system.get_bodies().len() + 1];
    let (mut edge, mut wrong) = (0, 0);
    for y in (0..height).step_by(4) {
        for x in (0..width).step_by(4) {
            let pixel = &pixels[4 * (y * width + x) as usize..][..4];
            let shows = |body: Option<(BodyID, [i32; 2], bool)>| match body {
                Some((id, light, _)) => is_lit(pixel, body_color(&bodies, id), light),
                None => pixel.iter().zip(BACKGROUND).all(|(p, b)| (f64::from(*p) - 255.0 * b).abs() < 1.0),
            };
            let expected = expected_at(x, y);
            if let Some((id, _, is_dark)) = expected {
                counts[id.get_index() as usize] += 1;
                *counts.last_mut().unwrap() += usize::from(is_dark);
            }
            // The axes at the origin are drawn too
            let is_axis = [[255, 0, 0], [0, 255, 0], [0, 0, 255]].contains(&[pixel[0], pixel[1], pixel[2]]);
            if !shows(expected) {
                // Between light and shadow, and at the side of a body, any light is possible
                let is_edge = is_axis
                    || (y - EDGE..=y + EDGE).any(|y| {
                        (x - EDGE..=x + EDGE).any(|x| {
                            let place = |at: Option<(BodyID, _, bool)>| at.map(|(id, _, is_dark)| (id, is_dark));
                            let other = expected_at(x, y);
                            let any_light = |(id, _, is_dark)| (id, [14, 131], is_dark);
                            shows(other) || place(other) != place(expected) && shows(expected.map(any_light))
                        })
                    });
                *if is_edge { &mut edge } else { &mut wrong } += 1;
            }
        }
    }
    println!("{edge} at an edge, {wrong} wrong, {} in the shadow", counts[counts.len() - 1]);
    assert!(wrong == 0 && edge <= max_edge);
    counts
}

/// Draws a scene for a second, and compares its state with that of a world that nobody draws.
fn run(name: &str, max_edge: usize) -> [Vec<usize>; 3] {
    println!("{name}");
    let mut picture = new_picture();
    let pool = JobSystemThreadPool::new(Some(2)).unwrap();
    let open = || open(name, &pool);
    let (mut drawn, mut other) = (open(), open().runner);
    let first = check(&other, &draw(&mut picture, &drawn), max_edge);

    let mut pixels = Vec::new();
    for i in 0..60 {
        assert_eq!(drawn.step(), EPhysicsUpdateError::NONE);
        pixels = draw(&mut picture, &drawn);
        // The picture shows the world before the last step
        if i < 59 {
            assert_eq!(other.step(Keyboard::default(), |_| {}), EPhysicsUpdateError::NONE);
        }
    }
    let last = check(&other, &pixels, max_edge);

    turn(&mut drawn.runner.camera, 1.0, -0.3, 0.7);
    other.camera = drawn.runner.camera;
    let turned = check(&other, &draw(&mut picture, &drawn), max_edge);

    assert_eq!(other.step(Keyboard::default(), |_| {}), EPhysicsUpdateError::NONE);
    let states = [&drawn.runner, &other].map(|runner| {
        let mut state = StateRecorder::default();
        runner.save_state(&mut state).unwrap();
        state.get_data().to_vec()
    });
    assert!(states[0] == states[1]);
    [first, last, turned]
}

#[test]
fn hello_world() {
    for [_floor, sphere, dark] in run("HelloWorld", 40).map(|counts| <[usize; 3]>::try_from(counts).unwrap()) {
        assert!(sphere > 100 && dark > 5, "{sphere} {dark}");
    }
}

#[test]
fn pyramid() {
    for counts in run("Pyramid", 45) {
        assert_eq!(counts.len(), 1242);
        // 2 sides
        assert!(counts.iter().filter(|n| **n > 0).count() > 100);
    }
}

#[test]
fn compound_shapes() {
    for counts in run("StaticCompoundShapeTest", 500) {
        assert!(counts.iter().filter(|n| **n > 0).count() > 8);
    }
}

/// Draws something with a camera that looks along -Z, and with double precision is far from the origin. `draw` gets the
/// point 10 m in front of the camera. The function in the result gives the pixel of a place beside this point.
fn look(draw: impl FnOnce(&dyn DebugRenderer, RVec3)) -> (Vec<u8>, impl Fn(f32, f32) -> (f32, f32)) {
    let pos = if cfg!(feature = "double-precision") { 1.0e7 } else { 1.0 } * RVec3::new(1.0, 2.0, 3.0);
    let camera = CameraState { pos, forward: -Vec3::axis_z(), ..Default::default() };
    let drawing = Drawing::default();
    (&drawing as &dyn DebugRenderer).initialize();
    draw(&drawing, camera.pos + Vec3::new(0.0, 0.0, -10.0));
    let pixels = read(&mut new_picture(), |picture, texture| {
        picture.draw(texture, &drawing, &camera, camera.pos, 1.0);
    });
    let scale = 0.5 * SIZE.height as f32 / (10.0 * tan(0.5 * camera.fov_y));
    (pixels, move |x, y| (0.5 * SIZE.width as f32 + scale * x, 0.5 * SIZE.height as f32 - scale * y))
}

/// The pixels that do not have the color of the background.
fn drawn_pixels(pixels: &[u8]) -> Vec<(f32, f32, [u8; 3])> {
    let place = |i: usize| ((i % SIZE.width as usize) as f32 + 0.5, (i / SIZE.width as usize) as f32 + 0.5);
    let pixels =
        pixels.as_chunks::<4>().0.iter().enumerate().map(|(i, p)| (place(i).0, place(i).1, [p[0], p[1], p[2]]));
    pixels.filter(|(.., color)| *color != [25, 25, 112]).collect()
}

#[test]
fn nothing() {
    assert_eq!(drawn_pixels(&look(|_, _| {}).0), []);
}

#[test]
fn lines() {
    let (pixels, place) = look(|renderer, center| {
        renderer.draw_line(center + Vec3::new(-3.0, -2.0, 0.0), center + Vec3::new(3.0, 1.0, 0.0), Color::YELLOW);
        // Behind the camera
        renderer.draw_line(center + Vec3::new(-3.0, 0.0, 20.0), center + Vec3::new(3.0, 0.0, 20.0), Color::RED);
    });
    let ((x1, y1), (x2, y2)) = (place(-3.0, -2.0), place(3.0, 1.0));
    let drawn = drawn_pixels(&pixels);
    for (x, y, color) in &drawn {
        assert_eq!(*color, [255, 255, 0]);
        assert!((y - y1 - (x - x1) * (y2 - y1) / (x2 - x1)).abs() < 1.0 && (x1 - 1.0..=x2 + 1.0).contains(x));
    }
    // Without a gap. Lavapipe draws all pixels that the line touches, so two in some columns
    for column in x1 as usize + 1..x2 as usize {
        assert!(drawn.iter().any(|(x, ..)| *x as usize == column), "{column}");
    }
}

/// `RestitutionTest` draws two green lines at the height 20. Its bodies hide other parts of them.
#[test]
fn lines_of_a_sample() {
    let pool = JobSystemThreadPool::new(Some(2)).unwrap();
    let mut scene = open("RestitutionTest", &pool);
    let camera = &mut scene.runner.camera;
    (camera.pos, camera.forward) = (RVec3::new(0.0, 25.0, 80.0), -Vec3::axis_z());
    let scale = 0.5 * SIZE.height as f32 / tan(0.5 * camera.fov_y);
    assert_eq!(scene.step(), EPhysicsUpdateError::NONE);
    let pixels = drawn_pixels(&draw(&mut new_picture(), &scene));
    for z in [-20.0, 20.0] {
        let [x, y] = [-54.5, 5.0].map(|offset| scale * offset / (80.0 - z));
        let (x, y) = (0.5 * SIZE.width as f32 + x, 0.5 * SIZE.height as f32 + y);
        let is_there =
            |(i, j, color): &(f32, f32, [u8; 3])| (x - i).abs() < 1.0 && (y - j).abs() < 1.0 && *color == [0, 255, 0];
        assert!(pixels.iter().any(is_there), "{z}");
    }
}

/// A scene shows the axes at the origin. The camera looks at it, and the floor hides all but the axis up.
#[test]
fn axes() {
    let pool = JobSystemThreadPool::new(Some(2)).unwrap();
    let mut scene = open("HelloWorld", &pool);
    let mut picture = new_picture();
    for _ in 0..2 {
        let pixels = drawn_pixels(&draw(&mut picture, &scene));
        let green: Vec<_> = pixels.iter().filter(|(.., color)| *color == [0, 255, 0]).collect();
        assert!(
            green.len() > 40 && green.iter().all(|(x, y, _)| (x - 640.0).abs() < 12.0 && (280.0..362.0).contains(y))
        );
        assert_eq!(scene.step(), EPhysicsUpdateError::NONE);
    }
}

fn pixel(pixels: &[u8], (x, y): (f32, f32)) -> [u8; 3] {
    let i = 4 * (y as usize * SIZE.width as usize + x as usize);
    [pixels[i], pixels[i + 1], pixels[i + 2]]
}

/// The camera sees a wall. A small triangle, which looks away from the light, is between its center and the light.
#[test]
fn cast_shadow() {
    for (cast_shadow, expected) in [(CastShadow::On, 0.3), (CastShadow::Off, 0.877)] {
        let (pixels, place) = look(|renderer, center| {
            let wall = [(-9.0, -9.0), (9.0, -9.0), (0.0, 9.0)].map(|(x, y)| center + Vec3::new(x, y, 0.0));
            renderer.draw_triangle(wall, Color::GREY, CastShadow::On);
            let small = [(1.0, 1.0, -2.0), (1.0, -1.0, 0.0), (-2.0, 0.0, 2.0)];
            let small = small.map(|(x, y, z)| center + Vec3::replicate(2.0) + 0.5 * Vec3::new(x, y, z));
            renderer.draw_triangle(small, Color::RED, cast_shadow);
        });
        let light = f32::from(pixel(&pixels, place(0.0, 0.0))[0]) / 128.0;
        assert!((light - expected).abs() < 0.02, "{light} {expected}");
    }
}

#[test]
fn wireframe() {
    let (pixels, place) = look(|renderer, center| {
        let bounds = AABox::new(Vec3::replicate(-1.0), Vec3::replicate(1.0));
        let matrix = RMat44::translation(center);
        renderer.draw_box_transformed(matrix, &bounds, Color::WHITE, CastShadow::Off, DrawMode::Wireframe);
    });
    // The front side is at a distance of 9 m. No diagonal of a side goes through the second point
    let (x, y) = place(10.0 / 9.0, 0.2);
    assert!((-2..=2).any(|i| pixel(&pixels, (x + i as f32, y)) != [25, 25, 112]));
    assert_eq!(pixel(&pixels, place(0.5, 0.2)), [25, 25, 112]);
}

/// Two triangles for each mode: one that looks at the camera, then one that looks away.
#[test]
fn cull_modes() {
    let modes =
        [(CullMode::CullBackFace, [true, false]), (CullMode::CullFrontFace, [false, true]), (CullMode::Off, [true; 2])];
    let (pixels, place) = look(|renderer, center| {
        let [a, b, c] = [(-0.5, -0.5), (0.5, -0.5), (0.0, 0.5)].map(|(x, y)| Vec3::new(x, y, 0.0));
        for (i, vertices) in [[a, b, c], [a, c, b]].into_iter().enumerate() {
            let [a, b, c] = vertices;
            let batch = renderer.create_triangle_batch(&[Triangle::new(a, b, c, Color::WHITE)]);
            let geometry = GeometryRef::new(Geometry::with_batch(batch, AABox::new(-Vec3::one(), Vec3::one())));
            for (j, (cull_mode, _)) in modes.into_iter().enumerate() {
                let matrix = RMat44::translation(center + Vec3::new(2.0 * i as f32, 2.0 * j as f32, 0.0));
                renderer.draw_geometry(matrix, Color::RED, &geometry, cull_mode, CastShadow::Off, DrawMode::Solid);
            }
        }
    });
    for (j, (_, expected)) in modes.into_iter().enumerate() {
        let is_drawn = [0.0, 2.0].map(|x| pixel(&pixels, place(x, 2.0 * j as f32)) != [25, 25, 112]);
        assert_eq!(is_drawn, expected, "{j}");
    }
}

/// The first line of a text starts at its position, and a triangle in front of it does not hide it.
#[test]
fn texts() {
    let (pixels, place) = look(|renderer, center| {
        renderer.draw_text_3d(center + Vec3::new(-1.0, 2.0, 0.0), "Fg\n é", Color::YELLOW, 2.0);
        let [a, b, c] = [(-9.0, -9.0), (9.0, -9.0), (0.0, 9.0)].map(|(x, y)| center + Vec3::new(x, y, 1.0));
        renderer.draw_triangle([a, b, c], Color::BLUE, CastShadow::Off);
    });
    // The font has no accents
    let expected = [
        "#####.......",
        "#...........",
        "#......####.",
        "####..#...#.",
        "#.....#...#.",
        "#......####.",
        "#.........#.",
        ".......###..",
        ".......###..",
        "......#...#.",
        "..........#.",
        ".........#..",
        "........#...",
        "............",
        "........#...",
        "............",
    ];
    for (i, line) in expected.into_iter().enumerate() {
        for (j, dot) in line.bytes().enumerate() {
            let pixel = pixel(&pixels, place(-1.0 + 0.2 * (j as f32 + 0.5), 2.0 - 0.25 * (i as f32 + 0.5)));
            assert_eq!(pixel == [255, 255, 0], dot == b'#', "{i} {j} {pixel:?}");
        }
    }
    let count = drawn_pixels(&pixels).iter().filter(|(.., color)| *color == [255, 255, 0]).count();
    let ((x1, y1), (x2, y2)) = (place(0.0, 0.0), place(0.2, -0.25));
    let dots = expected.concat().bytes().filter(|dot| *dot == b'#').count();
    let area = dots as f32 * (x2 - x1) * (y2 - y1);
    assert!((count as f32 / area - 1.0).abs() < 0.1, "{count} {area}");
}
