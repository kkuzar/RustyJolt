// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! A ball breaks a wall of bricks. Writes `site/scene.js`, the movement that the web page plays.

mod common;

use common::*;
use rustyjolt::math::{Quat, RVec3, Vec3};
use rustyjolt::physics::*;

const BRICK: Vec3 = Vec3::new(0.5, 0.25, 0.25); // Half the size
const RADIUS: f32 = 0.7;
const FRAMES: usize = 150; // 30 in a second

fn main() {
    let world = World::new();
    let mut bodies = Vec::new();
    for row in 0..8 {
        for column in 0..8 {
            let x = (column as f32 - 3.5 + 0.5 * (row % 2) as f32 - 0.25) * 1.01;
            let shape = BoxShape::new(BRICK, 0.02, None).unwrap();
            let position = RVec3::new(x as _, (0.25 + 0.5 * row as f32) as _, 0.0);
            let brick = BodyCreationSettings::new(shape, position, Quat::identity(), EMotionType::Dynamic, MOVING);
            bodies.push(world.add(&brick));
        }
    }
    let shape = SphereShape::new(RADIUS, None).unwrap();
    let start = RVec3::new(-3.0, 2.2, 11.0);
    let mut ball = BodyCreationSettings::new(shape, start, Quat::identity(), EMotionType::Dynamic, MOVING);
    ball.linear_velocity = Vec3::new(4.0, 2.5, -17.0);
    bodies.push(world.add(&ball));

    // For each frame and body: the position in 1/500 m as three i16, and the rotation in 1/127 as four i8
    let mut data = Vec::new();
    for _ in 0..FRAMES {
        for &body in &bodies {
            let (position, rotation) = world.system.get_body_interface().get_position_and_rotation(body);
            (0..3).for_each(|i| data.extend(((position[i] * 500.0).round() as i16).to_le_bytes()));
            let rotation = [rotation.get_x(), rotation.get_y(), rotation.get_z(), rotation.get_w()];
            data.extend(rotation.map(|v| (v * 127.0).round() as i8 as u8));
        }
        world.step();
        world.step();
    }

    let (bricks, half) = (bodies.len() - 1, [BRICK.get_x(), BRICK.get_y(), BRICK.get_z()]);
    let text = format!(
        "// Made by `cargo run --release -p rustyjolt --example site_scene`: do not change it by hand\n\
         const SCENE = {{ frames: {FRAMES}, bricks: {bricks}, half: {half:?}, radius: {RADIUS}, data: \"{}\" }};\n",
        base64(&data)
    );
    std::fs::write(concat!(env!("CARGO_MANIFEST_DIR"), "/../../site/scene.js"), text).unwrap();
}

/// The length must be a multiple of 3.
fn base64(data: &[u8]) -> String {
    const DIGITS: &[u8] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    assert_eq!(data.len() % 3, 0);
    let digits = |c: &[u8]| {
        let bits = u32::from_be_bytes([0, c[0], c[1], c[2]]);
        [18, 12, 6, 0].map(|shift| DIGITS[(bits >> shift) as usize & 63] as char)
    };
    data.chunks(3).flat_map(digits).collect()
}
