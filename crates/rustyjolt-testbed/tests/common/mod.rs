// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_testbed::Picture;
use wgpu::*;

// A row has a multiple of 256 bytes, as a copy needs
pub const SIZE: Extent3d = Extent3d { width: 1280, height: 720, depth_or_array_layers: 1 };

pub fn new_picture() -> Picture {
    let adapter = pollster::block_on(Instance::default().request_adapter(&RequestAdapterOptions::default())).unwrap();
    println!("{:?}", adapter.get_info());
    Picture::new(&adapter, TextureFormat::Rgba8Unorm).unwrap()
}

/// Draws into a texture and reads it.
pub fn read(picture: &mut Picture, draw: impl FnOnce(&mut Picture, &Texture)) -> Vec<u8> {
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
