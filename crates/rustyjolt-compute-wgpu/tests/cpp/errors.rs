// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Wrong input gives an error, and the queue works after it.

use rustyjolt_compute::cpu::ComputeSystemCPU;
use rustyjolt_compute::*;
use rustyjolt_compute_wgpu::{ComputeSystemWGPU, wgpu::Backends};
use std::sync::Arc;

type Buffer = Arc<dyn ComputeBuffer>;

/// `out[i] = c + a[i] + b[i]`
const ADD: &str = "
struct Constants { c: vec4<u32> }
@binding(0) @group(0) var<uniform> gC : Constants;
@binding(1) @group(0) var<storage, read> gA_mData_0 : array<u32>;
@binding(2) @group(0) var<storage, read> gB : array<vec4<u32>>;
@binding(5) @group(0) var<storage, read_write> gOut : array<u32>;
@compute @workgroup_size(4, 1, 1)
fn main(@builtin(global_invocation_id) id : vec3<u32>) {
    gOut[id.x] = gC.c.x + gA_mData_0[id.x] + gB[id.x / 4][id.x % 4];
}";

struct Test {
    system: ComputeSystemWGPU,
    queue: Box<dyn ComputeQueue>,
}

impl Test {
    fn new() -> Self {
        let mut system = ComputeSystemWGPU::create(Backends::all()).unwrap();
        system.register_shader("Add", ADD);
        let queue = system.create_compute_queue().unwrap();
        Self { system, queue }
    }

    fn buffer(&self, buffer_type: EBufferType, value: u32) -> Buffer {
        create_buffer(&self.system, buffer_type, &[value; 4]).unwrap()
    }

    fn add(&mut self, c: Option<&Buffer>, a: Option<&Buffer>, b: Option<&Buffer>, out: Option<&Buffer>) {
        self.queue.set_shader(&self.system.create_compute_shader("Add", [4, 1, 1]).unwrap());
        self.queue.set_constant_buffer("gC", c);
        self.queue.set_buffer("gA", a);
        self.queue.set_buffer("gB", b);
        self.queue.set_rw_buffer("gOut", out);
        self.queue.dispatch([1, 1, 1]);
    }

    fn read(&mut self, buffer: &Buffer) -> u32 {
        let readback = buffer.create_read_back_buffer().unwrap();
        self.queue.schedule_readback(&readback, buffer);
        self.queue.execute().unwrap();
        while !self.queue.try_wait().unwrap() {
            std::thread::yield_now();
        }
        let words = readback.read_words().unwrap();
        assert_eq!(words, [words[0]; 4]);
        words[0]
    }

    fn command_error(&mut self, part: &str) {
        match self.queue.execute() {
            Err(ComputeError::Command(text)) => assert!(text.contains(part), "{text}"),
            other => panic!("{part}: {other:?}"),
        }
        assert_eq!(self.queue.execute_and_wait(), Ok(()));
    }
}

#[test]
fn shaders() {
    let mut test = Test::new();
    for source in
        ["", "fn main() {", "@compute @workgroup_size(4, 1, 1) fn main() { a = 1; }", "@fragment fn main() {}"]
    {
        test.system.register_shader("Bad", source);
        assert!(
            matches!(test.system.create_compute_shader("Bad", [4, 1, 1]), Err(ComputeError::Shader(_))),
            "{source}"
        );
    }
    assert!(matches!(test.system.create_compute_shader("Add", [64, 1, 1]), Err(ComputeError::Shader(_))));
    let handle = "@group(0) @binding(0) var s: sampler; @compute @workgroup_size(1, 1, 1) fn main() {}";
    test.system.register_shader("Bad", handle);
    assert!(matches!(test.system.create_compute_shader("Bad", [1; 3]), Err(ComputeError::Shader(_))));
}

#[test]
fn buffers() {
    let test = Test::new();
    let new = |size, stride, data| test.system.create_compute_buffer(EBufferType::Buffer, size, stride, data);
    for result in [
        new(1, 0, None),
        new(usize::MAX, 2, None),
        new(usize::MAX / 4, 1, None),
        new(1 << 50, 1, None),
        new(0, usize::MAX, None),
        new(2, 2, Some(&[1])),
    ] {
        assert!(matches!(result, Err(ComputeError::Buffer(_))));
    }
    use EBufferType::*;
    for buffer_type in [UploadBuffer, ReadbackBuffer, ConstantBuffer, Buffer, RWBuffer] {
        let buffer = test.buffer(buffer_type, 0);
        assert_eq!((buffer.get_type(), buffer.get_size(), buffer.get_stride()), (buffer_type, 4, 1));
        assert_eq!(write_buffer(&*buffer, &[5_u32]).is_ok(), matches!(buffer_type, UploadBuffer | ConstantBuffer));
        assert_eq!(buffer.read_words().is_ok(), buffer_type == ReadbackBuffer);
        assert!(buffer.write_words(&[0; 5]).is_err());
        assert!(ComputeSystemWGPU::get_buffer(&*buffer).is_some());
    }
    let other = create_buffer(&ComputeSystemCPU::default(), Buffer, &[1_u32]).unwrap();
    assert!(ComputeSystemWGPU::get_buffer(&*other).is_none());
}

#[test]
fn dispatches() {
    use EBufferType::*;
    let mut test = Test::new();
    let (c, a, b) = (test.buffer(ConstantBuffer, 1000), test.buffer(UploadBuffer, 1), test.buffer(Buffer, 20));
    let (rw, out) = (test.buffer(RWBuffer, 300), test.buffer(RWBuffer, 0));
    test.add(Some(&c), Some(&a), Some(&b), Some(&out));
    assert_eq!(test.read(&out), 1021);
    // Buffers that are not set read zeros
    test.add(None, None, Some(&rw), Some(&out));
    test.add(None, Some(&a), None, None);
    assert_eq!(test.read(&out), 300);
    // Two names that only read one buffer
    test.add(None, Some(&b), Some(&b), Some(&out));
    assert_eq!(test.read(&out), 40);

    // A write only changes the dispatches that are recorded after it, and only the first words
    test.add(Some(&c), Some(&a), None, Some(&out));
    c.write_words(&[2000]).unwrap();
    a.write_words(&[2; 4]).unwrap();
    test.add(Some(&c), Some(&a), None, Some(&rw));
    assert_eq!(test.read(&out), 1001);
    assert_eq!(test.read(&rw), 2002);
    a.write_words(&[3]).unwrap();
    a.write_words(&[2]).unwrap();
    test.add(None, Some(&a), None, Some(&out));
    assert_eq!(test.read(&out), 2);

    // An empty buffer, and a second `execute` without `wait`
    let empty = create_empty_buffer::<u32>(&test.system, Buffer, 0).unwrap();
    test.add(None, Some(&empty), None, Some(&out));
    test.queue.execute().unwrap();
    test.add(None, Some(&out), Some(&b), Some(&rw));
    assert_eq!(test.read(&rw), 20);
}

#[test]
fn wrong_commands() {
    use EBufferType::*;
    let mut test = Test::new();
    let (a, out) = (test.buffer(Buffer, 1), test.buffer(RWBuffer, 0));
    test.queue.dispatch([1; 3]);
    test.command_error("without a shader");
    test.queue.set_buffer("gA", Some(&a));
    test.command_error("before the shader");
    test.add(None, Some(&a), None, Some(&a));
    test.command_error("cannot be a buffer of type Buffer");
    test.add(Some(&a), None, None, None);
    test.command_error("cannot be a buffer of type Buffer");
    test.add(None, Some(&out), None, Some(&out));
    test.command_error("also bound to another name");

    let shader = test.system.create_compute_shader("Add", [4, 1, 1]).unwrap();
    test.queue.set_shader(&shader);
    test.queue.set_buffer("gNone", Some(&a));
    test.command_error("has no Buffer gNone");
    test.queue.set_shader(&shader);
    test.queue.dispatch([1, MAX_THREAD_GROUPS + 1, 1]);
    test.command_error("too many");
    test.queue.schedule_readback(&a, &out);
    test.command_error("not a read-back buffer");
    test.queue.schedule_readback(&create_empty_buffer::<u32>(&test.system, ReadbackBuffer, 40).unwrap(), &out);
    test.command_error("not a read-back buffer");

    // One element of `gMaterials` has more words than the buffer
    test.queue.set_shader(&test.system.create_compute_shader("HairApplyGlobalPose", [64, 1, 1]).unwrap());
    test.queue.set_buffer("gMaterials", Some(&a));
    test.queue.dispatch([1; 3]);
    test.command_error("less than minimum");

    // Things of another backend and of another device
    let mut cpu = ComputeSystemCPU::default();
    cpu.register_shader(test_shaders::TestCompute::SHADER);
    test.queue.set_shader(&cpu.create_compute_shader("TestCompute", [64, 1, 1]).unwrap());
    test.command_error("not from the system of the queue");
    test.add(None, Some(&create_buffer(&cpu, Buffer, &[1_u32]).unwrap()), None, None);
    test.command_error("not from the system of the queue");
    let other = Test::new();
    test.add(None, Some(&other.buffer(Buffer, 1)), None, None);
    test.command_error("not from the system of the queue");
    test.queue.set_shader(&other.system.create_compute_shader("Add", [4, 1, 1]).unwrap());
    test.command_error("not from the system of the queue");

    // A read-back buffer that another queue has not finished with
    let readback = out.create_read_back_buffer().unwrap();
    test.queue.schedule_readback(&readback, &out);
    test.queue.schedule_readback(&readback, &out);
    test.queue.execute().unwrap();
    let mut second = test.system.create_compute_queue().unwrap();
    second.schedule_readback(&readback, &out);
    assert!(matches!(second.execute(), Err(ComputeError::Command(_))));
    test.queue.wait().unwrap();
    second.schedule_readback(&readback, &out);
    second.execute_and_wait().unwrap();
}

#[test]
fn a_lost_device_is_an_error() {
    let mut test = Test::new();
    let out = test.buffer(EBufferType::RWBuffer, 1);
    let readback = out.create_read_back_buffer().unwrap();
    test.system.get_device().destroy();
    test.queue.schedule_readback(&readback, &out);
    assert!(test.queue.execute_and_wait().is_err());
    assert!(test.system.create_compute_buffer(EBufferType::Buffer, 1, 1, None).is_err());
}

#[test]
fn a_dispatch_on_a_lost_device_is_an_error() {
    for wait in [true, false] {
        let mut test = Test::new();
        let out = test.buffer(EBufferType::RWBuffer, 1);
        test.add(None, None, None, Some(&out));
        test.system.get_device().destroy();
        let queue = &mut test.queue;
        let result = queue.execute().and_then(|()| if wait { queue.wait() } else { queue.try_wait().map(|_| ()) });
        assert!(matches!(result, Err(ComputeError::Device(_))), "{result:?}");
    }
}
