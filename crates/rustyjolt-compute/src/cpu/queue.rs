// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! C++: `ComputeQueueCPU`

use super::buffer::{ComputeBufferCPU, Memory};
use super::system::ComputeShaderCPU;
use crate::cpu::{Binding, EBindingType, Slot, Slots, Threads};
use crate::{ComputeBuffer, ComputeError, ComputeQueue, ComputeShader, EBufferType, MAX_THREAD_GROUPS};
use rustyjolt_core::sync::{RwLockReadGuard, RwLockWriteGuard};
use std::any::Any;
use std::sync::Arc;

/// What is bound to a [`Binding`].
#[derive(Clone, Default)]
enum Bound {
    #[default]
    Nothing,
    /// The copy that was made when the buffer was set.
    Constants(Vec<u32>),
    Memory(Arc<Memory>),
}

/// Runs each dispatch at once, so `execute` only reports the first error.
#[derive(Default)]
pub(super) struct ComputeQueueCPU {
    shader: Option<Arc<ComputeShaderCPU>>,
    /// One for each binding of the shader.
    bound: Vec<Bound>,
    error: Option<ComputeError>,
}

fn error(text: impl Into<String>) -> ComputeError {
    ComputeError::Command(text.into())
}

fn cpu_buffer(buffer: &Arc<dyn ComputeBuffer>) -> Result<&ComputeBufferCPU, ComputeError> {
    let any: &dyn Any = &**buffer;
    any.downcast_ref().ok_or_else(|| error("the buffer is not from a ComputeSystemCPU"))
}

impl ComputeQueueCPU {
    /// Runs a command, unless one before it has failed.
    fn record(&mut self, command: impl FnOnce(&mut Self) -> Result<(), ComputeError>) {
        if self.error.is_none() {
            self.error = command(self).err();
        }
    }

    fn bind(&mut self, name: &str, buffer: Option<&Arc<dyn ComputeBuffer>>, binding_type: EBindingType) {
        let Some(buffer) = buffer else { return };
        self.record(|queue| {
            let shader = &queue.shader.as_ref().ok_or_else(|| error(format!("{name} is set before the shader")))?.0;
            let index = shader.bindings.iter().position(|b| b.name == name && b.binding_type == binding_type);
            let index = index.ok_or_else(|| error(format!("{} has no {binding_type:?} {name}", shader.name)))?;
            let buffer = cpu_buffer(buffer)?;
            let fits = match binding_type {
                EBindingType::ConstantBuffer => buffer.buffer_type == EBufferType::ConstantBuffer,
                EBindingType::Buffer => matches!(
                    buffer.buffer_type,
                    EBufferType::UploadBuffer | EBufferType::Buffer | EBufferType::RWBuffer
                ),
                EBindingType::RWBuffer => buffer.buffer_type == EBufferType::RWBuffer,
            };
            if !fits {
                return Err(error(format!("{name} cannot be a buffer of type {:?}", buffer.buffer_type)));
            }
            queue.bound[index] = match binding_type {
                EBindingType::ConstantBuffer => Bound::Constants(buffer.memory.read().clone()),
                _ => Bound::Memory(buffer.memory.clone()),
            };
            Ok(())
        });
    }
}

/// The lock of a memory during a dispatch.
enum Guard<'a> {
    Read(RwLockReadGuard<'a, Vec<u32>>),
    Write(RwLockWriteGuard<'a, Vec<u32>>),
}

/// Locks the buffers in the order of [`Memory`] and runs the shader.
fn run(shader: &ComputeShaderCPU, bound: &[Bound], threads: Threads) -> Result<(), ComputeError> {
    let bindings = shader.0.bindings;
    let writes = |i: usize| bindings[i].binding_type == EBindingType::RWBuffer;

    // (address, memory, binding), sorted by the address
    let mut order: Vec<(usize, &Memory, usize)> = Vec::with_capacity(bound.len());
    for (i, bound) in bound.iter().enumerate() {
        if let Bound::Memory(memory) = bound {
            let address = Arc::as_ptr(memory).addr();
            order.insert(order.partition_point(|&(other, ..)| other <= address), (address, memory, i));
        }
    }
    let groups = || order.chunk_by(|a, b| a.0 == b.0);

    // Each memory is locked once: a second read lock in one thread can wait for a writer that waits for the first
    let mut guards = Vec::with_capacity(order.len());
    for group in groups() {
        let (_, memory, first) = group[0];
        let rw = group.iter().find(|&&(.., i)| writes(i));
        guards.push(match rw {
            Some(&(.., i)) if group.len() > 1 => {
                let Binding { name, .. } = bindings[i];
                return Err(error(format!("the buffer of {name} is also bound to another name")));
            }
            Some(_) => Guard::Write(memory.write()),
            None => {
                debug_assert!(!writes(first));
                Guard::Read(memory.read())
            }
        });
    }

    let mut slots: Vec<Slot> = bound
        .iter()
        .enumerate()
        .map(|(i, bound)| match bound {
            Bound::Constants(words) => Slot::Read(words),
            _ if writes(i) => Slot::Write(&mut []),
            _ => Slot::Read(&[]),
        })
        .collect();
    for (guard, group) in guards.iter_mut().zip(groups()) {
        match guard {
            Guard::Write(words) => slots[group[0].2] = Slot::Write(words),
            Guard::Read(words) => group.iter().for_each(|&(.., i)| slots[i] = Slot::Read(words)),
        }
    }
    (shader.0.dispatch)(Slots::new(slots), threads);
    Ok(())
}

impl ComputeQueue for ComputeQueueCPU {
    fn set_shader(&mut self, shader: &Arc<dyn ComputeShader>) {
        self.record(|queue| {
            let any: Arc<dyn Any + Send + Sync> = shader.clone();
            let shader: Arc<ComputeShaderCPU> =
                any.downcast().map_err(|_| error("the shader is not from a ComputeSystemCPU"))?;
            queue.bound.clear();
            queue.bound.resize(shader.0.bindings.len(), Bound::Nothing);
            queue.shader = Some(shader);
            Ok(())
        });
    }

    fn set_constant_buffer(&mut self, name: &str, buffer: Option<&Arc<dyn ComputeBuffer>>) {
        self.bind(name, buffer, EBindingType::ConstantBuffer);
    }

    fn set_buffer(&mut self, name: &str, buffer: Option<&Arc<dyn ComputeBuffer>>) {
        self.bind(name, buffer, EBindingType::Buffer);
    }

    fn set_rw_buffer(&mut self, name: &str, buffer: Option<&Arc<dyn ComputeBuffer>>) {
        self.bind(name, buffer, EBindingType::RWBuffer);
    }

    fn dispatch(&mut self, thread_groups: [u32; 3]) {
        self.record(|queue| {
            // Taken before the shader runs, so a panic in it leaves the queue without a shader
            let shader = queue.shader.take().ok_or_else(|| error("dispatch without a shader"))?;
            let bound = std::mem::take(&mut queue.bound);
            let mut threads = [0; 3];
            for ((threads, groups), size) in threads.iter_mut().zip(thread_groups).zip(shader.0.group_size) {
                let count = groups.checked_mul(size).filter(|_| groups <= MAX_THREAD_GROUPS);
                *threads = count.ok_or_else(|| error(format!("{groups} groups of {size} threads are too many")))?;
            }
            run(&shader, &bound, Threads(threads))
        });
    }

    fn schedule_readback(&mut self, dst: &Arc<dyn ComputeBuffer>, src: &Arc<dyn ComputeBuffer>) {
        self.record(|_| {
            let (dst, src) = (cpu_buffer(dst)?, cpu_buffer(src)?);
            if dst.buffer_type != EBufferType::ReadbackBuffer || !Arc::ptr_eq(&dst.memory, &src.memory) {
                return Err(error("the destination is not a read-back buffer of the source"));
            }
            Ok(()) // It has the same memory
        });
    }

    fn execute(&mut self) -> Result<(), ComputeError> {
        let Some(error) = self.error.take() else { return Ok(()) };
        self.shader = None;
        self.bound.clear();
        Err(error)
    }

    fn try_wait(&mut self) -> Result<bool, ComputeError> {
        Ok(true)
    }

    fn wait(&mut self) -> Result<(), ComputeError> {
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cpu::{ComputeSystemCPU, CpuShader};
    use crate::{ComputeSystem, create_buffer, create_empty_buffer, read_buffer, write_buffer};
    use std::sync::mpsc;
    use std::time::Duration;

    crate::cpu_shader! {
        struct Add = "Add" [4, 1, 1];
        constant { c = "gC": u32 }
        buffer { a = "gA": [u32; 4], b = "gB": [u32; 4] }
        rw { out = "gOut": [u32; 4] }
        main = add;

        struct Sizes = "Sizes" [2, 3, 4];
        constant {}
        buffer {}
        rw { out = "gOut": [u32; 3] }
        main = sizes;

        struct Panics = "Panics" [1, 1, 1];
        constant {}
        buffer {}
        rw { out = "gOut": u32 }
        main = panics;
    }

    fn add(s: &mut Add, threads: Threads) {
        for i in threads.x() {
            s.out.set(i, [s.a.get(i)[0] + s.b.get(i)[3] + s.c; 4]);
        }
    }

    fn sizes(s: &mut Sizes, threads: Threads) {
        s.out.set(0, threads.0);
    }

    fn panics(s: &mut Panics, _: Threads) {
        s.out.set(0, 1);
        panic!("a shader of a user");
    }

    /// A shader and a buffer of another backend.
    struct Foreign;

    impl ComputeShader for Foreign {
        fn get_group_size(&self) -> [u32; 3] {
            [1; 3]
        }
    }

    impl ComputeBuffer for Foreign {
        fn get_type(&self) -> EBufferType {
            EBufferType::RWBuffer
        }
        fn get_size(&self) -> usize {
            0
        }
        fn get_stride(&self) -> usize {
            1
        }
        fn write_words(&self, _: &[u32]) -> Result<(), ComputeError> {
            Ok(())
        }
        fn read_words(&self) -> Result<Vec<u32>, ComputeError> {
            Ok(Vec::new())
        }
        fn create_read_back_buffer(&self) -> Result<Arc<dyn ComputeBuffer>, ComputeError> {
            Ok(Arc::new(Foreign))
        }
    }

    type Buffer = Arc<dyn ComputeBuffer>;

    struct Test {
        system: ComputeSystemCPU,
        queue: Box<dyn ComputeQueue>,
    }

    impl Test {
        fn new() -> Self {
            let mut system = ComputeSystemCPU::default();
            for shader in [Add::SHADER, Sizes::SHADER, Panics::SHADER] {
                system.register_shader(shader);
            }
            let queue = system.create_compute_queue().unwrap();
            Self { system, queue }
        }

        fn shader(&self, name: &str) -> Arc<dyn ComputeShader> {
            let sizes = [[4, 1, 1], [2, 3, 4], [1, 1, 1], [1, 1, u32::MAX]];
            sizes.iter().find_map(|&size| self.system.create_compute_shader(name, size).ok()).unwrap()
        }

        fn buffer(&self, buffer_type: EBufferType, value: u32) -> Buffer {
            create_buffer(&self.system, buffer_type, &[[value; 4]; 4]).unwrap()
        }

        /// All 4 words of all 4 elements.
        fn read(buffer: &Buffer) -> [u32; 4] {
            let data = read_buffer::<[u32; 4]>(&*buffer.create_read_back_buffer().unwrap()).unwrap();
            std::array::from_fn(|i| {
                assert_eq!(data[i], [data[i][0]; 4], "half an element");
                data[i][0]
            })
        }

        fn add(&mut self, c: Option<&Buffer>, a: Option<&Buffer>, b: Option<&Buffer>, out: Option<&Buffer>) {
            self.queue.set_shader(&self.shader("Add"));
            self.queue.set_constant_buffer("gC", c);
            self.queue.set_buffer("gA", a);
            self.queue.set_buffer("gB", b);
            self.queue.set_rw_buffer("gOut", out);
            self.queue.dispatch([1, 1, 1]);
        }

        fn command_error(&mut self, part: &str) {
            match self.queue.execute() {
                Err(ComputeError::Command(text)) => assert!(text.contains(part), "{text}"),
                other => panic!("{part}: {other:?}"),
            }
            assert_eq!(self.queue.execute(), Ok(()));
        }
    }

    #[test]
    fn shaders_of_the_system() {
        let mut test = Test::new();
        let shader = |name, size| test.system.create_compute_shader(name, size).map(|s| s.get_group_size());
        assert_eq!(shader("Sizes", [2, 3, 4]), Ok([2, 3, 4]));
        assert!(matches!(shader("Sizes", [2, 3, 5]), Err(ComputeError::Shader(_))));
        assert!(matches!(shader("Missing", [1; 3]), Err(ComputeError::Shader(_))));
        test.system.register_shader(CpuShader { name: "Sizes", ..Panics::SHADER });
        assert_eq!(test.shader("Sizes").get_group_size(), [1; 3]);
    }

    #[test]
    fn buffers() {
        let test = Test::new();
        let new = |size, stride, data| test.system.create_compute_buffer(EBufferType::Buffer, size, stride, data);
        for result in
            [new(1, 0, None), new(usize::MAX, 2, None), new(usize::MAX / 2 + 1, 2, None), new(2, 2, Some(&[1]))]
        {
            assert!(matches!(result, Err(ComputeError::Buffer(_))));
        }
        let buffer = new(3, 2, None).unwrap();
        assert_eq!((buffer.get_type(), buffer.get_size(), buffer.get_stride()), (EBufferType::Buffer, 3, 2));

        use EBufferType::*;
        for buffer_type in [UploadBuffer, ReadbackBuffer, ConstantBuffer, Buffer, RWBuffer] {
            let buffer = create_empty_buffer::<u32>(&test.system, buffer_type, 2).unwrap();
            assert_eq!(write_buffer(&*buffer, &[5_u32]).is_ok(), matches!(buffer_type, UploadBuffer | ConstantBuffer));
            assert_eq!(buffer.read_words().is_ok(), buffer_type == ReadbackBuffer);
            let readback = buffer.create_read_back_buffer().unwrap();
            assert_eq!((readback.get_type(), readback.get_size(), readback.get_stride()), (ReadbackBuffer, 2, 1));
            let first = if matches!(buffer_type, UploadBuffer | ConstantBuffer) { 5 } else { 0 };
            assert_eq!(readback.read_words().unwrap(), [first, 0]);
        }
        let buffer = create_empty_buffer::<u32>(&test.system, UploadBuffer, 2).unwrap();
        assert!(matches!(write_buffer(&*buffer, &[1_u32, 2, 3]), Err(ComputeError::Buffer(_))));
        write_buffer(&*buffer, &[1_u32, 2]).unwrap();
        write_buffer(&*buffer, &[3_u32]).unwrap();
        assert_eq!(buffer.create_read_back_buffer().unwrap().read_words().unwrap(), [3, 2]);
    }

    #[test]
    fn dispatches() {
        use EBufferType::*;
        let mut test = Test::new();
        let (a, b) = (test.buffer(UploadBuffer, 1), test.buffer(Buffer, 20));
        let (rw, out) = (test.buffer(RWBuffer, 300), test.buffer(RWBuffer, 0));
        let c = create_buffer(&test.system, ConstantBuffer, &[4000_u32]).unwrap();

        test.add(Some(&c), Some(&a), Some(&b), Some(&out));
        assert_eq!(Test::read(&out), [4021; 4]);
        // Buffers that are not set read zeros, also after a dispatch that had them
        test.add(None, None, Some(&rw), Some(&out));
        assert_eq!(Test::read(&out), [300; 4]);
        // No output: the shader writes nothing
        test.add(None, Some(&a), None, None);
        // Two names that only read one buffer
        test.add(None, Some(&a), Some(&a), Some(&out));
        assert_eq!(Test::read(&out), [2; 4]);

        // A constant buffer is copied when it is set, the others are read at the dispatch
        test.queue.set_shader(&test.shader("Add"));
        test.queue.set_constant_buffer("gC", Some(&c));
        test.queue.set_buffer("gA", Some(&a));
        test.queue.set_rw_buffer("gOut", Some(&out));
        write_buffer(&*c, &[5000_u32]).unwrap();
        write_buffer(&*a, &[[7_u32; 4]; 4]).unwrap();
        test.queue.dispatch([1, 1, 1]);
        assert_eq!(Test::read(&out), [4007; 4]);
        test.add(Some(&c), Some(&a), None, Some(&out));
        assert_eq!(Test::read(&out), [5007; 4]);

        // The last buffer of a name counts, and a second `set_shader` forgets the buffers
        test.queue.set_shader(&test.shader("Add"));
        test.queue.set_buffer("gA", Some(&b));
        test.queue.set_buffer("gA", Some(&a));
        test.queue.set_rw_buffer("gOut", Some(&out));
        test.queue.dispatch([1, 1, 1]);
        assert_eq!(Test::read(&out), [7; 4]);
        test.queue.set_shader(&test.shader("Add"));
        test.queue.set_buffer("gA", Some(&a));
        test.queue.set_shader(&test.shader("Add"));
        test.queue.set_rw_buffer("gOut", Some(&out));
        test.queue.dispatch([1, 1, 1]);
        assert_eq!(Test::read(&out), [0; 4]);

        // The queue keeps what the caller drops
        test.queue.set_shader(&test.shader("Add"));
        test.queue.set_buffer("gA", Some(&test.buffer(Buffer, 9)));
        test.queue.set_rw_buffer("gOut", Some(&out));
        test.queue.dispatch([1, 1, 1]);
        assert_eq!(Test::read(&out), [9; 4]);

        // The number of threads in each direction
        let threads = create_empty_buffer::<[u32; 3]>(&test.system, RWBuffer, 1).unwrap();
        for (groups, expected) in [([5, 6, 7], [10, 18, 28]), ([MAX_THREAD_GROUPS, 0, 1], [131070, 0, 4])] {
            test.queue.set_shader(&test.shader("Sizes"));
            test.queue.set_rw_buffer("gOut", Some(&threads));
            test.queue.dispatch(groups);
            assert_eq!(read_buffer::<[u32; 3]>(&*threads.create_read_back_buffer().unwrap()).unwrap(), [expected]);
        }
        assert_eq!(test.queue.execute_and_wait(), Ok(()));
        assert_eq!(test.queue.try_wait(), Ok(true));
    }

    #[test]
    fn errors_of_a_queue() {
        use EBufferType::*;
        let mut test = Test::new();
        let types = [UploadBuffer, ReadbackBuffer, ConstantBuffer, Buffer, RWBuffer];
        let buffers = types.map(|t| test.buffer(t, 1));
        let [upload, readback, constant, buffer, rw] = &buffers;
        let foreign: self::Buffer = Arc::new(Foreign);
        let shader = test.shader("Add");

        // `None` is ignored, also without a shader
        test.queue.set_constant_buffer("gC", None);
        test.queue.set_buffer("gX", None);
        test.queue.set_rw_buffer("gOut", None);
        assert_eq!(test.queue.execute(), Ok(()));

        test.queue.set_buffer("gA", Some(buffer));
        test.command_error("before the shader");
        test.queue.dispatch([1, 1, 1]);
        test.command_error("without a shader");
        test.add(None, None, None, None);
        test.queue.dispatch([1, 1, 1]);
        test.command_error("without a shader");
        test.queue.set_shader(&(Arc::new(Foreign) as Arc<dyn ComputeShader>));
        test.command_error("shader is not from");

        // Each setter takes its own names and types of buffers
        for (name, buffer) in types.iter().zip(&buffers) {
            for (binding, fits) in [
                ("gC", *name == ConstantBuffer),
                ("gA", matches!(name, UploadBuffer | Buffer | RWBuffer)),
                ("gOut", *name == RWBuffer),
            ] {
                test.queue.set_shader(&shader);
                match binding {
                    "gC" => test.queue.set_constant_buffer(binding, Some(buffer)),
                    "gA" => test.queue.set_buffer(binding, Some(buffer)),
                    _ => test.queue.set_rw_buffer(binding, Some(buffer)),
                }
                assert_eq!(test.queue.execute().is_ok(), fits, "{binding} {name:?}");
            }
        }
        for name in ["gC", "gOut", "gX"] {
            test.queue.set_shader(&shader);
            test.queue.set_buffer(name, Some(rw));
            test.command_error("has no Buffer");
        }
        test.queue.set_shader(&shader);
        test.queue.set_rw_buffer("gA", Some(rw));
        test.command_error("has no RWBuffer");
        test.queue.set_shader(&shader);
        test.queue.set_constant_buffer("gA", Some(constant));
        test.command_error("has no ConstantBuffer");
        test.add(None, Some(&foreign), None, None);
        test.command_error("buffer is not from");

        // One buffer to write and with another name
        for (a, b) in [(Some(rw), None), (None, Some(rw)), (Some(rw), Some(rw))] {
            test.add(None, a, b, Some(rw));
            test.command_error("gOut is also bound");
        }
        assert_eq!(Test::read(rw), [1; 4]);

        for groups in [[MAX_THREAD_GROUPS + 1, 1, 1], [1, MAX_THREAD_GROUPS + 1, 1], [1, 1, MAX_THREAD_GROUPS + 1]] {
            test.queue.set_shader(&shader);
            test.queue.dispatch(groups);
            test.command_error("too many");
        }
        test.system.register_shader(CpuShader { name: "Huge", group_size: [1, 1, u32::MAX], ..Panics::SHADER });
        test.queue.set_shader(&test.shader("Huge"));
        test.queue.dispatch([1, 1, 2]);
        test.command_error("too many");

        let destination = rw.create_read_back_buffer().unwrap();
        let other = upload.create_read_back_buffer().unwrap();
        for (dst, src) in [(&other, rw), (rw, rw), (readback, rw), (&foreign, rw), (&destination, &foreign)] {
            test.queue.schedule_readback(dst, src);
            assert!(test.queue.execute().is_err());
        }
        test.queue.schedule_readback(&destination, rw);
        assert_eq!(test.queue.execute(), Ok(()));

        // The first error is kept, and no command after it runs
        let out = test.buffer(RWBuffer, 0);
        test.queue.set_shader(&shader);
        test.queue.set_buffer("first", Some(buffer));
        test.queue.set_buffer("second", Some(buffer));
        test.queue.dispatch([MAX_THREAD_GROUPS + 1, 1, 1]);
        test.add(None, Some(buffer), None, Some(&out));
        test.queue.schedule_readback(rw, rw);
        assert!(test.queue.wait().is_ok());
        test.command_error("first");
        assert_eq!(Test::read(&out), [0; 4]);
        // Nothing is left of the commands before the error
        test.queue.set_shader(&shader);
        test.queue.set_buffer("gX", Some(buffer));
        assert!(test.queue.execute().is_err());
        test.queue.dispatch([1, 1, 1]);
        test.command_error("without a shader");
        test.add(None, Some(buffer), None, Some(&out));
        assert_eq!(test.queue.execute(), Ok(()));
        assert_eq!(Test::read(&out), [1; 4]);
    }

    #[test]
    fn a_shader_that_panics() {
        let mut test = Test::new();
        let out = test.buffer(EBufferType::RWBuffer, 0);
        test.queue.set_shader(&test.shader("Panics"));
        test.queue.set_rw_buffer("gOut", Some(&out));
        let panic = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| test.queue.dispatch([1, 1, 1])));
        assert!(panic.is_err());
        test.queue.dispatch([1, 1, 1]);
        test.command_error("without a shader");
        // The written words stay, and the buffer works
        let words = out.create_read_back_buffer().unwrap().read_words().unwrap();
        assert_eq!(words[..2], [1, 0]);
        test.add(None, None, None, Some(&out));
        assert_eq!(test.queue.execute(), Ok(()));
        assert_eq!(Test::read(&out), [0; 4]);
    }

    /// Two queues use two buffers in opposite order, and a third thread writes a buffer that both read twice.
    #[test]
    fn threads_share_buffers() {
        const ROUNDS: u32 = 20_000;
        let test = Test::new();
        let x = test.buffer(EBufferType::RWBuffer, 0);
        let y = test.buffer(EBufferType::RWBuffer, 0);
        let shared = test.buffer(EBufferType::UploadBuffer, 0);
        let (done, wait) = mpsc::channel();
        for (from, to) in [(x.clone(), y.clone()), (y.clone(), x.clone())] {
            let (shared, done) = (shared.clone(), done.clone());
            std::thread::spawn(move || {
                let mut test = Test::new();
                for _ in 0..ROUNDS {
                    test.add(None, Some(&from), Some(&shared), Some(&to));
                    test.add(None, Some(&shared), Some(&shared), None);
                    Test::read(&to);
                }
                done.send(test.queue.execute()).unwrap();
            });
        }
        std::thread::spawn(move || {
            for i in 0..ROUNDS {
                write_buffer(&*shared, &[[i % 2; 4]; 4]).unwrap();
                Test::read(&shared);
            }
            done.send(Ok(())).unwrap();
        });
        for _ in 0..3 {
            assert_eq!(wait.recv_timeout(Duration::from_secs(30)).expect("deadlock"), Ok(()));
        }
    }
}
