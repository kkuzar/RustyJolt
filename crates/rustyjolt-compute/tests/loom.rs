// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Model check of the locks of the CPU backend.
//! `RUSTFLAGS="--cfg loom" cargo test --profile loom -p rustyjolt-compute --test loom`
#![cfg(loom)]

use loom::{model, thread};
use rustyjolt_compute::cpu::{ComputeSystemCPU, Threads};
use rustyjolt_compute::{ComputeSystem, EBufferType, cpu_shader, create_buffer, read_buffer};
use std::sync::Arc;

cpu_shader! {
    struct Next = "Next" [2, 1, 1];
    constant {}
    buffer { input = "gInput": u32 }
    rw { output = "gOutput": u32 }
    main = next;
}

fn next(s: &mut Next, threads: Threads) {
    assert_eq!(s.input.get(0), s.input.get(1), "half a dispatch");
    for i in threads.x() {
        s.output.set(i, s.input.get(i) + 1);
    }
}

/// Two queues use the same two buffers in opposite order: they never deadlock, and one dispatch runs after the other.
#[test]
fn queues_in_opposite_order() {
    model(|| {
        let mut system = ComputeSystemCPU::default();
        system.register_shader(Next::SHADER);
        let system = Arc::new(system);
        let buffers = [(); 2].map(|()| create_buffer(&*system, EBufferType::RWBuffer, &[0_u32; 2]).unwrap());
        let [x, y] = buffers.clone();
        let queues = [(x.clone(), y.clone()), (y, x)].map(|(from, to)| {
            let system = system.clone();
            thread::spawn(move || {
                let mut queue = system.create_compute_queue().unwrap();
                queue.set_shader(&system.create_compute_shader("Next", [2, 1, 1]).unwrap());
                queue.set_buffer("gInput", Some(&from));
                queue.set_rw_buffer("gOutput", Some(&to));
                queue.dispatch([1, 1, 1]);
                queue.execute_and_wait().unwrap();
            })
        });
        queues.into_iter().for_each(|queue| queue.join().unwrap());
        let values = buffers.map(|b| read_buffer::<u32>(&*b.create_read_back_buffer().unwrap()).unwrap());
        assert!(values == [[2, 2], [1, 1]] || values == [[1, 1], [2, 2]], "{values:?}");
    });
}
