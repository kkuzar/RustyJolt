// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_core::*;
use rustyjolt_testkit::Random;

// CPP: BinaryHeapTest::TestBinaryHeap
#[test]
fn test_binary_heap() {
    // Add some numbers
    let mut array: Vec<usize> = (0..1000).collect();

    // Ensure we have some duplicates
    array.extend((0..1000).step_by(10));

    // Shuffle the array. The order of `std::shuffle` depends on the library.
    let mut random = Random::new(123);
    for i in (1..array.len()).rev() {
        array.swap(i, random.bits() as usize % (i + 1));
    }

    // Add the numbers to the heap
    let mut heap = Vec::new();
    for i in array {
        heap.push(i);
        binary_heap_push(&mut heap, |a, b| a < b);
    }

    // Check that the heap is sorted
    let mut last = usize::MAX;
    let mut seen = [0; 1000];
    while !heap.is_empty() {
        binary_heap_pop(&mut heap, |a, b| a < b);
        let current = heap[heap.len() - 1];
        seen[current] += 1;
        assert!(seen[current] <= if current.is_multiple_of(10) { 2 } else { 1 });
        heap.pop();
        assert!(current <= last);
        last = current;
    }
}
