// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

/// Adds the last element of `heap` to the max-heap that the other elements form.
/// `less` returns true when its first argument is smaller than the second.
// `proofs/lean/Sorting.lean` is a model of this code: change both.
pub fn binary_heap_push<T>(heap: &mut [T], less: impl Fn(&T, &T) -> bool) {
    let mut current = heap.len().saturating_sub(1);
    while current > 0 {
        let parent = (current - 1) >> 1;
        if !less(&heap[parent], &heap[current]) {
            break;
        }
        heap.swap(parent, current);
        current = parent;
    }
}

/// Moves the largest element of the max-heap `heap` to the end; the other elements are a heap again.
/// `less` returns true when its first argument is smaller than the second.
pub fn binary_heap_pop<T>(heap: &mut [T], less: impl Fn(&T, &T) -> bool) {
    debug_assert!(!heap.is_empty());
    let count = heap.len() - 1;
    heap.swap(0, count);

    let mut current = 0;
    loop {
        let mut largest = current;
        for child in [2 * current + 1, 2 * current + 2] {
            if child < count && less(&heap[largest], &heap[child]) {
                largest = child;
            }
        }
        if largest == current {
            break;
        }
        heap.swap(current, largest);
        current = largest;
    }
}
