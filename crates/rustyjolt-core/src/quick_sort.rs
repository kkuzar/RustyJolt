// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::insertion_sort;

/// Moves the median of three elements to `middle`.
// `proofs/lean/Sorting.lean` is a model of this code: change both.
fn median_of_three<T>(e: &mut [T], first: usize, middle: usize, last: usize, less: impl Fn(&T, &T) -> bool) {
    debug_assert!(first != middle && middle != last);
    for (a, b) in [(first, middle), (first, last), (middle, last)] {
        if less(&e[b], &e[a]) {
            e.swap(a, b);
        }
    }
}

/// Moves the median of nine elements to `middle`.
fn ninther<T>(e: &mut [T], middle: usize, less: impl Fn(&T, &T) -> bool + Copy) {
    let last = e.len() - 1;
    let diff = last >> 3;
    median_of_three(e, 0, diff, 2 * diff, less);
    median_of_three(e, middle - diff, middle, middle + diff, less);
    median_of_three(e, last - 2 * diff, last - diff, last, less);
    median_of_three(e, diff, middle, last - diff, less);
}

/// Sorts `elements` with the comparisons and swaps of C++, so that equal elements end in the same order.
/// `less` returns true when its first argument goes before the second; it must return false for equal arguments.
pub fn quick_sort<T: Clone>(mut elements: &mut [T], less: impl Fn(&T, &T) -> bool + Copy) {
    // Each step calls itself for the smaller part only, so the recursion depth is at most log2(n)
    while elements.len() > 32 {
        let middle = (elements.len() - 1) >> 1;
        ninther(elements, middle, less);
        let pivot = elements[middle].clone();

        // Hoare's partition scheme
        let mut i = 0;
        let mut j = elements.len();
        loop {
            while less(&elements[i], &pivot) {
                i += 1;
            }
            j -= 1;
            while less(&pivot, &elements[j]) {
                j -= 1;
            }
            if i >= j {
                break;
            }
            elements.swap(i, j);
            i += 1;
        }

        let (left, right) = elements.split_at_mut(j + 1);
        let (small, large) = if left.len() < right.len() { (left, right) } else { (right, left) };
        quick_sort(small, less);
        elements = large;
    }
    insertion_sort(elements, less);
}
