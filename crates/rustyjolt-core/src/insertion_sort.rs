// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

/// Sorts `elements` with the comparisons of C++. `less` returns true when its first argument goes before the second.
// `proofs/lean/Sorting.lean` is a model of this code: change both.
pub fn insertion_sort<T>(elements: &mut [T], less: impl Fn(&T, &T) -> bool) {
    for i in 1..elements.len() {
        let x = &elements[i];
        // The first element is compared first, so the search below stops before it
        let mut j = i;
        if less(x, &elements[0]) {
            j = 0;
        } else {
            while less(x, &elements[j - 1]) {
                j -= 1;
            }
        }
        elements[j..=i].rotate_right(1);
    }
}
