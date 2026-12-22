// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `Array` is `Vec` in Rust. A Rust move copies the bytes and does not run a destructor for the old place, so the
//! numbers of move constructors of C++, and of the destructors that belong to them, are 0 here.

#![allow(clippy::useless_vec, clippy::vec_init_then_push, clippy::vec_resize_to_zero, clippy::nonminimal_bool)]

use std::cell::Cell;
use std::mem::{swap, take};

thread_local! {
    static CONSTRUCTORS: Cell<usize> = const { Cell::new(0) };
    static COPY_CONSTRUCTORS: Cell<usize> = const { Cell::new(0) };
    static DESTRUCTORS: Cell<usize> = const { Cell::new(0) };
}

/// Counts how often values are made, copied and destroyed.
struct NonTriv {
    value: i32,
}

impl NonTriv {
    fn new(value: i32) -> Self {
        CONSTRUCTORS.set(CONSTRUCTORS.get() + 1);
        Self { value }
    }
}

impl Default for NonTriv {
    fn default() -> Self {
        Self::new(0)
    }
}

impl Clone for NonTriv {
    fn clone(&self) -> Self {
        COPY_CONSTRUCTORS.set(COPY_CONSTRUCTORS.get() + 1);
        Self { value: self.value }
    }
}

impl Drop for NonTriv {
    fn drop(&mut self) {
        DESTRUCTORS.set(DESTRUCTORS.get() + 1);
    }
}

fn reset() {
    CONSTRUCTORS.set(0);
    COPY_CONSTRUCTORS.set(0);
    DESTRUCTORS.set(0);
}

#[track_caller]
fn assert_counts(constructors: usize, copy_constructors: usize, destructors: usize) {
    let counts = [&CONSTRUCTORS, &COPY_CONSTRUCTORS, &DESTRUCTORS].map(|counter| counter.get());
    assert_eq!(counts, [constructors, copy_constructors, destructors]);
}

// CPP: ArrayTest::TestConstructLength
#[test]
fn test_construct_length() {
    let arr = vec![0; 55];
    assert_eq!(arr.len(), 55);
}

// CPP: ArrayTest::TestConstructLengthNonTriv
#[test]
fn test_construct_length_non_triv() {
    reset();
    let arr: Vec<NonTriv> = std::iter::repeat_with(NonTriv::default).take(55).collect();
    assert_eq!(arr.len(), 55);
    assert_counts(55, 0, 0);
}

// CPP: ArrayTest::TestConstructValue
#[test]
fn test_construct_value() {
    let arr = vec![55; 5];
    assert_eq!(arr.len(), 5);
    for i in 0..5 {
        assert_eq!(arr[i], 55);
    }
}

// CPP: ArrayTest::TestConstructValueNonTriv
#[test]
fn test_construct_value_non_triv() {
    let v = NonTriv::new(55);
    reset();
    let arr = vec![v.clone(); 5];
    assert_eq!(arr.len(), 5);
    for i in 0..5 {
        assert_eq!(arr[i].value, 55);
    }
    assert_counts(0, 5, 0);
}

// CPP: ArrayTest::TestConstructIterator
#[test]
fn test_construct_iterator() {
    let values = [1, 2, 3];
    let arr = values.to_vec();
    assert_eq!(arr.len(), 3);
    assert_eq!(arr[0], 1);
    assert_eq!(arr[1], 2);
    assert_eq!(arr[2], 3);
}

// CPP: ArrayTest::TestConstructIteratorNonTriv
#[test]
fn test_construct_iterator_non_triv() {
    let values = [NonTriv::new(1), NonTriv::new(2), NonTriv::new(3)];
    reset();
    let arr = values.to_vec();
    assert_eq!(arr.len(), 3);
    assert_eq!(arr[0].value, 1);
    assert_eq!(arr[1].value, 2);
    assert_eq!(arr[2].value, 3);
    assert_counts(0, 3, 0);
}

// CPP: ArrayTest::TestConstructInitializerList
#[test]
fn test_construct_initializer_list() {
    let arr = vec![1, 2, 3];
    assert_eq!(arr.len(), 3);
    assert_eq!(arr[0], 1);
    assert_eq!(arr[1], 2);
    assert_eq!(arr[2], 3);
}

// CPP: ArrayTest::TestConstructInitializerListNonTriv
#[test]
fn test_construct_initializer_list_non_triv() {
    reset();
    let arr = [NonTriv::new(1), NonTriv::new(2), NonTriv::new(3)].to_vec();
    assert_eq!(arr.len(), 3);
    assert_eq!(arr[0].value, 1);
    assert_eq!(arr[1].value, 2);
    assert_eq!(arr[2].value, 3);
    assert_counts(3, 3, 3); // The constructors and destructors are for the list
}

// CPP: ArrayTest::TestConstructFromArray
#[test]
fn test_construct_from_array() {
    let arr = vec![1, 2, 3];
    let arr2 = arr.clone();
    assert_eq!(arr2.len(), 3);
    assert_eq!(arr2[0], 1);
    assert_eq!(arr2[1], 2);
    assert_eq!(arr2[2], 3);
}

// CPP: ArrayTest::TestConstructFromArrayNonTriv
#[test]
fn test_construct_from_array_non_triv() {
    let arr = vec![NonTriv::new(1), NonTriv::new(2), NonTriv::new(3)];
    reset();
    let arr2 = arr.clone();
    assert_eq!(arr2.len(), 3);
    assert_eq!(arr2[0].value, 1);
    assert_eq!(arr2[1].value, 2);
    assert_eq!(arr2[2].value, 3);
    assert_counts(0, 3, 0);
}

// CPP: ArrayTest::TestMoveFromArray
#[test]
fn test_move_from_array() {
    let mut arr = vec![1, 2, 3];
    let arr2 = take(&mut arr);
    assert_eq!(arr2.len(), 3);
    assert_eq!(arr2[0], 1);
    assert_eq!(arr2[1], 2);
    assert_eq!(arr2[2], 3);
    assert_eq!(arr.len(), 0);
    assert_eq!(arr.capacity(), 0);
}

// CPP: ArrayTest::TestMoveFromArrayNonTriv
#[test]
fn test_move_from_array_non_triv() {
    let mut arr = vec![NonTriv::new(1), NonTriv::new(2), NonTriv::new(3)];
    reset();
    let arr2 = take(&mut arr); // This just moves the pointer so should not call any constructors/destructors etc.
    assert_eq!(arr2.len(), 3);
    assert_eq!(arr2[0].value, 1);
    assert_eq!(arr2[1].value, 2);
    assert_eq!(arr2[2].value, 3);
    assert_eq!(arr.len(), 0);
    assert_eq!(arr.capacity(), 0);
    assert_counts(0, 0, 0);
}

// CPP: ArrayTest::TestClear
#[test]
fn test_clear() {
    let mut arr = vec![1, 2, 3];
    assert_eq!(arr.len(), 3);
    arr.clear();
    assert_eq!(arr.len(), 0);
}

// CPP: ArrayTest::TestClearNonTriv
#[test]
fn test_clear_non_triv() {
    reset();
    let mut arr = [NonTriv::new(1), NonTriv::new(2), NonTriv::new(3)].to_vec();
    assert_eq!(arr.len(), 3);
    assert_counts(3, 3, 3); // The constructors and destructors are for the list
    reset();
    arr.clear();
    assert_eq!(arr.len(), 0);
    assert_counts(0, 0, 3);
}

// CPP: ArrayTest::TestPushBack
#[test]
fn test_push_back() {
    let mut arr = Vec::new();
    assert_eq!(arr.len(), 0);
    assert_eq!(arr.capacity(), 0);

    arr.push(1);
    assert_eq!(arr.len(), 1);
    assert_eq!(arr[0], 1);

    arr.push(2);
    assert_eq!(arr.len(), 2);
    assert_eq!(arr[0], 1);
    assert_eq!(arr[1], 2);

    arr.pop();
    assert_eq!(arr.len(), 1);

    arr.pop();
    assert_eq!(arr.len(), 0);
    assert!(arr.is_empty());
}

// CPP: ArrayTest::TestPushBackNonTriv
#[test]
fn test_push_back_non_triv() {
    let v1 = NonTriv::new(1);
    let v2 = NonTriv::new(2);

    reset();
    let mut arr = Vec::new();
    assert_eq!(arr.len(), 0);
    assert_eq!(arr.capacity(), 0);
    assert_counts(0, 0, 0);

    reset();
    arr.push(v1.clone());
    assert_eq!(arr.len(), 1);
    assert_eq!(arr[0].value, 1);
    assert_counts(0, 1, 0);

    reset();
    arr.push(v2.clone());
    assert_eq!(arr.len(), 2);
    assert_eq!(arr[0].value, 1);
    assert_eq!(arr[1].value, 2);
    assert_counts(0, 1, 0);

    reset();
    arr.pop();
    assert_eq!(arr.len(), 1);
    assert_counts(0, 0, 1);

    reset();
    arr.pop();
    assert_eq!(arr.len(), 0);
    assert!(arr.is_empty());
    assert_counts(0, 0, 1);
}

// CPP: ArrayTest::TestPushBackMove
#[test]
fn test_push_back_move() {
    let mut arr = Vec::new();
    let mut arr2 = vec![1, 2, 3];
    arr.push(take(&mut arr2));
    assert_eq!(arr2.len(), 0);
    assert_eq!(arr[0], [1, 2, 3]);
}

// CPP: ArrayTest::TestEmplaceBack
#[test]
fn test_emplace_back() {
    struct Test {
        a: i32,
        b: i32,
    }

    let mut arr = Vec::new();
    arr.push(Test { a: 1, b: 2 });
    assert_eq!(arr.len(), 1);
    assert_eq!(arr[0].a, 1);
    assert_eq!(arr[0].b, 2);
}

// CPP: ArrayTest::TestReserve
#[test]
fn test_reserve() {
    let mut arr = Vec::<i32>::new();
    assert_eq!(arr.capacity(), 0);

    arr.reserve_exact(123);
    assert_eq!(arr.len(), 0);
    assert_eq!(arr.capacity(), 123);

    arr.reserve_exact(456);
    assert_eq!(arr.len(), 0);
    assert_eq!(arr.capacity(), 456);
}

// CPP: ArrayTest::TestReserveNonTriv
#[test]
fn test_reserve_non_triv() {
    reset();

    let mut arr = Vec::<NonTriv>::new();
    assert_eq!(arr.capacity(), 0);

    arr.reserve_exact(123);
    assert_eq!(arr.len(), 0);
    assert_eq!(arr.capacity(), 123);

    arr.reserve_exact(456);
    assert_eq!(arr.len(), 0);
    assert_eq!(arr.capacity(), 456);

    assert_counts(0, 0, 0);
}

// CPP: ArrayTest::TestResize
#[test]
fn test_resize() {
    // An empty `Vec` has no memory, but its pointer is not null
    let mut arr = Vec::new();
    assert_eq!(arr.len(), 0);
    assert_eq!(arr.capacity(), 0);

    arr.resize(0, 0);
    assert_eq!(arr.len(), 0);
    assert_eq!(arr.capacity(), 0);

    arr.resize(123, 0);
    assert_eq!(arr.len(), 123);
    assert_eq!(arr.capacity(), 123);
    for i in 0..123 {
        arr[i] = i;
    }

    arr.resize(456, 0);
    assert_eq!(arr.len(), 456);
    assert_eq!(arr.capacity(), 456);
    for i in 0..123 {
        assert_eq!(arr[i], i);
    }

    arr.resize(10, 0);
    assert_eq!(arr.len(), 10);
    assert!(arr.capacity() >= 10);
}

// CPP: ArrayTest::TestResizeNonTriv
#[test]
fn test_resize_non_triv() {
    reset();
    let mut arr = Vec::new();
    assert_eq!(arr.len(), 0);
    assert_eq!(arr.capacity(), 0);
    assert_counts(0, 0, 0);

    reset();
    arr.resize_with(123, NonTriv::default);
    assert_eq!(arr.len(), 123);
    assert_eq!(arr.capacity(), 123);
    assert_counts(123, 0, 0);
    for i in 0..123 {
        arr[i] = NonTriv::new(i as i32);
    }

    reset();
    arr.resize_with(456, NonTriv::default);
    assert_eq!(arr.len(), 456);
    assert_eq!(arr.capacity(), 456);
    for i in 0..123 {
        assert_eq!(arr[i].value, i as i32);
    }
    assert_counts(456 - 123, 0, 0);

    reset();
    arr.resize_with(10, NonTriv::default);
    assert_eq!(arr.len(), 10);
    assert!(arr.capacity() >= 10);
    assert_counts(0, 0, 456 - 10);
}

// CPP: ArrayTest::TestResizeWithValue
#[test]
fn test_resize_with_value() {
    let mut arr = Vec::new();
    arr.resize(10, 55);
    assert_eq!(arr.len(), 10);
    assert_eq!(arr.capacity(), 10);
    for i in 0..10 {
        assert_eq!(arr[i], 55);
    }
}

// CPP: ArrayTest::TestResizeWithValueNonTriv
#[test]
fn test_resize_with_value_non_triv() {
    let v = NonTriv::new(55);
    let mut arr = Vec::new();
    reset();
    arr.resize(10, v.clone());
    assert_eq!(arr.len(), 10);
    assert_eq!(arr.capacity(), 10);
    for i in 0..10 {
        assert_eq!(arr[i].value, 55);
    }
    assert_counts(0, 10, 0);
}

// CPP: ArrayTest::TestShrinkToFit
#[test]
fn test_shrink_to_fit() {
    let mut arr = Vec::new();
    for i in 0..5 {
        arr.push(i);
    }
    assert!(arr.capacity() > 5);
    assert_eq!(arr.len(), 5);

    arr.shrink_to_fit();
    assert_eq!(arr.capacity(), 5);
    assert_eq!(arr.len(), 5);
    for i in 0..5 {
        assert_eq!(arr[i], i);
    }

    arr.clear();
    assert_eq!(arr.capacity(), 5);
    assert_eq!(arr.len(), 0);

    // An empty `Vec` has no memory, but its pointer is not null
    arr.shrink_to_fit();
    assert_eq!(arr.capacity(), 0);
}

// CPP: ArrayTest::TestShrinkToFitNonTriv
#[test]
fn test_shrink_to_fit_non_triv() {
    let mut arr = Vec::new();
    for i in 0..5 {
        arr.push(NonTriv::new(i));
    }
    assert!(arr.capacity() > 5);
    assert_eq!(arr.len(), 5);

    reset();
    arr.shrink_to_fit();
    assert_eq!(arr.capacity(), 5);
    assert_eq!(arr.len(), 5);
    for i in 0..5 {
        assert_eq!(arr[i].value, i as i32);
    }
    assert_counts(0, 0, 0);
}

// CPP: ArrayTest::TestAssignIterator
#[test]
fn test_assign_iterator() {
    let values = [1, 2, 3];

    let mut arr = vec![4, 5, 6];
    arr.splice(.., values);
    assert_eq!(arr.len(), 3);
    assert_eq!(arr[0], 1);
    assert_eq!(arr[1], 2);
    assert_eq!(arr[2], 3);
}

// CPP: ArrayTest::TestAssignInitializerList
#[test]
fn test_assign_initializer_list() {
    let mut arr = vec![4, 5, 6];
    arr.splice(.., [1, 2, 3]);
    assert_eq!(arr.len(), 3);
    assert_eq!(arr[0], 1);
    assert_eq!(arr[1], 2);
    assert_eq!(arr[2], 3);
}

// CPP: ArrayTest::TestSwap
#[test]
fn test_swap() {
    let mut arr = vec![1, 2, 3];
    let mut arr2 = vec![4, 5, 6];
    swap(&mut arr, &mut arr2);
    assert_eq!(arr, [4, 5, 6]);
    assert_eq!(arr2, [1, 2, 3]);
}

// CPP: ArrayTest::TestInsertBegin
#[test]
fn test_insert_begin() {
    let mut arr = vec![1, 2, 3];
    arr.insert(0, 4);
    assert_eq!(arr, [4, 1, 2, 3]);
}

// CPP: ArrayTest::TestInsertMid
#[test]
fn test_insert_mid() {
    let mut arr = vec![1, 2, 3];
    arr.insert(1, 4);
    assert_eq!(arr, [1, 4, 2, 3]);
}

// CPP: ArrayTest::TestInsertEnd
#[test]
fn test_insert_end() {
    let mut arr = vec![1, 2, 3];
    arr.insert(3, 4);
    assert_eq!(arr, [1, 2, 3, 4]);
}

// CPP: ArrayTest::TestInsertMultipleBegin
#[test]
fn test_insert_multiple_begin() {
    let values_to_insert = vec![4, 5, 6, 7];
    let mut arr = vec![1, 2, 3];
    arr.splice(0..0, values_to_insert);
    assert_eq!(arr, [4, 5, 6, 7, 1, 2, 3]);
}

// CPP: ArrayTest::TestInsertMultipleMid
#[test]
fn test_insert_multiple_mid() {
    let values_to_insert = vec![4, 5, 6, 7];
    let mut arr = vec![1, 2, 3];
    arr.splice(1..1, values_to_insert);
    assert_eq!(arr, [1, 4, 5, 6, 7, 2, 3]);
}

// CPP: ArrayTest::TestInsertMultipleEnd
#[test]
fn test_insert_multiple_end() {
    let values_to_insert = vec![4, 5, 6, 7];
    let mut arr = vec![1, 2, 3];
    arr.splice(3..3, values_to_insert);
    assert_eq!(arr, [1, 2, 3, 4, 5, 6, 7]);
}

// CPP: ArrayTest::TestFrontBack
#[test]
fn test_front_back() {
    let arr = vec![1, 2, 3];
    assert_eq!(arr.first(), Some(&1));
    assert_eq!(arr.last(), Some(&3));
}

// CPP: ArrayTest::TestAssign
#[test]
fn test_assign() {
    // C++ also assigns an array to itself; Rust cannot express that
    let mut arr = vec![1, 2, 3];
    let arr2 = vec![4, 5, 6];
    arr.clone_from(&arr2);
    assert_eq!(arr, [4, 5, 6]);
    arr = vec![7, 8, 9];
    assert_eq!(arr, [7, 8, 9]);
}

// CPP: ArrayTest::TestAssignMove
#[test]
fn test_assign_move() {
    let mut arr = vec![1, 2, 3];
    let mut arr2 = vec![4, 5, 6];
    assert_eq!(arr, [1, 2, 3]);
    arr = take(&mut arr2);
    assert_eq!(arr, [4, 5, 6]);
    assert!(arr2.is_empty());
}

// CPP: ArrayTest::TestEraseBegin
#[test]
fn test_erase_begin() {
    let mut arr = vec![1, 2, 3];
    arr.remove(0);
    assert_eq!(arr, [2, 3]);
}

// CPP: ArrayTest::TestEraseMid
#[test]
fn test_erase_mid() {
    let mut arr = vec![1, 2, 3];
    arr.remove(1);
    assert_eq!(arr, [1, 3]);
}

// CPP: ArrayTest::TestEraseEnd
#[test]
fn test_erase_end() {
    let mut arr = vec![1, 2, 3];
    arr.remove(2);
    assert_eq!(arr, [1, 2]);
}

// CPP: ArrayTest::TestEraseMultipleBegin
#[test]
fn test_erase_multiple_begin() {
    let mut arr = vec![1, 2, 3, 4, 5];
    arr.drain(0..2);
    assert_eq!(arr, [3, 4, 5]);
}

// CPP: ArrayTest::TestEraseMultipleMid
#[test]
fn test_erase_multiple_mid() {
    let mut arr = vec![1, 2, 3, 4, 5];
    arr.drain(2..4);
    assert_eq!(arr, [1, 2, 5]);
}

// CPP: ArrayTest::TestEraseMultipleEnd
#[test]
fn test_erase_multiple_end() {
    let mut arr = vec![1, 2, 3, 4, 5];
    arr.drain(3..5);
    assert_eq!(arr, [1, 2, 3]);
}

// CPP: ArrayTest::TestEquals
#[test]
fn test_equals() {
    let arr = vec![1, 2, 3];
    let same = &arr;
    let arr2 = vec![4, 5, 6];
    assert!(arr == *same);
    assert!(!(arr == arr2));
    assert!(!(arr != *same));
    assert!(arr != arr2);
}

// CPP: ArrayTest::TestReverseIterator
#[test]
fn test_reverse_iterator() {
    // A Rust iterator cannot step back, so `r` is the number of steps from `rbegin`
    let mut arr = vec![1, 2, 3, 4, 5, 6];
    let mut at = |r| arr.iter_mut().rev().nth(r).copied();
    let mut r = 0;
    assert_eq!(at(r), Some(6));

    r += 1;
    assert_eq!(at(r), Some(5));

    r -= 1;
    assert_eq!(at(r), Some(6));

    r += 2;
    assert_eq!(at(r), Some(4));

    r -= 2;
    assert_eq!(at(r), Some(6));

    // The end is after 6 steps
    r += 6;
    assert_eq!(at(r), None);

    assert_eq!(at(3), Some(3));
    assert_eq!(at(r - 3), Some(3));
}

// CPP: ArrayTest::TestConstReverseIterator
#[test]
fn test_const_reverse_iterator() {
    let arr = vec![1, 2, 3, 4, 5, 6];
    let at = |r| arr.iter().rev().nth(r).copied();
    let mut r = 0;
    assert_eq!(at(r), Some(6));

    r += 1;
    assert_eq!(at(r), Some(5));

    r -= 1;
    assert_eq!(at(r), Some(6));

    r += 2;
    assert_eq!(at(r), Some(4));

    r -= 2;
    assert_eq!(at(r), Some(6));

    // The end is after 6 steps
    r += 6;
    assert_eq!(at(r), None);
    assert_eq!(arr.iter().rev().len(), r);

    assert_eq!(at(3), Some(3));
    assert_eq!(at(r - 3), Some(3));
}
