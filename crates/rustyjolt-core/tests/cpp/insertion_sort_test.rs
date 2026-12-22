// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_core::insertion_sort;
use rustyjolt_testkit::Random;

// CPP: InsertionSortTest::TestOrderedArray
#[test]
fn test_ordered_array() {
    let mut array: Vec<i32> = (0..10).collect();
    insertion_sort(&mut array, |a, b| a < b);
    for i in 0..10 {
        assert_eq!(array[i as usize], i);
    }
}

// CPP: InsertionSortTest::TestOrderedArrayComparator
#[test]
fn test_ordered_array_comparator() {
    let mut array: Vec<i32> = (0..100).collect();
    insertion_sort(&mut array, |a, b| a > b);
    for i in 0..100 {
        assert_eq!(array[i as usize], 99 - i);
    }
}

// CPP: InsertionSortTest::TestReversedArray
#[test]
fn test_reversed_array() {
    let mut array: Vec<i32> = (0..10).map(|i| 9 - i).collect();
    insertion_sort(&mut array, |a, b| a < b);
    for i in 0..10 {
        assert_eq!(array[i as usize], i);
    }
}

// CPP: InsertionSortTest::TestRandomArray
#[test]
fn test_random_array() {
    let mut random = Random::default();
    let mut array = Vec::new();
    for _ in 0..100 {
        let value = random.bits();

        // Insert value at beginning
        array.insert(0, value);

        // Insert value at end
        array.push(value);
    }

    insertion_sort(&mut array, |a, b| a < b);

    for i in (0..array.len() - 2).step_by(2) {
        // We inserted the same value twice so these elements should be the same
        assert_eq!(array[i], array[i + 1]);

        // The next element should be bigger or equal
        assert!(array[i] <= array[i + 2]);
    }
}

// CPP: InsertionSortTest::TestEmptyArray
#[test]
fn test_empty_array() {
    let mut array: Vec<i32> = Vec::new();
    insertion_sort(&mut array, |a, b| a < b);
    assert!(array.is_empty());
}

// CPP: InsertionSortTest::Test1ElementArray
#[test]
fn test1_element_array() {
    let mut array = vec![1];
    insertion_sort(&mut array, |a, b| a < b);
    assert_eq!(array[0], 1);
}

// CPP: InsertionSortTest::Test2ElementArray
#[test]
fn test2_element_array() {
    let mut array = vec![2, 1];
    insertion_sort(&mut array, |a, b| a < b);
    assert_eq!(array[0], 1);
    assert_eq!(array[1], 2);
}
