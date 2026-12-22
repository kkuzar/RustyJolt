// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Hash, hash_combine_args};
use std::fmt;
use std::mem::needs_drop;
use std::ops::{Deref, DerefMut};

/// An array with a variable length of at most `N`, without heap memory. It has all functions of a slice.
#[derive(Clone)]
pub struct StaticArray<T, const N: usize> {
    elements: [T; N],
    size: usize,
}

impl<T: Default, const N: usize> Default for StaticArray<T, N> {
    fn default() -> Self {
        Self { elements: std::array::from_fn(|_| T::default()), size: 0 }
    }
}

impl<T: Default, const N: usize> StaticArray<T, N> {
    /// Adds an element at the end; panics when the array is full. C++ calls it `push_back` or `emplace_back`.
    pub fn push(&mut self, element: T) {
        self.elements[self.size] = element;
        self.size += 1;
    }

    /// Removes the last element. C++ calls it `pop_back`.
    pub fn pop(&mut self) -> Option<T> {
        let last = std::mem::take(self.last_mut()?);
        self.size -= 1;
        Some(last)
    }

    /// Changes the number of elements; panics when it is more than `N`. New elements have the default value.
    pub fn resize(&mut self, size: usize) {
        // Also when the array becomes shorter, to release what the removed elements own
        let end = if needs_drop::<T>() { size.max(self.size) } else { size };
        self.elements[size.min(self.size)..end].fill_with(T::default);
        self.size = size;
    }

    /// Removes all elements.
    pub fn clear(&mut self) {
        self.resize(0);
    }
}

impl<T: fmt::Debug, const N: usize> fmt::Debug for StaticArray<T, N> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        (**self).fmt(f)
    }
}

impl<T, const N: usize> Deref for StaticArray<T, N> {
    type Target = [T];

    fn deref(&self) -> &[T] {
        &self.elements[..self.size]
    }
}

impl<T, const N: usize> DerefMut for StaticArray<T, N> {
    fn deref_mut(&mut self) -> &mut [T] {
        &mut self.elements[..self.size]
    }
}

impl<T: Default, const N: usize> FromIterator<T> for StaticArray<T, N> {
    fn from_iter<I: IntoIterator<Item = T>>(elements: I) -> Self {
        let mut array = Self::default();
        elements.into_iter().for_each(|element| array.push(element));
        array
    }
}

impl<T: PartialEq, const N: usize> PartialEq for StaticArray<T, N> {
    fn eq(&self, other: &Self) -> bool {
        **self == **other
    }
}

impl<T: Hash, const N: usize> Hash for StaticArray<T, N> {
    fn get_hash(&self) -> u64 {
        hash_combine_args(&(self.len() as u32), self)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Arc;

    #[test]
    fn behaves_like_an_array() {
        let mut a = StaticArray::<u32, 3>::default();
        assert!(a.is_empty() && a.pop().is_none());
        a.push(1);
        a.push(2);
        a.push(3);
        assert_eq!(*a, [1, 2, 3]);
        assert_eq!(a.pop(), Some(3));
        assert!(a == [1, 2].into_iter().collect());
        a[0] = 5;
        a.resize(3);
        assert_eq!(*a, [5, 2, 0]);
        a.clear();
        assert_eq!(a.len(), 0);
    }

    #[test]
    fn holds_static_arrays() {
        let mut a = StaticArray::<StaticArray<u32, 2>, 2>::default();
        a.push([1, 2].into_iter().collect());
        a.resize(2);
        a[1].push(3);
        assert_eq!((&*a[0], &*a[1]), (&[1, 2][..], &[3][..]));
    }

    #[test]
    fn removed_elements_are_released() {
        let handle = Arc::new(());
        let mut a: StaticArray<_, 4> = (0..4).map(|_| Some(handle.clone())).collect();
        assert_eq!(Arc::strong_count(&handle), 5);
        a.pop();
        assert_eq!(Arc::strong_count(&handle), 4);
        a.resize(1);
        assert_eq!(Arc::strong_count(&handle), 2);
        a.clear();
        assert_eq!(Arc::strong_count(&handle), 1);
    }

    #[test]
    #[should_panic(expected = "out of bounds")]
    fn a_full_array_panics() {
        let _ = [0; 3].into_iter().collect::<StaticArray<i32, 2>>();
    }
}
