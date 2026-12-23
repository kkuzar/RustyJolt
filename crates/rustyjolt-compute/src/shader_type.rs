// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use std::marker::PhantomData;

/// A value in a buffer. The default value must have only zeros as words.
pub trait ShaderType: Copy + Default + 'static {
    /// The number of words of the value in a buffer. There is no padding.
    const WORDS: usize;

    /// In a constant buffer the value must start at a multiple of this number of words.
    const ALIGNMENT: usize;

    /// True when HLSL and WGSL put the members of a constant buffer at the places that they have here.
    const FITS_CONSTANT_BUFFER: bool;

    /// Reads the value from [`WORDS`](Self::WORDS) words.
    fn read(words: &[u32]) -> Self;

    /// Writes the value to [`WORDS`](Self::WORDS) words.
    fn write(self, words: &mut [u32]);
}

macro_rules! scalar {
    ($($type:ident $read:expr, $write:expr;)*) => {$(
        impl ShaderType for $type {
            const WORDS: usize = 1;
            const ALIGNMENT: usize = 1;
            const FITS_CONSTANT_BUFFER: bool = true;

            #[inline(always)]
            fn read(words: &[u32]) -> Self {
                $read(words[0])
            }

            #[inline(always)]
            fn write(self, words: &mut [u32]) {
                words[0] = $write(self);
            }
        }
    )*};
}

scalar! {
    u32 |v| v, |v| v;
    i32 |v| v as i32, |v| v as u32;
    f32 f32::from_bits, f32::to_bits;
}

/// In a constant buffer each element of an array starts at a multiple of 4 words.
impl<T: ShaderType, const N: usize> ShaderType for [T; N]
where
    [T; N]: Default,
{
    const WORDS: usize = N * T::WORDS;
    const ALIGNMENT: usize = 4;
    const FITS_CONSTANT_BUFFER: bool = T::FITS_CONSTANT_BUFFER && T::WORDS.is_multiple_of(4);

    #[inline(always)]
    fn read(words: &[u32]) -> Self {
        std::array::from_fn(|i| T::read(&words[i * T::WORDS..][..T::WORDS]))
    }

    #[inline(always)]
    fn write(self, words: &mut [u32]) {
        self.into_iter().zip(words.chunks_exact_mut(T::WORDS)).for_each(|(value, words)| value.write(words));
    }
}

/// Declares a struct of [`ShaderType`]s that is one itself. All members are public.
///
/// ```
/// rustyjolt_compute::shader_struct! {
///     /// The constants of a shader.
///     pub struct Context {
///         /// The number of elements.
///         pub count: u32,
///     }
/// }
/// ```
#[macro_export]
macro_rules! shader_struct {
    ($(
        $(#[$meta:meta])*
        $vis:vis struct $name:ident { $($(#[$member_meta:meta])* pub $member:ident: $type:ty),+ $(,)? }
    )+) => {$(
        $(#[$meta])*
        #[derive(Clone, Copy, Debug, Default, PartialEq)]
        $vis struct $name { $($(#[$member_meta])* pub $member: $type),+ }

        impl $crate::ShaderType for $name {
            const WORDS: usize = 0 $(+ <$type as $crate::ShaderType>::WORDS)+;
            const ALIGNMENT: usize = 4;
            const FITS_CONSTANT_BUFFER: bool = {
                let mut at = 0;
                let mut fits = true;
                $(
                    fits &= <$type as $crate::ShaderType>::FITS_CONSTANT_BUFFER;
                    fits &= usize::is_multiple_of(at, <$type as $crate::ShaderType>::ALIGNMENT);
                    at += <$type as $crate::ShaderType>::WORDS;
                )+
                fits && at == Self::WORDS
            };

            #[inline(always)]
            fn read(words: &[u32]) -> Self {
                $(let ($member, words) = words.split_at(<$type as $crate::ShaderType>::WORDS);)+
                let _ = words;
                Self { $($member: <$type as $crate::ShaderType>::read($member)),+ }
            }

            #[inline(always)]
            fn write(self, words: &mut [u32]) {
                $(
                    let (member, words) = words.split_at_mut(<$type as $crate::ShaderType>::WORDS);
                    <$type as $crate::ShaderType>::write(self.$member, member);
                )+
                let _ = words;
            }
        }
    )+};
}

/// The words of element `index`, `None` when it is not in the buffer.
#[inline(always)]
fn range<T: ShaderType>(index: u32) -> Option<std::ops::Range<usize>> {
    let start = (index as usize).checked_mul(T::WORDS)?;
    Some(start..start.checked_add(T::WORDS)?)
}

/// A buffer that a shader reads. As with D3D, an element that does not exist is zero.
#[derive(Clone, Copy)]
pub struct View<'a, T> {
    words: &'a [u32],
    element: PhantomData<T>,
}

impl<'a, T: ShaderType> View<'a, T> {
    /// Sees `words` as elements of type `T`.
    pub fn new(words: &'a [u32]) -> Self {
        Self { words, element: PhantomData }
    }

    /// The number of elements.
    #[inline(always)]
    pub fn len(&self) -> usize {
        self.words.len() / T::WORDS
    }

    /// Whether there is no element.
    #[inline(always)]
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// The element `index`.
    #[inline(always)]
    pub fn get(&self, index: u32) -> T {
        range::<T>(index).and_then(|r| self.words.get(r)).map_or_else(T::default, T::read)
    }

    /// The elements in order, for a shader that converts all of them only once.
    pub fn iter(&self) -> impl Iterator<Item = T> + 'a {
        self.words.chunks_exact(T::WORDS).map(T::read)
    }
}

/// A buffer that a shader reads and writes. As with D3D, an element that does not exist is zero, and writing it does
/// nothing.
pub struct ViewMut<'a, T> {
    words: &'a mut [u32],
    element: PhantomData<T>,
}

impl<'a, T: ShaderType> ViewMut<'a, T> {
    /// Sees `words` as elements of type `T`.
    pub fn new(words: &'a mut [u32]) -> Self {
        Self { words, element: PhantomData }
    }

    /// The element `index`.
    #[inline(always)]
    pub fn get(&self, index: u32) -> T {
        View::new(self.words).get(index)
    }

    /// Replaces the element `index`.
    #[inline(always)]
    pub fn set(&mut self, index: u32, value: T) {
        if let Some(words) = range::<T>(index).and_then(|r| self.words.get_mut(r)) {
            value.write(words);
        }
    }
}

impl ViewMut<'_, i32> {
    /// Adds to the element `index`, and wraps around. C++: `JPH_AtomicAdd`; here one thread runs the shader.
    #[inline(always)]
    pub fn add(&mut self, index: u32, value: i32) {
        self.set(index, self.get(index).wrapping_add(value));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hlsl::{Float3, Float4, Mat44};

    shader_struct! {
        /// `float3` and `uint` share 4 words.
        struct Good { pub a: Float3, pub b: u32, pub c: Mat44, pub d: i32 }

        /// `b` would start in the middle of 4 words.
        struct Bad { pub a: u32, pub b: Float3 }

        /// The elements would have a distance of 4 words.
        struct BadArray { pub a: [f32; 4] }
    }

    fn good() -> Good {
        let row = |x| Float4::new(x, x + 1.0, x + 2.0, x + 3.0);
        Good { a: Float3::new(1.0, 2.0, -0.0), b: 7, c: [row(10.0), row(20.0), row(30.0), row(40.0)], d: -8 }
    }

    #[test]
    fn a_struct_has_no_padding() {
        assert_eq!((Good::WORDS, Bad::WORDS), (21, 4));
        let mut words = [0xffff_ffff; 21];
        good().write(&mut words);
        assert_eq!(words[..4], [1.0_f32.to_bits(), 2.0_f32.to_bits(), 0x8000_0000, 7]);
        assert_eq!(words[4..9], [10.0_f32, 11.0, 12.0, 13.0, 20.0].map(f32::to_bits));
        assert_eq!(words[20], -8_i32 as u32);
        assert_eq!(Good::read(&words), good());
    }

    #[test]
    fn rules_of_constant_buffers() {
        const { assert!(Good::FITS_CONSTANT_BUFFER && !Bad::FITS_CONSTANT_BUFFER && !BadArray::FITS_CONSTANT_BUFFER) };
    }

    #[test]
    fn the_default_is_zero() {
        let mut words = [1; 21];
        Good::default().write(&mut words);
        assert_eq!(words, [0; 21]);
    }

    #[test]
    fn elements_that_do_not_exist() {
        let mut words = [1, 2, 3, 4, 5]; // One element and a half
        let view = View::<[u32; 3]>::new(&words);
        assert_eq!([0, 1, u32::MAX].map(|i| view.get(i)), [[1, 2, 3], [0; 3], [0; 3]]);
        assert_eq!(view.iter().collect::<Vec<_>>(), [[1, 2, 3]]);

        let mut view = ViewMut::<[u32; 3]>::new(&mut words);
        view.set(1, [9; 3]);
        view.set(u32::MAX, [9; 3]);
        view.set(0, [6, 7, 8]);
        assert_eq!((view.get(0), view.get(1)), ([6, 7, 8], [0; 3]));
        assert_eq!(words, [6, 7, 8, 4, 5]);
        assert_eq!(View::<f32>::new(&[]).get(0), 0.0);
    }

    #[test]
    fn add_wraps_around() {
        let mut words = [i32::MAX as u32, 5];
        let mut view = ViewMut::<i32>::new(&mut words);
        view.add(0, 1);
        view.add(1, -7);
        view.add(2, 1);
        assert_eq!((view.get(0), view.get(1), view.get(2)), (i32::MIN, -2, 0));
    }
}
