// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::Factory;
use rustyjolt_math::*;
use std::io::{Error, ErrorKind, Read, Result, Write};

/// A binary stream to read from, and the types that can be created from it.
pub struct StreamIn<'a> {
    stream: &'a mut dyn Read,
    factory: &'a Factory,
    depth: u32,
}

static NO_CLASSES: Factory = Factory::new();

impl<'a> StreamIn<'a> {
    /// The number of objects in objects that can be restored. More could use all of the stack.
    pub const MAX_DEPTH: u32 = 100;

    /// Reads from `stream`; use a `BufReader` for a file.
    pub fn new(stream: &'a mut dyn Read, factory: &'a Factory) -> Self {
        Self { stream, factory, depth: 0 }
    }

    /// For data without objects of [`restore_object`](crate::restore_object), such as a `LinearCurve`.
    pub fn without_factory(stream: &'a mut dyn Read) -> Self {
        Self::new(stream, &NO_CLASSES)
    }

    /// The classes that can be created.
    pub fn factory(&self) -> &'a Factory {
        self.factory
    }

    /// Calls `restore` for an object that can contain other objects. Returns an error when it is in more than
    /// [`MAX_DEPTH`](Self::MAX_DEPTH) others.
    pub fn nested<T>(&mut self, restore: impl FnOnce(&mut Self) -> Result<T>) -> Result<T> {
        if self.depth == Self::MAX_DEPTH {
            return Err(invalid("Too many objects in objects"));
        }
        self.depth += 1;
        let result = restore(self);
        self.depth -= 1;
        result
    }

    /// Fills `bytes`. All code in this crate passes the current value in `bytes`, so that a `Read` with its own
    /// `read_exact` can compare it with the stream; the validation of `StateRecorder` needs this.
    pub fn read_bytes(&mut self, bytes: &mut [u8]) -> Result<()> {
        self.stream.read_exact(bytes)
    }
}

/// A value that can be saved to and restored from a binary stream, with the bytes of C++ on a little-endian machine.
///
/// Both functions stop at the first error. The value is then partly restored: valid, but without meaning.
pub trait BinaryState {
    /// Writes the value. In C++ also `StreamOut::Write`.
    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()>;

    /// Replaces the value by the next one of the stream. In C++ also `StreamIn::Read`.
    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()>;

    /// Writes the elements of an array. Only `u8` replaces it, to write all bytes at once.
    fn save_elements(elements: &[Self], stream: &mut dyn Write) -> Result<()>
    where
        Self: Sized,
    {
        elements.iter().try_for_each(|element| element.save_binary_state(stream))
    }

    /// Replaces the elements by the next `length` of the stream. The memory grows with the elements that were read, so
    /// a wrong length costs nothing.
    fn restore_elements(elements: &mut Vec<Self>, length: usize, stream: &mut StreamIn) -> Result<()>
    where
        Self: Sized + Default,
    {
        elements.truncate(length);
        elements.iter_mut().try_for_each(|element| element.restore_binary_state(stream))?;
        while elements.len() < length {
            let mut element = Self::default();
            element.restore_binary_state(stream)?;
            elements.push(element);
        }
        Ok(())
    }
}

/// Implements [`BinaryState`] for a struct: all named fields in this order.
#[macro_export]
macro_rules! binary_state {
    ($type:ty { $($field:ident),* $(,)? }) => {
        impl $crate::BinaryState for $type {
            fn save_binary_state(&self, stream: &mut dyn ::std::io::Write) -> ::std::io::Result<()> {
                $($crate::BinaryState::save_binary_state(&self.$field, stream)?;)*
                Ok(())
            }

            fn restore_binary_state(&mut self, stream: &mut $crate::StreamIn) -> ::std::io::Result<()> {
                $($crate::BinaryState::restore_binary_state(&mut self.$field, stream)?;)*
                Ok(())
            }
        }
    };
}

binary_state!(Float3 { x, y, z });
binary_state!(Float4 { x, y, z, w });
binary_state!(Double3 { x, y, z });
binary_state!(Color { r, g, b, a });

macro_rules! numbers {
    ($($type:ty)*) => {
        $(impl BinaryState for $type {
            fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
                stream.write_all(&self.to_le_bytes())
            }

            fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
                let mut bytes = self.to_le_bytes();
                stream.read_bytes(&mut bytes)?;
                *self = Self::from_le_bytes(bytes);
                Ok(())
            }
        })*
    };
}

numbers!(u16 u32 u64 i32 f32 f64);

impl BinaryState for u8 {
    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        stream.write_all(&[*self])
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        stream.read_bytes(std::slice::from_mut(self))
    }

    fn save_elements(elements: &[u8], stream: &mut dyn Write) -> Result<()> {
        stream.write_all(elements)
    }

    fn restore_elements(elements: &mut Vec<u8>, length: usize, stream: &mut StreamIn) -> Result<()> {
        const PART: usize = 1 << 16;
        elements.truncate(length);
        for start in (0..length).step_by(PART) {
            let end = length.min(start + PART);
            if elements.len() < end {
                elements.resize(end, 0);
            }
            stream.read_bytes(&mut elements[start..end])?;
        }
        Ok(())
    }
}

/// Implements `BinaryState` for types that are saved as another type.
macro_rules! convert {
    ($($type:ty: $value:ident => $to:expr, $saved:pat => $from:expr;)*) => {
        $(impl BinaryState for $type {
            fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
                let $value = self;
                $to.save_binary_state(stream)
            }

            fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
                let $value = &*self;
                let mut saved = $to;
                saved.restore_binary_state(stream)?;
                let $saved = saved;
                *self = $from;
                Ok(())
            }
        })*
    };
}

convert! {
    // Another byte than 0 or 1 is undefined behaviour in C++
    bool: v => u8::from(*v), v => if v < 2 { v == 1 } else { return Err(invalid("Not a bool")) };
    // Without W
    Vec3: v => v.store_float3(), v => v.into();
    DVec3: v => v.store_double3(), v => v.into();
    Vec4: v => v.store_float4(), v => v.into();
    UVec4: v => v.store_int4(), v => UVec4::load_int4(&v);
    Quat: v => v.store_float4(), v => v.into();
    Mat44: v => v.store_float4x4(), v => Mat44::load_float4x4(&v);
}

impl BinaryState for DMat44 {
    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        [0, 1, 2].map(|i| self.get_column4(i)).save_binary_state(stream)?;
        self.get_translation().save_binary_state(stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        let mut columns = [0, 1, 2].map(|i| self.get_column4(i));
        columns.restore_binary_state(stream)?;
        let mut translation = self.get_translation();
        translation.restore_binary_state(stream)?;
        let [x, y, z] = columns;
        *self = Self::with_translation(x, y, z, translation);
        Ok(())
    }
}

/// An array of C++ with a fixed size, which has no length in the stream. Only for elements without hidden bytes: C++
/// writes the W of each vector of a `Vec3[N]`.
impl<T: BinaryState, const N: usize> BinaryState for [T; N] {
    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.iter().try_for_each(|element| element.save_binary_state(stream))
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.iter_mut().try_for_each(|element| element.restore_binary_state(stream))
    }
}

/// The number of elements, then the elements.
impl<T: BinaryState + Default> BinaryState for Vec<T> {
    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        save_length(self.len(), stream)?;
        T::save_elements(self, stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        let length = restore_length(self.len(), stream)?;
        T::restore_elements(self, length, stream)
    }
}

/// The number of bytes, then the bytes. C++ allows all bytes. If they are not UTF-8, each byte becomes the character
/// with that number (Latin-1). Such a text is saved as UTF-8: the only value that does not get the bytes of C++ again.
impl BinaryState for String {
    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        save_length(self.len(), stream)?;
        stream.write_all(self.as_bytes())
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        let mut bytes = std::mem::take(self).into_bytes();
        let length = restore_length(bytes.len(), stream)?;
        u8::restore_elements(&mut bytes, length, stream)?;
        *self = string_from_bytes(bytes);
        Ok(())
    }
}

/// UTF-8, or else Latin-1.
pub(crate) fn string_from_bytes(bytes: Vec<u8>) -> String {
    String::from_utf8(bytes).unwrap_or_else(|e| e.as_bytes().iter().map(|&b| char::from(b)).collect())
}

pub(crate) fn save_length(length: usize, stream: &mut dyn Write) -> Result<()> {
    u32::try_from(length).map_err(|_| invalid("Too many elements"))?.save_binary_state(stream)
}

pub(crate) fn restore_length(current: usize, stream: &mut StreamIn) -> Result<usize> {
    let mut length = current as u32;
    length.restore_binary_state(stream)?;
    Ok(length as usize)
}

pub(crate) fn invalid(message: &'static str) -> Error {
    Error::new(ErrorKind::InvalidData, message)
}

/// Run by `cargo kani -p rustyjolt-stream`.
#[cfg(kani)]
mod proofs {
    use super::*;

    /// Any short stream gives the elements that are in it, or an error: also with a wrong length or a wrong `bool`.
    #[kani::proof]
    #[kani::unwind(6)]
    fn restore_vec_of_any_bytes() {
        let (bytes, len): ([u8; 7], usize) = (kani::any(), kani::any());
        kani::assume(len <= bytes.len());
        let mut input = &bytes[..len];
        let mut values = vec![true];
        let ok = values.restore_binary_state(&mut StreamIn::without_factory(&mut input)).is_ok();
        if ok {
            assert!(len >= 4 && values.len() == u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]) as usize);
            assert!((0..values.len()).all(|i| u8::from(values[i]) == bytes[4 + i]));
        }
        kani::cover!((ok, values.len()) == (true, 3));
        kani::cover!((ok, len) == (false, 7));
    }
}
