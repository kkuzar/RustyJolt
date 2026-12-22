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
    pub(crate) factory: &'a Factory,
}

impl<'a> StreamIn<'a> {
    /// Reads from `stream`; use a `BufReader` for a file. Only [`restore_object`](crate::restore_object) needs types
    /// in `factory`.
    pub fn new(stream: &'a mut dyn Read, factory: &'a Factory) -> Self {
        Self { stream, factory }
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

numbers!(u8 u16 u32 u64 i32 f32 f64);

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

/// The number of elements, then the elements. The memory grows with the elements that were read, so a wrong number
/// costs nothing.
impl<T: BinaryState + Default> BinaryState for Vec<T> {
    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        save_length(self.len(), stream)?;
        self.iter().try_for_each(|element| element.save_binary_state(stream))
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        let length = restore_length(self.len(), stream)?;
        self.truncate(length);
        self.iter_mut().try_for_each(|element| element.restore_binary_state(stream))?;
        while self.len() < length {
            let mut element = T::default();
            element.restore_binary_state(stream)?;
            self.push(element);
        }
        Ok(())
    }
}

/// The number of bytes, then the bytes. Restoring gives an error when they are not UTF-8; C++ allows all bytes.
impl BinaryState for String {
    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        save_length(self.len(), stream)?;
        stream.write_all(self.as_bytes())
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        let mut bytes = std::mem::take(self).into_bytes();
        let length = restore_length(bytes.len(), stream)?;
        bytes.truncate(length);
        // In parts, so that a wrong length does not allocate its memory
        for start in (0..length).step_by(PART) {
            let end = length.min(start + PART);
            if bytes.len() < end {
                bytes.resize(end, 0);
            }
            stream.read_bytes(&mut bytes[start..end])?;
        }
        *self = Self::from_utf8(bytes).map_err(|_| invalid("Not a UTF-8 string"))?;
        Ok(())
    }
}

/// The number of bytes that a string reads at once.
const PART: usize = 4096;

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
