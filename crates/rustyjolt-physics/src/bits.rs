// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Enums, bit fields and tables of bits.

use std::io::{Error, ErrorKind};

pub(crate) fn invalid(message: &'static str) -> Error {
    Error::new(ErrorKind::InvalidData, message)
}

/// Implements `BinaryState` for an enum that C++ stores in a `uint8`. The variants must have the values 0, 1, 2...
macro_rules! binary_enum {
    ($type:ident { $($variant:ident),* }) => {
        $crate::bits::binary_enum!(u8, $type { $($variant),* });
    };
    ($bits:ty, $type:ident { $($variant:ident),* }) => {
        impl ::rustyjolt_stream::BinaryState for $type {
            fn save_binary_state(&self, stream: &mut dyn ::std::io::Write) -> ::std::io::Result<()> {
                (*self as $bits).save_binary_state(stream)
            }

            fn restore_binary_state(&mut self, stream: &mut ::rustyjolt_stream::StreamIn) -> ::std::io::Result<()> {
                let mut value = *self as $bits;
                value.restore_binary_state(stream)?;
                *self = *[$(Self::$variant),*]
                    .get(value as usize)
                    .ok_or_else(|| $crate::bits::invalid(concat!("Not a ", stringify!($type))))?;
                Ok(())
            }
        }
    };
}
pub(crate) use binary_enum;

/// The same for an enum without a type in C++, which has 4 bytes.
macro_rules! binary_enum32 {
    ($type:ident $variants:tt) => {
        $crate::bits::binary_enum!(u32, $type $variants);
    };
}
pub(crate) use binary_enum32;

/// Implements the operators of a bit field that is a tuple struct with a `u8`.
macro_rules! bit_field {
    ($type:ident, $($Op:ident $op:ident $OpAssign:ident $op_assign:ident $sign:tt),*) => {
        $(impl ::std::ops::$Op for $type {
            type Output = Self;

            fn $op(self, rhs: Self) -> Self {
                Self(self.0 $sign rhs.0)
            }
        }

        impl ::std::ops::$OpAssign for $type {
            fn $op_assign(&mut self, rhs: Self) {
                *self = *self $sign rhs;
            }
        })*

        impl ::std::ops::Not for $type {
            type Output = Self;

            fn not(self) -> Self {
                Self(!self.0)
            }
        }
    };
    ($type:ident) => {
        $crate::bits::bit_field!($type, BitOr bitor BitOrAssign bitor_assign |, BitAnd bitand BitAndAssign bitand_assign &,
            BitXor bitxor BitXorAssign bitxor_assign ^);
    };
}
pub(crate) use bit_field;

pub(crate) fn get_bit(table: &[u8], bit: usize) -> bool {
    table[bit >> 3] & (1 << (bit & 7)) != 0
}

pub(crate) fn set_bit(table: &mut [u8], bit: usize, value: bool) {
    let mask = 1 << (bit & 7);
    if value {
        table[bit >> 3] |= mask;
    } else {
        table[bit >> 3] &= !mask;
    }
}
