// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use rustyjolt_core::{Hash, hash_combine_args};
use std::ops::Index;

macro_rules! storage {
    ($(#[$doc:meta])* $name:ident, $scalar:ident, $n:literal, $($field:ident $i:literal),*) => {
        $(#[$doc])*
        #[derive(Clone, Copy, Debug, Default, PartialEq)]
        #[repr(C)]
        #[allow(missing_docs)]
        pub struct $name {
            $(pub $field: $scalar),*
        }

        impl $name {
            /// Creates the value from its components.
            #[inline(always)]
            pub const fn new($($field: $scalar),*) -> Self {
                Self { $($field),* }
            }
        }

        impl Index<usize> for $name {
            type Output = $scalar;

            #[inline(always)]
            fn index(&self, coordinate: usize) -> &$scalar {
                match coordinate {
                    $($i => &self.$field,)*
                    _ => panic!("component {coordinate} of {}", $n),
                }
            }
        }
    };
}

storage!(
    /// 2 floats, for storage.
    Float2, f32, 2, x 0, y 1
);
storage!(
    /// 3 floats, for storage. Convert to `Vec3` for calculations.
    Float3, f32, 3, x 0, y 1, z 2
);
storage!(
    /// 4 floats, for storage. Convert to `Vec4` for calculations.
    Float4, f32, 4, x 0, y 1, z 2, w 3
);
storage!(
    /// 3 doubles, for storage. Convert to `DVec3` for calculations.
    Double3, f64, 3, x 0, y 1, z 2
);

impl Hash for Float3 {
    fn get_hash(&self) -> u64 {
        hash_combine_args(&self.x, &[self.y, self.z])
    }
}

impl Hash for Double3 {
    fn get_hash(&self) -> u64 {
        hash_combine_args(&self.x, &[self.y, self.z])
    }
}

/// A list of vertices.
pub type VertexList = Vec<Float3>;
