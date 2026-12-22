// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! `ObjectStreamTypes.h`: the types without attributes, as bytes and as text.

use crate::binary_state::{invalid, string_from_bytes};
use crate::{Attribute, AttributeType, ObjectStreamIn, ObjectStreamOut};
use rustyjolt_math::*;
use std::io::Result;

/// A number or a bool: one word of a text file.
trait Scalar: Copy + Default {
    fn to_text(self) -> String;
    fn from_text(word: &str) -> Option<Self>;
}

macro_rules! scalars {
    ($($type:ty: $value:ident => $to:expr, $word:ident => $from:expr;)*) => {
        $(impl Scalar for $type {
            fn to_text(self) -> String {
                let $value = self;
                $to
            }

            fn from_text($word: &str) -> Option<Self> {
                $from
            }
        })*
    };
}

scalars! {
    u8: v => v.to_string(), w => w.parse().ok();
    u16: v => v.to_string(), w => w.parse().ok();
    i32: v => v.to_string(), w => w.parse().ok();
    u32: v => v.to_string(), w => w.parse().ok();
    u64: v => v.to_string(), w => w.parse().ok();
    bool: v => v.to_string(), w => w.to_ascii_lowercase().parse().ok();
    f32: v => format_g(v.into(), 9), w => w.parse().ok().filter(|v: &f32| v.is_finite() || !ends_with_digit(w));
    f64: v => format_g(v, 17), w => w.parse().ok().filter(|v: &f64| v.is_finite() || !ends_with_digit(w));
}

/// A number that is too large for the type also becomes infinite, but C++ gives an error.
fn ends_with_digit(word: &str) -> bool {
    word.ends_with(|c: char| c.is_ascii_digit())
}

/// `%.<precision>g` of C. A NaN is `nan`; glibc writes `-nan` when its sign bit is set, macOS does not.
fn format_g(v: f64, precision: usize) -> String {
    if !v.is_finite() {
        return v.to_string().to_lowercase();
    }
    // The rounding can change the exponent, so take it from the rounded text
    let scientific = format!("{v:.*e}", precision - 1);
    let (mantissa, exponent) = scientific.split_once('e').expect("the format has an exponent");
    let exponent: i32 = exponent.parse().expect("the exponent is a number");
    let trim = |s: &str| s.trim_end_matches('0').trim_end_matches('.').to_string();
    match usize::try_from(precision as i32 - 1 - exponent) {
        Ok(0) => format!("{v:.0}"),
        Ok(decimals) if exponent >= -4 => trim(&format!("{v:.decimals$}")),
        _ => format!("{}e{}{:02}", trim(mantissa), if exponent < 0 { '-' } else { '+' }, exponent.abs()),
    }
}

/// `Type number "name": scalar count variable, ...; value => (arrays of these scalars), the value from the variables`
macro_rules! primitives {
    ($($type:ident $variant:ident $number:literal $name:literal: $($scalar:ident $n:literal $s:ident),+;
        $v:ident => ($($to:expr),+), $from:expr;)*) => {
        /// The types in a file. The numbers are those of C++ and are stored in binary files.
        #[derive(Clone, Copy, Debug, PartialEq, Eq)]
        #[allow(missing_docs)]
        pub enum EOSDataType {
            Declare = 0,
            Object = 1,
            Instance = 2,
            Pointer = 3,
            Array = 4,
            String = 12,
            $($variant = $number),*
        }

        impl EOSDataType {
            /// All types with their names in text files.
            pub(crate) const ALL: &[(&str, Self)] = &[
                ("declare", Self::Declare),
                ("object", Self::Object),
                ("instance", Self::Instance),
                ("pointer", Self::Pointer),
                ("array", Self::Array),
                ("string", Self::String),
                $(($name, Self::$variant)),*
            ];

            /// The number of bytes and of words of a value, for the types where this is constant.
            pub(crate) fn size(self) -> Result<(usize, usize)> {
                match self {
                    $(Self::$variant => Ok((0 $(+ $n * size_of::<$scalar>())+, 0 $(+ $n)+)),)*
                    _ => Err(invalid("Not a type of an attribute")),
                }
            }
        }

        $(impl Attribute for $type {
            fn attribute_type() -> AttributeType {
                AttributeType { array_depth: 0, data_type: EOSDataType::$variant, class: None, is_reference: false }
            }

            fn write(&self, stream: &mut ObjectStreamOut) -> Result<()> {
                stream.hint_next_item()?;
                if !stream.is_text() {
                    return stream.binary(self);
                }
                let $v = *self;
                let mut words = Vec::new();
                $(words.extend($to.map(Scalar::to_text));)+
                stream.text(&words.join(" "))
            }

            fn read(&mut self, stream: &mut ObjectStreamIn) -> Result<()> {
                if !stream.is_text() {
                    return stream.binary(self);
                }
                $(let mut $s = [$scalar::default(); $n];
                for s in &mut $s {
                    let word = std::str::from_utf8(stream.word()?).ok();
                    *s = word.and_then(Scalar::from_text).ok_or_else(|| invalid("Not a value of this type"))?;
                })+
                *self = $from;
                Ok(())
            }
        })*
    };
}

primitives! {
    u8 UInt8 5 "uint8": u8 1 s; v => ([v]), s[0];
    u16 UInt16 6 "uint16": u16 1 s; v => ([v]), s[0];
    i32 Int 7 "int": i32 1 s; v => ([v]), s[0];
    u32 UInt32 8 "uint32": u32 1 s; v => ([v]), s[0];
    u64 UInt64 9 "uint64": u64 1 s; v => ([v]), s[0];
    f32 Float 10 "float": f32 1 s; v => ([v]), s[0];
    bool Bool 11 "bool": bool 1 s; v => ([v]), s[0];
    Float3 Float3 13 "float3": f32 3 s; v => ([v.x, v.y, v.z]), Float3::new(s[0], s[1], s[2]);
    Vec3 Vec3 14 "vec3": f32 3 s; v => ([v.get_x(), v.get_y(), v.get_z()]), Vec3::new(s[0], s[1], s[2]);
    Vec4 Vec4 15 "vec4": f32 4 s; v => (scalars(v)), vec4(s);
    Quat Quat 16 "quat": f32 4 s; v => (scalars(v.get_xyzw())), vec4(s).into();
    Mat44 Mat44 17 "mat44": f32 4 x, f32 4 y, f32 4 z, f32 4 t;
        v => (scalars(v.get_column4(0)), scalars(v.get_column4(1)), scalars(v.get_column4(2)), scalars(v.get_column4(3))),
        Mat44::new(vec4(x), vec4(y), vec4(z), vec4(t));
    f64 Double 18 "double": f64 1 s; v => ([v]), s[0];
    DVec3 DVec3 19 "dvec3": f64 3 s; v => ([v.get_x(), v.get_y(), v.get_z()]), DVec3::new(s[0], s[1], s[2]);
    DMat44 DMat44 20 "dmat44": f32 4 x, f32 4 y, f32 4 z, f64 3 t;
        v => (scalars(v.get_column4(0)), scalars(v.get_column4(1)), scalars(v.get_column4(2)),
            [v.get_translation().get_x(), v.get_translation().get_y(), v.get_translation().get_z()]),
        DMat44::with_translation(vec4(x), vec4(y), vec4(z), DVec3::new(t[0], t[1], t[2]));
    Double3 Double3 21 "double3": f64 3 s; v => ([v.x, v.y, v.z]), Double3::new(s[0], s[1], s[2]);
    Float4 Float4 22 "float4": f32 4 s; v => ([v.x, v.y, v.z, v.w]), Float4::new(s[0], s[1], s[2], s[3]);
    UVec4 UVec4 23 "uvec4": u32 4 s; v => (v.store_int4()), UVec4::load_int4(&s);
}

fn vec4([x, y, z, w]: [f32; 4]) -> Vec4 {
    Vec4::new(x, y, z, w)
}

fn scalars(v: Vec4) -> [f32; 4] {
    [v.get_x(), v.get_y(), v.get_z(), v.get_w()]
}

impl Attribute for String {
    fn attribute_type() -> AttributeType {
        AttributeType { array_depth: 0, data_type: EOSDataType::String, class: None, is_reference: false }
    }

    fn write(&self, stream: &mut ObjectStreamOut) -> Result<()> {
        stream.hint_next_item()?;
        stream.charge(self.len());
        stream.string(self)
    }

    fn read(&mut self, stream: &mut ObjectStreamIn) -> Result<()> {
        let bytes = stream.string()?;
        stream.charge(bytes.len())?;
        *self = string_from_bytes(bytes.into_owned());
        Ok(())
    }
}
