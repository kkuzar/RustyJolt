// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Saving and loading of RustyJolt, with the bytes of C++ on a little-endian machine.
//!
//! **Streams.** `StreamOut` of C++ is `std::io::Write`. [`StreamIn`] is a `std::io::Read` with a [`Factory`]. So the
//! wrappers of `StreamWrapper.h` are not needed; give a file a `BufReader` or `BufWriter`, and call `flush`.
//!
//! **Errors.** C++ goes on with wrong values after an error, and the caller has to look at `IsEOF` and `IsFailed` at
//! the end. Here each function stops and returns the `io::Error`: `UnexpectedEof` is `IsEOF`, `InvalidData` is an error
//! of a C++ `Result` or a value that does not exist, and all others are the `IsFailed` of the stream.
//!
//! **Files can be hostile.** Do not reserve memory for a length from a stream: add the elements one by one, as `Vec`
//! and `String` do here. An enum returns an error for an unknown number. Objects in objects use the stack:
//! [`restore_object`] limits them with [`StreamIn::nested`], and `Shape::sRestoreWithChildren` must do the same. That
//! one must also limit the longest chain of `Arc`s: a shape can refer to one that was already read, and dropping a long
//! chain uses the stack too.
//!
//! **Values.** [`BinaryState`] is `SaveBinaryState` and `RestoreBinaryState`, also for numbers, vectors and arrays.
//! [`binary_state!`] implements it for the fields of a struct; a base class is a field. Where C++ writes a whole struct
//! or a `Vec3[N]`, the bytes include padding and the W of `Vec3`, so write these by hand.
//!
//! **Classes.** [`rtti!`] gives a type its C++ name, and [`SerializableObject`] is an object of an unknown class. An
//! abstract base class is a trait, `Ref<Base>` is `Arc<dyn Base>`, and [`dynamic_cast`] goes from one to the other.
//! There is no global factory: the caller makes a [`Factory`] and registers the classes. [`save_object`] writes the
//! hash of the class, so `save_binary_state` of a base class must not. [`save_object_reference`] and
//! [`restore_object_reference`] keep shared objects shared.
//!
//! **Shapes** are created by sub type and not by hash. The application adds its own (`User1`) with
//! [`Factory::register_sub_type`]. **Vehicles:** `VehicleConstraintSettings::RestoreBinaryState` of C++
//! cannot restore a new object (null wheels), so that PR must return an error or define which wheels it creates.
//!
//! **ObjectStream.** [`write_object`] and [`read_object`] are for files that must survive changes of the classes: the
//! file declares the attributes. [`rtti!`] lists them, and each member is an [`Attribute`]: numbers, vectors, strings,
//! arrays, classes, enums with [`enum_attribute!`], `Option<Arc<T>>` for `Ref<T>`, and `Weak<T>` for `T *`. The limits
//! for hostile files are in the documentation of [`read_object`]. An application gives its own classes to `rtti!` and
//! registers them.
//!
//! `Ref<T>` is declared as `instance` but stored as a number, as in C++. So a file with an unknown `Ref` attribute cannot
//! be read, and tests with old files need classes with the attributes of that time.
//!
//! Feature `double-precision`: [`RVec3`](rustyjolt_math::RVec3) and other large world types are read and written with `f64`.

mod attribute;
mod binary_state;
mod linear_curve;
mod object_stream_in;
mod object_stream_out;
mod primitive;
mod rtti;
mod stream_utils;

pub use attribute::{Attribute, AttributeType};
pub use binary_state::{BinaryState, StreamIn};
pub use linear_curve::{LinearCurve, LinearCurvePoint};
pub use object_stream_in::{ObjectStreamIn, read_object, read_object_complete};
pub use object_stream_out::{EStreamType, ObjectStreamOut, write_object};
pub use primitive::EOSDataType;
pub use rtti::*;
pub use stream_utils::*;
