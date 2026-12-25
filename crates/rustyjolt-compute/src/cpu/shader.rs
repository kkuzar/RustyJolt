// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{EBufferType, ShaderType, View, ViewMut};

/// How a shader uses a buffer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EBindingType {
    /// One element with constants.
    ConstantBuffer,
    /// The shader reads it.
    Buffer,
    /// The shader reads and writes it.
    RWBuffer,
}

impl EBindingType {
    /// True when a buffer of this type can be used so.
    pub fn accepts(self, buffer_type: EBufferType) -> bool {
        use EBufferType::{Buffer, ConstantBuffer, RWBuffer, UploadBuffer};
        match self {
            Self::ConstantBuffer => buffer_type == ConstantBuffer,
            Self::Buffer => matches!(buffer_type, UploadBuffer | Buffer | RWBuffer),
            Self::RWBuffer => buffer_type == RWBuffer,
        }
    }
}

/// A buffer that a shader needs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Binding {
    /// The name in the HLSL source.
    pub name: &'static str,
    /// How the shader uses it.
    pub binding_type: EBindingType,
}

/// The words of the buffer for a [`Binding`]. They are empty when no buffer was set.
pub enum Slot<'a> {
    /// For constants and for a buffer that the shader reads.
    Read(&'a [u32]),
    /// For a buffer that the shader reads and writes.
    Write(&'a mut [u32]),
}

/// The buffers of a dispatch, in the order of [`CpuShader::bindings`]. [`cpu_shader!`](crate::cpu_shader) takes them out.
pub struct Slots<'a>(std::vec::IntoIter<Slot<'a>>);

impl<'a> Slots<'a> {
    /// There must be one slot for each binding, `Write` for `RWBuffer` and `Read` for the others.
    pub fn new(slots: Vec<Slot<'a>>) -> Self {
        Self(slots.into_iter())
    }

    /// The next slot as constants. Words that are missing are 0.
    #[doc(hidden)]
    pub fn constants<T: ShaderType>(&mut self) -> T {
        const { assert!(T::FITS_CONSTANT_BUFFER, "HLSL and WGSL would put a member at another place") };
        let mut words = vec![0; T::WORDS];
        words.iter_mut().zip(self.read()).for_each(|(to, from)| *to = *from);
        T::read(&words)
    }

    /// The next slot as a buffer to read.
    #[doc(hidden)]
    pub fn buffer<T: ShaderType>(&mut self) -> View<'a, T> {
        View::new(self.read())
    }

    /// The next slot as a buffer to read and write.
    #[doc(hidden)]
    pub fn rw_buffer<T: ShaderType>(&mut self) -> ViewMut<'a, T> {
        match self.0.next() {
            Some(Slot::Write(words)) => ViewMut::new(words),
            _ => panic!("the slots do not match the bindings"),
        }
    }

    fn read(&mut self) -> &'a [u32] {
        match self.0.next() {
            Some(Slot::Read(words)) => words,
            _ => panic!("the slots do not match the bindings"),
        }
    }
}

/// The threads of a dispatch: the group size times the number of groups in x, y and z.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Threads(pub [u32; 3]);

impl Threads {
    /// The x of the thread IDs, for a shader that does not use y and z. C++: `tid.x`
    ///
    /// The range repeats for each y and z, as C++ runs the shader for each.
    #[inline(always)]
    pub fn x(self) -> impl Iterator<Item = u32> {
        let [nx, ny, nz] = self.0;
        let repeats = if nx == 0 { 0 } else { u64::from(ny) * u64::from(nz) };
        (0..repeats).flat_map(move |_| 0..nx)
    }

    /// The thread IDs in the order of C++: x is the fastest, z the slowest.
    pub fn xyz(self) -> impl Iterator<Item = [u32; 3]> {
        let [nx, ny, nz] = self.0;
        (0..nz).flat_map(move |z| (0..ny).flat_map(move |y| (0..nx).map(move |x| [x, y, z])))
    }
}

/// A shader for the CPU, made by [`cpu_shader!`](crate::cpu_shader).
#[derive(Clone, Copy)]
pub struct CpuShader {
    /// The name for `create_compute_shader`.
    pub name: &'static str,
    /// The number of threads of a group in x, y and z.
    pub group_size: [u32; 3],
    /// The buffers.
    pub bindings: &'static [Binding],
    /// Runs all threads.
    pub dispatch: fn(Slots<'_>, Threads),
}

/// Declares shaders for the CPU: for each a struct with its constants and views of its buffers, and in it the constant
/// `SHADER`, a [`CpuShader`](crate::cpu::CpuShader).
///
/// The function after `main` gets this struct and the threads, and runs **all** threads. So it can convert values that do
/// not change, such as materials, once before the loop. `return` in an HLSL shader is `continue` here.
///
/// The names in quotes are those of the HLSL source. There must be the three parts `constant`, `buffer` and `rw`, but each
/// can be empty.
///
/// ```
/// use rustyjolt_compute::cpu::{Slot, Slots, Threads};
/// use rustyjolt_compute::{cpu_shader, shader_struct};
///
/// shader_struct! {
///     /// The constants.
///     pub struct Context { pub count: u32, pub factor: f32 }
/// }
///
/// cpu_shader! {
///     /// Multiplies numbers.
///     pub struct Multiply = "Multiply" [64, 1, 1];
///     constant { context = "gContext": Context }
///     buffer { input = "gInput": f32 }
///     rw { output = "gOutput": f32 }
///     main = multiply;
/// }
///
/// fn multiply(s: &mut Multiply, threads: Threads) {
///     for i in threads.x() {
///         if i >= s.context.count {
///             continue;
///         }
///         s.output.set(i, s.input.get(i) * s.context.factor);
///     }
/// }
///
/// let (context, input, mut output) = ([2, 3.0_f32.to_bits()], [1.0_f32.to_bits(); 4], [0; 4]);
/// let slots = Slots::new(vec![Slot::Read(&context), Slot::Read(&input), Slot::Write(&mut output)]);
/// (Multiply::SHADER.dispatch)(slots, Threads([64, 1, 1]));
/// assert_eq!(output.map(f32::from_bits), [3.0, 3.0, 0.0, 0.0]);
/// ```
#[macro_export]
macro_rules! cpu_shader {
    ($(
        $(#[$meta:meta])*
        $vis:vis struct $name:ident = $shader:literal [$x:expr, $y:expr, $z:expr];
        constant { $($constant:ident = $constant_name:literal: $constant_type:ty),* $(,)? }
        buffer { $($buffer:ident = $buffer_name:literal: $buffer_type:ty),* $(,)? }
        rw { $($rw:ident = $rw_name:literal: $rw_type:ty),* $(,)? }
        main = $main:path;
    )+) => {$(
        $(#[$meta])*
        #[allow(missing_docs)]
        $vis struct $name<'a> {
            $(pub $constant: $constant_type,)*
            $(pub $buffer: $crate::View<'a, $buffer_type>,)*
            $(pub $rw: $crate::ViewMut<'a, $rw_type>,)*
        }

        impl $name<'_> {
            /// The shader, to register it.
            $vis const SHADER: $crate::cpu::CpuShader = $crate::cpu::CpuShader {
                name: $shader,
                group_size: [$x, $y, $z],
                bindings: &[
                    $($crate::cpu::Binding {
                        name: $constant_name,
                        binding_type: $crate::cpu::EBindingType::ConstantBuffer,
                    },)*
                    $($crate::cpu::Binding {
                        name: $buffer_name,
                        binding_type: $crate::cpu::EBindingType::Buffer,
                    },)*
                    $($crate::cpu::Binding {
                        name: $rw_name,
                        binding_type: $crate::cpu::EBindingType::RWBuffer,
                    },)*
                ],
                dispatch: |mut slots, threads| {
                    // The fields are evaluated in this order, which is that of the bindings
                    let mut shader = $name {
                        $($constant: slots.constants(),)*
                        $($buffer: slots.buffer(),)*
                        $($rw: slots.rw_buffer(),)*
                    };
                    $main(&mut shader, threads);
                },
            };
        }
    )+};
}

#[cfg(test)]
mod tests {
    use super::*;

    crate::cpu_shader! {
        struct Sum = "Sum" [2, 1, 1];
        constant { factor = "gFactor": u32, offset = "gOffset": u32 }
        buffer { a = "gA": u32, b = "gB": [u32; 2] }
        rw { c = "gC": u32, count = "gCount": i32 }
        main = sum;
    }

    fn sum(s: &mut Sum, threads: Threads) {
        for i in threads.x() {
            s.c.set(i, s.a.get(i) * s.factor + s.b.get(i)[1] + s.offset);
            s.count.add(0, 1);
        }
    }

    #[test]
    fn slots_have_the_order_of_the_bindings() {
        let names = Sum::SHADER.bindings.iter().map(|b| b.name);
        assert_eq!(names.collect::<Vec<_>>(), ["gFactor", "gOffset", "gA", "gB", "gC", "gCount"]);
        let types = Sum::SHADER.bindings.iter().map(|b| b.binding_type).collect::<Vec<_>>();
        use EBindingType::*;
        assert_eq!(types, [ConstantBuffer, ConstantBuffer, Buffer, Buffer, RWBuffer, RWBuffer]);
        assert_eq!((Sum::SHADER.name, Sum::SHADER.group_size), ("Sum", [2, 1, 1]));

        let (mut c, mut count) = ([0; 3], [0]);
        let slots = Slots::new(vec![
            Slot::Read(&[10]),
            Slot::Read(&[]), // Not set
            Slot::Read(&[1, 2, 3]),
            Slot::Read(&[0, 5, 0, 6]),
            Slot::Write(&mut c),
            Slot::Write(&mut count),
        ]);
        (Sum::SHADER.dispatch)(slots, Threads([4, 1, 1]));
        assert_eq!((c, count), ([15, 26, 30], [4]));
    }

    #[test]
    fn x_is_the_fastest() {
        let ids: Vec<_> = Threads([2, 1, 2]).xyz().collect();
        assert_eq!(ids, [[0, 0, 0], [1, 0, 0], [0, 0, 1], [1, 0, 1]]);
        assert_eq!(Threads([0, 1, 1]).xyz().count(), 0);
        assert_eq!(Threads([2, 1, 2]).x().collect::<Vec<_>>(), [0, 1, 0, 1]);
        assert_eq!(Threads([2, 0, 1]).x().count() + Threads([0, u32::MAX, u32::MAX]).x().count(), 0);
    }
}
