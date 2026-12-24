// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use std::cell::Cell;
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

struct Record {
    input: Vec<u32>,
    output: Vec<u32>,
}

/// The recorded C++ results of one module. Every recorded function must be checked before the value is dropped.
pub struct Golden {
    module: String,
    functions: BTreeMap<String, (Cell<bool>, Vec<Record>)>,
}

/// The inputs of one record, in the order in which the oracle drew them.
pub struct In<'a>(&'a [u32]);

/// The results of the Rust code for one record.
#[derive(Default)]
pub struct Out(Vec<u32>);

/// `golden/<f|d>/<file>`. `RUSTYJOLT_GOLDEN` names another root, for the large nightly files.
pub(crate) fn golden_path(file: &str) -> PathBuf {
    let precision = if cfg!(feature = "double-precision") { "d" } else { "f" };
    let default = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../golden");
    std::env::var_os("RUSTYJOLT_GOLDEN").map_or(default, Into::into).join(precision).join(file)
}

impl Golden {
    /// Loads the file `<module>.jgv`, see `golden_path`.
    pub fn load(module: &str) -> Self {
        let path = golden_path(&format!("{module}.jgv"));
        let bytes = std::fs::read(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
        Self::parse(module, &bytes)
    }

    fn parse(module: &str, bytes: &[u8]) -> Self {
        assert!(bytes.starts_with(b"JGV1") && bytes.len().is_multiple_of(4), "{module}: not a JGV1 file");
        let words: Vec<u32> =
            bytes.as_chunks::<4>().0.iter().map(|c| u32::from_le_bytes([c[0], c[1], c[2], c[3]])).collect();
        let mut at = 1;
        let mut take = |n: usize| {
            at += n;
            &words[at - n..at]
        };
        let mut functions = BTreeMap::new();
        for _ in 0..take(1)[0] {
            let length = take(1)[0] as usize;
            let mut name: Vec<u8> = take(length.div_ceil(4)).iter().flat_map(|w| w.to_le_bytes()).collect();
            name.truncate(length);
            let count = take(1)[0];
            assert!(count > 0, "{module}: no records for a function");
            let records = (0..count)
                .map(|_| {
                    let sizes = take(2);
                    Record { input: take(sizes[0] as usize).to_vec(), output: take(sizes[1] as usize).to_vec() }
                })
                .collect();
            let name = String::from_utf8(name).expect("function names are ASCII");
            assert!(functions.insert(name, (Cell::new(false), records)).is_none());
        }
        assert!(!functions.is_empty() && at == words.len(), "{module}: empty file or trailing data");
        Self { module: module.into(), functions }
    }

    /// Runs `f` on every record of `function` and compares each result bit by bit.
    pub fn check(&self, function: &str, f: impl Fn(&mut In, &mut Out)) {
        let (used, records) =
            self.functions.get(function).unwrap_or_else(|| panic!("{}: no function {function}", self.module));
        used.set(true);
        for (i, record) in records.iter().enumerate() {
            let mut input = In(&record.input);
            let mut out = Out::default();
            f(&mut input, &mut out);
            assert!(input.0.is_empty(), "{}::{function} did not read all inputs", self.module);
            assert!(
                out.0 == record.output,
                "{}::{function} record {i}\n in   {}\n rust {}\n c++  {}",
                self.module,
                show(&record.input),
                show(&out.0),
                show(&record.output)
            );
        }
    }
}

impl Drop for Golden {
    fn drop(&mut self) {
        if !std::thread::panicking() {
            let unused: Vec<_> = self.functions.iter().filter(|(_, (used, _))| !used.get()).map(|(n, _)| n).collect();
            assert!(unused.is_empty(), "{}: recorded but not checked: {unused:?}", self.module);
        }
    }
}

/// The one NaN that the oracle writes for each NaN. The sign of a new NaN is not the same on x86 and arm64.
pub trait Canonical {
    /// `self`, or that NaN.
    #[must_use]
    fn canonical(self) -> Self;
}

impl Canonical for f32 {
    fn canonical(self) -> Self {
        if self.is_nan() { Self::from_bits(0x7fc0_0000) } else { self }
    }
}

impl Canonical for f64 {
    fn canonical(self) -> Self {
        if self.is_nan() { Self::from_bits(0x7ff8_0000_0000_0000) } else { self }
    }
}

/// The saved state of a constraint, a bool and then words, with that NaN for each NaN.
#[must_use]
pub fn canonical_state(state: &[u8]) -> Vec<u8> {
    let mut state = state.to_vec();
    if let Some((_, words)) = state.split_first_mut() {
        for word in words.as_chunks_mut().0 {
            *word = f32::from_le_bytes(*word).canonical().to_le_bytes();
        }
    }
    state
}

fn show(words: &[u32]) -> String {
    words.iter().map(|&w| format!("{w:08x}({:?}) ", f32::from_bits(w))).collect()
}

impl In<'_> {
    /// The next word.
    pub fn u32(&mut self) -> u32 {
        let (first, rest) = self.0.split_first().expect("more inputs read than recorded");
        self.0 = rest;
        *first
    }

    /// The next signed integer.
    pub fn i32(&mut self) -> i32 {
        self.u32() as i32
    }

    /// The next float.
    pub fn f32(&mut self) -> f32 {
        f32::from_bits(self.u32())
    }

    /// The next double.
    pub fn f64(&mut self) -> f64 {
        let low = u64::from(self.u32());
        f64::from_bits(low | u64::from(self.u32()) << 32)
    }

    /// The next `N` words.
    pub fn u32s<const N: usize>(&mut self) -> [u32; N] {
        std::array::from_fn(|_| self.u32())
    }

    /// The next `N` floats.
    pub fn f32s<const N: usize>(&mut self) -> [f32; N] {
        std::array::from_fn(|_| self.f32())
    }

    /// The next `N` doubles.
    pub fn f64s<const N: usize>(&mut self) -> [f64; N] {
        std::array::from_fn(|_| self.f64())
    }
}

impl Out {
    /// Adds a word.
    pub fn u32(&mut self, v: u32) {
        self.0.push(v);
    }

    /// Adds a 64 bit integer.
    pub fn u64(&mut self, v: u64) {
        self.0.extend([v as u32, (v >> 32) as u32]);
    }

    /// Adds a boolean.
    pub fn bool(&mut self, v: bool) {
        self.0.push(v.into());
    }

    /// Adds a float; every NaN counts as the same value.
    pub fn f32(&mut self, v: f32) {
        self.0.push(v.canonical().to_bits());
    }

    /// Adds a double; every NaN counts as the same value.
    pub fn f64(&mut self, v: f64) {
        self.u64(v.canonical().to_bits());
    }

    /// Adds floats.
    pub fn f32s(&mut self, v: &[f32]) {
        v.iter().for_each(|&v| self.f32(v));
    }

    /// Adds doubles.
    pub fn f64s(&mut self, v: &[f64]) {
        v.iter().for_each(|&v| self.f64(v));
    }

    /// Adds words.
    pub fn u32s(&mut self, v: &[u32]) {
        self.0.extend_from_slice(v);
    }
}

#[cfg(test)]
mod tests {
    use super::Golden;

    /// One function `ab` with one record: input 7, output 1.0.
    const FILE: [u32; 8] = [0x3156_474a, 1, 2, 0x6261, 1, 1, 1, 7];

    fn parse(tail: &[u32]) -> Golden {
        Golden::parse("m", &FILE.iter().chain(tail).flat_map(|w| w.to_le_bytes()).collect::<Vec<_>>())
    }

    #[test]
    fn equal_results_pass() {
        parse(&[1.0_f32.to_bits()]).check("ab", |i, o| o.f32(i.u32() as f32 - 6.0));
    }

    #[test]
    #[should_panic(expected = "m::ab record 0")]
    fn another_bit_fails() {
        parse(&[1.0_f32.to_bits()]).check("ab", |i, o| o.f32(i.u32() as f32 - 6.0 + f32::EPSILON));
    }

    #[test]
    #[should_panic(expected = "did not read all inputs")]
    fn unread_input_fails() {
        parse(&[1.0_f32.to_bits()]).check("ab", |_, o| o.f32(1.0));
    }

    #[test]
    #[should_panic(expected = "recorded but not checked")]
    fn unchecked_function_fails() {
        parse(&[0]);
    }

    #[test]
    #[should_panic(expected = "trailing data")]
    fn trailing_data_fails() {
        parse(&[0, 0]);
    }

    #[test]
    #[should_panic(expected = "no records")]
    fn empty_function_fails() {
        let words = [0x3156_474a_u32, 1, 2, 0x6261, 0];
        Golden::parse("m", &words.iter().flat_map(|w| w.to_le_bytes()).collect::<Vec<_>>());
    }
}
