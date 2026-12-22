// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use std::cell::Cell;
use std::collections::BTreeMap;
use std::path::Path;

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

impl Golden {
    /// Loads `golden/<f|d>/<module>.jgv`. `RUSTYJOLT_GOLDEN` names another root, for the large nightly files.
    pub fn load(module: &str) -> Self {
        let precision = if cfg!(feature = "double-precision") { "d" } else { "f" };
        let default = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../golden");
        let root = std::env::var_os("RUSTYJOLT_GOLDEN").map_or(default, Into::into);
        let path = root.join(precision).join(format!("{module}.jgv"));
        let bytes = std::fs::read(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
        assert_eq!(&bytes[..4], b"JGV1");

        let words: Vec<u32> = bytes.chunks_exact(4).map(|c| u32::from_le_bytes([c[0], c[1], c[2], c[3]])).collect();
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
            let records = (0..count)
                .map(|_| {
                    let sizes = take(2);
                    Record { input: take(sizes[0] as usize).to_vec(), output: take(sizes[1] as usize).to_vec() }
                })
                .collect();
            let name = String::from_utf8(name).expect("function names are ASCII");
            assert!(functions.insert(name, (Cell::new(false), records)).is_none());
        }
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
        self.0.push(if v.is_nan() { 0x7fc0_0000 } else { v.to_bits() });
    }

    /// Adds a double; every NaN counts as the same value.
    pub fn f64(&mut self, v: f64) {
        self.u64(if v.is_nan() { 0x7ff8_0000_0000_0000 } else { v.to_bits() });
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
