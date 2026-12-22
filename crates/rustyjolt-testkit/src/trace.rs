// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::golden::golden_path;
use std::path::Path;

/// The state of a simulation after each step, as `jolt-oracle trace` writes it (format: `oracle/src/Trace.cpp`).
#[derive(Debug)]
pub struct Trace {
    real_size: usize,
    steps: Vec<Step>,
}

#[derive(Debug)]
enum Step {
    Bytes(Vec<u8>),
    Hash(u64),
}

/// Reads `oracle/scenes/<name>.scene` (format: `README.md` there): the words of each line that is not empty.
pub fn scene(name: &str) -> Vec<Vec<String>> {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join(format!("../../oracle/scenes/{name}.scene"));
    let text = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    let words = |line: &str| line.split('#').next().unwrap_or("").split_whitespace().map(String::from).collect();
    text.lines().map(words).filter(|words: &Vec<String>| !words.is_empty()).collect()
}

impl Default for Trace {
    /// A trace without steps, in the precision of this build.
    fn default() -> Self {
        Self { real_size: if cfg!(feature = "double-precision") { 8 } else { 4 }, steps: Vec::new() }
    }
}

impl Trace {
    /// Loads the golden trace of a scene.
    pub fn load(scene: &str) -> Self {
        let path = ["jgt", "jgh"].map(|e| golden_path(&format!("{scene}.{e}"))).into_iter().find(|p| p.exists());
        let path = path.unwrap_or_else(|| panic!("no golden trace of {scene}"));
        let bytes = std::fs::read(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
        Self::parse(&bytes).unwrap_or_else(|e| panic!("{}: {e}", path.display()))
    }

    /// Reads a file of `jolt-oracle trace`.
    pub fn parse(bytes: &[u8]) -> Result<Self, String> {
        let (magic, rest) = bytes.split_first_chunk().ok_or("truncated file")?;
        let (real_size, mut rest) = rest.split_first_chunk().ok_or("truncated file")?;
        let real_size = u32::from_le_bytes(*real_size) as usize;
        if real_size != 4 && real_size != 8 {
            return Err(format!("{real_size} is not the size of a float or a double"));
        }
        let mut steps = Vec::new();
        while !rest.is_empty() {
            let (step, tail) = match magic {
                b"JGT2" => {
                    let (size, tail) = rest.split_first_chunk().ok_or("truncated file")?;
                    let (step, tail) =
                        tail.split_at_checked(u32::from_le_bytes(*size) as usize).ok_or("truncated file")?;
                    (Step::Bytes(step.to_vec()), tail)
                }
                b"JGH2" => {
                    let (hash, tail) = rest.split_first_chunk().ok_or("truncated file")?;
                    (Step::Hash(u64::from_le_bytes(*hash)), tail)
                }
                _ => return Err("not a JGT2 or JGH2 file".into()),
            };
            steps.push(step);
            rest = tail;
        }
        if steps.is_empty() {
            return Err("no steps were recorded".into());
        }
        Ok(Self { real_size, steps })
    }

    /// Adds a step. With [`Trace::default`] and [`Trace::to_bytes`] this writes a file for `cargo xtask diff`.
    pub fn push(&mut self, bytes: &[u8]) {
        self.steps.push(Step::Bytes(bytes.to_vec()));
    }

    /// The content of a `.jgt` file. Panics when this trace has only hashes.
    pub fn to_bytes(&self) -> Vec<u8> {
        let mut file = b"JGT2".to_vec();
        file.extend((self.real_size as u32).to_le_bytes());
        for step in &self.steps {
            let Step::Bytes(bytes) = step else { panic!("the trace has only hashes") };
            file.extend((bytes.len() as u32).to_le_bytes());
            file.extend(bytes);
        }
        file
    }

    /// The number of steps.
    pub fn num_steps(&self) -> usize {
        self.steps.len()
    }

    /// Keeps only the first steps.
    pub fn truncate(&mut self, num_steps: usize) {
        self.steps.truncate(num_steps);
    }

    /// Compares step `index` with `bytes`, the same data from Rust. The error names the first field that differs.
    pub fn check(&self, index: usize, bytes: &[u8]) -> Result<(), String> {
        self.compare_step(index, &Step::Bytes(bytes.to_vec()))
    }

    /// Compares all steps and returns their number.
    pub fn compare(&self, other: &Self) -> Result<usize, String> {
        if self.real_size != other.real_size {
            return Err("single versus double precision".into());
        }
        for (i, step) in other.steps.iter().take(self.steps.len()).enumerate() {
            self.compare_step(i, step)?;
        }
        match (self.steps.len(), other.steps.len()) {
            (n, m) if n == m => Ok(n),
            (n, m) => Err(format!("{n} steps versus {m}")),
        }
    }

    fn compare_step(&self, index: usize, other: &Step) -> Result<(), String> {
        let first = self.steps.get(index).ok_or_else(|| format!("step {index} was not recorded"))?;
        let (Step::Bytes(a), Step::Bytes(b)) = (first, other) else {
            let equal = first.hash() == other.hash();
            return if equal { Ok(()) } else { Err(format!("step {index} has another hash")) };
        };
        if a == b {
            return Ok(());
        }
        let at = a.iter().zip(b).position(|(p, q)| p != q).unwrap_or(a.len().min(b.len()));
        let (field, start, size) = describe(a, at, self.real_size);
        let show = |bytes: &[u8]| match bytes.get(start..start + size) {
            Some(&[a, b, c, d]) => {
                let word = u32::from_le_bytes([a, b, c, d]);
                format!("{word:#010x} ({:?})", f32::from_bits(word))
            }
            Some(&[a, b, c, d, e, f, g, h]) => {
                let word = u64::from_le_bytes([a, b, c, d, e, f, g, h]);
                format!("{word:#018x} ({:?})", f64::from_bits(word))
            }
            bytes => format!("{bytes:02x?}"),
        };
        Err(format!("step {index}, byte {at}: {field}\n first  {}\n second {}", show(a), show(b)))
    }
}

impl Step {
    /// `HashBytes` of C++ (FNV-1a).
    fn hash(&self) -> u64 {
        match self {
            Step::Hash(hash) => *hash,
            Step::Bytes(bytes) => bytes
                .iter()
                .fold(0xcbf2_9ce4_8422_2325, |hash, &byte| (hash ^ u64::from(byte)).wrapping_mul(0x100_0000_01b3)),
        }
    }
}

/// The name, the start and the size of the value that contains byte `at`. Reads only bytes before `at`, which are the
/// same in both traces, and the ID or type of the item with that byte.
fn describe(step: &[u8], at: usize, real_size: usize) -> (String, usize, usize) {
    let word = |i: usize| step.get(i..i + 4).map_or(0, |b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]));
    let mut end = 0;
    // Walks over `count` values of `size` bytes
    let mut value = |name: &str, count: usize, size: usize| {
        let start = end;
        end += count * size;
        let index = at.saturating_sub(start) / size;
        let name = if count > 1 { format!("{name} [{index}]") } else { name.into() };
        if at < end { Err((name, start + index * size, size)) } else { Ok(start) }
    };
    let mut walk = || {
        value("update error", 1, 4)?;
        let num_bodies = word(value("number of bodies", 1, 4)?);
        let mut has_motion = Vec::new();
        for i in 0..num_bodies {
            let id = word(value(&format!("ID of body {i}"), 1, 4)?);
            has_motion.push(word(value(&format!("body {id:#x} has motion properties"), 1, 4)?) != 0);
            value(&format!("body {id:#x} bounds"), 6, 4)?;
        }
        let num_callbacks = word(value("number of callbacks", 1, 4)?);
        for i in 0..num_callbacks {
            let size = value(&format!("size of callback {i}"), 1, 4)?;
            let kind = ["validate", "added", "persisted", "removed", "activated", "deactivated", "solved"]
                .get(word(size + 4) as usize)
                .unwrap_or(&"?");
            value(&format!("callback {i} ({kind}), word"), word(size) as usize, 4)?;
        }
        value("hash of the scene", 1, 8)?;
        value("saved parts", 1, 1)?;
        value("previous delta time", 1, 4)?;
        value("gravity", 3, 4)?;
        value("number of saved bodies", 1, 4)?;
        for (i, has_motion) in has_motion.into_iter().enumerate() {
            let id = word(value(&format!("ID of saved body {i}"), 1, 4)?);
            let mut field = |name: &str, count, size| value(&format!("body {id:#x} {name}"), count, size);
            field("active", 1, 1)?;
            field("position", 3, real_size)?;
            field("rotation", 4, 4)?;
            if has_motion {
                field("linear velocity", 3, 4)?;
                field("angular velocity", 3, 4)?;
                field("force", 3, 4)?;
                field("torque", 3, 4)?;
                if real_size == 8 {
                    field("sleep test offset", 3, 8)?;
                }
                field("sleep test spheres", 12, 4)?;
                field("sleep test timer", 1, 4)?;
                field("allow sleeping", 1, 1)?;
            }
        }
        let num_pairs = word(value("number of body pairs", 1, 4)?);
        for i in 0..num_pairs {
            value(&format!("body pair {i} IDs"), 2, 4)?;
            value(&format!("body pair {i} relative position"), 3, 4)?;
            value(&format!("body pair {i} relative rotation"), 3, 4)?;
            let num_manifolds = word(value(&format!("body pair {i} number of manifolds"), 1, 4)?);
            for j in 0..num_manifolds {
                let mut field =
                    |name: &str, count, size| value(&format!("body pair {i}, manifold {j} {name}"), count, size);
                field("key", 4, 4)?;
                let start = field("number of points", 1, 2)?;
                field("normal", 3, 4)?;
                field("friction impulses", 3, 4)?;
                for k in 0..step[start] {
                    field(&format!("point {k} (on 1, on 2, impulse)"), 7, 4)?;
                }
            }
        }
        let num_ccd = word(value("number of CCD contacts", 1, 4)?);
        for i in 0..num_ccd {
            value(&format!("CCD contact {i} key"), 4, 4)?;
        }
        value("number of constraints", 1, 4)
    };
    match walk() {
        Err(found) => found,
        Ok(start) => ("constraints, 4 bytes from here".into(), start + (at - start) / 4 * 4, 4),
    }
}

#[cfg(test)]
mod tests {
    use super::{Trace, scene};
    use std::path::Path;

    const TRACE: &[u8] = b"JGT2\x04\0\0\0\x02\0\0\0ab\x01\0\0\0c";

    fn compare(a: &[u8], b: &[u8]) -> Result<usize, String> {
        Trace::parse(a)?.compare(&Trace::parse(b)?)
    }

    #[test]
    fn equal_traces() {
        assert_eq!(compare(TRACE, TRACE), Ok(2));
        // FNV-1a of "a"
        let hashes = b"JGH2\x04\0\0\0\x8c\xec\x01\x86\x4c\xdc\x63\xaf";
        assert_eq!(compare(hashes, b"JGT2\x04\0\0\0\x01\0\0\0a"), Ok(1));
        assert!(compare(hashes, b"JGT2\x04\0\0\0\x01\0\0\0b").unwrap_err().contains("another hash"));
    }

    #[test]
    fn reports_the_first_difference() {
        let error = compare(TRACE, b"JGT2\x04\0\0\0\x02\0\0\0ab\x01\0\0\0d").unwrap_err();
        assert!(error.starts_with("step 1, byte 0: update error"), "{error}");
        assert!(compare(TRACE, b"JGT2\x04\0\0\0\x02\0\0\0a").unwrap_err().contains("truncated"));
        assert!(compare(TRACE, b"JGT2\x04\0\0\0\x02\0\0\0ab").unwrap_err().contains("2 steps versus 1"));
        assert!(compare(TRACE, b"JGT2\x08\0\0\0\x02\0\0\0ab").unwrap_err().contains("precision"));
        assert!(compare(TRACE, b"JGV1\x04\0\0\0a").unwrap_err().contains("not a JGT2"));
        assert!(compare(TRACE, b"JGT2\0\0\0\0\x02\0\0\0ab").unwrap_err().contains("not the size"));
        assert!(compare(b"JGT2\x04\0\0\0", TRACE).unwrap_err().contains("no steps"));
    }

    /// `FreeFall` has one body and, in the first step, one callback.
    #[test]
    fn names_the_field() {
        let trace = Trace::load("FreeFall");
        let super::Step::Bytes(bytes) = &trace.steps[0] else { panic!("only hashes") };
        assert_eq!(trace.check(0, bytes), Ok(()));
        let real = if cfg!(feature = "double-precision") { 8 } else { 4 };
        let velocity = 98 + 3 * real + 16;
        for (at, field) in [
            (16, "body 0x800000 bounds [0]"),
            (40, "number of callbacks"),
            (48, "callback 0 (activated), word [0]"),
            (52, "callback 0 (activated), word [1]"),
            (98 + real, "body 0x800000 position [1]"),
            (velocity + 9, "body 0x800000 linear velocity [2]"),
            (bytes.len() - 13, "body 0x800000 allow sleeping"),
            (bytes.len() - 9, "number of body pairs"),
            (bytes.len() - 1, "number of constraints"),
        ] {
            let mut other = bytes.clone();
            other[at] ^= 1;
            let error = trace.check(0, &other).unwrap_err();
            assert!(error.contains(field), "byte {at}: {error}");
        }
    }

    /// In step 20 the sphere of `HelloWorld` has one contact with one point. After it there are only two counts.
    #[test]
    fn names_the_contact() {
        let trace = Trace::load("HelloWorld");
        let super::Step::Bytes(bytes) = &trace.steps[20] else { panic!("only hashes") };
        let mut other = bytes.clone();
        other[bytes.len() - 9] ^= 1;
        let error = trace.check(20, &other).unwrap_err();
        assert!(error.contains("body pair 0, manifold 0 point 0 (on 1, on 2, impulse) [6]"), "{error}");
    }

    #[test]
    fn writes_what_it_reads() {
        let trace = Trace::load("FreeFall");
        let mut copy = Trace::default();
        for step in &trace.steps {
            let super::Step::Bytes(bytes) = step else { panic!("only hashes") };
            copy.push(bytes);
        }
        assert_eq!(Trace::parse(&copy.to_bytes()).unwrap().compare(&trace), Ok(60));
    }

    #[test]
    fn every_scene_has_a_golden_trace() {
        let folder = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../oracle/scenes");
        let mut count = 0;
        for entry in std::fs::read_dir(folder).unwrap() {
            let path = entry.unwrap().path();
            if path.extension().is_some_and(|e| e == "scene") {
                let name = path.file_stem().unwrap().to_str().unwrap();
                let steps = scene(name).iter().find(|line| line[0] == "steps").unwrap()[1].parse();
                assert_eq!(Ok(Trace::load(name).num_steps()), steps, "{name}");
                count += 1;
            }
        }
        assert!(count > 0);
    }
}
