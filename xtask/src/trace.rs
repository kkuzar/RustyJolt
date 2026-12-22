// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Finds the first difference between two trace files of `jolt-oracle trace` (format: `oracle/src/Trace.cpp`).

/// Splits a trace into the state bytes of each step.
fn steps(bytes: &[u8]) -> Result<Vec<&[u8]>, String> {
    let mut rest = bytes.strip_prefix(b"JGT1").ok_or("not a JGT1 file")?;
    let mut steps = Vec::new();
    while let Some((size, tail)) = rest.split_first_chunk() {
        let (step, tail) = tail.split_at_checked(u32::from_le_bytes(*size) as usize).ok_or("truncated file")?;
        steps.push(step);
        rest = tail;
    }
    if rest.is_empty() { Ok(steps) } else { Err("truncated file".into()) }
}

fn compare(a: &[u8], b: &[u8]) -> Result<usize, String> {
    let (a, b) = (steps(a)?, steps(b)?);
    for (i, (x, y)) in a.iter().zip(&b).enumerate() {
        if x != y {
            let at = x.iter().zip(*y).position(|(p, q)| p != q).unwrap_or(x.len().min(y.len()));
            let show = |s: &[u8]| format!("{:02x?} of {} bytes", &s[at..s.len().min(at + 16)], s.len());
            return Err(format!("step {i} differs at byte {at}\n first  {}\n second {}", show(x), show(y)));
        }
    }
    match (a.len(), b.len()) {
        (0, 0) => Err("no steps were recorded".into()),
        (n, m) if n == m => Ok(n),
        (n, m) => Err(format!("{n} steps versus {m}")),
    }
}

/// Compares two trace files.
pub fn diff(first: &str, second: &str) -> Result<(), String> {
    let read = |path: &str| std::fs::read(path).map_err(|e| format!("{path}: {e}"));
    println!("{} steps are equal", compare(&read(first)?, &read(second)?)?);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::compare;

    const TRACE: &[u8] = b"JGT1\x02\0\0\0ab\x01\0\0\0c";

    #[test]
    fn equal_traces() {
        assert_eq!(compare(TRACE, TRACE), Ok(2));
    }

    #[test]
    fn reports_the_first_difference() {
        let error = compare(TRACE, b"JGT1\x02\0\0\0ab\x01\0\0\0d").unwrap_err();
        assert!(error.starts_with("step 1 differs at byte 0"), "{error}");
        assert!(compare(TRACE, b"JGT1\x02\0\0\0a").unwrap_err().contains("truncated"));
        assert!(compare(TRACE, b"JGT1\x02\0\0\0ab").unwrap_err().contains("2 steps versus 1"));
        assert!(compare(TRACE, b"JGV1").unwrap_err().contains("not a JGT1"));
        assert!(compare(b"JGT1", b"JGT1").unwrap_err().contains("no steps"));
    }
}
