// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The `.hair` files of <https://www.cemyuksel.com/research/hairmodels/>, which `HairTest` reads, and small files that
//! the tests make themselves. The models of that page are not in this repository and are never downloaded.
//!
//! The format is little endian: a header of 128 bytes (`HAIR`, `u32` strands, `u32` points, `u32` features, `u32`
//! segments of each strand), then, with feature 1, a `u16` of segments for each strand, then, with feature 2, three
//! `f32` for each point. C++ reads it in `HairTest::Initialize` without checks of the sizes.

use crate::Error;
use crate::assets::asset_path;
use rustyjolt_core::sync::{Mutex, lock};
use rustyjolt_math::Float3;
use std::io::Read;
use std::path::{Path, PathBuf};

/// The grooms of the menu. C++: `sGrooms`.
pub(super) const GROOMS: [&str; 3] = ["Straight", "Curly", "Wavy"];

const HEADER_SIZE: usize = 128;
const HAS_SEGMENTS: u32 = 0b01;
const HAS_POINTS: u32 = 0b10;
/// The largest file of the page has 60 MB.
const MAX_FILE_SIZE: u64 = 256 << 20;

/// The folder that replaces `third_party/JoltPhysics/Assets` for the test files.
static FOLDER: Mutex<Option<PathBuf>> = Mutex::new(None);

/// What `HairTest` reads of a file.
#[derive(Debug, PartialEq)]
pub(super) struct GroomFile {
    /// The number of points that the header gives. C++ makes so many unused vertices.
    pub num_points: u32,
    /// The points of each strand, at least one.
    pub strands: Vec<Vec<Float3>>,
}

fn error(text: impl std::fmt::Display) -> Error {
    Error(text.to_string())
}

fn u32_at(data: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes(data[offset..offset + 4].try_into().expect("4 bytes"))
}

/// Reads the bytes of a file, with at most `max_strands` strands. No size of the header is trusted.
pub(super) fn parse(data: &[u8], max_strands: Option<u32>) -> Result<GroomFile, Error> {
    if data.len() < HEADER_SIZE || data[..4] != *b"HAIR" {
        return Err(error("Invalid hair file"));
    }
    let (mut num_strands, num_points, features) = (u32_at(data, 4), u32_at(data, 8), u32_at(data, 12));
    if features & HAS_POINTS == 0 {
        return Err(error("We require points to be defined"));
    }
    let too_short = || error("Invalid hair file: it is shorter than its header says");
    let body = &data[HEADER_SIZE..];
    // Where C++ takes the number of segments of a strand: from the list, or always from the header
    let segments_size = if features & HAS_SEGMENTS != 0 { u64::from(num_strands) * 2 } else { 0 };
    let segments_size = usize::try_from(segments_size).ok().filter(|&size| size <= body.len()).ok_or_else(too_short)?;
    let (segments, points) = body.split_at(segments_size);
    let points = points.as_chunks::<12>().0;
    let points = points.get(..num_points as usize).ok_or_else(too_short)?;

    if let Some(max_strands) = max_strands {
        num_strands = num_strands.min(max_strands);
    }
    // Each strand has at least one point
    if num_strands > num_points {
        return Err(too_short());
    }
    let mut strands = Vec::with_capacity(num_strands as usize);
    let mut points = points.iter();
    for strand in 0..num_strands as usize {
        let offset = if features & HAS_SEGMENTS != 0 { strand * 2 } else { 0 };
        let list = if features & HAS_SEGMENTS != 0 { segments } else { &data[16..] };
        let count = usize::from(u16::from_le_bytes([list[offset], list[offset + 1]])) + 1;
        // C++ counts the points in a `u16`, so that for 65535 segments its loop does not end
        if count > usize::from(u16::MAX) || count > points.len() {
            return Err(too_short());
        }
        let float = |p: &[u8; 12], i: usize| f32::from_bits(u32_at(p, 4 * i));
        strands.push(points.by_ref().take(count).map(|p| Float3::new(float(p, 0), float(p, 1), float(p, 2))).collect());
    }
    Ok(GroomFile { num_points, strands })
}

/// Reads the file of a groom of [`GROOMS`], with the error of C++ when it is not there.
pub(super) fn read(groom: &str, max_strands: Option<u32>) -> Result<GroomFile, Error> {
    let name = format!("w{groom}.hair");
    let path = lock(&FOLDER).as_ref().map_or_else(|| asset_path(&name), |folder| folder.join(&name));
    let file = std::fs::File::open(&path).map_err(|_| {
        error(format!(
            "File {} not found.\n\nwCurly.hair, wStraight.hair and wWavy.hair should be downloaded from \
             https://www.cemyuksel.com/research/hairmodels/ (or by running Assets/download_hair.sh)",
            path.display()
        ))
    })?;
    let mut data = Vec::new();
    file.take(MAX_FILE_SIZE + 1).read_to_end(&mut data).map_err(|e| error(format!("{name}: {e}")))?;
    if data.len() as u64 > MAX_FILE_SIZE {
        return Err(error(format!("{name}: the file is too large")));
    }
    parse(&data, max_strands)
}

/// The bytes of a small groom for the tests, `jolt-samples` makes the same (`TestGroom` in `Main.cpp`). The roots are
/// on the top of the head of `face.bin`, and all numbers are whole, so that both have the same bits.
fn test_groom(groom: usize) -> Vec<u8> {
    const ROOTS: [[i32; 3]; 8] = [
        [-22, -27, 37],
        [-1, -20, 53],
        [17, -13, 48],
        [-40, -4, 41],
        [-19, 4, 59],
        [23, 13, 39],
        [-24, 19, 52],
        [-22, 26, 37],
    ];
    const WAVE: [i32; 4] = [0, 1, 0, -1];
    const NUM_STRANDS: usize = 40;
    let segments = |strand: usize| match groom {
        0 => 5 + strand % 4,
        1 => 12,
        _ => 4 + strand % 3,
    };
    let num_points: usize = (0..NUM_STRANDS).map(|strand| segments(strand) + 1).sum();
    // Curly has the same number of segments for all strands, in the header
    let features = if groom == 1 { HAS_POINTS } else { HAS_POINTS | HAS_SEGMENTS };
    let mut data = b"HAIR".to_vec();
    for value in [NUM_STRANDS as u32, num_points as u32, features, segments(0) as u32] {
        data.extend_from_slice(&value.to_le_bytes());
    }
    data.resize(HEADER_SIZE, 0);
    if features & HAS_SEGMENTS != 0 {
        (0..NUM_STRANDS).for_each(|strand| data.extend_from_slice(&(segments(strand) as u16).to_le_bytes()));
    }
    for strand in 0..NUM_STRANDS {
        let [x, y, z] = ROOTS[strand % ROOTS.len()];
        let ring = (strand / ROOTS.len()) as i32;
        let (x, y) = (x + ring, y - ring);
        let (sign_x, sign_y) = (if x >= -8 { 1 } else { -1 }, if y >= 0 { 1 } else { -1 });
        for point in 0..=segments(strand) as i32 {
            let wave = |phase: i32| WAVE[((point + phase) % 4) as usize] * groom as i32 * 2;
            let position = [x + sign_x * 3 * point + wave(0), y + sign_y * 2 * point + wave(1), z - 6 * point];
            position.iter().for_each(|&v| data.extend_from_slice(&(v as f32).to_le_bytes()));
        }
    }
    data
}

/// Writes the test grooms into `folder` and makes `HairTest` read them there, in place of the models in
/// `third_party/JoltPhysics/Assets`.
pub(crate) fn use_test_grooms(folder: &Path) -> std::io::Result<()> {
    for (index, groom) in GROOMS.iter().enumerate() {
        std::fs::write(folder.join(format!("w{groom}.hair")), test_groom(index))?;
    }
    *lock(&FOLDER) = Some(folder.to_path_buf());
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn set(data: &mut [u8], offset: usize, value: u32) {
        data[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
    }

    #[test]
    fn reads_the_test_grooms() {
        for (groom, num_points) in [(0, 300), (1, 520), (2, 239)] {
            let data = test_groom(groom);
            let file = parse(&data, None).ok().unwrap();
            assert_eq!((file.strands.len(), file.num_points), (40, num_points));
            assert_eq!(file.strands.iter().map(Vec::len).sum::<usize>(), num_points as usize);
            assert_eq!(parse(&data, Some(3)).ok().unwrap().strands, file.strands[..3]);
            assert_eq!(parse(&data, Some(100)).ok().unwrap(), file);
        }
    }

    #[test]
    fn refuses_hostile_files() {
        for groom in 0..3 {
            let data = test_groom(groom);
            for length in 0..data.len() {
                assert!(parse(&data[..length], None).is_err(), "{length} of {}", data.len());
            }
            // Too many strands or points for the file, no points, another magic
            for (offset, value) in [(4, u32::MAX), (4, 1000), (8, u32::MAX), (8, 1000), (8, 0), (12, 1), (0, 0)] {
                let mut bad = data.clone();
                set(&mut bad, offset, value);
                assert!(parse(&bad, None).is_err(), "{value} at {offset}");
            }
        }
        // Constant segments: more than there are points, and the number that C++ cannot count
        for segments in [1000, u32::from(u16::MAX)] {
            let mut bad = test_groom(1);
            set(&mut bad, 16, segments);
            assert!(parse(&bad, None).is_err());
        }
        // A limit on the strands does not make the size of the list of segments smaller
        let mut bad = test_groom(0);
        set(&mut bad, 4, u32::MAX);
        assert!(parse(&bad, Some(1)).is_err());
    }
}
