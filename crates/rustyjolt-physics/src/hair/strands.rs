// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::hair::{HairError, HairSettings, Material, RStrand, RVertex, SStrand, SVertex};
use rustyjolt_core::quick_sort;
use rustyjolt_math::Vec3;

impl HairSettings {
    /// Uses all strands to render, simulates a part of them (`simulation_strands_fraction` of the material), and attaches
    /// each render vertex to the closest simulated strand of the same material. It replaces the four lists of vertices and
    /// strands. The selection is that of C++ with the library of clang.
    ///
    /// A strand can have any number of vertices. [`init`](Self::init) refuses a simulated strand that does not have 2 to
    /// 255. An error means that C++ reads out of range or that its result is not defined; the settings do not change.
    pub fn init_render_and_simulation_strands(
        &mut self,
        vertices: &[SVertex],
        strands: &[SStrand],
    ) -> Result<(), HairError> {
        check((1..=256).contains(&self.materials.len()), "The number of materials must be 1 to 256")?;
        check(!strands.is_empty(), "There are no strands")?;
        check(u32::try_from(vertices.len()).is_ok(), "Too many vertices")?;
        check(u32::try_from(strands.len()).is_ok(), "Too many strands")?;
        let mut num_vertices = 0_u64;
        let mut strands_of_material = [0_u32; 256];
        for strand in strands {
            check_range(vertices, strand)?;
            let material = strand.material_index as usize;
            check(material < self.materials.len(), "A strand has a material that does not exist")?;
            strands_of_material[material] += 1;
            num_vertices += u64::from(strand.vertex_count());
        }
        check(num_vertices <= u64::from(u32::MAX), "Too many vertices")?;
        for (material, count) in self.materials.iter().zip(strands_of_material) {
            // C++ converts this number to an integer and sorts that many strands: it is not defined below 0, when it is
            // NaN or above the number of strands
            let simulated = num_simulated(material, count);
            check(
                count == 0 || (simulated >= 0.0 && simulated <= f64::from(count)),
                "simulation_strands_fraction must be 0 to 1",
            )?;
        }

        // Copy the original strands to the render strands
        let mut render_vertices: Vec<RVertex> =
            vertices.iter().map(|v| RVertex { position: v.position, ..Default::default() }).collect();
        let mut sim_vertices: Vec<SVertex> = Vec::new();
        let mut sim_strands: Vec<SStrand> = Vec::new();

        // Order the strands on material index
        let mut indices: Vec<u32> = (0..strands.len() as u32).collect();
        quick_sort(&mut indices, |&a, &b| strands[a as usize].material_index < strands[b as usize].material_index);

        let material_of = |index: u32| strands[index as usize].material_index;
        for material in indices.chunk_by_mut(|&a, &b| material_of(a) == material_of(b)) {
            let material_index = material_of(material[0]);
            let settings_of_material = &self.materials[material_index as usize];

            // Select a random part of the strands to simulate
            shuffle(material, &mut Mt19937::new());
            let count = (num_simulated(settings_of_material, material.len() as u32) as usize).max(1);
            let (simulated, others) = material.split_at_mut(count);
            quick_sort(simulated, |a, b| a < b); // Back to the original order
            for &index in &*simulated {
                let strand = &strands[index as usize];
                let start = sim_vertices.len() as u32;
                sim_strands.push(SStrand::new(start, start + strand.vertex_count(), strand.material_index));
                for v in strand.start_vtx as usize..strand.end_vtx as usize {
                    // Link the render vertex to the simulation vertex
                    render_vertices[v].influences[0].vertex_index = sim_vertices.len() as u32;
                    sim_vertices.push(vertices[v]);
                }
            }

            // Attach the other strands
            for &index in &*others {
                let render_strand = &strands[index as usize];
                let range = render_strand.start_vtx as usize..render_strand.end_vtx as usize;
                let render = &mut render_vertices[range];
                let closest = closest_sim_strand(&sim_vertices, &sim_strands, render, render_strand.material_index)?;
                // There is at least one: each material simulates a strand before it attaches the others
                let closest = sim_strands[closest];
                for rv in render {
                    let mut closest_d_sq = f32::MAX;
                    for cv in closest.start_vtx..closest.end_vtx {
                        let position = Vec3::from(sim_vertices[cv as usize].position);
                        let d_sq = (position - Vec3::from(rv.position)).length_sq();
                        if d_sq < closest_d_sq {
                            closest_d_sq = d_sq;
                            rv.influences[0].vertex_index = cv;
                        }
                    }
                }
            }
        }
        self.render_strands = strands.iter().map(|s| RStrand::new(s.start_vtx, s.end_vtx)).collect();
        self.render_vertices = render_vertices;
        self.sim_vertices = sim_vertices;
        self.sim_strands = sim_strands;
        Ok(())
    }

    /// Gives all strands the same number of vertices, with equal distances, and returns the new vertices. Call it before
    /// [`init_render_and_simulation_strands`](Self::init_render_and_simulation_strands). C++: `sResample`, which replaces
    /// the vertices.
    ///
    /// An error means that C++ reads out of range, or calculates 0/0: a strand without length gets 2 vertices only.
    pub fn resample(
        vertices: &[SVertex],
        strands: &mut [SStrand],
        num_vertices_per_strand: u32,
    ) -> Result<Vec<SVertex>, HairError> {
        let n = num_vertices_per_strand;
        check(n >= 2, "A strand must have at least 2 vertices")?;
        let total = (strands.len() as u64).saturating_mul(u64::from(n));
        check(total <= u64::from(u32::MAX), "Too many vertices")?;

        let mut out = Vec::new();
        check(out.try_reserve_exact(total as usize).is_ok(), "Too many vertices")?;
        for strand in &*strands {
            check_range(vertices, strand)?;
            let length = strand.measure_length(vertices);

            // C++ reads the first 2 vertices and the last one, also for a strand with less than 2 vertices
            let (start, end) = (strand.start_vtx as usize, strand.end_vtx as usize);
            check(start + 1 < vertices.len() && end > 0, "A strand is outside the vertices")?;
            out.push(vertices[start]);

            let mut cur_length = 0.0;
            let mut v0 = start;
            let segment_length_of =
                |i: usize| (Vec3::from(vertices[i + 1].position) - Vec3::from(vertices[i].position)).length();
            let mut segment_length = segment_length_of(v0);
            check(n == 2 || length != 0.0 || segment_length != 0.0, "A strand has no length")?;
            for resampled_point in 1..n - 1 {
                let desired_len = resampled_point as f32 * length / (n - 1) as f32;
                while cur_length + segment_length < desired_len {
                    cur_length += segment_length;
                    v0 += 1;
                    // Only rounding with millions of vertices can go past the strand, and C++ then reads what follows
                    check(v0 + 1 < vertices.len(), "A strand is outside the vertices")?;
                    segment_length = segment_length_of(v0);
                }

                let (v0, v1) = (&vertices[v0], &vertices[v0 + 1]);
                let mut out_v = *v0;
                let fraction = (desired_len - cur_length) / segment_length;
                let p0 = Vec3::from(v0.position);
                out_v.position = (p0 + (Vec3::from(v1.position) - p0) * fraction).store_float3();
                out_v.inv_mass = if v0.inv_mass + (v1.inv_mass - v0.inv_mass) * fraction < 0.5 { 0.0 } else { 1.0 };
                out.push(out_v);
            }
            out.push(vertices[end - 1]);
        }

        for (i, strand) in strands.iter_mut().enumerate() {
            let start = i as u32 * n;
            *strand = SStrand::new(start, start + n, strand.material_index);
        }
        Ok(out)
    }
}

/// The simulated strand of the same material with the smallest distance to the vertices of `render_strand`.
fn closest_sim_strand(
    sim_vertices: &[SVertex],
    sim_strands: &[SStrand],
    render: &[RVertex],
    material_index: u32,
) -> Result<usize, HairError> {
    let position = |v: u32| {
        let vertex = sim_vertices.get(v as usize).map(|v| Vec3::from(v.position));
        vertex.ok_or(HairError::Invalid("A simulated strand without vertices".into()))
    };
    let mut closest_d_sq = f32::MAX;
    let mut closest_strand = 0;
    for (index, sim_strand) in sim_strands.iter().enumerate() {
        if sim_strand.material_index != material_index {
            continue;
        }
        // The first 2 vertices of the simulated strand
        // Wraps for a strand without vertices, as C++
        let v_max = sim_strand.end_vtx.wrapping_sub(1);
        let mut v_next = (sim_strand.start_vtx + 1).min(v_max);
        let mut v_pos = position(sim_strand.start_vtx)?;
        let mut v_next_pos = position(v_next)?;

        let mut d_sq_total = 0.0;
        for rv in render {
            let rv_pos = Vec3::from(rv.position);

            // The closest simulated vertex. The strands do not turn back, so the search only goes forward.
            let mut d_sq = (rv_pos - v_pos).length_sq();
            let mut d_sq_next = (rv_pos - v_next_pos).length_sq();
            while d_sq_next < d_sq {
                v_next = (v_next + 1).min(v_max);
                v_pos = v_next_pos;
                v_next_pos = position(v_next)?;
                d_sq = d_sq_next;
                d_sq_next = (rv_pos - v_next_pos).length_sq();
            }

            d_sq_total += d_sq;
            if d_sq_total > closest_d_sq {
                break;
            }
        }

        if d_sq_total < closest_d_sq {
            closest_d_sq = d_sq_total;
            closest_strand = index;
        }
    }
    Ok(closest_strand)
}

/// How many of the `count` strands of a material are simulated, before the minimum of 1.
fn num_simulated(material: &Material, count: u32) -> f64 {
    (f64::from(material.simulation_strands_fraction) * f64::from(count)).ceil()
}

fn check(condition: bool, message: &'static str) -> Result<(), HairError> {
    if condition { Ok(()) } else { Err(HairError::Invalid(message.into())) }
}

fn check_range(vertices: &[SVertex], strand: &SStrand) -> Result<(), HairError> {
    check(
        strand.start_vtx <= strand.end_vtx && strand.end_vtx as usize <= vertices.len(),
        "A strand is outside the vertices",
    )
}

/// `std::mt19937` with its default seed.
struct Mt19937 {
    state: [u32; 624],
    index: usize,
}

impl Mt19937 {
    fn new() -> Self {
        let mut state = [5489; 624];
        for i in 1..624 {
            let previous = state[i - 1];
            state[i] = 1_812_433_253_u32.wrapping_mul(previous ^ (previous >> 30)).wrapping_add(i as u32);
        }
        Self { state, index: 624 }
    }

    fn bits(&mut self) -> u32 {
        if self.index == 624 {
            for i in 0..624 {
                let y = (self.state[i] & 0x8000_0000) | (self.state[(i + 1) % 624] & 0x7fff_ffff);
                let twist = if y & 1 == 0 { 0 } else { 0x9908_b0df };
                self.state[i] = self.state[(i + 397) % 624] ^ (y >> 1) ^ twist;
            }
            self.index = 0;
        }
        let mut y = self.state[self.index];
        self.index += 1;
        y ^= y >> 11;
        y ^= (y << 7) & 0x9d2c_5680;
        y ^= (y << 15) & 0xefc6_0000;
        y ^ (y >> 18)
    }
}

/// `std::shuffle` of libc++. The number for `0..=d` is made of the low bits of one value, again while it is too large.
fn shuffle(elements: &mut [u32], random: &mut Mt19937) {
    for i in 0..elements.len().saturating_sub(1) {
        let d = (elements.len() - 1 - i) as u32;
        let mask = u32::MAX >> d.leading_zeros();
        let k = loop {
            let k = random.bits() & mask;
            if k <= d {
                break k;
            }
        };
        elements.swap(i, i + k as usize);
    }
}

#[cfg(test)]
mod tests {
    use super::{Mt19937, shuffle};
    use crate::hair::{HairError, HairSettings, Material, NO_INFLUENCE, SStrand, SVertex};
    use rustyjolt_math::Float3;

    /// The orders that libc++ gives for `0..n` with a new `std::mt19937`.
    #[test]
    fn shuffle_as_libcxx() {
        let orders: [&[u32]; 6] = [
            &[0, 1],
            &[0, 1, 2],
            &[4, 3, 0, 2, 1],
            &[4, 7, 3, 1, 2, 6, 0, 5],
            &[14, 10, 0, 8, 5, 15, 9, 12, 7, 11, 1, 4, 13, 6, 3, 16, 2],
            &[
                28, 23, 16, 0, 2, 10, 7, 18, 11, 14, 9, 27, 19, 17, 15, 32, 26, 12, 4, 3, 5, 20, 1, 30, 21, 29, 13, 8,
                24, 22, 6, 25, 31,
            ],
        ];
        for expected in orders {
            let mut order: Vec<u32> = (0..expected.len() as u32).collect();
            shuffle(&mut order, &mut Mt19937::new());
            assert_eq!(order, expected);
        }
    }

    /// Enough numbers to use all the bits of the generator.
    #[test]
    fn long_shuffle_as_libcxx() {
        let mut order: Vec<u32> = (0..70_000).collect();
        shuffle(&mut order, &mut Mt19937::new());
        let hash =
            order.iter().fold(0xcbf2_9ce4_8422_2325_u64, |h, &v| (h ^ u64::from(v)).wrapping_mul(0x100_0000_01b3));
        assert_eq!(hash, 0x15ca_c0c4_c417_114f);
    }

    /// Adds a strand along y from `(x, y, 0)`, and returns it.
    fn strand(vertices: &mut Vec<SVertex>, x: f32, y: f32, num_vertices: u32, material: u32) -> SStrand {
        let start = vertices.len() as u32;
        vertices.extend((0..num_vertices).map(|i| SVertex::new(Float3::new(x, y + i as f32, 0.0), 1.0)));
        SStrand::new(start, start + num_vertices, material)
    }

    fn settings(fraction: f32) -> HairSettings {
        let material = Material { simulation_strands_fraction: fraction, ..Default::default() };
        HairSettings { materials: vec![material], ..Default::default() }
    }

    fn attached_to(settings: &HairSettings, strand: usize) -> Vec<u32> {
        let strand = settings.render_strands[strand];
        let vertices = &settings.render_vertices[strand.start_vtx as usize..strand.end_vtx as usize];
        vertices.iter().map(|v| v.influences[0].vertex_index).collect()
    }

    #[test]
    fn attaches_to_the_closest_strand_and_vertex() {
        // libc++ puts 5 strands in the order 4, 3, 0, 2, 1: the strands 3 and 4 are simulated
        let mut v = Vec::new();
        let strands = [
            strand(&mut v, 0.0, 0.0, 3, 0),
            strand(&mut v, 10.0, 1.0, 4, 0),
            // Equally far from both: the first one is taken
            strand(&mut v, 6.0, 0.0, 3, 0),
            strand(&mut v, 1.0, 0.0, 3, 0),
            strand(&mut v, 11.0, 0.0, 3, 0),
        ];
        let mut s = settings(0.375);
        s.init_render_and_simulation_strands(&v, &strands).unwrap();
        assert_eq!(s.sim_strands, [SStrand::new(0, 3, 0), SStrand::new(3, 6, 0)]);
        assert_eq!(attached_to(&s, 0), [0, 1, 2]);
        // Its vertices are one higher, and the last one is past the end
        assert_eq!(attached_to(&s, 1), [4, 5, 5, 5]);
        assert_eq!(attached_to(&s, 2), [0, 1, 2]);
        assert_eq!(attached_to(&s, 3), [0, 1, 2]);
        assert!(s.render_vertices.iter().all(|r| r.influences[1].vertex_index == NO_INFLUENCE));

        // A second call replaces all
        let first = s.clone();
        s.init_render_and_simulation_strands(&v, &strands).unwrap();
        assert_eq!((s.sim_vertices, s.sim_strands), (first.sim_vertices, first.sim_strands));
        assert_eq!(s.render_vertices, first.render_vertices);
    }

    #[test]
    fn selects_the_strand_along_all_vertices() {
        // The strands 3 and 4 of material 1 are simulated, and the only strand of material 0, which is closer to all
        let mut v = Vec::new();
        let strands = [
            strand(&mut v, 0.5, 4.0, 2, 1),
            strand(&mut v, -0.25, 0.5, 2, 1),
            strand(&mut v, -9.0, 0.0, 2, 1),
            strand(&mut v, 0.0, 0.0, 5, 1),
            strand(&mut v, 1.4, 3.0, 5, 1),
            strand(&mut v, 0.5, 4.0, 2, 0),
        ];
        let mut s = settings(1.0);
        s.materials.push(settings(0.375).materials[0].clone());
        s.init_render_and_simulation_strands(&v, &strands).unwrap();
        assert_eq!(s.sim_strands.len(), 3);
        // The first of them has the vertices 2 to 6: the closest one for each vertex
        assert_eq!(attached_to(&s, 0), [6, 6]);
        // Halfway between two vertices: the first one
        assert_eq!(attached_to(&s, 1), [2, 3]);
    }

    fn refused(fraction: f32, vertices: &[SVertex], strands: &[SStrand]) -> bool {
        let mut s = settings(fraction);
        let result = s.init_render_and_simulation_strands(vertices, strands);
        assert!(result.is_ok() || (s.render_vertices.is_empty() && s.sim_strands.is_empty()));
        matches!(result, Err(HairError::Invalid(_)))
    }

    #[test]
    fn refuses_what_is_not_defined() {
        let mut v = Vec::new();
        let two = [strand(&mut v, 0.0, 0.0, 2, 0), strand(&mut v, 1.0, 0.0, 255, 0)];
        assert!(!refused(1.0, &v, &two));
        // C++ rounds -0.98 up to -0
        assert!(!refused(-0.49, &v, &two));
        for fraction in [-0.5, 1.000_000_1, f32::NAN, f32::INFINITY] {
            assert!(refused(fraction, &v, &two), "{fraction}");
        }
        assert!(refused(1.0, &v, &[]));
        let end = v.len() as u32;
        for bad in [(0, end + 1), (3, 2)] {
            assert!(refused(1.0, &v, &[SStrand::new(bad.0, bad.1, 0)]), "{bad:?}");
        }
        assert!(refused(1.0, &v, &[SStrand::new(0, 2, 1)]));

        let mut s = settings(1.0);
        s.materials.clear();
        assert!(s.init_render_and_simulation_strands(&v, &two).is_err());
        // A material without strands can have any value
        s.materials = vec![settings(f32::NAN).materials[0].clone(); 256];
        s.materials[255] = settings(1.0).materials[0].clone();
        assert!(s.init_render_and_simulation_strands(&v, &[SStrand::new(0, 2, 255)]).is_ok());
        s.materials.push(settings(1.0).materials[0].clone());
        assert!(s.init_render_and_simulation_strands(&v, &[SStrand::new(0, 2, 255)]).is_err());
    }

    #[test]
    fn strands_of_any_length() {
        // The strands 0 and 3 are render only: 1, 300 and no vertices
        let mut v = Vec::new();
        let strands = [
            strand(&mut v, 0.0, 0.0, 1, 0),
            strand(&mut v, 1.0, 0.0, 300, 0),
            strand(&mut v, 2.0, 0.0, 0, 0),
            strand(&mut v, 3.0, 0.0, 3, 0),
            strand(&mut v, 4.0, 0.0, 3, 0),
        ];
        let mut s = settings(0.375);
        s.init_render_and_simulation_strands(&v, &strands).unwrap();
        assert_eq!(s.sim_strands, [SStrand::new(0, 3, 0), SStrand::new(3, 6, 0)]);
        assert_eq!(attached_to(&s, 0), [0]);
        assert_eq!(attached_to(&s, 1)[..4], [0, 1, 2, 2]);
        s.init().unwrap();

        // Simulated, such a strand is accepted here and refused by `init`
        for n in [1, 256] {
            let mut v = Vec::new();
            let strands = [strand(&mut v, 0.0, 0.0, n, 0)];
            let mut s = settings(1.0);
            s.init_render_and_simulation_strands(&v, &strands).unwrap();
            assert!(s.init().is_err());
        }

        // The search of a simulated strand with one vertex stays on it
        let mut s = settings(0.5);
        let one = SStrand::new(0, 1, 0);
        s.init_render_and_simulation_strands(&[SVertex::default()], &[one, one]).unwrap();

        // The first simulated strand has no vertices: the search of C++ reads past the end
        let mut s = settings(0.5);
        let strands = [SStrand::new(0, 0, 0), SStrand::new(0, 1, 0)];
        assert!(s.init_render_and_simulation_strands(&[SVertex::default()], &strands).is_err());
        assert!(s.sim_strands.is_empty() && s.render_vertices.is_empty());
    }

    #[test]
    fn number_of_simulated_strands_in_f64() {
        // 0.1 as f32 is above 0.1
        let mut v = Vec::new();
        let strands: Vec<SStrand> = (0..10).map(|i| strand(&mut v, i as f32, 0.0, 2, 0)).collect();
        let mut s = settings(0.1);
        s.init_render_and_simulation_strands(&v, &strands).unwrap();
        assert_eq!(s.sim_strands.len(), 2);
    }

    #[test]
    fn search_starts_at_the_second_vertex() {
        // Both vertices of the first strand are at the second vertex of the strand 3, which is the closest
        let mut v = Vec::new();
        let first = strand(&mut v, 0.5, 1.0, 1, 0);
        v.push(v[0]);
        let strands = [
            SStrand::new(first.start_vtx, first.end_vtx + 1, 0),
            strand(&mut v, -9.0, 0.0, 2, 0),
            strand(&mut v, -9.0, 0.0, 2, 0),
            strand(&mut v, 0.0, 0.0, 3, 0),
            strand(&mut v, 1.5, 1.0, 2, 0),
        ];
        let mut s = settings(0.375);
        s.init_render_and_simulation_strands(&v, &strands).unwrap();
        assert_eq!(attached_to(&s, 0), [1, 1]);
    }

    #[test]
    fn without_a_distance_the_first_strand_is_taken() {
        // Each distance is finite, their sum is not: the strand of the other material stays the closest one
        let mut v = Vec::new();
        let strands =
            [strand(&mut v, 0.0, 0.0, 2, 0), strand(&mut v, 1.0, 0.0, 2, 1), strand(&mut v, 1.4e19, 0.0, 2, 1)];
        let mut s = settings(1.0);
        s.materials.push(settings(0.5).materials[0].clone());
        s.init_render_and_simulation_strands(&v, &strands).unwrap();
        assert_eq!(s.sim_strands.len(), 2);
        assert_eq!(attached_to(&s, 2), [0, 0]);
    }

    /// A new vertex at the end of a segment has the other values of the start of the segment, as C++.
    #[test]
    fn resample_at_the_end_of_a_segment() {
        let mut v = Vec::new();
        let mut strands = [strand(&mut v, 0.0, 0.0, 3, 0)];
        v[0].length = 7.0;
        let resampled = HairSettings::resample(&v, &mut strands, 3).unwrap();
        assert_eq!((resampled[1].position, resampled[1].length), (v[1].position, 7.0));
    }

    #[test]
    fn resample_refuses_what_is_not_defined() {
        let mut v = Vec::new();
        let good = strand(&mut v, 0.0, 0.0, 3, 0);
        let resample = |strands: &[SStrand], n| {
            let mut changed = strands.to_vec();
            let result = HairSettings::resample(&v, &mut changed, n);
            assert!(result.is_ok() || changed == strands);
            result.map(|vertices| vertices.len())
        };
        assert_eq!(resample(&[good], 2).unwrap(), 2);
        assert_eq!(resample(&[good, good], 255).unwrap(), 510);
        assert_eq!(resample(&[good], 1000).unwrap(), 1000);
        for n in [0, 1] {
            assert!(resample(&[good], n).is_err(), "{n}");
        }
        assert!(resample(&[good, good], u32::MAX).is_err());
        // Outside the vertices, and C++ reads the vertex after the first one
        for bad in [(0, 4), (2, 1), (2, 3), (0, 0)] {
            assert!(resample(&[good, SStrand::new(bad.0, bad.1, 0)], 2).is_err(), "{bad:?}");
        }
        // One vertex or none: the next vertex gives the segment
        assert_eq!(resample(&[SStrand::new(0, 1, 0), SStrand::new(1, 1, 0)], 3).unwrap(), 6);

        // Without length only 2 vertices, the others would be 0/0
        let mut same = [SStrand::new(0, 2, 0)];
        assert!(HairSettings::resample(&[v[0], v[0]], &mut same, 3).is_err());
        assert_eq!(HairSettings::resample(&[v[0], v[0]], &mut same, 2).unwrap(), [v[0], v[0]]);
    }
}
