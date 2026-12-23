// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! C++: `HairCalculateCollisionPlanes.hlsl`

use crate::hair::shaders::HairCalculateCollisionPlanes;
use crate::hair::structs::HairCollisionPlane;
use rustyjolt_compute::cpu::Threads;
use rustyjolt_compute::hlsl::{
    Float3, Float4, get_closest_point_on_line, plane_from_point_and_normal, plane_get_normal, plane_signed_distance,
};

pub(super) fn calculate_collision_planes(s: &mut HairCalculateCollisionPlanes, threads: Threads) {
    // The counts in a buffer of a user can be wrong: nothing is read after its end, where C++ reads other memory
    let num_indices = u32::try_from(s.shape_indices.len()).unwrap_or(u32::MAX);
    for i in threads.x() {
        // Check if this is a valid vertex
        let vtx = i.wrapping_add(s.context.num_strands); // Skip the root of each strand, it's fixed
        if vtx >= s.context.num_vertices {
            continue;
        }

        // Load the vertex
        let pos = s.positions.get(vtx).position;

        // Start with a plane that is far away (i.e. no collision)
        let mut collision_plane = HairCollisionPlane { plane: Float4::new(1.0, 0.0, 0.0, 1.0e6), shape_index: 0 };
        let mut largest_penetration = -1.0e6_f32;

        // Loop over all shapes
        let mut current_idx = 0_u32;
        let mut current_plane = 0_u32;
        for current_shape_idx in 0_u32.. {
            // Find most facing plane
            let mut max_distance = -1.0e6_f32;
            let mut max_plane_normal = Float3::default();
            let mut max_plane_face_info = 0;

            // Get number of faces in this shape
            let nf = s.shape_indices.get(current_idx);
            current_idx = current_idx.wrapping_add(1);
            if nf == 0 {
                break;
            }

            for _ in 0..nf {
                if current_idx >= num_indices {
                    break;
                }

                // Get the plane
                let plane = s.shape_planes.get(current_plane);
                current_plane = current_plane.wrapping_add(1);
                let distance = plane_signed_distance(plane, pos);
                if distance > max_distance {
                    max_distance = distance;
                    max_plane_normal = plane_get_normal(plane);
                    max_plane_face_info = current_idx;
                }

                // Skip over vertex start and end
                current_idx = current_idx.wrapping_add(2);
            }

            // Project point onto that plane, in local space to the vertex
            let mut closest_point = -max_distance * max_plane_normal;

            // Check edges if we're outside the hull (when inside we know the closest face is also the closest point to
            // the surface)
            let is_outside = max_distance > 0.0;
            if is_outside {
                // Loop over edges
                let mut closest_point_dist_sq = 1.0e12_f32;
                let vi = s.shape_indices.get(max_plane_face_info);
                let vi_end = s.shape_indices.get(max_plane_face_info.wrapping_add(1));
                let vertex = |vi| s.shape_vertices.get(s.shape_indices.get(vi));
                let mut p1 = vertex(vi_end.wrapping_sub(1));
                for vi in vi..vi_end.min(num_indices) {
                    // Get edge points
                    let p2 = vertex(vi);

                    // Check if the position is outside the edge (if not, the face will be closer)
                    let p1_p2 = p2 - p1;
                    let p1_pos = p1 - pos;
                    let edge_normal = p1_p2.cross(max_plane_normal);
                    if edge_normal.dot(p1_pos) <= 0.0 {
                        // Get closest point on edge
                        let closest = get_closest_point_on_line(p1_pos, p1_p2);
                        let distance_sq = closest.dot(closest);
                        if distance_sq < closest_point_dist_sq {
                            closest_point_dist_sq = distance_sq;
                            closest_point = closest;
                        }
                    }

                    // Cycle vertex
                    p1 = p2;
                }
            }

            // Check if this is the largest penetration
            let mut normal = -closest_point;
            let normal_length = normal.length();
            let mut penetration = normal_length;
            if is_outside {
                penetration = -penetration;
            } else {
                normal = -normal;
            }
            if penetration > largest_penetration {
                // Calculate contact plane
                normal = if normal_length > 0.0 { normal / normal_length } else { max_plane_normal };
                collision_plane.plane = plane_from_point_and_normal(pos + closest_point, normal);
                collision_plane.shape_index = current_shape_idx;
                largest_penetration = penetration;
            }
        }

        s.collision_planes.set(vtx, collision_plane);
    }
}

#[cfg(test)]
mod tests {
    use crate::hair::shaders::HairCalculateCollisionPlanes;
    use crate::hair::structs::HairUpdateContext;
    use rustyjolt_compute::ShaderType;
    use rustyjolt_compute::cpu::{Slot, Slots, Threads};

    /// Counts that wrap the place in the buffer around, so that it comes back to the first one. C++ reads other memory.
    #[test]
    fn counts_beyond_the_buffer_end_the_loops() {
        let mut context = vec![0; HairUpdateContext::WORDS];
        HairUpdateContext { num_vertices: 1, ..Default::default() }.write(&mut context);
        let indices = [1 << 31, (1 << 31) - 1];
        let mut planes = [0; 8];
        let slots = vec![
            Slot::Read(&context),
            Slot::Read(&[]),
            Slot::Read(&[]),
            Slot::Read(&[]),
            Slot::Read(&indices),
            Slot::Write(&mut planes),
        ];
        (HairCalculateCollisionPlanes::SHADER.dispatch)(Slots::new(slots), Threads([1, 1, 1]));
        assert_ne!(planes, [0; 8]);
    }
}
