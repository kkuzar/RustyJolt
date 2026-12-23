// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! C++: `HairSettings::Init` and `sHairSettingsFindClosestTriangle`

use crate::hair::{
    GradientSampler, GridSampler, HAIR_NUM_SVERTEX_INFLUENCES, HairError, HairSettings, NO_INFLUENCE, SVertexInfluence,
    SkinPoint,
};
use rustyjolt_core::quick_sort;
use rustyjolt_geometry::closest_point::{get_bary_centric_coordinates_triangle, get_closest_point_on_triangle};
use rustyjolt_geometry::{AABBTreeBuilder, AABox, Content, IndexedTriangle, TriangleSplitter};
use rustyjolt_math::{Float3, Float4, Mat44, Quat, Vec3, Vec4, asin, std_max};

impl HairSettings {
    /// Calculates all other members from the strands, the scalp and the materials. Returns the largest squared distance of
    /// a root to the scalp, which shows if the hair fits. It can be called again after a change.
    ///
    /// The roots move to the scalp. Without skin points a call does what C++ does: the neutral density is added to what
    /// is there, and the weights are summed in the order that they have.
    ///
    /// With skin points C++ reads out of range: it appends new ones and takes the strand of each, or it has no scalp for
    /// the old ones. Here they are replaced, the neutral density starts at zero, and a root that is where its skin point
    /// says stays, so that a second call on the same groom gives the same bits, except for the returned distance.
    pub fn init(&mut self) -> Result<f32, HairError> {
        self.validate_inputs()?;
        let repeat = !self.skin_points.is_empty();
        let max_dist_sq = self.attach_to_scalp()?;
        self.init_strands()?;
        self.init_skin_points()?;
        self.init_grid(repeat);
        self.init_render_vertices(repeat);
        Ok(max_dist_sq)
    }

    /// Finds the skin point of each strand and moves the root to it.
    fn attach_to_scalp(&mut self) -> Result<f32, HairError> {
        let old = std::mem::take(&mut self.skin_points);
        if self.scalp_triangles.is_empty() {
            return Ok(0.0);
        }

        // Build a tree for all scalp triangles
        let triangles: Vec<_> = (0..)
            .zip(&self.scalp_triangles)
            .map(|(i, t)| IndexedTriangle::new(t.idx[0], t.idx[1], t.idx[2], i, 0))
            .collect();
        let tree = AABBTreeBuilder::build(&self.scalp_vertices, &triangles, TriangleSplitter::Binning, 8)
            .map_err(|_| invalid("The triangles of the scalp give a tree that is too deep"))?;

        let mut max_dist_sq = 0.0;
        for (i, strand) in self.sim_strands.iter().enumerate() {
            // Where the root moves to when the skin point is used
            let project = |sp: &SkinPoint| {
                let [v0, v1, v2] = self.scalp_triangle(sp.triangle_index);
                (sp.u * v0 + sp.v * v1 + (1.0 - sp.u - sp.v) * v2).store_float3()
            };
            let root = &self.sim_vertices[strand.start_vtx as usize].position;

            let mut skin_point = SkinPoint::default();
            let mut closest_dist_sq = f32::MAX;
            self.find_closest_triangle(Vec3::from(*root), &tree, 0, &mut closest_dist_sq, &mut skin_point);
            max_dist_sq = std_max(max_dist_sq, closest_dist_sq);

            // A root that was already moved to its skin point stays, else the next `init` would move it a little
            let bits = |p: Float3| [p.x, p.y, p.z].map(f32::to_bits);
            if let Some(old) = old.get(i)
                && (old.triangle_index as usize) < self.scalp_triangles.len()
                && bits(project(old)) == bits(*root)
            {
                skin_point = *old;
            }

            // Project root to the triangle as we will during simulation.
            // This ensures that we calculate the Bishop frame for the root correctly.
            let projected = project(&skin_point);
            self.sim_vertices[strand.start_vtx as usize].position = projected;
            self.skin_points.push(skin_point);
        }
        Ok(max_dist_sq)
    }

    fn scalp_triangle(&self, index: u32) -> [Vec3; 3] {
        self.scalp_triangles[index as usize].idx.map(|i| Vec3::from(self.scalp_vertices[i as usize]))
    }

    /// C++: `sHairSettingsFindClosestTriangle`
    fn find_closest_triangle(
        &self,
        point: Vec3,
        tree: &AABBTreeBuilder,
        node: usize,
        closest_dist_sq: &mut f32,
        skin_point: &mut SkinPoint,
    ) {
        match tree.nodes[node].content {
            Content::Children([mut child0, mut child1]) => {
                // Order so that the first one is closest
                let mut dist_sq0 = tree.nodes[child0].bounds.get_sq_distance_to(point);
                let mut dist_sq1 = tree.nodes[child1].bounds.get_sq_distance_to(point);
                if dist_sq1 < dist_sq0 {
                    std::mem::swap(&mut child0, &mut child1);
                    std::mem::swap(&mut dist_sq0, &mut dist_sq1);
                }

                // Visit in order of closeness
                if dist_sq0 < *closest_dist_sq {
                    self.find_closest_triangle(point, tree, child0, closest_dist_sq, skin_point);
                }
                if dist_sq1 < *closest_dist_sq {
                    self.find_closest_triangle(point, tree, child1, closest_dist_sq, skin_point);
                }
            }
            Content::Triangles(begin, count) => {
                for t in &tree.triangles[begin..begin + count] {
                    let [v0, v1, v2] = t.idx.map(|i| Vec3::from(self.scalp_vertices[i as usize]) - point);

                    // Check if it is the closest triangle
                    let (closest_point, _) = get_closest_point_on_triangle::<false>(v0, v1, v2);
                    let dist_sq = closest_point.length_sq();
                    if dist_sq < *closest_dist_sq {
                        *closest_dist_sq = dist_sq;
                        skin_point.triangle_index = t.material_index;

                        // Get barycentric coordinates of attachment point
                        let (_, u, v, _) = get_bary_centric_coordinates_triangle(v0, v1, v2);
                        (skin_point.u, skin_point.v) = (u, v);
                    }
                }
            }
        }
    }

    /// Strand fractions, rod lengths and frames.
    fn init_strands(&mut self) -> Result<(), HairError> {
        // Outside loop to avoid reallocations
        let (mut r, mut x, mut k, mut g, mut bishop) = (Vec::new(), Vec::new(), Vec::new(), Vec::new(), Vec::new());
        self.max_vertices_per_strand = 0;
        for &strand in &self.sim_strands {
            // Calculate max number of vertices per strand
            let vertex_count = strand.vertex_count() as usize;
            self.max_vertices_per_strand = self.max_vertices_per_strand.max(strand.vertex_count());

            // Calculate strand fraction for each vertex
            let total_length = strand.measure_length(&self.sim_vertices);
            let vertices = &mut self.sim_vertices[strand.start_vtx as usize..strand.end_vtx as usize];
            let mut cur_length = 0.0;
            for i in 0..vertex_count - 1 {
                vertices[i].strand_fraction = cur_length / total_length;
                cur_length += (Vec3::from(vertices[i + 1].position) - Vec3::from(vertices[i].position)).length();
            }
            vertices[vertex_count - 1].strand_fraction = 1.0;

            // Particles
            // i=0     1       2
            // +------>+------>+
            //    x1      x2
            //
            // Let r_i be the edge between particle i - 1 and i in the rest pose
            // Let x_i be the edge between particle i - 1 and i in the deformed pose
            //
            // The force on particle i is:
            // f_i = k_i * (r_i - x_i) - k_{i+1} * (r_{i+1} - x_{i+1})
            // Where k_i = 1 / compliance_i
            //
            // We want to counter gravity, so:
            // f_i = -m_i * g
            //
            // Rearranging gives:
            // x_{i+1} * k_{i+1} - x_i * k_i = k_{i+1} * r_{i+1} - k_i * r_i + m_i * g
            //
            // Solving this with Gauss Seidel iteration:
            // x_i = (k_i * r_i - k_{i+1} * (r_{i+1} - x_{i+1}) - m_i * g) / k_i

            // Rest edge, deformed edge, spring constant and gravity. The first element is unused.
            for list in [&mut r, &mut x, &mut k, &mut g] {
                list.clear();
                list.push(Vec3::nan());
            }

            let material = &self.materials[strand.material_index as usize];
            let gravity_sampler = GradientSampler::new(&material.gravity_factor);
            for pair in vertices.windows(2) {
                let (v1, v2) = (&pair[0], &pair[1]);
                let edge = Vec3::from(v2.position) - Vec3::from(v1.position);
                r.push(edge);
                x.push(edge);
                const MIN_COMPLIANCE: f32 = 1.0e-10;
                let bend_compliance = 1.0 / std_max(MIN_COMPLIANCE, material.get_bend_compliance(v2.strand_fraction));
                let stretch_compliance = 1.0 / std_max(MIN_COMPLIANCE, material.stretch_compliance);
                k.push(Vec3::new(bend_compliance, bend_compliance, stretch_compliance));
                g.push(if v2.inv_mass > 0.0 {
                    (material.gravity_preload_factor / v2.inv_mass)
                        * self.initial_gravity
                        * gravity_sampler.sample(v2.strand_fraction)
                } else {
                    Vec3::zero()
                });
            }

            // Solve for x
            if material.gravity_preload_factor > 0.0 {
                for _ in 0..10 {
                    // Don't modify the 1st vertex since it's fixed
                    // Loop backwards so that we can use the latest value of x[i + 1]
                    for i in (1..vertex_count).rev() {
                        // Calculate reference frame for this edge
                        let frame_x = x[i].normalized();
                        let frame_y = frame_x.get_normalized_perpendicular();
                        let frame_z = frame_x.cross(frame_y);
                        let frame = frame(frame_y, frame_z, frame_x);

                        // Gauss Seidel iteration
                        // Note that we take all quantities to local space so that we can separate bend and stretch
                        // compliance and apply those as a simple vector multiplication
                        let mut x_local =
                            k[i] * frame.multiply_3x3_transposed(r[i]) - frame.multiply_3x3_transposed(g[i]);
                        if i < vertex_count - 1 {
                            x_local -= k[i + 1] * frame.multiply_3x3_transposed(r[i + 1] - x[i + 1]);
                        }
                        x[i] = frame.multiply_3x3(x_local / k[i]);
                    }
                }
            }

            // Calculate the Bishop frame for the first rod in the strand
            bishop.clear();
            {
                let (length, tangent) = direction(x[1]);
                vertices[0].length = length;
                let normal = tangent.get_normalized_perpendicular();
                let binormal = tangent.cross(normal);
                let frame = rotation(frame(normal, binormal, tangent).get_quaternion().normalized())?;
                bishop.push(frame);
                vertices[0].bishop = frame.store_float4();
            }

            // Calculate the Bishop frames for the rest of the rods in the strand
            for i in 1..vertex_count - 1 {
                // Get the normal and tangent of the first rod's Bishop frame (that was already calculated)
                let r1_frame = Mat44::rotation(bishop[i - 1]);
                let tangent1 = r1_frame.get_axis_z();
                let normal1 = r1_frame.get_axis_x();

                // Calculate the Bishop frame for the 2nd rod
                let (length, tangent2) = direction(x[i + 1]);
                vertices[i].length = length;
                let mut t1_cross_t2 = tangent1.cross(tangent2);
                let sin_angle = t1_cross_t2.length();
                let mut normal2 = normal1;
                if sin_angle > 1.0e-6 {
                    // Rotate normal2
                    t1_cross_t2 /= sin_angle;
                    normal2 = Quat::rotation(t1_cross_t2, asin(sin_angle)) * normal2;

                    // Ensure normal2 is perpendicular to tangent2
                    normal2 -= normal2.dot(tangent2) * tangent2;
                    normal2 = normal2.normalized();
                }
                let binormal2 = tangent2.cross(normal2);
                bishop.push(rotation(frame(normal2, binormal2, tangent2).get_quaternion().normalized())?);

                // Calculate the delta, used in simulation
                vertices[i].omega0 = (bishop[i - 1].conjugated() * bishop[i]).normalized().store_float4();

                // Calculate the Bishop frame in the modeled pose for initializing the simulation
                let modeled_tangent2 =
                    (Vec3::from(vertices[i + 1].position) - Vec3::from(vertices[i].position)).normalized();
                let modeled_bishop = rotation(Quat::from_to(tangent2, modeled_tangent2) * bishop[i])?;
                vertices[i].bishop = modeled_bishop.store_float4();
            }

            // Copy Bishop frame to the last vertex
            vertices[vertex_count - 1].bishop = vertices[vertex_count - 2].bishop;
        }
        Ok(())
    }

    /// Calculates how to go from the frame of the triangle to the Bishop frame.
    fn init_skin_points(&mut self) -> Result<(), HairError> {
        let mut skin_points = std::mem::take(&mut self.skin_points);
        for (sp, strand) in skin_points.iter_mut().zip(&self.sim_strands) {
            let [v0, v1, v2] = self.scalp_triangle(sp.triangle_index);

            // Get tangent vector
            let tangent = (v1 - v0).normalized();

            // Get normal of the triangle
            let normal = tangent.cross(v2 - v0).normalized();

            // Calculate basis for the triangle
            let binormal = tangent.cross(normal);
            let triangle_basis = frame(normal, binormal, tangent).get_quaternion();

            // Calculate how to rotate from the triangle basis to the Bishop frame of the root
            let root = self.sim_vertices[strand.start_vtx as usize].bishop;
            let to_bishop = triangle_basis.conjugated() * Quat::from(root);
            // C++ reads out of range when all components are NaN
            if Vec4::from(to_bishop.store_float4()).is_nan() {
                return Err(invalid("A triangle of the scalp has no area"));
            }
            sp.to_bishop = to_bishop.compress_unit_quat();
        }
        self.skin_points = skin_points;
        Ok(())
    }

    /// The bounds and the neutral density.
    fn init_grid(&mut self, repeat: bool) {
        // Calculate the grid size
        let mut bounds = AABox::default();
        for v in &self.sim_vertices {
            bounds.encapsulate(Vec3::from(v.position));
        }
        bounds.expand_by(self.simulation_bounds_padding);
        self.simulation_bounds = bounds;

        // Prepare neutral density grid
        let size = self.grid_size;
        let mut density = std::mem::take(&mut self.neutral_density);
        if repeat {
            density.clear();
        }
        density.resize((size.get_x() * size.get_y() * size.get_z()) as usize, 0.0);
        let sampler = GridSampler::new(self);
        for v in &self.sim_vertices {
            if v.inv_mass > 0.0 {
                sampler.sample(Vec3::from(v.position), |index, fraction| {
                    density[index as usize] += fraction / v.inv_mass;
                });
            }
        }

        // Calculate density scale for drawing the grid
        self.density_scale = density.iter().fold(0.0, |scale, &d| std_max(scale, d));
        if self.density_scale > 0.0 {
            self.density_scale = 1.0 / self.density_scale;
        }
        self.neutral_density = density;
    }

    /// Places each render vertex in the frames of its simulated vertices.
    fn init_render_vertices(&mut self, repeat: bool) {
        for v in &mut self.render_vertices {
            let render_pos = Vec3::from(v.position);

            let old = v.influences;
            let mut raw = [None; HAIR_NUM_SVERTEX_INFLUENCES];
            let mut total_weight = 0.0;
            for (inf, raw) in v.influences.iter_mut().zip(&mut raw) {
                if inf.vertex_index != NO_INFLUENCE {
                    let simulated_vertex = &self.sim_vertices[inf.vertex_index as usize];
                    let simulated_pos = Vec3::from(simulated_vertex.position);
                    let local_position = to_frame(simulated_vertex.bishop, render_pos - simulated_pos);
                    inf.relative_position = local_position.store_float3();

                    // Weigh according to inverse distance to the simulated vertex
                    let weight = 1.0 / (local_position.length() + 1.0e-6);
                    *raw = Some(weight);
                    total_weight += weight;
                }
            }

            // An earlier `init` sorted the influences, so the sum above can have other last bits than the sum that it
            // divided by. Keep its weights then.
            let [a, b, c] = raw.map(|w| w.unwrap_or(0.0));
            for total in [(a + c) + b, (b + c) + a] {
                let same = |(a, w): (&SVertexInfluence, Option<f32>)| {
                    w.is_none_or(|w| a.weight.to_bits() == (w / total).to_bits())
                };
                if repeat && old.iter().zip(raw).all(same) {
                    total_weight = total;
                }
            }

            // Normalize weights. Each used one is above zero, unless the render vertex is infinitely far away.
            for (a, w) in v.influences.iter_mut().zip(raw) {
                let w = w.unwrap_or(0.0);
                a.weight = if total_weight > 0.0 { w / total_weight } else { w };
            }

            // Order so that largest weight comes first
            quick_sort(&mut v.influences, |lhs, rhs| lhs.weight > rhs.weight);
        }
    }
}

fn invalid(message: &'static str) -> HairError {
    HairError::Invalid(message.into())
}

/// The matrix with these three columns.
fn frame(x: Vec3, y: Vec3, z: Vec3) -> Mat44 {
    Mat44::new(Vec4::from_vec3(x, 0.0), Vec4::from_vec3(y, 0.0), Vec4::from_vec3(z, 0.0), Vec4::new(0.0, 0.0, 0.0, 1.0))
}

/// `Quat::inverse_rotate`, also for a frame that is no rotation. `init` does not calculate the frame of a vertex that is in no
/// strand, so it can be anything, and C++ uses it. `init_compute` refuses an influence of such a vertex.
fn to_frame(bishop: Float4, v: Vec3) -> Vec3 {
    let bishop = Vec4::from(bishop);
    let xyz = Vec3::from(bishop);
    let q_cross_p = v.cross(xyz);
    let r = bishop.splat_w3() * q_cross_p + q_cross_p.cross(xyz);
    v + (r + r)
}

/// The length and the direction of a rod. A rod that is very short has a direction without unit length, as in C++.
fn direction(rod: Vec3) -> (f32, Vec3) {
    let length = rod.length();
    (length, rod / length)
}

/// An error for a frame that is NaN, which C++ compresses with an index out of range.
fn rotation(frame: Quat) -> Result<Quat, HairError> {
    // A rod without length: a root that moved onto the next vertex, or a gravity preload that takes all of it away
    if Vec4::from(frame.store_float4()).is_nan() {
        return Err(invalid("A rod has no length or no direction"));
    }
    Ok(frame)
}
