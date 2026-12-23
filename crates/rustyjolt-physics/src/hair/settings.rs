// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::hair::structs::{HAIR_NUM_SVERTEX_INFLUENCES, HairSkinPoint, HairSkinWeight};
use rustyjolt_geometry::{AABox, IndexedTriangleNoMaterial};
use rustyjolt_math::{Float3, Float4, Mat44, UVec4, Vec3, Vec4, pow, std_max, std_min};

/// The number of iterations per second for which the factors of a [`Material`] are defined.
pub const DEFAULT_ITERATIONS_PER_SECOND: u32 = 360;

/// The vertex index of an [`SVertexInfluence`] that is not used. C++: `cNoInfluence`
pub const NO_INFLUENCE: u32 = !0;

/// How much a joint moves a vertex of the scalp. C++: `HairSettings::SkinWeight`
pub type SkinWeight = HairSkinWeight;

/// Where a strand is attached to the scalp. C++: `HairSettings::SkinPoint`
pub type SkinPoint = HairSkinPoint;

/// How a simulated vertex moves a render vertex. C++: `HairSettings::SVertexInfluence`
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SVertexInfluence {
    /// The index in `sim_vertices`, or [`NO_INFLUENCE`].
    pub vertex_index: u32,
    /// The render vertex in the frame of the simulated vertex.
    pub relative_position: Float3,
    /// 0 = not attached, 1 = fully attached.
    pub weight: f32,
}

impl Default for SVertexInfluence {
    fn default() -> Self {
        Self { vertex_index: NO_INFLUENCE, relative_position: Float3::default(), weight: 0.0 }
    }
}

/// A vertex to render. C++: `HairSettings::RVertex`
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RVertex {
    /// The position in the modeled pose.
    pub position: Float3,
    /// The simulated vertices that move it. `init` calculates the relative positions and the weights.
    pub influences: [SVertexInfluence; HAIR_NUM_SVERTEX_INFLUENCES],
}

/// A simulated vertex. C++: `HairSettings::SVertex`
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SVertex {
    /// The position in the modeled pose.
    pub position: Float3,
    /// The inverse mass. 0 = the vertex is fixed.
    pub inv_mass: f32,
    /// The distance to the next vertex without gravity. Calculated by `init`, as the members below.
    pub length: f32,
    /// 0 at the root, 1 at the tip.
    pub strand_fraction: f32,
    /// The Bishop frame in the modeled pose.
    pub bishop: Float4,
    /// The rotation from the previous rod to this one without gravity: `conjugate(previous bishop) * bishop`.
    pub omega0: Float4,
}

impl SVertex {
    /// A vertex with a position and an inverse mass.
    pub fn new(position: Float3, inv_mass: f32) -> Self {
        Self { position, inv_mass, ..Self::default() }
    }
}

impl Default for SVertex {
    fn default() -> Self {
        let identity = Float4::new(0.0, 0.0, 0.0, 1.0);
        Self {
            position: Float3::default(),
            inv_mass: 1.0,
            length: 0.0,
            strand_fraction: 0.0,
            bishop: identity,
            omega0: identity,
        }
    }
}

/// A strand to render. C++: `HairSettings::RStrand`
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RStrand {
    /// The index of the first vertex.
    pub start_vtx: u32,
    /// The index after the last vertex.
    pub end_vtx: u32,
}

impl RStrand {
    /// The strand with the vertices `start_vtx..end_vtx`.
    pub const fn new(start_vtx: u32, end_vtx: u32) -> Self {
        Self { start_vtx, end_vtx }
    }

    /// The number of vertices.
    pub const fn vertex_count(&self) -> u32 {
        self.end_vtx - self.start_vtx
    }
}

/// A simulated strand. C++: `HairSettings::SStrand`
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SStrand {
    /// The index of the first vertex.
    pub start_vtx: u32,
    /// The index after the last vertex.
    pub end_vtx: u32,
    /// The index in `materials`.
    pub material_index: u32,
}

impl SStrand {
    /// The strand with the vertices `start_vtx..end_vtx`.
    pub const fn new(start_vtx: u32, end_vtx: u32, material_index: u32) -> Self {
        Self { start_vtx, end_vtx, material_index }
    }

    /// The number of vertices.
    pub const fn vertex_count(&self) -> u32 {
        self.end_vtx - self.start_vtx
    }

    /// The length of all rods together.
    pub fn measure_length(&self, vertices: &[SVertex]) -> f32 {
        let strand = &vertices[self.start_vtx as usize..self.end_vtx as usize];
        strand
            .windows(2)
            .fold(0.0, |length, v| length + (Vec3::from(v[1].position) - Vec3::from(v[0].position)).length())
    }
}

/// A value that changes along a strand. C++: `HairSettings::Gradient`
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gradient {
    /// The value from the root to `min_fraction`. It can be larger than `max`.
    pub min: f32,
    /// The value from `max_fraction` to the tip.
    pub max: f32,
    /// Where the change starts: 0 = root, 1 = tip.
    pub min_fraction: f32,
    /// Where the change ends. It must differ from `min_fraction`.
    pub max_fraction: f32,
}

impl Default for Gradient {
    fn default() -> Self {
        Self::new(0.0, 1.0)
    }
}

impl Gradient {
    /// From `min` at the root to `max` at the tip.
    pub const fn new(min: f32, max: f32) -> Self {
        Self::with_fractions(min, max, 0.0, 1.0)
    }

    /// The same value everywhere.
    pub const fn constant(value: f32) -> Self {
        Self::new(value, value)
    }

    /// From `min` at `min_fraction` to `max` at `max_fraction`.
    pub const fn with_fractions(min: f32, max: f32, min_fraction: f32, max_fraction: f32) -> Self {
        Self { min, max, min_fraction, max_fraction }
    }

    /// Converts factors that are applied once per default time step to another time step: `1 - (1 - k)^time_ratio`.
    /// `time_ratio` is the time step divided by the default one.
    pub fn make_step_dependent(&self, time_ratio: f32) -> Self {
        let dependent = |value| 1.0 - pow(1.0 - value, time_ratio);
        Self::with_fractions(dependent(self.min), dependent(self.max), self.min_fraction, self.max_fraction)
    }
}

/// A [`Gradient`] that is prepared to calculate values. C++: `HairSettings::GradientSampler`
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GradientSampler {
    multiplier: f32,
    offset: f32,
    min: f32,
    max: f32,
}

impl GradientSampler {
    /// Prepares a gradient.
    pub fn new(gradient: &Gradient) -> Self {
        let Gradient { min, max, min_fraction, max_fraction } = *gradient;
        let multiplier = (max - min) / (max_fraction - min_fraction);
        Self { multiplier, offset: min - min_fraction * multiplier, min: std_min(min, max), max: std_max(min, max) }
    }

    /// The value at a place of the strand: 0 = root, 1 = tip.
    pub fn sample(&self, fraction: f32) -> f32 {
        std_min(self.max, std_max(self.min, self.offset + fraction * self.multiplier))
    }

    /// The value at a vertex of `strand`. C++: `Sample`
    pub fn sample_strand(&self, strand: &SStrand, vertex: u32) -> f32 {
        let vertex = vertex.wrapping_sub(strand.start_vtx);
        self.sample(vertex as f32 / strand.vertex_count().wrapping_sub(1) as f32)
    }

    /// Multiplier, offset, minimum and maximum, for the shaders.
    pub fn to_float4(&self) -> Float4 {
        Float4::new(self.multiplier, self.offset, self.min, self.max)
    }
}

/// How strands behave. C++: `HairSettings::Material`
#[derive(Clone, Debug, PartialEq)]
pub struct Material {
    /// Collide with convex hulls.
    pub enable_collision: bool,
    /// Long range attachments: no vertex goes farther from the root than in the modeled pose. This keeps the strand from
    /// stretching when the head moves quickly.
    pub enable_lra: bool,
    /// Damping of the velocity.
    pub linear_damping: f32,
    /// Damping of the angular velocity.
    pub angular_damping: f32,
    /// The maximum velocity of a vertex.
    pub max_linear_velocity: f32,
    /// The maximum angular velocity of a rod.
    pub max_angular_velocity: f32,
    /// How much gravity acts: 0 = not, 1 = fully.
    pub gravity_factor: Gradient,
    /// Friction with the hulls, usually 0 to 1.
    pub friction: f32,
    /// Compliance of the bend constraints: 1 / stiffness.
    pub bend_compliance: f32,
    /// Factors for the bend compliance at 0 %, 33 %, 66 % and 100 % of the strand.
    pub bend_compliance_multiplier: Float4,
    /// Compliance of the stretch constraints: 1 / stiffness.
    pub stretch_compliance: f32,
    /// The inertia of a rod is its mass times this factor.
    pub inertia_multiplier: f32,
    /// The radius for collisions.
    pub hair_radius: Gradient,
    /// What a movement of the head does: 0 = the hair moves with it, 1 = the hair stays behind and is simulated.
    pub world_transform_influence: Gradient,
    /// The part of the velocity of the grid that a vertex takes in each iteration of
    /// [`DEFAULT_ITERATIONS_PER_SECOND`]. Another number of iterations gives the same behaviour.
    pub grid_velocity_factor: Gradient,
    /// How much the hair is pushed towards its density in the modeled pose. This can look bad, so it is 0.
    pub grid_density_force_factor: f32,
    /// The part of the way to the modeled pose that a vertex goes in each iteration, as `grid_velocity_factor`.
    pub global_pose: Gradient,
    /// How much the modeled pose follows the skin of the scalp: 0 = not, 1 = fully.
    pub skin_global_pose: Gradient,
    /// The part of the strands that `init_render_and_simulation_strands` simulates.
    pub simulation_strands_fraction: f32,
    /// How much gravity `init` removes from the modeled pose: 1 = the hair does not sag at the start. In C++ this does not
    /// work fully yet.
    pub gravity_preload_factor: f32,
}

impl Default for Material {
    fn default() -> Self {
        Self {
            enable_collision: true,
            enable_lra: true,
            linear_damping: 2.0,
            angular_damping: 2.0,
            max_linear_velocity: 10.0,
            max_angular_velocity: 50.0,
            gravity_factor: Gradient::with_fractions(0.1, 1.0, 0.2, 0.8),
            friction: 0.2,
            bend_compliance: 1.0e-7,
            bend_compliance_multiplier: Float4::new(1.0, 100.0, 100.0, 1.0),
            stretch_compliance: 1.0e-8,
            inertia_multiplier: 10.0,
            hair_radius: Gradient::constant(0.001),
            world_transform_influence: Gradient::new(0.0, 1.0),
            grid_velocity_factor: Gradient::new(0.05, 0.01),
            grid_density_force_factor: 0.0,
            global_pose: Gradient::with_fractions(0.01, 0.0, 0.0, 0.3),
            skin_global_pose: Gradient::with_fractions(1.0, 0.0, 0.0, 0.1),
            simulation_strands_fraction: 0.1,
            gravity_preload_factor: 0.0,
        }
    }
}

impl Material {
    /// True when the grid must be calculated.
    pub fn needs_grid(&self) -> bool {
        self.grid_velocity_factor.min != 0.0
            || self.grid_velocity_factor.max != 0.0
            || self.grid_density_force_factor != 0.0
    }

    /// True when the strands only follow the modeled pose.
    pub fn global_pose_only(&self) -> bool {
        !self.enable_collision && self.global_pose.min == 1.0 && self.global_pose.max == 1.0
    }

    /// The bend compliance at a place of the strand: 0 = root, 1 = tip.
    pub fn get_bend_compliance(&self, strand_fraction: f32) -> f32 {
        let fraction = strand_fraction * 3.0;
        let index = std_min(fraction as u32, 2);
        let fraction = fraction - index as f32;
        let Float4 { x, y, z, w } = self.bend_compliance_multiplier;
        let m = [x, y, z, w];
        let multiplier = m[index as usize] * (1.0 - fraction) + m[index as usize + 1] * fraction;
        multiplier * self.bend_compliance
    }
}

/// A groom: the strands, the scalp and the materials. Many [`Hair`](crate::hair::Hair)s can share it.
///
/// Fill it, then call `init_render_and_simulation_strands`, [`init`](Self::init) and
/// [`init_compute`](Self::init_compute).
#[derive(Clone, Debug)]
pub struct HairSettings {
    /// The simulated vertices.
    pub sim_vertices: Vec<SVertex>,
    /// The simulated strands.
    pub sim_strands: Vec<SStrand>,
    /// The vertices to render.
    pub render_vertices: Vec<RVertex>,
    /// The strands to render.
    pub render_strands: Vec<RStrand>,
    /// The vertices of the scalp, in the same space as the strands. Without them the roots do not follow a skin.
    pub scalp_vertices: Vec<Float3>,
    /// The triangles of the scalp.
    pub scalp_triangles: Vec<IndexedTriangleNoMaterial>,
    /// The inverse bind pose of the joints, which are in the space of the model.
    pub scalp_inverse_bind_pose: Vec<Mat44>,
    /// `scalp_num_skin_weights_per_vertex` weights for each vertex of the scalp.
    pub scalp_skin_weights: Vec<SkinWeight>,
    /// The number of weights per vertex.
    pub scalp_num_skin_weights_per_vertex: u32,
    /// The number of iterations of the solver per second.
    /// A very large product with `max_delta_time` is accepted as in C++: an update then only takes very long.
    pub num_iterations_per_second: u32,
    /// The longest time step. A longer one makes the hair slower than the time.
    pub max_delta_time: f32,
    /// The number of cells of the grid in x, y and z. W is not used.
    pub grid_size: UVec4,
    /// Space between the hair in the modeled pose and the border of the grid. No collision is found outside of the grid.
    pub simulation_bounds_padding: Vec3,
    /// Gravity in the modeled pose, in the space of the hair, for `gravity_preload_factor`.
    pub initial_gravity: Vec3,
    /// The materials of the strands.
    pub materials: Vec<Material>,

    /// Where each simulated strand is attached to the scalp. Calculated by `init`, as the members below.
    pub skin_points: Vec<SkinPoint>,
    /// The bounds of the grid.
    pub simulation_bounds: AABox,
    /// The density of the hair in the modeled pose for each cell of the grid.
    pub neutral_density: Vec<f32>,
    /// The largest neutral density.
    pub density_scale: f32,
    /// The number of vertices of the longest strand. The buffers have this number of places for each strand.
    pub max_vertices_per_strand: u32,
}

impl Default for HairSettings {
    fn default() -> Self {
        Self {
            sim_vertices: Vec::new(),
            sim_strands: Vec::new(),
            render_vertices: Vec::new(),
            render_strands: Vec::new(),
            scalp_vertices: Vec::new(),
            scalp_triangles: Vec::new(),
            scalp_inverse_bind_pose: Vec::new(),
            scalp_skin_weights: Vec::new(),
            scalp_num_skin_weights_per_vertex: 0,
            num_iterations_per_second: DEFAULT_ITERATIONS_PER_SECOND,
            max_delta_time: 1.0 / 30.0,
            grid_size: UVec4::new(32, 32, 32, 0),
            simulation_bounds_padding: Vec3::replicate(0.1),
            initial_gravity: Vec3::new(0.0, -9.81, 0.0),
            materials: Vec::new(),
            skin_points: Vec::new(),
            simulation_bounds: AABox::new(Vec3::replicate(-1.0), Vec3::replicate(1.0)),
            neutral_density: Vec::new(),
            density_scale: 0.0,
            max_vertices_per_strand: 0,
        }
    }
}

impl HairSettings {
    /// The neutral density of a cell of the grid.
    pub fn get_neutral_density(&self, x: u32, y: u32, z: u32) -> f32 {
        let (size_x, size_y) = (self.grid_size.get_x(), self.grid_size.get_y());
        debug_assert!(x < size_x && y < size_y && z < self.grid_size.get_z());
        self.neutral_density[(x + y * size_x + z * size_x * size_y) as usize]
    }

    /// The number of vertices in the buffers, with the unused places of short strands.
    pub fn get_num_vertices_padded(&self) -> u32 {
        (self.sim_strands.len() as u32).wrapping_mul(self.max_vertices_per_strand)
    }
}

/// Finds the cells of the grid around a position. C++: `HairSettings::GridSampler`
#[derive(Clone, Copy, Debug)]
pub struct GridSampler {
    /// The grid size - 2.
    pub grid_size_min2: UVec4,
    /// The grid size - 1.
    pub grid_size_min1: Vec3,
    /// The distance of neighbours in x, y and z in the list of cells.
    pub grid_stride: UVec4,
    /// The minimum of the bounds.
    pub offset: Vec3,
    /// The number of cells per meter.
    pub scale: Vec3,
}

impl GridSampler {
    /// Prepares the grid of `settings`.
    pub fn new(settings: &HairSettings) -> Self {
        let size = settings.grid_size;
        Self {
            grid_size_min2: size - UVec4::replicate(2),
            grid_size_min1: Vec3::from((size - UVec4::replicate(1)).to_float()),
            grid_stride: UVec4::new(1, size.get_x(), size.get_x().wrapping_mul(size.get_y()), 0),
            offset: settings.simulation_bounds.min,
            scale: Vec3::from(size.to_float()) / settings.simulation_bounds.get_size(),
        }
    }

    /// The cell in which `position` is, and where in the cell.
    pub fn position_to_index_and_fraction(&self, position: Vec3) -> (UVec4, Vec3) {
        // The position in grid space
        let grid = Vec3::min(Vec3::max(position - self.offset, Vec3::zero()) * self.scale, self.grid_size_min1);
        let index = UVec4::min(Vec4::from(grid).to_int(), self.grid_size_min2);
        (index, grid - Vec3::from(index.to_float()))
    }

    /// Calls `f` with the index in the list of cells and the weight, for the 8 cells around a position. C++: `Sample`
    pub fn sample(&self, position: Vec3, mut f: impl FnMut(u32, f32)) {
        let (index, fraction) = self.position_to_index_and_fraction(position);
        let fractions = [Vec3::replicate(1.0) - fraction, fraction];
        for z in 0..2 {
            for y in 0..2 {
                for x in 0..2 {
                    let cell = self.grid_stride.dot(index + UVec4::new(x, y, z, 0));
                    let weight = fractions[x as usize].get_x() * fractions[y as usize].get_y();
                    f(cell, weight * fractions[z as usize].get_z());
                }
            }
        }
    }
}
