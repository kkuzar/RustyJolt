// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::hair::collision_buffers::CollisionBuffers;
use crate::hair::context::UpdateContext;
use crate::hair::read_back::ReadBack;
use crate::hair::*;
use crate::{ObjectLayer, PhysicsSystem};
use rustyjolt_compute::{
    ComputeBuffer, ComputeError, ComputeQueue, ComputeShader, ComputeSystem, EBufferType, ShaderType, create_buffer,
    create_empty_buffer, hlsl,
};
use rustyjolt_math::{Float3, Mat44, Quat, RMat44, RVec3, UVec4, Vec4, exp, square};
use std::sync::Arc;

type Buffer = Arc<dyn ComputeBuffer>;
/// The name of a buffer in the shader, and the buffer.
type Binding<'a> = (&'static str, Option<&'a Buffer>);

/// Converts the read-back copy of a buffer of render positions with an own format. The second argument is the number of
/// vertices.
pub type RenderPositionsToFloat3 =
    Box<dyn Fn(&dyn ComputeBuffer, usize) -> Result<Vec<Float3>, ComputeError> + Send + Sync>;

/// The hair of one head.
///
/// It collides only with [`ConvexHullShape`](crate::ConvexHullShape)s, also in compound shapes.
pub struct Hair {
    pub(super) groom: Arc<HairBuffers>,
    /// The position at the last update.
    pub(super) previous_position: RVec3,
    pub(super) position: RVec3,
    pub(super) previous_rotation: Quat,
    pub(super) rotation: Quat,
    teleported: bool,
    pub(super) layer: ObjectLayer,
    scalp_to_head: Mat44,
    /// At first those of the settings.
    materials: Vec<Material>,
    /// At first that of the settings.
    pub(super) num_iterations_per_second: u32,
    /// Set when the buffer of render positions is not ours.
    pub(super) render_positions_to_float3: Option<RenderPositionsToFloat3>,

    // The buffers that the application can give
    pub(super) scalp_vertices: Option<Buffer>,
    scalp_triangles: Option<Buffer>,
    pub(super) render_positions: Option<Buffer>,
    /// `None` before `init`.
    pub(super) buffers: Option<Buffers>,
    pub(super) read_back: ReadBack,
}

/// The buffers of `Hair::init`.
pub(super) struct Buffers {
    /// `None` without skinning, and before the first update.
    scalp_joint_matrices: Option<Buffer>,
    /// Where the skin moves the roots to. An update goes there in steps.
    targets: Option<Targets>,
    global_pose_transforms: Buffer,
    collision: CollisionBuffers,
    collision_planes: Buffer,
    /// `None` before the first update.
    materials: Option<Buffer>,
    previous_positions: Buffer,
    pub positions: Buffer,
    pub velocities: Buffer,
    pub velocity_and_density: Buffer,
    constants: Buffer,
    iteration_constants: Vec<Buffer>,
    /// Memory for the words of the upload buffers.
    words: Vec<u32>,
}

struct Targets {
    positions: Buffer,
    global_pose_transforms: Buffer,
}

impl Hair {
    /// Creates hair that collides as `layer`.
    pub fn new(groom: Arc<HairBuffers>, position: RVec3, rotation: Quat, layer: ObjectLayer) -> Self {
        Self {
            materials: groom.settings.materials.clone(),
            num_iterations_per_second: groom.settings.num_iterations_per_second,
            groom,
            previous_position: position,
            position,
            previous_rotation: rotation,
            rotation,
            teleported: true,
            layer,
            scalp_to_head: Mat44::identity(),
            render_positions_to_float3: None,
            scalp_vertices: None,
            scalp_triangles: None,
            render_positions: None,
            buffers: None,
            read_back: ReadBack::default(),
        }
    }

    /// Creates the buffers. Call it before the first update.
    pub fn init(&mut self, system: &dyn ComputeSystem) -> Result<(), HairError> {
        use EBufferType::{ConstantBuffer, RWBuffer};
        let settings = &self.groom.settings;
        let num_vertices = settings.get_num_vertices_padded() as usize;
        // C++ makes them only for hair without a scalp. Here the skin replaces them in the first update.
        let identity =
            HairGlobalPoseTransform { rotation: hlsl::Float4::new(0.0, 0.0, 0.0, 1.0), ..Default::default() };
        let buffers = Buffers {
            scalp_joint_matrices: None,
            targets: None,
            global_pose_transforms: create_buffer(system, RWBuffer, &vec![identity; settings.sim_strands.len()])?,
            collision: CollisionBuffers::default(),
            collision_planes: create_empty_buffer::<HairCollisionPlane>(system, RWBuffer, num_vertices)?,
            materials: None,
            previous_positions: create_empty_buffer::<HairPosition>(system, RWBuffer, num_vertices)?,
            positions: create_empty_buffer::<HairPosition>(system, RWBuffer, num_vertices)?,
            velocities: create_empty_buffer::<HairVelocity>(system, RWBuffer, num_vertices)?,
            velocity_and_density: create_empty_buffer::<hlsl::Float4>(
                system,
                RWBuffer,
                settings.neutral_density.len(),
            )?,
            constants: create_empty_buffer::<HairUpdateContext>(system, ConstantBuffer, 1)?,
            iteration_constants: Vec::new(),
            words: Vec::new(),
        };
        let float3_buffer = |size| create_empty_buffer::<hlsl::Float3>(system, RWBuffer, size);
        let scalp_vertices =
            self.groom.scalp_vertices.as_ref().map(|_| float3_buffer(settings.scalp_vertices.len())).transpose()?;
        if self.render_positions_to_float3.is_none() {
            self.render_positions = Some(float3_buffer(settings.render_vertices.len())?);
        }
        if scalp_vertices.is_some() {
            self.scalp_vertices = scalp_vertices;
            self.scalp_triangles = self.groom.scalp_triangles.clone();
        }
        self.buffers = Some(buffers);
        self.read_back = ReadBack::default();
        self.teleported = true; // The new buffers have no pose
        Ok(())
    }

    /// The settings and the buffers that this hair shares. C++: `GetHairSettings`
    pub fn get_groom(&self) -> &Arc<HairBuffers> {
        &self.groom
    }

    /// The materials that this hair uses.
    pub fn get_materials(&self) -> &[Material] {
        &self.materials
    }

    /// Replaces the materials while the hair is simulated, from the next update on. In C++ the application changes
    /// `HairSettings::mMaterials`, for all hairs with these settings; here call it for each hair.
    ///
    /// The number of materials must stay the same. `simulation_strands_fraction` and `gravity_preload_factor` have no effect
    /// here, because only [`HairSettings`] uses them, before the hair exists.
    pub fn set_materials(&mut self, materials: Vec<Material>) -> Result<(), HairError> {
        if materials.len() != self.materials.len() {
            return Err(HairError::Invalid("The number of materials cannot change".into()));
        }
        self.materials = materials;
        Ok(())
    }

    /// Replaces [`HairSettings::num_iterations_per_second`] for this hair, from the next update on, as
    /// [`set_materials`](Self::set_materials).
    pub fn set_num_iterations_per_second(&mut self, num_iterations_per_second: u32) {
        self.num_iterations_per_second = num_iterations_per_second;
    }

    /// Moves the hair in the world. The next update sees the movement.
    pub fn set_position(&mut self, position: RVec3) {
        self.position = position;
    }

    /// Rotates the hair in the world. The next update sees the movement.
    pub fn set_rotation(&mut self, rotation: Quat) {
        self.rotation = rotation;
    }

    /// The transform from the space of the hair to the world.
    pub fn get_world_transform(&self) -> RMat44 {
        RMat44::rotation_translation(self.rotation, self.position)
    }

    /// The next update starts in the modeled pose without velocity.
    ///
    /// Call it also after an error of the queue: then the hair has moved to its new position, but the buffers have not or
    /// only in part. An error of [`update`](Self::update) itself changes nothing that the next update sees.
    pub fn on_teleported(&mut self) {
        self.teleported = true;
    }

    /// Uses the vertices of a scalp that the application has skinned. The buffer must have a `Float3` for each vertex, or
    /// the shader `HairSkinRoots` must be replaced.
    pub fn set_scalp_vertices_cb(&mut self, buffer: Arc<dyn ComputeBuffer>) {
        self.scalp_vertices = Some(buffer);
        self.read_back.scalp_vertices = None;
    }

    /// Uses the triangles of the application: three `u32` for each, or the shader `HairSkinRoots` must be replaced.
    pub fn set_scalp_triangles_cb(&mut self, buffer: Arc<dyn ComputeBuffer>) {
        self.scalp_triangles = Some(buffer);
    }

    /// The transform from the space of the scalp to the hair, for an own buffer of scalp vertices.
    pub fn set_scalp_to_head(&mut self, scalp_to_head: Mat44) {
        self.scalp_to_head = scalp_to_head;
    }

    /// The application gives the buffer of render positions with [`set_render_positions_cb`](Self::set_render_positions_cb)
    /// and replaces the shader `HairCalculateRenderPositions`. Call it before [`init`](Self::init).
    pub fn override_render_positions_cb(&mut self, to_float3: RenderPositionsToFloat3) {
        debug_assert!(self.render_positions.is_none(), "Must be called before init");
        self.render_positions_to_float3 = Some(to_float3);
    }

    /// Sets the buffer for the render positions, see
    /// [`override_render_positions_cb`](Self::override_render_positions_cb).
    pub fn set_render_positions_cb(&mut self, buffer: Arc<dyn ComputeBuffer>) {
        debug_assert!(self.render_positions_to_float3.is_some(), "Must call override_render_positions_cb first");
        self.render_positions = Some(buffer);
        self.read_back.render_positions = None;
    }

    /// Records a step of `delta_time` seconds in `queue`. The caller executes it.
    ///
    /// `joint_matrices` are in the space of the model, one for each of `scalp_inverse_bind_pose`, and `joint_to_hair`
    /// transforms from there to the space of the hair. A groom with skinning needs them in the first update; without them a
    /// later update uses both again from the last one that had them. Without skinning they are ignored.
    ///
    /// The time step must not be negative, or longer than 65,536 iterations after the limit of `max_delta_time`. The number
    /// of iterations is rounded: a time step of less than half an iteration (0, for example) moves the hair with the head
    /// and the scalp, but simulates nothing.
    ///
    /// **Locks.** When a material collides, this asks the broad phase, and locks each body near the hair for reading, one
    /// after the other, until its hulls are copied. No lock is held after that, so also not in the shaders. During
    /// [`PhysicsSystem::update`] in another thread it waits for the end of that update. In a callback of the physics
    /// system, and in a thread that has a body locked, it panics, because it would wait forever. Hair without collisions can
    /// be updated there.
    #[expect(clippy::too_many_arguments)] // The arguments of C++
    pub fn update(
        &mut self,
        delta_time: f32,
        joint_to_hair: Mat44,
        joint_matrices: Option<&[Mat44]>,
        system: &PhysicsSystem,
        shaders: &HairShaders,
        compute_system: &dyn ComputeSystem,
        queue: &mut dyn ComputeQueue,
    ) -> Result<(), HairError> {
        let ctx = self.initialize_context(delta_time, system)?;
        let invalid = |text: &'static str| Err(HairError::Invalid(text.into()));
        let Self { groom, scalp_vertices, materials, buffers: Some(buffers), .. } = self else {
            return invalid("Hair::init was not called");
        };
        let settings = &groom.settings;
        let Some(render_positions) = &self.render_positions else { return invalid("There is no render_positions_cb") };
        // Without strands there is no root to skin, and C++ does nothing
        let skins_roots = scalp_vertices.is_some() && !settings.sim_strands.is_empty();
        if skins_roots && (self.scalp_triangles.is_none() || groom.skin_points.is_none()) {
            return invalid("The scalp has vertices, but no triangles or no skin points");
        }

        let words = &mut buffers.words;
        if ctx.needs_collision {
            buffers.collision.update(&ctx.shapes, compute_system, words)?;
        }
        upload(&mut buffers.materials, compute_system, words, materials.iter().map(|m| material(m, &ctx)))?;
        write(&buffers.constants, words, [constants(settings, &ctx, self.scalp_to_head)].into_iter())?;

        // Ensure that we have the right number of constant buffers allocated
        while buffers.iteration_constants.len() < ctx.num_iterations as usize {
            let buffer = create_empty_buffer::<HairIterationContext>(compute_system, EBufferType::ConstantBuffer, 1)?;
            buffers.iteration_constants.push(buffer);
        }
        for (i, buffer) in (0..ctx.num_iterations).zip(&buffers.iteration_constants) {
            let context = HairIterationContext {
                accumulated_delta_time: ctx.delta_time * (i + 1) as f32,
                iteration_fraction: 1.0 / (ctx.num_iterations - i) as f32,
            };
            write(buffer, words, [context].into_iter())?;
        }

        // Determine if we directly write to the position / transform buffers or if we need to interpolate
        let was_teleported = self.teleported;
        let needs_interpolate = scalp_vertices.is_some() && !ctx.global_pose_only && !was_teleported;
        if needs_interpolate && buffers.targets.is_none() {
            let (size, rw) = (settings.sim_strands.len(), EBufferType::RWBuffer);
            buffers.targets = Some(Targets {
                positions: create_empty_buffer::<HairPosition>(compute_system, rw, size)?,
                global_pose_transforms: create_empty_buffer::<HairGlobalPoseTransform>(compute_system, rw, size)?,
            });
        }
        let targets = buffers.targets.as_ref().filter(|_| needs_interpolate);

        // The last step that can fail, because a later update can use these matrices again
        let is_skinned = groom.scalp_vertices.is_some();
        if is_skinned {
            let bind_pose = &settings.scalp_inverse_bind_pose;
            if joint_matrices.map_or(buffers.scalp_joint_matrices.is_none(), |m| m.len() != bind_pose.len()) {
                return invalid("Each joint of the scalp needs a matrix");
            }
            if let Some(joint_matrices) = joint_matrices {
                // As `prepare_for_scalp_skinning`, without a list
                let joints = joint_matrices.iter().zip(bind_pose).map(|(&m, &inverse)| joint_to_hair * m * inverse);
                upload(&mut buffers.scalp_joint_matrices, compute_system, words, joints.map(to_hlsl))?;
            }
        }

        // Nothing fails after this
        self.teleported = false;
        self.previous_position = self.position;
        self.previous_rotation = self.rotation;

        let num_strands = settings.sim_strands.len() as u32;
        let num_vertices = settings.get_num_vertices_padded();
        let per_vertex = num_vertices.div_ceil(HAIR_PER_VERTEX_BATCH);
        let per_vertex_skip_first_vertex = (num_vertices - num_strands).div_ceil(HAIR_PER_VERTEX_BATCH);
        let per_grid_cell = (settings.neutral_density.len() as u32).div_ceil(HAIR_PER_GRID_CELL_BATCH);
        let per_strand = num_strands.div_ceil(HAIR_PER_STRAND_BATCH);

        let vertices_fixed = ("gVerticesFixed", Some(&groom.vertices_fixed));
        let strand_fractions = ("gStrandFractions", Some(&groom.vertices_strand_fraction));
        let initial_positions = ("gInitialPositions", Some(&groom.vertices_position));
        let initial_bishops = ("gInitialBishops", Some(&groom.vertices_bishop));
        let neutral_density = ("gNeutralDensity", Some(&groom.neutral_density));
        let strand_material_index = ("gStrandMaterialIndex", Some(&groom.strand_material_index));
        let materials = ("gMaterials", buffers.materials.as_ref());
        let positions = ("gPositions", Some(&buffers.positions));
        let previous_positions = ("gPreviousPositions", Some(&buffers.previous_positions));
        let velocities = ("gVelocities", Some(&buffers.velocities));
        let velocity_and_density = ("gVelocityAndDensity", Some(&buffers.velocity_and_density));
        let global_pose_transforms = ("gGlobalPoseTransforms", Some(&buffers.global_pose_transforms));
        let collision_shapes = ("gCollisionShapes", buffers.collision.shapes.as_ref());
        let collision_planes = ("gCollisionPlanes", Some(&buffers.collision_planes));

        // Records a dispatch. All buffers were written before, so the queue sees the new data.
        let mut dispatch = |shader: &Arc<dyn ComputeShader>,
                            iteration: Option<&Buffer>,
                            buffers_read: &[Binding],
                            buffers_rw: &[Binding],
                            groups: u32| {
            queue.set_shader(shader);
            queue.set_constant_buffer("gContext", Some(&buffers.constants));
            if iteration.is_some() {
                queue.set_constant_buffer("gIterationContext", iteration);
            }
            buffers_read.iter().for_each(|&(name, buffer)| queue.set_buffer(name, buffer));
            buffers_rw.iter().for_each(|&(name, buffer)| queue.set_rw_buffer(name, buffer));
            queue.dispatch([groups, 1, 1]);
        };

        if was_teleported {
            // Initialize positions and velocities
            dispatch(
                &shaders.teleport,
                None,
                &[initial_positions, initial_bishops],
                &[positions, velocities],
                per_vertex,
            );
        } else if !ctx.global_pose_only && ctx.has_transform_changed {
            dispatch(
                &shaders.apply_delta_transform,
                None,
                &[vertices_fixed, strand_fractions, materials, strand_material_index],
                &[positions, velocities],
                per_vertex_skip_first_vertex,
            );
        }

        if is_skinned {
            // Skin the scalp mesh
            dispatch(
                &shaders.skin_vertices,
                None,
                &[
                    ("gScalpVertices", groom.scalp_vertices.as_ref()),
                    ("gScalpSkinWeights", groom.scalp_skin_weights.as_ref()),
                    ("gScalpJointMatrices", buffers.scalp_joint_matrices.as_ref()),
                ],
                &[("gScalpVerticesOut", scalp_vertices.as_ref())],
                (settings.scalp_vertices.len() as u32).div_ceil(HAIR_PER_VERTEX_BATCH),
            );
        }

        if scalp_vertices.is_some() {
            // Skin the strand roots to the scalp mesh
            let (to_positions, to_transforms) = match targets {
                Some(targets) => (&targets.positions, &targets.global_pose_transforms),
                None => (&buffers.positions, &buffers.global_pose_transforms),
            };
            dispatch(
                &shaders.skin_roots,
                None,
                &[
                    ("gSkinPoints", groom.skin_points.as_ref()),
                    ("gScalpVertices", scalp_vertices.as_ref()),
                    ("gScalpTriangles", self.scalp_triangles.as_ref()),
                    initial_positions,
                    initial_bishops,
                ],
                &[("gPositions", Some(to_positions)), ("gGlobalPoseTransforms", Some(to_transforms))],
                per_strand,
            );
        }

        if ctx.global_pose_only {
            // Only run global pose logic
            dispatch(
                &shaders.apply_global_pose,
                None,
                &[
                    vertices_fixed,
                    strand_fractions,
                    initial_positions,
                    initial_bishops,
                    strand_material_index,
                    materials,
                    global_pose_transforms,
                ],
                &[positions],
                per_vertex_skip_first_vertex,
            );
        } else if ctx.num_iterations > 0 {
            if ctx.needs_collision {
                dispatch(
                    &shaders.calculate_collision_planes,
                    None,
                    &[
                        positions,
                        ("gShapePlanes", buffers.collision.planes.as_ref()),
                        ("gShapeVertices", buffers.collision.vertices.as_ref()),
                        ("gShapeIndices", buffers.collision.indices.as_ref()),
                    ],
                    &[collision_planes],
                    per_vertex_skip_first_vertex,
                );
            }

            if ctx.needs_grid {
                dispatch(&shaders.grid_clear, None, &[], &[velocity_and_density], per_grid_cell);
                dispatch(
                    &shaders.grid_accumulate,
                    None,
                    &[vertices_fixed, positions, velocities],
                    &[velocity_and_density],
                    per_vertex_skip_first_vertex,
                );
                dispatch(&shaders.grid_normalize, None, &[], &[velocity_and_density], per_grid_cell);
            }

            // First integrate
            dispatch(
                &shaders.integrate,
                None,
                &[
                    vertices_fixed,
                    strand_fractions,
                    neutral_density,
                    velocity_and_density,
                    strand_material_index,
                    materials,
                    velocities,
                ],
                &[positions, previous_positions],
                per_vertex_skip_first_vertex,
            );

            let iterations = &buffers.iteration_constants[..ctx.num_iterations as usize];
            for (i, iteration) in iterations.iter().enumerate() {
                if let Some(targets) = targets {
                    // Interpolate the skinned roots towards the target positions
                    dispatch(
                        &shaders.update_roots,
                        Some(iteration),
                        &[
                            ("gTargetPositions", Some(&targets.positions)),
                            ("gTargetGlobalPoseTransforms", Some(&targets.global_pose_transforms)),
                        ],
                        &[positions, global_pose_transforms],
                        per_strand,
                    );
                }

                // Then update the constraints per strand
                dispatch(
                    &shaders.update_strands,
                    None,
                    &[
                        vertices_fixed,
                        strand_fractions,
                        initial_positions,
                        ("gOmega0s", Some(&groom.vertices_omega0)),
                        ("gInitialLengths", Some(&groom.vertices_length)),
                        ("gStrandVertexCounts", Some(&groom.strand_vertex_counts)),
                        strand_material_index,
                        materials,
                    ],
                    &[positions],
                    per_strand,
                );

                if i + 1 == iterations.len() {
                    // Last iteration: only update velocities
                    dispatch(
                        &shaders.update_velocity,
                        Some(iteration),
                        &[
                            vertices_fixed,
                            strand_fractions,
                            initial_positions,
                            initial_bishops,
                            strand_material_index,
                            materials,
                            previous_positions,
                            global_pose_transforms,
                            collision_shapes,
                            collision_planes,
                        ],
                        &[positions, velocities],
                        per_vertex_skip_first_vertex,
                    );
                } else {
                    // Other iterations: update velocities then integrate again
                    dispatch(
                        &shaders.update_velocity_integrate,
                        Some(iteration),
                        &[
                            vertices_fixed,
                            strand_fractions,
                            initial_positions,
                            initial_bishops,
                            neutral_density,
                            velocity_and_density,
                            strand_material_index,
                            materials,
                            global_pose_transforms,
                            collision_shapes,
                            collision_planes,
                        ],
                        &[previous_positions, positions],
                        per_vertex_skip_first_vertex,
                    );
                }
            }
        }

        // Remap simulation positions to render positions
        dispatch(
            &shaders.calculate_render_positions,
            None,
            &[("gSVertexInfluences", Some(&groom.svertex_influences)), positions],
            &[("gRenderPositions", Some(render_positions))],
            (settings.render_vertices.len() as u32).div_ceil(HAIR_PER_RENDER_VERTEX_BATCH),
        );
        Ok(())
    }

    /// The vertices of the scalp after skinning. `None` when the hair is not attached to a scalp.
    pub fn get_scalp_vertices_cb(&self) -> Option<&Arc<dyn ComputeBuffer>> {
        self.scalp_vertices.as_ref()
    }

    /// The triangles of the scalp. `None` when the hair is not attached to a scalp.
    pub fn get_scalp_triangles_cb(&self) -> Option<&Arc<dyn ComputeBuffer>> {
        self.scalp_triangles.as_ref()
    }

    /// `HairPosition` for each vertex, in the order of [`HairBuffers`]. `None` before [`init`](Self::init), as below.
    pub fn get_positions_cb(&self) -> Option<&Arc<dyn ComputeBuffer>> {
        self.buffers.as_ref().map(|buffers| &buffers.positions)
    }

    /// `HairVelocity` for each vertex, in the order of [`HairBuffers`].
    pub fn get_velocities_cb(&self) -> Option<&Arc<dyn ComputeBuffer>> {
        self.buffers.as_ref().map(|buffers| &buffers.velocities)
    }

    /// The grid: a `Float4` with velocity and density for each cell.
    pub fn get_velocity_and_density_cb(&self) -> Option<&Arc<dyn ComputeBuffer>> {
        self.buffers.as_ref().map(|buffers| &buffers.velocity_and_density)
    }

    /// A `Float3` for each of `render_vertices`, or the buffer of the application.
    pub fn get_render_positions_cb(&self) -> Option<&Arc<dyn ComputeBuffer>> {
        self.render_positions.as_ref()
    }
}

fn to_hlsl(m: Mat44) -> hlsl::Mat44 {
    std::array::from_fn(|i| m.get_column4(i).into())
}

/// The values of a material for one iteration.
fn material(m: &Material, ctx: &UpdateContext) -> HairMaterial {
    let sampler = |gradient: &Gradient| Vec4::from(GradientSampler::new(gradient).to_float4()).into();
    let global_pose =
        if ctx.global_pose_only { m.global_pose } else { m.global_pose.make_step_dependent(ctx.time_ratio) };
    HairMaterial {
        world_transform_influence: sampler(&m.world_transform_influence),
        global_pose: sampler(&global_pose),
        skin_global_pose: sampler(&m.skin_global_pose),
        gravity_factor: sampler(&m.gravity_factor),
        hair_radius: sampler(&m.hair_radius),
        bend_compliance_multiplier: Vec4::from(m.bend_compliance_multiplier).into(),
        grid_velocity_factor: sampler(&m.grid_velocity_factor.make_step_dependent(ctx.time_ratio)),
        enable_collision: (ctx.needs_collision && m.enable_collision).into(),
        enable_lra: m.enable_lra.into(),
        enable_grid: m.needs_grid().into(),
        friction: m.friction,
        exp_linear_damping_delta_time: exp(-m.linear_damping * ctx.delta_time),
        exp_angular_damping_delta_time: exp(-m.angular_damping * ctx.delta_time),
        bend_compliance_inv_delta_time_sq: m.bend_compliance * ctx.inv_delta_time_sq,
        stretch_compliance_inv_delta_time_sq: m.stretch_compliance * ctx.inv_delta_time_sq,
        grid_density_force_factor: m.grid_density_force_factor,
        inertia_multiplier: m.inertia_multiplier,
        max_linear_velocity_sq: square(m.max_linear_velocity),
        max_angular_velocity_sq: square(m.max_angular_velocity),
    }
}

/// The constants of all shaders.
fn constants(settings: &HairSettings, ctx: &UpdateContext, scalp_to_head: Mat44) -> HairUpdateContext {
    let grid = GridSampler::new(settings);
    let to_uint3 = |v: UVec4| hlsl::UInt3::new(v.get_x(), v.get_y(), v.get_z());
    HairUpdateContext {
        num_strands: settings.sim_strands.len() as u32,
        num_vertices: settings.get_num_vertices_padded(),
        num_grid_points: settings.neutral_density.len() as u32,
        num_render_vertices: settings.render_vertices.len() as u32,
        grid_size_min2: to_uint3(grid.grid_size_min2),
        two_div_delta_time: ctx.two_div_delta_time,
        grid_size_min1: grid.grid_size_min1.into(),
        delta_time: ctx.delta_time,
        grid_offset: grid.offset.into(),
        half_delta_time: ctx.half_delta_time,
        grid_scale: grid.scale.into(),
        inv_delta_time_sq: ctx.inv_delta_time_sq,
        sub_step_gravity: ctx.sub_step_gravity.into(),
        num_skin_vertices: settings.scalp_vertices.len() as u32,
        grid_stride: to_uint3(grid.grid_stride),
        num_skin_weights_per_vertex: settings.scalp_num_skin_weights_per_vertex,
        delta_transform: to_hlsl(ctx.delta_transform),
        scalp_to_head: to_hlsl(scalp_to_head),
        delta_transform_quat: ctx.delta_transform_quat.into(),
    }
}

/// Replaces the first elements of a buffer. `words` keeps its memory for the next call.
fn write<T: ShaderType>(
    buffer: &Buffer,
    words: &mut Vec<u32>,
    data: impl Iterator<Item = T>,
) -> Result<(), ComputeError> {
    to_words(words, data);
    buffer.write_words(words)
}

fn to_words<T: ShaderType>(words: &mut Vec<u32>, data: impl Iterator<Item = T>) {
    words.clear();
    for value in data {
        let start = words.len();
        words.resize(start + T::WORDS, 0);
        value.write(&mut words[start..]);
    }
}

/// As [`write`], for an upload buffer that is created again when it is too small.
pub(super) fn upload<T: ShaderType>(
    buffer: &mut Option<Buffer>,
    system: &dyn ComputeSystem,
    words: &mut Vec<u32>,
    data: impl Iterator<Item = T>,
) -> Result<(), ComputeError> {
    to_words(words, data);
    upload_words(buffer, system, words, T::WORDS)
}

/// As [`upload`], for elements of `stride` words.
pub(super) fn upload_words(
    buffer: &mut Option<Buffer>,
    system: &dyn ComputeSystem,
    words: &[u32],
    stride: usize,
) -> Result<(), ComputeError> {
    let size = words.len() / stride;
    let buffer = match buffer {
        Some(buffer) if buffer.get_size() >= size => buffer,
        _ => {
            *buffer = None; // Free the memory first
            buffer.insert(system.create_compute_buffer(EBufferType::UploadBuffer, size.max(1), stride, None)?)
        }
    };
    buffer.write_words(words)
}
