// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! C++: `SoftBodyShape`.

use crate::bits::invalid;
use crate::soft_body::SoftBodyMotionProperties;
use crate::*;
use rustyjolt_core::sync::{RwLock, RwLockReadGuard, RwLockWriteGuard};
use rustyjolt_geometry::{AABox, Plane, ray_triangle};
#[cfg(feature = "debug-renderer")]
use rustyjolt_math::{Color, RMat44};
use rustyjolt_math::{Float3, Mat44, Quat, Vec3};
use rustyjolt_stream::StreamIn;
use std::io::Result;
use std::ops::{Deref, DerefMut};
use std::sync::{Arc, PoisonError};

/// The shape of a soft body: its faces at the positions of its vertices. Only the creation of a soft body makes it.
///
/// A query takes a snapshot, so that it can use the shape while the body changes, also after the body is destroyed.
pub struct SoftBodyShape {
    base: ShapeBase,
    state: RwLock<Arc<SoftBodyMotionProperties>>,
}

/// Write access to a soft body. The first change copies the data if there is a snapshot of it.
///
/// While it exists, this thread must not read the shape of the body again, for example its bounds: it would wait
/// forever. Do not call code of the user with it.
pub struct SoftBodyMut<'a>(RwLockWriteGuard<'a, Arc<SoftBodyMotionProperties>>);

impl Deref for SoftBodyMut<'_> {
    type Target = SoftBodyMotionProperties;

    fn deref(&self) -> &SoftBodyMotionProperties {
        &self.0
    }
}

impl DerefMut for SoftBodyMut<'_> {
    fn deref_mut(&mut self) -> &mut SoftBodyMotionProperties {
        Arc::make_mut(&mut self.0)
    }
}

impl SoftBodyShape {
    pub(crate) fn new(motion: SoftBodyMotionProperties) -> Self {
        Self { base: ShapeBase::default(), state: RwLock::new(Arc::new(motion)) }
    }

    /// For [`Shape::restore_from_binary_state`], which fails: the data of a soft body is not in its shape.
    pub(crate) fn empty() -> Self {
        Self::new(SoftBodyMotionProperties::default())
    }

    fn read(&self) -> RwLockReadGuard<'_, Arc<SoftBodyMotionProperties>> {
        self.state.read().unwrap_or_else(PoisonError::into_inner)
    }

    /// The faces at the positions of the vertices. C++: `Draw`.
    #[cfg(feature = "debug-renderer")]
    pub(crate) fn draw(&self, renderer: &dyn rustyjolt_debug::DebugRenderer, com: RMat44, color: Color) {
        let state = self.snapshot(); // The renderer runs without the lock
        for face in state.get_faces() {
            let corners = face.vertex.map(|i| com * state.get_vertices()[i as usize].position);
            renderer.draw_triangle(corners, color, rustyjolt_debug::CastShadow::On);
        }
    }

    /// The state now.
    pub fn snapshot(&self) -> Arc<SoftBodyMotionProperties> {
        self.read().clone()
    }

    pub(crate) fn write(&self) -> SoftBodyMut<'_> {
        SoftBodyMut(self.state.write().unwrap_or_else(PoisonError::into_inner))
    }

    /// Replaces the state.
    pub(crate) fn set_state(&self, motion: SoftBodyMotionProperties) {
        *self.write().0 = Arc::new(motion);
    }

    /// The number of bits of a [`SubShapeID`] for a face. No faces give 32, as in C++.
    pub fn get_sub_shape_id_bits(&self) -> u32 {
        sub_shape_id_bits(&self.read())
    }

    /// The face of a sub shape.
    ///
    /// The ID must be of the faces that the body has now. An ID from before new settings with fewer faces asserts in a
    /// debug build, as in C++. Without the assert it gives the number in its low bits: a face, or no face.
    pub fn get_face_index(&self, id: SubShapeID) -> u32 {
        face_index(&self.read(), id)
    }

    fn cast_ray_faces(
        motion: &SoftBodyMotionProperties,
        this: &Shape,
        ray: &RayCast,
        settings: &RayCastSettings,
        id: SubShapeIDCreator,
        collector: &mut CastRayCollector,
        filter: ShapeFilterArg,
    ) {
        if !filter.should_collide(this, id.get_id()) {
            return;
        }
        let bits = sub_shape_id_bits(motion);
        let check_backfaces =
            settings.back_face_mode_triangles == EBackFaceMode::IgnoreBackFaces && !motion.get_faces_double_sided();
        for (i, [x1, x2, x3]) in triangles(motion) {
            if check_backfaces && (x2 - x1).cross(x3 - x1).dot(ray.direction) > 0.0 {
                continue;
            }
            let fraction = ray_triangle(ray.origin, ray.direction, x1, x2, x3);
            if fraction < collector.get_early_out_fraction() {
                let body_id = TransformedShape::get_body_id(collector.get_context());
                let sub_shape_id2 = id.push_id(i, bits).get_id();
                collector.add_hit(&RayCastResult { body_id, fraction, sub_shape_id2 });
            }
        }
    }

    fn collide_convex_vs_soft_body(
        shape1: &Shape,
        shape2: &Shape,
        scale1: Vec3,
        scale2: Vec3,
        center_of_mass_transform1: &Mat44,
        center_of_mass_transform2: &Mat44,
        id1: SubShapeIDCreator,
        id2: SubShapeIDCreator,
        settings: &CollideShapeSettings,
        collector: &mut CollideShapeCollector,
        _filter: ShapeFilterArg,
    ) {
        let Shape::SoftBody(shape2) = shape2 else { return };
        let motion = shape2.snapshot();
        let mut settings = *settings;
        if motion.get_faces_double_sided() {
            settings.back_face_mode = EBackFaceMode::CollideWithBackFaces;
        }
        let mut buffers = Default::default();
        let mut collider = CollideConvexVsTriangles::new(
            shape1,
            scale1,
            scale2,
            *center_of_mass_transform1,
            *center_of_mass_transform2,
            id1.get_id(),
            &settings,
            collector,
            &mut buffers,
        );
        let bits = sub_shape_id_bits(&motion);
        for (i, [x1, x2, x3]) in triangles(&motion) {
            collider.collide(x1, x2, x3, 0b111, id2.push_id(i, bits).get_id());
        }
    }

    fn collide_sphere_vs_soft_body(
        shape1: &Shape,
        shape2: &Shape,
        scale1: Vec3,
        scale2: Vec3,
        center_of_mass_transform1: &Mat44,
        center_of_mass_transform2: &Mat44,
        id1: SubShapeIDCreator,
        id2: SubShapeIDCreator,
        settings: &CollideShapeSettings,
        collector: &mut CollideShapeCollector,
        _filter: ShapeFilterArg,
    ) {
        let (Shape::Sphere(shape1), Shape::SoftBody(shape2)) = (shape1, shape2) else { return };
        let motion = shape2.snapshot();
        let mut settings = *settings;
        if motion.get_faces_double_sided() {
            settings.back_face_mode = EBackFaceMode::CollideWithBackFaces;
        }
        let mut collider = CollideSphereVsTriangles::new(
            shape1,
            scale1,
            scale2,
            *center_of_mass_transform1,
            *center_of_mass_transform2,
            id1.get_id(),
            &settings,
            collector,
        );
        let bits = sub_shape_id_bits(&motion);
        for (i, [x1, x2, x3]) in triangles(&motion) {
            collider.collide(x1, x2, x3, 0b111, id2.push_id(i, bits).get_id());
        }
    }

    fn cast_convex_vs_soft_body(
        shape_cast: &ShapeCast,
        settings: &ShapeCastSettings,
        shape: &Shape,
        scale: Vec3,
        _filter: ShapeFilterArg,
        center_of_mass_transform2: &Mat44,
        id1: SubShapeIDCreator,
        id2: SubShapeIDCreator,
        collector: &mut CastShapeCollector,
    ) {
        let Shape::SoftBody(shape) = shape else { return };
        let motion = shape.snapshot();
        let mut settings = *settings;
        if motion.get_faces_double_sided() {
            settings.back_face_mode_triangles = EBackFaceMode::CollideWithBackFaces;
        }
        let mut buffer = SupportBuffer::default();
        let mut caster = CastConvexVsTriangles::new(
            shape_cast,
            &settings,
            scale,
            *center_of_mass_transform2,
            id1,
            collector,
            &mut buffer,
        );
        let bits = sub_shape_id_bits(&motion);
        for (i, [x1, x2, x3]) in triangles(&motion) {
            caster.cast(x1, x2, x3, 0b111, id2.push_id(i, bits).get_id());
        }
    }

    fn cast_sphere_vs_soft_body(
        shape_cast: &ShapeCast,
        settings: &ShapeCastSettings,
        shape: &Shape,
        scale: Vec3,
        _filter: ShapeFilterArg,
        center_of_mass_transform2: &Mat44,
        id1: SubShapeIDCreator,
        id2: SubShapeIDCreator,
        collector: &mut CastShapeCollector,
    ) {
        let (Shape::Sphere(sphere), Shape::SoftBody(shape)) = (shape_cast.shape, shape) else { return };
        let motion = shape.snapshot();
        let mut settings = *settings;
        if motion.get_faces_double_sided() {
            settings.back_face_mode_triangles = EBackFaceMode::CollideWithBackFaces;
        }
        let mut caster = CastSphereVsTriangles::new(
            sphere,
            shape_cast,
            &settings,
            scale,
            *center_of_mass_transform2,
            id1,
            collector,
        );
        let bits = sub_shape_id_bits(&motion);
        for (i, [x1, x2, x3]) in triangles(&motion) {
            caster.cast(x1, x2, x3, 0b111, id2.push_id(i, bits).get_id());
        }
    }

    pub(crate) fn register(dispatch: &mut CollisionDispatch) {
        use EShapeSubType::{SoftBody, Sphere};
        for s in EShapeSubType::CONVEX {
            dispatch.register_collide_shape(s, SoftBody, Self::collide_convex_vs_soft_body);
            dispatch.register_cast_shape(s, SoftBody, Self::cast_convex_vs_soft_body);

            dispatch.register_collide_shape(SoftBody, s, CollisionDispatch::reversed_collide_shape);
            dispatch.register_cast_shape(SoftBody, s, CollisionDispatch::reversed_cast_shape);
        }

        // Specialized collision functions
        dispatch.register_collide_shape(Sphere, SoftBody, Self::collide_sphere_vs_soft_body);
        dispatch.register_cast_shape(Sphere, SoftBody, Self::cast_sphere_vs_soft_body);
    }
}

fn sub_shape_id_bits(motion: &SoftBodyMotionProperties) -> u32 {
    32 - (motion.get_faces().len() as u32).wrapping_sub(1).leading_zeros()
}

fn face_index(motion: &SoftBodyMotionProperties, id: SubShapeID) -> u32 {
    let (index, remainder) = id.pop_id(sub_shape_id_bits(motion));
    debug_assert!(remainder.is_empty(), "Invalid subshape ID");
    index
}

/// The number of each face and its corners.
fn triangles(motion: &SoftBodyMotionProperties) -> impl Iterator<Item = (u32, [Vec3; 3])> {
    let vertices = motion.get_vertices();
    let faces = motion.get_faces().iter().map(|f| f.vertex.map(|v| vertices[v as usize].position));
    (0..).zip(faces)
}

/// The corners of the face of a sub shape, `None` when the number of the ID is that of no face. C++ reads past the faces.
fn triangle(motion: &SoftBodyMotionProperties, id: SubShapeID) -> Option<[Vec3; 3]> {
    let face = motion.get_faces().get(face_index(motion, id) as usize)?;
    Some(face.vertex.map(|v| motion.get_vertex(v).position))
}

/// The material of a face. `None` in the list is the default material.
fn material(motion: &SoftBodyMotionProperties, material_index: u32) -> &PhysicsMaterialRef {
    motion.get_materials()[material_index as usize].as_ref().unwrap_or_else(|| default_physics_material())
}

/// The triangles that were not returned yet, of the snapshot of the start. C++ calls it `SBSGetTrianglesContext`.
pub(crate) struct SoftBodyTriangles {
    motion: Arc<SoftBodyMotionProperties>,
    center_of_mass_transform: Mat44,
    triangle_index: usize,
}

impl SoftBodyTriangles {
    /// See [`GetTrianglesContext::get_triangles_next`].
    pub(crate) fn get_triangles_next(
        &mut self,
        max_triangles: usize,
        vertices: &mut [Float3],
        mut materials: Option<&mut [PhysicsMaterialRef]>,
    ) -> usize {
        let faces = &self.motion.get_faces()[self.triangle_index..];
        let num_triangles = max_triangles.min(faces.len());
        for (i, (f, out)) in faces[..num_triangles].iter().zip(vertices.as_chunks_mut::<3>().0.iter_mut()).enumerate() {
            for (out, v) in out.iter_mut().zip(f.vertex) {
                *out = (self.center_of_mass_transform * self.motion.get_vertex(v).position).store_float3();
            }
            if let Some(materials) = &mut materials {
                materials[i] = material(&self.motion, f.material_index).clone();
            }
        }
        self.triangle_index += num_triangles;
        num_triangles
    }
}

impl CustomShape for SoftBodyShape {
    fn get_type(&self) -> EShapeType {
        EShapeType::SoftBody
    }

    fn get_sub_type(&self) -> EShapeSubType {
        EShapeSubType::SoftBody
    }

    fn base(&self) -> &ShapeBase {
        &self.base
    }

    fn base_mut(&mut self) -> &mut ShapeBase {
        &mut self.base
    }

    fn get_local_bounds(&self) -> AABox {
        self.read().get_local_bounds()
    }

    fn get_sub_shape_id_bits_recursive(&self) -> u32 {
        self.get_sub_shape_id_bits()
    }

    fn get_inner_radius(&self) -> f32 {
        0.0
    }

    fn get_mass_properties(&self) -> MassProperties {
        MassProperties::default()
    }

    fn get_volume(&self) -> f32 {
        self.read().get_volume()
    }

    fn get_stats(&self) -> Stats {
        Stats { size_bytes: size_of::<Self>(), num_triangles: self.read().get_faces().len() as u32 }
    }

    /// The default material when the number of the ID is that of no face. See [`SoftBodyShape::get_face_index`].
    fn get_material(&self, id: SubShapeID) -> PhysicsMaterialRef {
        let motion = self.snapshot();
        let face = motion.get_faces().get(face_index(&motion, id) as usize);
        face.map(|f| material(&motion, f.material_index)).unwrap_or(default_physics_material()).clone()
    }

    /// The Y axis for a face without area and when the number of the ID is that of no face.
    fn get_surface_normal(&self, id: SubShapeID, _local_surface_position: Vec3) -> Vec3 {
        triangle(&self.read(), id)
            .map_or(Vec3::axis_y(), |[x1, x2, x3]| (x2 - x1).cross(x3 - x1).normalized_or(Vec3::axis_y()))
    }

    /// The corners keep their order when the scale is inside out, as in C++.
    fn get_supporting_face(
        &self,
        id: SubShapeID,
        _direction: Vec3,
        scale: Vec3,
        center_of_mass_transform: Mat44,
        vertices: &mut Face,
    ) {
        for v in triangle(&self.read(), id).into_iter().flatten() {
            vertices.push(center_of_mass_transform * (scale * v));
        }
    }

    fn get_submerged_volume(&self, _: Mat44, _: Vec3, _: &Plane) -> SubmergedVolume {
        SubmergedVolume { total_volume: self.get_volume(), submerged_volume: 0.0, center_of_buoyancy: Vec3::zero() }
    }

    fn cast_ray(&self, ray: &RayCast, id: SubShapeIDCreator, hit: &mut RayCastResult) -> bool {
        let motion = self.snapshot();
        let mut triangle_index = None;
        for (i, [x1, x2, x3]) in triangles(&motion) {
            let fraction = ray_triangle(ray.origin, ray.direction, x1, x2, x3);
            if fraction < hit.fraction {
                hit.fraction = fraction;
                triangle_index = Some(i);
            }
        }
        let Some(i) = triangle_index else { return false };
        hit.sub_shape_id2 = id.push_id(i, sub_shape_id_bits(&motion)).get_id();
        true
    }

    fn cast_ray_all(
        &self,
        this: &Shape,
        ray: &RayCast,
        settings: &RayCastSettings,
        id: SubShapeIDCreator,
        collector: &mut CastRayCollector,
        filter: ShapeFilterArg,
    ) {
        Self::cast_ray_faces(&self.snapshot(), this, ray, settings, id, collector, filter);
    }

    /// The faces must be closed: the point is inside when a ray from it has an odd number of hits.
    ///
    /// This is [`collide_point_using_ray_cast`], which reads the shape twice, on one snapshot.
    fn collide_point(
        &self,
        this: &Shape,
        point: Vec3,
        id: SubShapeIDCreator,
        collector: &mut CollidePointCollector,
        filter: ShapeFilterArg,
    ) {
        let motion = self.snapshot();
        let bounds = motion.get_local_bounds();
        if !bounds.contains(point) {
            return;
        }
        // A ray that is 10% longer than the height of the bounding box
        let ray = RayCast { origin: point, direction: 1.1 * bounds.get_size().get_y() * Vec3::axis_y() };
        let mut settings = RayCastSettings::default();
        settings.set_back_face_mode(EBackFaceMode::CollideWithBackFaces);
        let mut hits = AllHitCollisionCollector::default();
        Self::cast_ray_faces(&motion, this, &ray, &settings, id, &mut hits, filter);

        if hits.hits.len() % 2 == 1 {
            let body_id = TransformedShape::get_body_id(collector.get_context());
            let sub_shape_id2 = hits.hits[hits.hits.len() - 1].sub_shape_id2;
            collector.add_hit(&CollidePointResult { body_id, sub_shape_id2 });
        }
    }

    // As C++, a soft body does not collide with the vertices of another one
    fn collide_soft_body_vertices(&self, _: Mat44, _: Vec3, _: &mut [CollideSoftBodyVertex], _: i32) {}

    fn get_triangles_start<'a>(
        &'a self,
        _bounds: &AABox,
        position_com: Vec3,
        rotation: Quat,
        scale: Vec3,
    ) -> GetTrianglesContext<'a> {
        GetTrianglesContext::soft_body(SoftBodyTriangles {
            motion: self.snapshot(),
            center_of_mass_transform: Mat44::rotation_translation(rotation, position_com) * Mat44::scale(scale),
            triangle_index: 0,
        })
    }

    fn restore_binary_state(&mut self, _stream: &mut StreamIn) -> Result<()> {
        Err(invalid("The shape of a soft body cannot be restored: create the soft body"))
    }
}
