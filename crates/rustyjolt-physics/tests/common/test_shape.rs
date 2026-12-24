// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! A shape of the application. It records what it gets in its local space, as `Probe` of
//! `oracle/src/PhysTransformedShape.cpp`.
#![allow(dead_code)] // Each test uses a part of it

use rustyjolt_geometry::{AABox, Plane};
use rustyjolt_math::*;
use rustyjolt_physics::*;
use rustyjolt_stream::rtti;
use std::io::{Error, Result};
use std::sync::{Arc, Mutex};

pub struct TestShape {
    pub base: ShapeBase,
    pub sub_type: EShapeSubType,
    pub center_of_mass: Vec3,
    pub material: Option<PhysicsMaterialRef>,
    pub children: Vec<Option<Shape>>,
    /// The number of hits of a ray.
    pub num_hits: u32,
    pub log: Mutex<Vec<f32>>,
    /// The bounds in world space, which then do not move with the shape.
    pub world_bounds: Option<AABox>,
}

impl Default for TestShape {
    fn default() -> Self {
        Self {
            base: ShapeBase::default(),
            sub_type: EShapeSubType::UserConvex1,
            center_of_mass: Vec3::zero(),
            material: None,
            children: Vec::new(),
            num_hits: 1,
            log: Mutex::default(),
            world_bounds: None,
        }
    }
}

rtti!(TestShape, "TestShape": dyn CustomShape);

impl TestShape {
    pub fn shape(self) -> Shape {
        Shape::custom(Arc::new(self)).unwrap()
    }

    pub fn with_type(sub_type: EShapeSubType) -> Shape {
        Self { sub_type, ..Self::default() }.shape()
    }

    fn log(&self, vectors: &[Vec3]) {
        self.log.lock().unwrap().extend(vectors.iter().flat_map(|v| [v[0], v[1], v[2]]));
    }

    fn log4(&self, v: Vec4) {
        self.log.lock().unwrap().extend([v[0], v[1], v[2], v[3]]);
    }

    fn log_id(&self, id: SubShapeID) {
        self.log.lock().unwrap().push(f32::from_bits(id.get_value()));
    }

    fn log_box(&self, bounds: &AABox, position: Vec3, rotation: Quat, scale: Vec3) {
        self.log(&[bounds.min, bounds.max, position]);
        self.log4(rotation.get_xyzw());
        self.log(&[scale]);
    }
}

impl CustomShape for TestShape {
    fn get_type(&self) -> EShapeType {
        if self.sub_type >= EShapeSubType::UserConvex1 { EShapeType::Convex } else { EShapeType::User1 }
    }

    fn get_sub_type(&self) -> EShapeSubType {
        self.sub_type
    }

    fn base(&self) -> &ShapeBase {
        &self.base
    }

    fn base_mut(&mut self) -> &mut ShapeBase {
        &mut self.base
    }

    fn get_center_of_mass(&self) -> Vec3 {
        self.center_of_mass
    }

    fn get_depth(&self) -> u32 {
        self.children.iter().flatten().fold(0, |depth, child| depth.max(child.get_depth())) + 1
    }

    fn get_local_bounds(&self) -> AABox {
        AABox::new(Vec3::replicate(-1.0), Vec3::one())
    }

    fn get_world_space_bounds(&self, center_of_mass_transform: Mat44, scale: Vec3) -> AABox {
        let moved = || self.get_local_bounds().scaled(scale).transformed(center_of_mass_transform);
        self.world_bounds.unwrap_or_else(moved)
    }

    fn get_sub_shape_id_bits_recursive(&self) -> u32 {
        0
    }

    fn get_inner_radius(&self) -> f32 {
        1.0
    }

    fn get_volume(&self) -> f32 {
        1.0
    }

    fn get_mass_properties(&self) -> MassProperties {
        MassProperties::default()
    }

    fn get_stats(&self) -> Stats {
        Stats { size_bytes: 10, num_triangles: 1 }
    }

    fn get_material(&self, _: SubShapeID) -> PhysicsMaterialRef {
        self.material.clone().unwrap_or_else(|| default_physics_material().clone())
    }

    fn get_surface_normal(&self, id: SubShapeID, local_surface_position: Vec3) -> Vec3 {
        self.log_id(id);
        self.log(&[local_surface_position]);
        local_surface_position
    }

    fn get_supporting_face(&self, id: SubShapeID, direction: Vec3, scale: Vec3, transform: Mat44, vertices: &mut Face) {
        self.log_id(id);
        self.log(&[direction, scale]);
        (0..4).for_each(|column| self.log4(transform.get_column4(column)));
        vertices.push(transform * direction);
    }

    fn get_submerged_volume(&self, _: Mat44, _: Vec3, _: &Plane) -> SubmergedVolume {
        SubmergedVolume::default()
    }

    fn cast_ray(&self, ray: &RayCast, id: SubShapeIDCreator, hit: &mut RayCastResult) -> bool {
        self.log(&[ray.origin, ray.direction]);
        let is_hit = hit.fraction > 0.5;
        if is_hit {
            hit.fraction = 0.5;
            hit.sub_shape_id2 = id.get_id();
        }
        is_hit
    }

    fn cast_ray_all(
        &self,
        this: &Shape,
        ray: &RayCast,
        _: &RayCastSettings,
        id: SubShapeIDCreator,
        collector: &mut CastRayCollector,
        filter: ShapeFilterArg,
    ) {
        self.log(&[ray.origin, ray.direction]);
        if filter.should_collide(this, id.get_id()) {
            let body_id = TransformedShape::get_body_id(collector.get_context());
            for n in 0..self.num_hits {
                let id = if self.num_hits == 1 { id } else { id.push_id(n, 4) };
                collector.add_hit(&RayCastResult { body_id, fraction: 0.5, sub_shape_id2: id.get_id() });
            }
        }
    }

    fn collide_point(
        &self,
        this: &Shape,
        point: Vec3,
        id: SubShapeIDCreator,
        collector: &mut CollidePointCollector,
        filter: ShapeFilterArg,
    ) {
        self.log(&[point]);
        if filter.should_collide(this, id.get_id()) {
            let body_id = TransformedShape::get_body_id(collector.get_context());
            collector.add_hit(&CollidePointResult { body_id, sub_shape_id2: id.get_id() });
        }
    }

    fn collide_soft_body_vertices(&self, _: Mat44, _: Vec3, _: &mut [CollideSoftBodyVertex], _: i32) {}

    fn collect_transformed_shapes(
        &self,
        _: &Shape,
        bounds: &AABox,
        position_com: Vec3,
        rotation: Quat,
        scale: Vec3,
        id: SubShapeIDCreator,
        collector: &mut TransformedShapeCollector,
        filter: ShapeFilterArg,
    ) {
        self.log_box(bounds, position_com, rotation, scale);
        // The default of the trait, which an override cannot call
        let sphere = Shape::from(SphereShape::new(1.0, None).unwrap());
        sphere.collect_transformed_shapes(bounds, position_com, rotation, scale, id, collector, filter);
    }

    fn get_triangles_start(
        &self,
        bounds: &AABox,
        position_com: Vec3,
        rotation: Quat,
        scale: Vec3,
    ) -> GetTrianglesContext<'_> {
        self.log_box(bounds, position_com, rotation, scale);
        GetTrianglesContext::default()
    }

    fn save_material_state(&self) -> Vec<Option<PhysicsMaterialRef>> {
        vec![self.material.clone()]
    }

    fn restore_material_state(&mut self, materials: &[Option<PhysicsMaterialRef>]) -> Result<()> {
        let [material] = materials else { return Err(Error::other("Not one material")) };
        self.material = material.clone();
        Ok(())
    }

    fn save_sub_shape_state(&self) -> Vec<Option<Shape>> {
        self.children.clone()
    }

    fn restore_sub_shape_state(&mut self, sub_shapes: &[Option<Shape>]) -> Result<()> {
        self.children = sub_shapes.to_vec();
        Ok(())
    }
}
