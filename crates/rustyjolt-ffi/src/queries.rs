// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
//! Finds what is at a place or on a line.

use crate::arrays::Reader;
use crate::types::{Shape, *};
use crate::world::World;
use rustyjolt::math::{self, Real};
use rustyjolt::physics::*;
use std::collections::BTreeSet;
use std::sync::Arc;

/// For the length of a ray or cast on each axis (m).
const MAX_LENGTH: f64 = 1.0e6;

/// What a query finds. Without it a query finds all bodies in the world, also sensors: give them their own object layer to
/// leave them out.
#[derive(Clone, Debug, Default, uniffi::Record)]
pub struct QueryFilter {
    /// Only bodies in these object layers. Empty for all.
    #[uniffi(default = [])]
    pub object_layers: Vec<u16>,
    /// Not these bodies, for example the one that shoots.
    #[uniffi(default = [])]
    pub ignored_bodies: Vec<u64>,
}

/// Where a ray hits a body.
#[derive(Clone, Copy, Debug, PartialEq, uniffi::Record)]
pub struct RayHit {
    /// The body.
    pub id: u64,
    /// The part of the shape of the body, for shapes with parts.
    pub sub_shape: u32,
    /// Where on the ray: 0 is the origin and 1 the end.
    pub fraction: f32,
    /// The same in the world.
    pub point: RVec3,
    /// The direction of the surface, out of the body. For a triangle always that of its front, also when the ray hits its back.
    pub normal: Vec3,
}

/// Where a shape hits a body.
#[derive(Clone, Copy, Debug, PartialEq, uniffi::Record)]
pub struct ShapeHit {
    /// The body.
    pub id: u64,
    /// The part of the shape of the body, for shapes with parts.
    pub sub_shape: u32,
    /// The part of the shape of the query.
    pub query_sub_shape: u32,
    /// Where on the cast: 0 is the start and 1 the end. Always 0 for [`World::collide_shape`].
    pub fraction: f32,
    /// The point on the body.
    pub point: RVec3,
    /// The direction that moves the shape of the query out of the body.
    pub normal: Vec3,
    /// How deep the shapes are in each other (m). Negative for the distance of shapes that do not touch. For a cast only when
    /// `fraction` is 0.
    pub penetration_depth: f32,
}

/// A body that contains a point.
#[derive(Clone, Copy, Debug, PartialEq, uniffi::Record)]
pub struct PointHit {
    /// The body.
    pub id: u64,
    /// The part of its shape, for shapes with parts.
    pub sub_shape: u32,
}

/// [`QueryFilter`] for the engine.
struct Filter {
    /// For each object layer. `None` for all.
    layers: Option<Vec<bool>>,
    ignored: BTreeSet<BodyID>,
}

impl ObjectLayerFilter for Filter {
    fn should_collide(&self, layer: ObjectLayer) -> bool {
        self.layers.as_ref().is_none_or(|layers| layers[usize::from(layer.0)])
    }
}

impl BodyFilter for Filter {
    fn should_collide(&self, id: BodyID) -> bool {
        !self.ignored.contains(&id)
    }
}

/// The order of the hits: the best first, then by the ID of the body and the parts of both shapes. So it does not depend on
/// the order in which the engine finds them.
type Key = (f32, u64, u32, u32);

/// Makes the hits of a query.
struct Hits<H, F> {
    only_best: bool,
    early_out_fraction: f32,
    body: Option<TransformedShape>,
    /// Makes a hit from a result of the engine.
    convert: F,
    hits: Vec<(Key, H)>,
}

impl<H: Clone, F> Hits<H, F> {
    fn new<T: CollisionCollectorTraits>(only_best: bool, convert: F) -> Self {
        Self { only_best, early_out_fraction: T::INITIAL_EARLY_OUT_FRACTION, body: None, convert, hits: Vec::new() }
    }

    fn sorted(mut self) -> Vec<H> {
        rustyjolt::core::quick_sort(&mut self.hits, |a, b| a.0 < b.0);
        self.hits.into_iter().map(|(_, hit)| hit).collect()
    }
}

impl<R, T, H, F> CollisionCollector<R, T> for Hits<H, F>
where
    R: CollisionResult,
    T: CollisionCollectorTraits,
    F: Fn(&TransformedShape, &R) -> (Key, H),
{
    fn get_early_out_fraction(&self) -> f32 {
        self.early_out_fraction
    }

    fn reset_early_out_fraction(&mut self, fraction: f32) {
        self.early_out_fraction = fraction;
    }

    fn set_context(&mut self, body: Option<&TransformedShape>) {
        self.body = body.cloned();
    }

    fn get_context(&self) -> Option<&TransformedShape> {
        self.body.as_ref()
    }

    fn add_hit(&mut self, result: &R) {
        let Some(body) = &self.body else { return };
        let hit = (self.convert)(body, result);
        if self.only_best {
            // A bit higher, or of two equal hits the engine gives only the first that it finds
            let fraction = result.get_early_out_fraction();
            let limit = (fraction + 1.0e-4 * fraction.abs()).next_up();
            self.early_out_fraction = math::std_min(self.early_out_fraction, limit);
            if self.hits.first().is_some_and(|best| best.0 <= hit.0) {
                return;
            }
            self.hits.clear();
        }
        self.hits.push(hit);
    }
}

/// The unit vector in a direction, which can be very short. `None` without a direction.
fn unit_vector(v: math::Vec3) -> Option<math::Vec3> {
    let v = v / v.abs().reduce_max();
    (!v.is_nan()).then(|| v.normalized())
}

fn check_ray(origin: RVec3, direction: Vec3) -> Result<RRayCast> {
    Ok(RRayCast { origin: origin.checked("origin")?, direction: direction.checked(MAX_LENGTH, "direction")? })
}

/// The transform of the center of mass of the shape of a query.
fn check_query_shape(shape: &Shape, position: RVec3, rotation: Option<Quat>) -> Result<math::RMat44> {
    check(!shape.0.must_be_static(), "a query cannot have a mesh, a height field or a plane")?;
    let rotation = rotation.map_or(Ok(math::Quat::identity()), Quat::checked)?;
    Ok(math::RMat44::rotation_translation(rotation, position.checked("position")?))
}

impl World {
    fn filter(&self, filter: Option<QueryFilter>) -> Result<Filter> {
        let QueryFilter { object_layers, ignored_bodies } = filter.unwrap_or_default();
        let ignored = ignored_bodies.into_iter().map(|id| self.body_id(id)).collect::<Result<_>>()?;
        let layers = (!object_layers.is_empty()).then(|| self.layers(object_layers)).transpose()?;
        Ok(Filter { layers, ignored })
    }

    fn rays(&self, query: &NarrowPhaseQuery, ray: &RRayCast, filter: &Filter, only_best: bool) -> Vec<RayHit> {
        let convert = |body: &TransformedShape, result: &RayCastResult| {
            let (id, sub_shape) = (self.user_id(result.body_id), result.sub_shape_id2.get_value());
            let point = ray.get_point_on_ray(result.fraction);
            let mut normal = body.get_world_space_surface_normal(result.sub_shape_id2, point);
            if normal.is_nan() {
                normal = unit_vector(-ray.direction).unwrap_or(math::Vec3::axis_y());
            }
            let normal = normal.into();
            let hit = RayHit { id, sub_shape, fraction: result.fraction, point: point.into(), normal };
            ((result.fraction, id, sub_shape, 0), hit)
        };
        let mut hits = Hits::new::<CollisionCollectorTraitsCastRay>(only_best, convert);
        let settings = RayCastSettings {
            back_face_mode_triangles: EBackFaceMode::CollideWithBackFaces,
            ..RayCastSettings::default()
        };
        query.cast_ray_all(ray, &settings, &mut hits, &(), filter, filter, ShapeFilterArg::default());
        hits.sorted()
    }

    fn shape_hit(
        &self,
        offset: math::RVec3,
        result: &CollideShapeResult,
        order: f32,
        fraction: f32,
    ) -> (Key, ShapeHit) {
        let (id, sub_shape) = (self.user_id(result.body_id2), result.sub_shape_id2.get_value());
        let query_sub_shape = result.sub_shape_id1.get_value();
        let hit = ShapeHit {
            id,
            sub_shape,
            query_sub_shape,
            fraction,
            point: (offset + result.contact_point_on2).into(),
            normal: unit_vector(-result.penetration_axis).unwrap_or(math::Vec3::zero()).into(),
            penetration_depth: result.penetration_depth,
        };
        ((order, id, sub_shape, query_sub_shape), hit)
    }

    fn shape_casts(
        &self,
        shape: &Shape,
        position: RVec3,
        direction: Vec3,
        rotation: Option<Quat>,
        filter: Option<QueryFilter>,
        only_best: bool,
    ) -> Result<Vec<ShapeHit>> {
        let system = self.system()?;
        let transform = check_query_shape(shape, position, rotation)?;
        let direction = direction.checked(MAX_LENGTH, "direction")?;
        let filter = self.filter(filter)?;
        let cast = RShapeCast::from_world_transform(&shape.0, math::Vec3::one(), transform, direction);
        let offset = cast.center_of_mass_start.get_translation();
        let convert = |_: &TransformedShape, result: &ShapeCastResult| {
            self.shape_hit(offset, &result.base, result.get_early_out_fraction(), result.fraction)
        };
        let mut hits = Hits::new::<CollisionCollectorTraitsCastShape>(only_best, convert);
        let settings = ShapeCastSettings { return_deepest_point: true, ..ShapeCastSettings::default() };
        let query = system.get_narrow_phase_query();
        query.cast_shape(&cast, &settings, offset, &mut hits, &(), &filter, &filter, ShapeFilterArg::default());
        Ok(hits.sorted())
    }
}

/// Queries wait while a step runs. When a step starts during a query, the query can find some bodies at their old place and
/// others at the new one. A direction has the length of the ray or cast: at most 1e6 m on each axis.
#[uniffi::export]
impl World {
    /// The first body on a ray. Shapes are solid: a ray that starts inside has a hit at 0. Triangles have two sides.
    #[uniffi::method(default(filter = None))]
    pub fn cast_ray(&self, origin: RVec3, direction: Vec3, filter: Option<QueryFilter>) -> Result<Option<RayHit>> {
        let system = self.system()?;
        let (ray, filter) = (check_ray(origin, direction)?, self.filter(filter)?);
        Ok(self.rays(&system.get_narrow_phase_query(), &ray, &filter, true).into_iter().next())
    }

    /// All hits of a ray, the closest first.
    #[uniffi::method(default(filter = None))]
    pub fn cast_ray_all(&self, origin: RVec3, direction: Vec3, filter: Option<QueryFilter>) -> Result<Vec<RayHit>> {
        let system = self.system()?;
        let (ray, filter) = (check_ray(origin, direction)?, self.filter(filter)?);
        Ok(self.rays(&system.get_narrow_phase_query(), &ray, &filter, false))
    }

    /// [`Self::cast_ray`] for many rays. An entry of `rays` has an origin and a direction: 24 bytes, or 36 with double
    /// precision. An entry of the result has 28 bytes, in the order of the rays: the ID, the sub shape, the fraction and the
    /// normal. Without a hit all are 0.
    #[uniffi::method(default(filter = None))]
    pub fn cast_rays(&self, rays: &[u8], filter: Option<QueryFilter>) -> Result<Vec<u8>> {
        let system = self.system()?;
        let (query, filter) = (system.get_narrow_phase_query(), self.filter(filter)?);
        let rays = Reader::rows(rays, 3 * size_of::<Real>() + 12, |r| check_ray(r.position(), r.vec3()))?;
        let mut bytes = Vec::with_capacity(rays.len() * 28);
        for ray in &rays {
            match self.rays(&query, ray, &filter, true).first() {
                None => bytes.extend([0; 28]),
                Some(RayHit { id, sub_shape, fraction, normal, .. }) => {
                    bytes.extend(id.to_le_bytes());
                    bytes.extend(sub_shape.to_le_bytes());
                    bytes.extend([fraction, &normal.x, &normal.y, &normal.z].into_iter().flat_map(|v| v.to_le_bytes()));
                }
            }
        }
        Ok(bytes)
    }

    /// The first body that a shape hits when it moves along a line without rotation. When it touches bodies at the start, it
    /// is the one with the deepest contact. The shape cannot have a mesh, a height field or a plane. The front of triangles
    /// has hits, not the back, and a contact at the start has no hit when the shape moves out of it.
    #[uniffi::method(default(rotation = None, filter = None))]
    pub fn cast_shape(
        &self,
        shape: Arc<Shape>,
        position: RVec3,
        direction: Vec3,
        rotation: Option<Quat>,
        filter: Option<QueryFilter>,
    ) -> Result<Option<ShapeHit>> {
        Ok(self.shape_casts(&shape, position, direction, rotation, filter, true)?.into_iter().next())
    }

    /// All hits of [`Self::cast_shape`], one for each part of a body, the first ones first.
    #[uniffi::method(default(rotation = None, filter = None))]
    pub fn cast_shape_all(
        &self,
        shape: Arc<Shape>,
        position: RVec3,
        direction: Vec3,
        rotation: Option<Quat>,
        filter: Option<QueryFilter>,
    ) -> Result<Vec<ShapeHit>> {
        self.shape_casts(&shape, position, direction, rotation, filter, false)
    }

    /// The bodies that touch a shape, or are at most `max_distance` away (from 0 to 1e5 m): one hit for each part of a body,
    /// the deepest first. The shape cannot have a mesh, a height field or a plane. The front of triangles has hits, not the
    /// back.
    #[uniffi::method(default(rotation = None, max_distance = 0.0, filter = None))]
    pub fn collide_shape(
        &self,
        shape: Arc<Shape>,
        position: RVec3,
        rotation: Option<Quat>,
        max_distance: f32,
        filter: Option<QueryFilter>,
    ) -> Result<Vec<ShapeHit>> {
        let system = self.system()?;
        let transform = check_query_shape(&shape, position, rotation)?.pre_translated(shape.0.get_center_of_mass());
        let max_separation_distance = check_range(max_distance, 0.0..=*SIZES.end(), "max_distance")?;
        let filter = self.filter(filter)?;
        let offset = transform.get_translation();
        let convert = |_: &TransformedShape, result: &CollideShapeResult| {
            self.shape_hit(offset, result, -result.penetration_depth, 0.0)
        };
        let mut hits = Hits::new::<CollisionCollectorTraitsCollideShape>(false, convert);
        let settings = CollideShapeSettings { max_separation_distance, ..CollideShapeSettings::default() };
        let (query, one) = (system.get_narrow_phase_query(), math::Vec3::one());
        let all = ShapeFilterArg::default();
        query.collide_shape(&shape.0, one, transform, &settings, offset, &mut hits, &(), &filter, &filter, all);
        Ok(hits.sorted())
    }

    /// The bodies that contain a point, in the order of their IDs. A mesh must be closed for this.
    #[uniffi::method(default(filter = None))]
    pub fn collide_point(&self, point: RVec3, filter: Option<QueryFilter>) -> Result<Vec<PointHit>> {
        let system = self.system()?;
        let (point, filter) = (point.checked("point")?, self.filter(filter)?);
        let convert = |_: &TransformedShape, result: &CollidePointResult| {
            let hit = PointHit { id: self.user_id(result.body_id), sub_shape: result.sub_shape_id2.get_value() };
            ((0.0, hit.id, hit.sub_shape, 0), hit)
        };
        let mut hits = Hits::new::<CollisionCollectorTraitsCollidePoint>(false, convert);
        let query = system.get_narrow_phase_query();
        query.collide_point(point, &mut hits, &(), &filter, &filter, ShapeFilterArg::default());
        Ok(hits.sorted())
    }
}
