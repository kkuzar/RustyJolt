// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Soft bodies: cloth, balls with a pressure and jelly.

use crate::arrays::Reader;
use crate::types::*;
use crate::world::World;
use rustyjolt::math;
use rustyjolt::physics::soft_body::{
    self as engine, EBendType, ELRAType, Edge, Face, SoftBodyCreationSettings, SoftBodyError,
    SoftBodySharedSettingsVertex, VertexAttributes, Volume,
};
use rustyjolt::physics::{BodyMut, BodyRef, EBodyType, ObjectLayer};
use std::collections::BTreeMap;
use std::ops::RangeInclusive;
use std::sync::Arc;

/// More makes a step too slow for a game.
const MAX_VERTICES: usize = 100_000;
/// The engine compares all of them with each other.
const MAX_FACES_OF_AN_EDGE: usize = 16;
/// For the vertices that constraints connect to one vertex.
const MAX_CONNECTIONS: usize = 256;
/// For the time to group the vertices, see [`check_connections`].
const MAX_WORK: usize = 100_000_000;
/// For the distance of a vertex from the origin on each axis (m).
const MAX_VERTEX_POSITION: f64 = 1.0e3;
/// The same for a body that exists, which can be longer now.
const MAX_LOCAL_POSITION: f64 = 1.0e5;
/// For the length of an edge (m).
const MIN_EDGE: f32 = 1.0e-4;
/// For the mass of a vertex that can move (kg).
const VERTEX_MASSES: RangeInclusive<f32> = 1.0e-6..=1.0e6;
const MAX_COMPLIANCE: f32 = 1.0e6;
const MAX_PRESSURE: f32 = 1.0e6;
/// As for all bodies (m/s).
const MAX_VERTEX_SPEED: f32 = 500.0;

impl From<SoftBodyError> for JoltError {
    fn from(error: SoftBodyError) -> Self {
        invalid(error)
    }
}

/// How two faces with a common edge resist when they bend.
#[derive(Clone, Copy, Debug, PartialEq, Eq, uniffi::Enum)]
pub enum BendType {
    /// Not at all.
    None,
    /// An edge between the two vertices that they do not share. Cheap.
    Distance,
    /// It keeps the angle between them. It costs more, and is better for a body that is not flat. A triangle that gets very
    /// thin can throw its vertices far away.
    Dihedral,
}

/// Holds each vertex at its closest pinned vertex, so that a long cloth does not stretch. Only the edges of faces lead to a
/// pinned vertex, not `edges`: so a rope cannot have it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, uniffi::Enum)]
pub enum LongRangeAttachment {
    /// Not at all.
    None,
    /// With the straight distance.
    Straight,
    /// With the distance along the edges.
    AlongEdges,
}

/// The constraints that the library makes from the faces. A compliance is the inverse of a stiffness (m/N): 0 is stiff, and
/// at most 1e6.
#[derive(Clone, Copy, Debug, PartialEq, uniffi::Record)]
pub struct FaceConstraints {
    /// Of the edges of the faces.
    #[uniffi(default = 0.0)]
    pub compliance: f32,
    /// Of the diagonals of two triangles that are a square.
    #[uniffi(default = 0.0)]
    pub shear_compliance: f32,
    #[allow(missing_docs)]
    pub bend_type: BendType,
    /// Of what [`Self::bend_type`] makes.
    #[uniffi(default = 0.0)]
    pub bend_compliance: f32,
    #[allow(missing_docs)]
    pub long_range_attachment: LongRangeAttachment,
    /// How much further than at the start a vertex can be from its pinned vertex: a factor from 1 to 10.
    #[uniffi(default = 1.0)]
    pub long_range_factor: f32,
}

impl FaceConstraints {
    fn apply(self, settings: &mut engine::SoftBodySharedSettings) -> Result<()> {
        check(
            self.long_range_attachment == LongRangeAttachment::None || !settings.faces.is_empty(),
            "a long range attachment needs faces: it does not use `edges`",
        )?;
        let compliance = |value, name| check_range(value, 0.0..=MAX_COMPLIANCE, name);
        let attributes = VertexAttributes::new(
            compliance(self.compliance, "compliance")?,
            compliance(self.shear_compliance, "shear_compliance")?,
            compliance(self.bend_compliance, "bend_compliance")?,
            match self.long_range_attachment {
                LongRangeAttachment::None => ELRAType::None,
                LongRangeAttachment::Straight => ELRAType::EuclideanDistance,
                LongRangeAttachment::AlongEdges => ELRAType::GeodesicDistance,
            },
            check_range(self.long_range_factor, 1.0..=MAX_FACTOR, "long_range_factor")?,
        );
        let bend_type = match self.bend_type {
            BendType::None => EBendType::None,
            BendType::Distance => EBendType::Distance,
            BendType::Dihedral => EBendType::Dihedral,
        };
        // The angle is the default one of C++
        Ok(settings.create_constraints(&[attributes], bend_type, math::degrees_to_radians(8.0))?)
    }
}

/// The vertices and constraints of a soft body. Many bodies can share it, and it never changes.
#[derive(uniffi::Object)]
pub struct SoftBodySharedSettings(Arc<engine::SoftBodySharedSettings>);

fn position(settings: &engine::SoftBodySharedSettings, vertex: u32) -> Result<math::Vec3> {
    let vertex = settings.vertices.get(vertex as usize);
    vertex.map(|v| math::Vec3::from(v.position)).ok_or_else(|| invalid("a vertex does not exist"))
}

fn check_edge(settings: &engine::SoftBodySharedSettings, a: u32, b: u32) -> Result<()> {
    let length = (position(settings, a)? - position(settings, b)?).length();
    check(length >= MIN_EDGE, "two connected vertices are equal, or closer than 1e-4 m")
}

/// Also the vertices that face each other at an edge: the constraints of the faces connect them.
fn check_faces(settings: &engine::SoftBodySharedSettings) -> Result<()> {
    let mut opposite = BTreeMap::<[u32; 2], Vec<u32>>::new();
    for face in &settings.faces {
        for i in 0..3 {
            let [a, b, c] = [0, 1, 2].map(|k| face.vertex[(i + k) % 3]);
            check_edge(settings, a, b)?;
            let others = opposite.entry([a.min(b), a.max(b)]).or_default();
            for &other in others.iter().filter(|&&other| other != c) {
                check_edge(settings, other, c)?;
            }
            others.push(c);
            check(others.len() <= MAX_FACES_OF_AN_EDGE, "more than 16 faces have the same edge")?;
        }
    }
    Ok(())
}

/// The engine puts connected vertices into groups. It searches all vertices again for each piece of the body, and all
/// neighbors of all neighbors for each vertex. The long range attachments are not a problem.
fn check_connections(settings: &engine::SoftBodySharedSettings) -> Result<()> {
    let num_vertices = settings.vertices.len();
    let mut pairs = Vec::<[u32; 2]>::new();
    let mut connect = |vertices: &[u32]| {
        for (i, &a) in vertices.iter().enumerate() {
            pairs.extend(vertices[..i].iter().map(|&b| [a.min(b), a.max(b)]));
        }
    };
    settings.edge_constraints.iter().for_each(|c| connect(&c.vertex));
    settings.dihedral_bend_constraints.iter().for_each(|c| connect(&c.vertex));
    settings.volume_constraints.iter().for_each(|c| connect(&c.vertex));
    rustyjolt::core::quick_sort(&mut pairs, |a, b| a < b);
    pairs.dedup();

    let mut num_connections = vec![0_usize; num_vertices];
    let mut num_pieces = num_vertices;
    // Each vertex leads to the first one of its piece
    let mut parent: Vec<usize> = (0..num_vertices).collect();
    for pair in pairs {
        let first = pair.map(|vertex| {
            let mut vertex = vertex as usize;
            num_connections[vertex] += 1;
            while parent[vertex] != vertex {
                parent[vertex] = parent[parent[vertex]];
                vertex = parent[vertex];
            }
            vertex
        });
        if first[0] != first[1] {
            parent[first[0].max(first[1])] = first[0].min(first[1]);
            num_pieces -= 1;
        }
    }
    check(num_connections.iter().all(|&n| n <= MAX_CONNECTIONS), "a vertex is connected to more than 256 others")?;
    check(num_connections.iter().map(|n| n * n).sum::<usize>() <= MAX_WORK, "the vertices have too many connections")?;
    check(num_pieces * num_vertices <= MAX_WORK, "too many vertices are not connected with the others")
}

/// The pressure must not give a vertex more than the largest acceleration at the start. Outside of a closed body it has no
/// meaning.
fn check_pressure(
    settings: &engine::SoftBodySharedSettings,
    inv_masses: impl Iterator<Item = f32>,
    pressure: f32,
) -> Result<()> {
    if pressure == 0.0 {
        return Ok(());
    }
    let mut sums = vec![math::Vec3::zero(); settings.vertices.len()];
    let (mut six_volume, mut sum, mut area) = (0.0, math::Vec3::zero(), 0.0);
    let origin = position(settings, 0)?;
    for face in &settings.faces {
        let [a, b, c] = face.vertex.map(|v| math::Vec3::from(settings.vertices[v as usize].position) - origin);
        six_volume += a.cross(b).dot(c);
        let normal = (b - a).cross(c - a);
        face.vertex.iter().for_each(|&v| sums[v as usize] += normal);
        (sum, area) = (sum + normal, area + normal.length());
    }
    check(
        six_volume > 0.0 && sum.length() <= 0.01 * area,
        "only a closed body with a volume can have a pressure, with the front of its faces outside",
    )?;
    let max = inv_masses.zip(sums).fold(0.0, |max, (inv_mass, sum)| math::std_max(max, inv_mass * sum.length()));
    check(
        f64::from(pressure) * f64::from(max) <= MAX_SPEED * f64::from(six_volume),
        "the pressure is too high for the volume and the masses: it gives a vertex more than 1e5 m/s²",
    )
}

/// The largest inverse mass that a force on the whole body meets: each vertex gets an equal part of the force.
pub(crate) fn inverse_mass_for_force(inv_masses: impl ExactSizeIterator<Item = f32>) -> f32 {
    let num_vertices = inv_masses.len() as f32;
    inv_masses.fold(0.0, math::std_max) / num_vertices
}

/// The force of the next step must not give a vertex more than the largest acceleration.
pub(crate) fn check_force(force: math::Vec3, inv_mass: f32) -> Result<()> {
    Vec3::from(force * inv_mass).checked(MAX_SPEED, "the sum of the forces or the impulse, divided by the mass")?;
    Ok(())
}

fn inv_mass(mass: f32) -> Result<f32> {
    if mass == 0.0 { Ok(0.0) } else { Ok(1.0 / check_range(mass, VERTEX_MASSES, "a mass that is not 0")?) }
}

#[uniffi::export]
impl SoftBodySharedSettings {
    /// All arrays are bytes, as in [`World::bodies`]:
    ///
    /// - `vertices`: X, Y and Z, at most 1000 m from the origin, and the mass (16 bytes): from 1e-6 to 1e6 kg, or 0 for a
    ///   vertex that is pinned.
    /// - `faces`: three `u32`, counter clockwise when you look at their front (12 bytes). They collide, and `constraints`
    ///   makes edges from them.
    /// - `edges`: more edges, for example of a rope: two `u32` and a compliance (12 bytes).
    /// - `volumes`: tetrahedra that keep their volume: four `u32` and a compliance (20 bytes).
    ///
    /// At most 100000 vertices, and 1.6 million entries in each other array. Connected vertices are at least 1e-4 m apart. At
    /// most 16 faces have the same edge, and a vertex is connected to at most 256 others. The README has the limits for very
    /// large bodies.
    #[uniffi::constructor(default(constraints = None))]
    pub fn new(
        vertices: &[u8],
        faces: &[u8],
        edges: &[u8],
        volumes: &[u8],
        constraints: Option<FaceConstraints>,
    ) -> Result<Self> {
        check(vertices.len() <= MAX_VERTICES * 16, "more than 100000 vertices")?;
        let max = MAX_VERTICES * 16;
        let fits = faces.len() / 12 <= max && edges.len() / 12 <= max && volumes.len() / 20 <= max;
        check(fits, "an array has more than 1.6 million entries")?;
        let mut settings = engine::SoftBodySharedSettings::default();
        settings.vertices = Reader::rows(vertices, 16, |r| {
            let position = r.vec3().checked(MAX_VERTEX_POSITION, "a vertex")?.store_float3();
            let inv_mass = inv_mass(r.f32())?;
            Ok(SoftBodySharedSettingsVertex { position, inv_mass, ..Default::default() })
        })?;
        settings.faces = Reader::rows(faces, 12, |r| {
            let [a, b, c] = [(); 3].map(|_| r.u32());
            Ok(Face::new(a, b, c, 0))
        })?;
        check_faces(&settings)?;
        if let Some(constraints) = constraints {
            constraints.apply(&mut settings)?;
        }
        let compliance = |r: &mut Reader| check_range(r.f32(), 0.0..=MAX_COMPLIANCE, "a compliance");
        let edges = Reader::rows(edges, 12, |r| {
            let [a, b] = [(); 2].map(|_| r.u32());
            check_edge(&settings, a, b)?;
            Ok(Edge::new(a, b, compliance(r)?))
        })?;
        let volumes = Reader::rows(volumes, 20, |r| {
            let v = [(); 4].map(|_| r.u32());
            for i in 0..4 {
                v[..i].iter().try_for_each(|&other| check_edge(&settings, other, v[i]))?;
            }
            Ok(Volume::new(v[0], v[1], v[2], v[3], compliance(r)?))
        })?;
        settings.edge_constraints.extend(edges);
        settings.volume_constraints = volumes;
        check_connections(&settings)?;
        settings.calculate_edge_lengths()?;
        settings.calculate_volume_constraint_volumes()?;
        settings.optimize()?;
        settings.validate()?;
        Ok(Self(Arc::new(settings)))
    }

    /// A cube of jelly around the origin with `grid_size` (from 2 to 46) vertices along each axis, which have a distance of
    /// `grid_spacing` (from 1e-4 to 10 m) and a mass of 1 kg. It has edges, volumes and faces.
    #[uniffi::constructor]
    pub fn cube(grid_size: u32, grid_spacing: f32) -> Result<Self> {
        check((2..=46).contains(&grid_size), "grid_size is not from 2 to 46")?;
        check_range(grid_spacing, MIN_EDGE..=10.0, "grid_spacing")?;
        Ok(Self(Arc::new(engine::SoftBodySharedSettings::create_cube(grid_size, grid_spacing)?)))
    }

    /// The faces, as in [`Self::new`], for example to draw a cube.
    pub fn faces(&self) -> Result<Vec<u8>> {
        Ok(self.0.faces.iter().flat_map(|face| face.vertex).flat_map(u32::to_le_bytes).collect())
    }
}

/// The settings of a new soft body.
#[derive(Clone, uniffi::Record)]
pub struct SoftBodySettings {
    #[allow(missing_docs)]
    pub shared: Arc<SoftBodySharedSettings>,
    #[allow(missing_docs)]
    pub object_layer: u16,
    /// Where the origin of the vertices is.
    #[uniffi(default)]
    pub position: RVec3,
    /// It turns the vertices: the body itself has no rotation at the start.
    #[uniffi(default)]
    pub rotation: Quat,
    /// How often a step solves the constraints: from 1 to 100. More is stiffer and slower.
    #[uniffi(default = 5)]
    pub num_iterations: u32,
    /// As for a body.
    #[uniffi(default = 0.1)]
    pub linear_damping: f32,
    /// As for a body.
    #[uniffi(default = 0.2)]
    pub friction: f32,
    /// As for a body.
    #[uniffi(default = 0.0)]
    pub restitution: f32,
    /// As for a body.
    #[uniffi(default = 1.0)]
    pub gravity_factor: f32,
    /// See [`World::set_soft_body_pressure`].
    #[uniffi(default = 0.0)]
    pub pressure: f32,
    /// The distance that the vertices keep to other bodies: from 0 to 10 m. With it a cloth does not go into them when you
    /// draw it.
    #[uniffi(default = 0.0)]
    pub vertex_radius: f32,
    /// If it can go to sleep.
    #[uniffi(default = true)]
    pub allow_sleeping: bool,
    /// If [`World::cast_shape`] and [`World::collide_shape`] hit the back of the faces too, as rays do.
    #[uniffi(default = false)]
    pub faces_double_sided: bool,
    /// A value of the user.
    #[uniffi(default = 0)]
    pub user_data: u64,
    /// As for a body.
    #[uniffi(default)]
    pub collision_group: Option<CollisionGroup>,
}

const NO_SOFT_BODY: &str = "it is not a soft body";

impl World {
    /// Changes a soft body in one lock.
    fn change_soft_body(
        &self,
        id: u64,
        check: impl Fn(BodyRef, &engine::SoftBodyMotionProperties) -> Result<()>,
        apply: impl Fn(&mut BodyMut),
    ) -> Result<()> {
        let locks = self.system()?.get_body_lock_interface();
        let check = |body: BodyRef, _: &()| check(body, &*body.get_soft_body().ok_or_else(|| invalid(NO_SOFT_BODY))?);
        self.change(&[(id, ())], check, |_, id, _| {
            let mut lock = locks.write(id).ok_or(JoltError::NoSuchBody)?;
            apply(&mut lock.body());
            Ok(())
        })
    }

    fn wake_up(&self, id: u64, activate: bool) -> Result<()> {
        if activate { self.activate_body(id) } else { Ok(()) }
    }
}

/// The error for an array with the wrong number of entries.
fn check_num(body: &engine::SoftBodyMotionProperties, num_entries: usize) -> Result<()> {
    check(body.get_vertices().len() == num_entries, "the array does not have one entry for each vertex")
}

#[uniffi::export]
impl World {
    /// Creates a soft body and returns its ID. As for [`Self::create_body`], [`Self::add_body`] puts it into the world.
    ///
    /// The other functions for a body work too, with these differences: its velocity is that of its vertices, so
    /// [`Self::set_velocity`] and [`Self::add_impulse`] only wake it up, [`Self::body_state`] shows theirs until the next step, and [`Self::move_kinematic`] gives an error.
    pub fn create_soft_body(&self, settings: SoftBodySettings) -> Result<u64> {
        self.layers(vec![settings.object_layer])?;
        check((1..=100).contains(&settings.num_iterations), "num_iterations is not from 1 to 100")?;
        let shared = &settings.shared.0;
        let collision_group = settings.collision_group.map(CollisionGroup::checked).transpose()?;
        let body = SoftBodyCreationSettings {
            settings: Some(settings.shared.0.clone()),
            position: settings.position.checked("position")?,
            rotation: settings.rotation.checked()?,
            object_layer: ObjectLayer(settings.object_layer),
            num_iterations: settings.num_iterations,
            linear_damping: check_range(settings.linear_damping, 0.0..=MAX_DAMPING, "linear_damping")?,
            friction: check_range(settings.friction, 0.0..=MAX_FACTOR, "friction")?,
            restitution: check_range(settings.restitution, 0.0..=MAX_FACTOR, "restitution")?,
            gravity_factor: check_range(settings.gravity_factor, -MAX_FACTOR..=MAX_FACTOR, "gravity_factor")?,
            pressure: check_range(settings.pressure, 0.0..=MAX_PRESSURE, "pressure")?,
            vertex_radius: check_range(settings.vertex_radius, 0.0..=10.0, "vertex_radius")?,
            allow_sleeping: settings.allow_sleeping,
            faces_double_sided: settings.faces_double_sided,
            user_data: settings.user_data,
            collision_group: collision_group.unwrap_or_default(),
            max_linear_velocity: MAX_VERTEX_SPEED,
            ..Default::default()
        };
        check_pressure(shared, shared.vertices.iter().map(|v| v.inv_mass), body.pressure)?;
        Ok(self.user_id(self.system()?.get_body_interface().create_soft_body(&body)?))
    }

    /// The IDs of the soft bodies that move, sorted: [`Self::active_bodies`] does not have them.
    pub fn active_soft_bodies(&self) -> Result<Vec<u64>> {
        let mut ids = self.system()?.get_active_bodies(EBodyType::SoftBody);
        rustyjolt::core::quick_sort(&mut ids, |a, b| a < b);
        Ok(ids.into_iter().map(|id| self.user_id(id)).collect())
    }

    /// The vertices of a soft body, in the order of its settings. An entry has 24 bytes: the position (three `f32`) and the
    /// velocity. Both are relative to the position and rotation of the body, which moves with the center of its vertices.
    pub fn soft_body_vertices(&self, id: u64) -> Result<Vec<u8>> {
        let lock = self.system()?.get_body_lock_interface().read(self.body_id(id)?).ok_or(JoltError::NoSuchBody)?;
        let body = lock.body().get_soft_body().ok_or_else(|| invalid(NO_SOFT_BODY))?;
        drop(lock);
        let numbers = body.get_vertices().iter().flat_map(|v| [v.position, v.velocity]);
        Ok(numbers.flat_map(|v| [v[0], v[1], v[2]]).flat_map(f32::to_le_bytes).collect())
    }

    /// Changes all vertices. The array is that of [`Self::soft_body_vertices`], with positions up to 1e5 m and speeds up to
    /// 1e5 m/s on each axis, which are lowered to 500 m/s. A pinned vertex moves with its velocity. To move the whole body, use
    /// [`Self::set_position_and_rotation`]: queries and the next step still search near the old positions.
    #[uniffi::method(default(activate = true))]
    pub fn set_soft_body_vertices(&self, id: u64, vertices: &[u8], activate: bool) -> Result<()> {
        let vertices = Reader::rows(vertices, 24, |r| {
            let position = r.vec3().checked(MAX_LOCAL_POSITION, "a position")?;
            let velocity = r.vec3().checked(MAX_SPEED, "a velocity")?;
            let speed = velocity.length();
            let is_fast = speed > MAX_VERTEX_SPEED;
            Ok((position, if is_fast { velocity * (MAX_VERTEX_SPEED / speed) } else { velocity }))
        })?;
        self.change_soft_body(
            id,
            |_, body| check_num(body, vertices.len()),
            |body| {
                let Some(mut body) = body.get_soft_body_mut() else { return };
                for (vertex, &(position, velocity)) in body.get_vertices_mut().iter_mut().zip(&vertices) {
                    (vertex.position, vertex.velocity) = (position, velocity);
                }
            },
        )?;
        self.wake_up(id, activate)
    }

    /// Changes the masses of all vertices: one `f32` for each, as in [`SoftBodySharedSettings::new`]. A vertex that gets pinned
    /// stops where it is. The long range attachments stay at the vertices that were pinned at the start.
    /// [`Self::state_hash`] does not have the masses. The forces of the next step and the pressure must fit to the new masses.
    #[uniffi::method(default(activate = true))]
    pub fn set_soft_body_masses(&self, id: u64, masses: &[u8], activate: bool) -> Result<()> {
        let inv_masses = Reader::rows(masses, 4, |r| inv_mass(r.f32()))?;
        let check = |body: BodyRef, soft: &engine::SoftBodyMotionProperties| {
            check_num(soft, inv_masses.len())?;
            check_force(body.get_accumulated_force(), inverse_mass_for_force(inv_masses.iter().copied()))?;
            check_pressure(soft.get_settings(), inv_masses.iter().copied(), soft.get_pressure())
        };
        self.change_soft_body(id, check, |body| {
            if let Some(mut body) = body.get_soft_body_mut() {
                for (vertex, &inv_mass) in body.get_vertices_mut().iter_mut().zip(&inv_masses) {
                    if inv_mass == 0.0 && vertex.inv_mass != 0.0 {
                        vertex.velocity = math::Vec3::zero();
                    }
                    vertex.inv_mass = inv_mass;
                }
            }
            body.calculate_soft_body_mass_and_inertia();
        })?;
        self.wake_up(id, activate)
    }

    /// Changes the pressure of the gas in a closed body: the pressure in Pa times the volume in m³ (n R T), from 0 to 1e6. The
    /// front of the faces must be outside. With the volume at the start it gives each vertex at most 1e5 m/s².
    /// [`Self::state_hash`] does not have it.
    #[uniffi::method(default(activate = true))]
    pub fn set_soft_body_pressure(&self, id: u64, pressure: f32, activate: bool) -> Result<()> {
        check_range(pressure, 0.0..=MAX_PRESSURE, "pressure")?;
        self.change_soft_body(
            id,
            |_, body| check_pressure(body.get_settings(), body.get_vertices().iter().map(|v| v.inv_mass), pressure),
            |body| {
                if let Some(mut body) = body.get_soft_body_mut() {
                    body.set_pressure(pressure);
                }
            },
        )?;
        self.wake_up(id, activate)
    }
}
