// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::shape::compound_shape::Restored;
use crate::shape::scale_helpers::{is_zero_scale, make_non_zero_scale};
use crate::soft_body::SoftBodyShape;
use crate::*;
use rustyjolt_core::sync::{AtomicU64, Ordering};
use rustyjolt_geometry::{AABox, Plane};
use rustyjolt_math::{DMat44, Mat44, Quat, RMat44, Vec3};
use rustyjolt_stream::{
    BinaryState, IDToObjectMap, ObjectToIDMap, SerializableObject, StreamIn, dynamic_cast, restore_object_array, rtti,
    save_object_array,
};
use std::any::Any;
use std::borrow::Cow;
use std::collections::BTreeMap;
use std::fmt::{Debug, Display, Formatter};
use std::io::{Error, ErrorKind, Result, Write};
use std::ops::Deref;
use std::sync::{Arc, OnceLock};

/// The group of a shape.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
#[repr(u8)]
pub enum EShapeType {
    /// Shapes with a support function, such as [`SphereShape`].
    Convex,
    /// Shapes that consist of other shapes.
    Compound,
    /// Shapes that change one other shape.
    Decorated,
    /// Triangles.
    Mesh,
    /// Terrain.
    HeightField,
    /// The shape of a soft body.
    SoftBody,
    /// For the application.
    User1,
    /// For the application.
    User2,
    /// For the application.
    User3,
    /// For the application.
    User4,
    /// A half space.
    Plane,
    /// A shape without volume that collides with nothing.
    Empty,
}

macro_rules! sub_types {
    ($($name:ident)*) => {
        /// The type of a shape. The number is part of the saved data.
        #[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
        #[repr(u8)]
        pub enum EShapeSubType {
            $(#[doc = concat!("`", stringify!($name), "Shape`; `User` types are for the application.")] $name,)*
        }

        impl EShapeSubType {
            /// All types, in the order of their numbers. C++ calls it `sAllSubShapeTypes`.
            pub const ALL: [Self; 34] = [$(Self::$name),*];

            /// The name. C++ calls it `sSubShapeTypeNames`.
            pub const fn name(self) -> &'static str {
                match self {
                    $(Self::$name => stringify!($name),)*
                }
            }
        }
    };
}

sub_types! {
    Sphere Box Triangle Capsule TaperedCapsule Cylinder ConvexHull StaticCompound MutableCompound RotatedTranslated
    Scaled OffsetCenterOfMass Mesh HeightField SoftBody User1 User2 User3 User4 User5 User6 User7 User8 UserConvex1
    UserConvex2 UserConvex3 UserConvex4 UserConvex5 UserConvex6 UserConvex7 UserConvex8 Plane TaperedCylinder Empty
}

impl EShapeSubType {
    /// The types of [`EShapeType::Convex`]. C++ calls it `sConvexSubShapeTypes`.
    pub const CONVEX: [Self; 16] = [
        Self::Sphere,
        Self::Box,
        Self::Triangle,
        Self::Capsule,
        Self::TaperedCapsule,
        Self::Cylinder,
        Self::ConvexHull,
        Self::TaperedCylinder,
        Self::UserConvex1,
        Self::UserConvex2,
        Self::UserConvex3,
        Self::UserConvex4,
        Self::UserConvex5,
        Self::UserConvex6,
        Self::UserConvex7,
        Self::UserConvex8,
    ];

    /// The types of [`EShapeType::Compound`]. C++ calls it `sCompoundSubShapeTypes`.
    pub const COMPOUND: [Self; 2] = [Self::StaticCompound, Self::MutableCompound];

    /// The types of [`EShapeType::Decorated`]. C++ calls it `sDecoratorSubShapeTypes`.
    pub const DECORATOR: [Self; 3] = [Self::RotatedTranslated, Self::Scaled, Self::OffsetCenterOfMass];
}

/// Why a shape cannot be created.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ShapeError(pub Cow<'static, str>);

impl Display for ShapeError {
    fn fmt(&self, f: &mut Formatter) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for ShapeError {}

/// The number of a null reference.
const NULL: u32 = !0;
pub(super) const TOO_DEEP: &str = "Too many shapes in shapes";

pub(super) fn invalid(error: impl Into<Box<dyn std::error::Error + Send + Sync>>) -> Error {
    Error::new(ErrorKind::InvalidData, error)
}

/// A new shape.
pub type ShapeResult = std::result::Result<Shape, ShapeError>;
/// A material of a shape. In C++ `PhysicsMaterialRefC`.
pub type PhysicsMaterialRef = Arc<dyn PhysicsMaterial>;
/// The numbers of the shapes that were saved, by address. The map holds the shapes, so that no other shape gets the
/// address.
pub type ShapeToIDMap = BTreeMap<*const (), (u32, Shape)>;
/// The shapes that were restored, by number. `None` is a shape whose children are not restored yet.
pub type IDToShapeMap = Vec<Option<Shape>>;
/// The numbers of the materials that were saved.
pub type MaterialToIDMap = ObjectToIDMap<dyn PhysicsMaterial>;
/// The materials that were restored, by number.
pub type IDToMaterialMap = IDToObjectMap<dyn PhysicsMaterial>;

/// The result of [`CustomShape::get_submerged_volume`].
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SubmergedVolume {
    /// The volume of the shape.
    pub total_volume: f32,
    /// The volume below the surface.
    pub submerged_volume: f32,
    /// The center of the volume below the surface, in world space.
    pub center_of_buoyancy: Vec3,
}

/// The result of [`CustomShape::get_stats`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Stats {
    /// The memory of the shape without its children, in bytes.
    pub size_bytes: usize,
    /// The number of triangles, if the shape has them.
    pub num_triangles: u32,
}

/// The values that all shapes have.
pub struct ShapeBase {
    user_data: AtomicU64,
}

impl Default for ShapeBase {
    fn default() -> Self {
        Self::new(0)
    }
}

impl ShapeBase {
    /// The values of a shape with this user data.
    pub fn new(user_data: u64) -> Self {
        Self { user_data: AtomicU64::new(user_data) }
    }

    /// The user data, for the application.
    pub fn get_user_data(&self) -> u64 {
        self.user_data.load(Ordering::Relaxed)
    }

    /// Sets the user data, also of a shape that is in use.
    pub fn set_user_data(&self, user_data: u64) {
        self.user_data.store(user_data, Ordering::Relaxed);
    }

    /// Saves the type and the user data. [`CustomShape::save_binary_state`] calls it first.
    pub fn save_binary_state(&self, sub_type: EShapeSubType, stream: &mut dyn Write) -> Result<()> {
        (sub_type as u8).save_binary_state(stream)?;
        self.get_user_data().save_binary_state(stream)
    }

    /// Restores the user data. [`CustomShape::restore_binary_state`] calls it first.
    pub fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        let mut user_data = 0;
        user_data.restore_binary_state(stream)?;
        self.set_user_data(user_data);
        Ok(())
    }
}

/// The functions of a shape. In C++ these are the virtual functions of `Shape`; [`Shape`] calls them.
///
/// The user implements it for the types `User*` and `UserConvex*`, see [`Shape::custom`]. To save such a shape it needs
/// `rtti!(MyShape, "MyShape": dyn CustomShape)` and `Factory::register_sub_type`. A convex shape calls the functions of
/// [`ConvexShape`] for what it does not know better.
///
/// All positions are relative to the center of mass, and a scale is in the local space of the shape. `this` is the
/// [`Shape`] that holds `self`: the filters and results need it.
pub trait CustomShape: Any + Send + Sync {
    /// The group.
    fn get_type(&self) -> EShapeType;

    /// The type.
    fn get_sub_type(&self) -> EShapeSubType;

    /// The values that all shapes have.
    fn base(&self) -> &ShapeBase;

    /// The values that all shapes have.
    fn base_mut(&mut self) -> &mut ShapeBase;

    /// Tells if only static bodies can have this shape.
    fn must_be_static(&self) -> bool {
        false
    }

    /// The center of mass in the space in which the shape was created.
    fn get_center_of_mass(&self) -> Vec3 {
        Vec3::zero()
    }

    /// 1 for a shape without children, otherwise 1 more than the largest value of the children. [`Shape`] stores it.
    /// C++ does not have it.
    fn get_depth(&self) -> u32 {
        1
    }

    /// The bounding box, with the convex radius.
    fn get_local_bounds(&self) -> AABox;

    /// The largest number of bits that a [`SubShapeID`] in this shape needs. A shape with children must store it: a child
    /// can be shared, so that a calculation at each call takes twice the time for each level.
    fn get_sub_shape_id_bits_recursive(&self) -> u32;

    /// The bounding box in world space.
    fn get_world_space_bounds(&self, center_of_mass_transform: Mat44, scale: Vec3) -> AABox {
        self.get_local_bounds().scaled(scale).transformed(center_of_mass_transform)
    }

    /// The radius of the largest sphere in the shape, for shapes with children the smallest one of the children.
    fn get_inner_radius(&self) -> f32;

    /// The volume. For meshes it is 0.
    fn get_volume(&self) -> f32;

    /// The mass and inertia.
    fn get_mass_properties(&self) -> MassProperties;

    /// The size, without the children.
    fn get_stats(&self) -> Stats;

    /// The shape without children on the path `id`, and what remains of the path (for example a triangle). `None` when the
    /// path is wrong.
    fn get_leaf_shape(&self, this: &Shape, id: SubShapeID) -> Option<(Shape, SubShapeID)> {
        Some((this.clone(), id))
    }

    /// The material of an element.
    fn get_material(&self, id: SubShapeID) -> PhysicsMaterialRef;

    /// The normal of the face at a position on the surface.
    fn get_surface_normal(&self, id: SubShapeID, local_surface_position: Vec3) -> Vec3;

    /// Adds the vertices, transformed with `center_of_mass_transform`, of the face that is furthest against `direction`
    /// (in local space). There are none when the shape has no flat face there.
    fn get_supporting_face(
        &self,
        _id: SubShapeID,
        _direction: Vec3,
        _scale: Vec3,
        _center_of_mass_transform: Mat44,
        _vertices: &mut Face,
    ) {
    }

    /// The user data of the shape without children on the path `id`.
    fn get_sub_shape_user_data(&self, _id: SubShapeID) -> u64 {
        self.base().get_user_data()
    }

    /// The direct child on the path `id`, and what remains of the path. The child has no body and no path.
    fn get_sub_shape_transformed_shape(
        &self,
        this: &Shape,
        _id: SubShapeID,
        position_com: Vec3,
        rotation: Quat,
        scale: Vec3,
    ) -> (TransformedShape, SubShapeID) {
        (this.transformed(position_com, rotation, scale), SubShapeID::default())
    }

    /// The part of the shape that is below a surface. A height field, mesh or plane does not support this: it
    /// panics with debug assertions, else it gives zeros, where C++ leaves the results unwritten.
    fn get_submerged_volume(&self, center_of_mass_transform: Mat44, scale: Vec3, surface: &Plane) -> SubmergedVolume;

    /// The support function of a convex shape, `None` for others. It can use `buffer` for its points.
    fn get_support_function<'a>(
        &'a self,
        _mode: ESupportMode,
        _buffer: &'a mut SupportBuffer,
        _scale: Vec3,
    ) -> Option<ConvexSupport<'a>> {
        None
    }

    /// See [`TransformedShape::cast_ray`].
    fn cast_ray(&self, ray: &RayCast, id: SubShapeIDCreator, hit: &mut RayCastResult) -> bool;

    /// Finds all hits of a ray. C++ calls it `CastRay`.
    fn cast_ray_all(
        &self,
        this: &Shape,
        ray: &RayCast,
        settings: &RayCastSettings,
        id: SubShapeIDCreator,
        collector: &mut CastRayCollector,
        filter: ShapeFilterArg,
    );

    /// Adds a hit if the point is in the shape. A mesh must be closed for this.
    fn collide_point(
        &self,
        this: &Shape,
        point: Vec3,
        id: SubShapeIDCreator,
        collector: &mut CollidePointCollector,
        filter: ShapeFilterArg,
    );

    /// Collides the vertices of a soft body. `center_of_mass_transform` is relative to the vertices.
    fn collide_soft_body_vertices(
        &self,
        center_of_mass_transform: Mat44,
        scale: Vec3,
        vertices: &mut [CollideSoftBodyVertex],
        colliding_shape_index: i32,
    );

    /// Finds the shapes without children that touch a box in world space.
    fn collect_transformed_shapes(
        &self,
        this: &Shape,
        _bounds: &AABox,
        position_com: Vec3,
        rotation: Quat,
        scale: Vec3,
        id: SubShapeIDCreator,
        collector: &mut TransformedShapeCollector,
        filter: ShapeFilterArg,
    ) {
        if filter.should_collide(this, id.get_id()) {
            let body_id = TransformedShape::get_body_id(collector.get_context());
            let shape = this.transformed(position_com, rotation, scale);
            collector.add_hit(&TransformedShape { body_id, sub_shape_id_creator: id, ..shape });
        }
    }

    /// Gives the shapes without children after a transform, which can have a scale. Not all shapes can have each scale;
    /// they get the closest one.
    fn transform_shape(
        &self,
        this: &Shape,
        center_of_mass_transform: Mat44,
        collector: &mut TransformedShapeCollector,
    ) {
        let (transform, scale) = center_of_mass_transform.decompose();
        let (position, rotation) = (transform.get_translation(), transform.get_quaternion());
        collector.add_hit(&this.transformed(position, rotation, self.make_scale_valid(scale)));
    }

    /// The triangles that are about in a box in world space. Shapes with children give none.
    fn get_triangles_start<'a>(
        &'a self,
        bounds: &AABox,
        position_com: Vec3,
        rotation: Quat,
        scale: Vec3,
    ) -> GetTrianglesContext<'a>;

    /// Tells if the shape can have this scale. For example, a sphere needs a uniform scale.
    fn is_valid_scale(&self, scale: Vec3) -> bool {
        !is_zero_scale(scale)
    }

    /// The closest scale that the shape can have.
    fn make_scale_valid(&self, scale: Vec3) -> Vec3 {
        make_non_zero_scale(scale)
    }

    /// Draws the shape. The default draws nothing. C++: `Draw`.
    #[cfg(feature = "debug-renderer")]
    fn draw(
        &self,
        _renderer: &dyn rustyjolt_debug::DebugRenderer,
        _center_of_mass_transform: RMat44,
        _scale: Vec3,
        _settings: &ShapeDrawSettings,
    ) {
    }

    /// The default draws the support function of a convex shape. C++: `DrawGetSupportFunction`.
    #[cfg(feature = "debug-renderer")]
    fn draw_get_support_function(
        &self,
        renderer: &dyn rustyjolt_debug::DebugRenderer,
        center_of_mass_transform: RMat44,
        scale: Vec3,
        color: rustyjolt_math::Color,
        draw_support_direction: bool,
    ) {
        if self.get_type() != EShapeType::Convex {
            return;
        }
        let mut buffer = SupportBuffer::default();
        if let Some(support) = self.get_support_function(ESupportMode::ExcludeConvexRadius, &mut buffer, scale) {
            let com = center_of_mass_transform;
            super::draw::convex_support_function(renderer, com, support, color, draw_support_direction);
        }
    }

    /// The default draws the supporting faces of a convex shape. C++: `DrawGetSupportingFace`.
    #[cfg(feature = "debug-renderer")]
    fn draw_get_supporting_face(
        &self,
        renderer: &dyn rustyjolt_debug::DebugRenderer,
        center_of_mass_transform: RMat44,
        scale: Vec3,
    ) {
        if self.get_type() == EShapeType::Convex {
            super::draw::convex_supporting_face(renderer, center_of_mass_transform, &|direction, face| {
                self.get_supporting_face(SubShapeID::default(), direction, scale, Mat44::identity(), face);
            });
        }
    }

    /// Saves the shape without its materials and children. It starts with [`ShapeBase::save_binary_state`].
    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.base().save_binary_state(self.get_sub_type(), stream)
    }

    /// Restores what [`Self::save_binary_state`] saved after the type. It starts with
    /// [`ShapeBase::restore_binary_state`]. Values that cannot make a shape are errors.
    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.base_mut().restore_binary_state(stream)
    }

    /// The materials, for the application to save.
    fn save_material_state(&self) -> Vec<Option<PhysicsMaterialRef>> {
        Vec::new()
    }

    /// Sets the materials of [`Self::save_material_state`]. A wrong number is an error.
    fn restore_material_state(&mut self, materials: &[Option<PhysicsMaterialRef>]) -> Result<()> {
        if materials.is_empty() { Ok(()) } else { Err(invalid("The shape has no materials")) }
    }

    /// The children of a compound, with their transforms. In C++ `CompoundShape::GetSubShapes`.
    #[doc(hidden)]
    fn compound_sub_shapes(&self) -> Cow<'_, [SubShape]> {
        Cow::Borrowed(&[])
    }

    /// The children, for the application to save.
    fn save_sub_shape_state(&self) -> Vec<Option<Shape>> {
        Vec::new()
    }

    /// Sets the children of [`Self::save_sub_shape_state`]. A wrong number is an error.
    fn restore_sub_shape_state(&mut self, sub_shapes: &[Option<Shape>]) -> Result<()> {
        if sub_shapes.is_empty() { Ok(()) } else { Err(invalid("The shape has no children")) }
    }
}

/// A [`Shape`] of the application.
#[derive(Clone)]
pub struct CustomShapeRef {
    sub_type: EShapeSubType,
    /// Stored, because children can be shared: without it the time doubles for each level.
    depth: u32,
    shape: Arc<dyn CustomShape>,
}

impl Deref for CustomShapeRef {
    type Target = dyn CustomShape;

    fn deref(&self) -> &Self::Target {
        &*self.shape
    }
}

/// Everything that needs the list of the shapes. `$d` is `$`, for the macro in this macro.
macro_rules! shapes {
    ($d:tt $($name:ident($type:ty) $as_type:ident)*) => {
        /// The collision volume of a body: a reference to a shape that does not change. In C++ `Ref<Shape>`.
        ///
        /// It has all functions of [`CustomShape`]. A clone is the same shape.
        #[derive(Clone)]
        pub enum Shape {
            $(#[doc = concat!("See [`", stringify!($name), "Shape`].")] $name(Arc<$type>),)*
            /// A shape of the application.
            Custom(CustomShapeRef),
        }

        /// Calls a function of the shape in any variant.
        macro_rules! with_shape {
            ($d shape:expr, $d s:ident => $d call:expr) => {
                match $d shape {
                    $(Shape::$name($d s) => $d call,)*
                    Shape::Custom($d s) => $d call,
                }
            };
        }

        $(impl From<Arc<$type>> for Shape {
            fn from(shape: Arc<$type>) -> Self {
                Self::$name(shape)
            }
        }

        impl From<$type> for Shape {
            fn from(shape: $type) -> Self {
                Arc::new(shape).into()
            }
        })*

        impl Shape {
            $(#[doc = concat!("The [`", stringify!($type), "`], `None` for other shapes.")]
            pub fn $as_type(&self) -> Option<&Arc<$type>> {
                if let Self::$name(shape) = self { Some(shape) } else { None }
            })*

            /// The type.
            pub fn get_sub_type(&self) -> EShapeSubType {
                match self {
                    $(Self::$name(_) => EShapeSubType::$name,)*
                    Self::Custom(shape) => shape.sub_type,
                }
            }

            /// The shape, if there is no clone of it.
            fn get_mut(&mut self) -> Result<&mut dyn CustomShape> {
                let shape = match self {
                    $(Self::$name(shape) => Arc::get_mut(shape).map(|shape| shape as &mut dyn CustomShape),)*
                    Self::Custom(shape) => Arc::get_mut(&mut shape.shape),
                };
                shape.ok_or_else(|| invalid("The shape is in use"))
            }

            /// Restores a shape that is not of the application. `None` for other types.
            fn restore_built_in(sub_type: u8, stream: &mut StreamIn) -> Option<Result<Self>> {
                fn restore<T: CustomShape + Into<Shape>>(mut shape: T, stream: &mut StreamIn) -> Result<Shape> {
                    shape.restore_binary_state(stream)?;
                    Ok(shape.into())
                }

                match EShapeSubType::ALL.get(usize::from(sub_type))? {
                    $(EShapeSubType::$name => Some(restore(<$type>::empty(), stream)),)*
                    _ => None,
                }
            }
        }
    };
}

shapes! { $
    Sphere(SphereShape) as_sphere
    Box(BoxShape) as_box
    Triangle(TriangleShape) as_triangle
    Capsule(CapsuleShape) as_capsule
    TaperedCapsule(TaperedCapsuleShape) as_tapered_capsule
    Cylinder(CylinderShape) as_cylinder
    TaperedCylinder(TaperedCylinderShape) as_tapered_cylinder
    ConvexHull(ConvexHullShape) as_convex_hull
    StaticCompound(StaticCompoundShape) as_static_compound
    MutableCompound(MutableCompoundShape) as_mutable_compound
    RotatedTranslated(RotatedTranslatedShape) as_rotated_translated
    Scaled(ScaledShape) as_scaled
    OffsetCenterOfMass(OffsetCenterOfMassShape) as_offset_center_of_mass
    Mesh(MeshShape) as_mesh
    HeightField(HeightFieldShape) as_height_field
    SoftBody(SoftBodyShape) as_soft_body
    Plane(PlaneShape) as_plane
    Empty(EmptyShape) as_empty
}

impl Debug for Shape {
    fn fmt(&self, f: &mut Formatter) -> std::fmt::Result {
        write!(f, "Shape::{}({:p})", self.get_sub_type().name(), self.as_ptr())
    }
}

/// Functions with the parameters of [`CustomShape`]; `with this` gives `self` for `this`.
macro_rules! forward {
    ($($name:ident($($arg:ident: $type:ty),*) $(-> $result:ty)?;)*) => {
        $(#[doc = concat!("See [`CustomShape::", stringify!($name), "`].")]
        pub fn $name(&self, $($arg: $type),*) $(-> $result)? {
            with_shape!(self, s => s.$name($($arg),*))
        })*
    };
    (with this: $($name:ident($($arg:ident: $type:ty),*) $(-> $result:ty)?;)*) => {
        $(#[doc = concat!("See [`CustomShape::", stringify!($name), "`].")]
        pub fn $name(&self, $($arg: $type),*) $(-> $result)? {
            with_shape!(self, s => s.$name(self, $($arg),*))
        })*
    };
}

/// The shapes that [`Shape::save_with_children`] has visited. `None` while their children are visited.
type FoundShapes = BTreeMap<*const (), (Shape, Option<Restored>)>;

impl Shape {
    /// The smallest number of triangles for [`GetTrianglesContext::get_triangles_next`]. C++ calls it
    /// `cGetTrianglesMinTrianglesRequested`.
    pub const GET_TRIANGLES_MIN_TRIANGLES_REQUESTED: usize = 32;

    /// A shape of the application. Its type must be `UserConvex*` with [`EShapeType::Convex`], or `User*` with
    /// `EShapeType::User*`.
    pub fn custom(shape: Arc<dyn CustomShape>) -> ShapeResult {
        use EShapeSubType::{User1, User8, UserConvex1, UserConvex8};
        let (sub_type, shape_type) = (shape.get_sub_type(), shape.get_type());
        let valid = if shape_type == EShapeType::Convex {
            (UserConvex1..=UserConvex8).contains(&sub_type)
        } else {
            (EShapeType::User1..=EShapeType::User4).contains(&shape_type) && (User1..=User8).contains(&sub_type)
        };
        if !valid {
            return Err(ShapeError("Not a type for the application".into()));
        }
        let depth = shape.get_depth();
        if depth > StreamIn::MAX_DEPTH {
            return Err(ShapeError(TOO_DEEP.into()));
        }
        Ok(Self::Custom(CustomShapeRef { sub_type, depth, shape }))
    }

    forward! {
        get_type() -> EShapeType;
        must_be_static() -> bool;
        get_center_of_mass() -> Vec3;
        get_local_bounds() -> AABox;
        get_sub_shape_id_bits_recursive() -> u32;
        get_world_space_bounds(center_of_mass_transform: Mat44, scale: Vec3) -> AABox;
        get_inner_radius() -> f32;
        get_volume() -> f32;
        get_mass_properties() -> MassProperties;
        get_stats() -> Stats;
        get_material(id: SubShapeID) -> PhysicsMaterialRef;
        get_surface_normal(id: SubShapeID, local_surface_position: Vec3) -> Vec3;
        get_supporting_face(
            id: SubShapeID, direction: Vec3, scale: Vec3, center_of_mass_transform: Mat44, vertices: &mut Face
        );
        get_sub_shape_user_data(id: SubShapeID) -> u64;
        get_submerged_volume(center_of_mass_transform: Mat44, scale: Vec3, surface: &Plane) -> SubmergedVolume;
        cast_ray(ray: &RayCast, id: SubShapeIDCreator, hit: &mut RayCastResult) -> bool;
        collide_soft_body_vertices(
            center_of_mass_transform: Mat44,
            scale: Vec3,
            vertices: &mut [CollideSoftBodyVertex],
            colliding_shape_index: i32
        );
        get_triangles_start(
            bounds: &AABox, position_com: Vec3, rotation: Quat, scale: Vec3
        ) -> GetTrianglesContext<'_>;
        is_valid_scale(scale: Vec3) -> bool;
        make_scale_valid(scale: Vec3) -> Vec3;
        save_binary_state(stream: &mut dyn Write) -> Result<()>;
        save_material_state() -> Vec<Option<PhysicsMaterialRef>>;
        save_sub_shape_state() -> Vec<Option<Shape>>;
        compound_sub_shapes() -> Cow<'_, [SubShape]>;
    }

    forward! {
        with this:
        get_leaf_shape(id: SubShapeID) -> Option<(Shape, SubShapeID)>;
        get_sub_shape_transformed_shape(
            id: SubShapeID, position_com: Vec3, rotation: Quat, scale: Vec3
        ) -> (TransformedShape, SubShapeID);
        cast_ray_all(
            ray: &RayCast,
            settings: &RayCastSettings,
            id: SubShapeIDCreator,
            collector: &mut CastRayCollector,
            filter: ShapeFilterArg
        );
        collide_point(
            point: Vec3, id: SubShapeIDCreator, collector: &mut CollidePointCollector, filter: ShapeFilterArg
        );
        collect_transformed_shapes(
            bounds: &AABox,
            position_com: Vec3,
            rotation: Quat,
            scale: Vec3,
            id: SubShapeIDCreator,
            collector: &mut TransformedShapeCollector,
            filter: ShapeFilterArg
        );
        transform_shape(center_of_mass_transform: Mat44, collector: &mut TransformedShapeCollector);
    }

    /// See [`CustomShape::get_support_function`].
    pub fn get_support_function<'a>(
        &'a self,
        mode: ESupportMode,
        buffer: &'a mut SupportBuffer,
        scale: Vec3,
    ) -> Option<ConvexSupport<'a>> {
        with_shape!(self, s => s.get_support_function(mode, buffer, scale))
    }

    /// See [`CustomShape::get_depth`].
    pub fn get_depth(&self) -> u32 {
        match self {
            Self::Custom(shape) => shape.depth,
            _ => with_shape!(self, s => s.get_depth()),
        }
    }

    /// See [`ShapeBase::get_user_data`].
    pub fn get_user_data(&self) -> u64 {
        with_shape!(self, s => s.base().get_user_data())
    }

    /// See [`ShapeBase::set_user_data`]. All clones of the shape get the value.
    pub fn set_user_data(&self, user_data: u64) {
        with_shape!(self, s => s.base().set_user_data(user_data));
    }

    /// This shape, without a body and a path.
    #[cfg_attr(not(feature = "double-precision"), expect(clippy::useless_conversion))]
    pub(super) fn transformed(&self, position_com: Vec3, rotation: Quat, scale: Vec3) -> TransformedShape {
        TransformedShape {
            shape_position_com: position_com.into(),
            shape_rotation: rotation,
            shape: Some(self.clone()),
            shape_scale: scale.store_float3(),
            ..Default::default()
        }
    }

    /// The address, which is the identity of the shape.
    pub fn as_ptr(&self) -> *const () {
        with_shape!(self, s => (&raw const **s).cast())
    }

    /// Tells if both are the same shape.
    pub fn ptr_eq(&self, other: &Self) -> bool {
        self.as_ptr() == other.as_ptr()
    }

    /// As [`Self::get_world_space_bounds`], in double precision. C++ calls it `GetWorldSpaceBounds(DMat44Arg)`.
    pub fn get_world_space_bounds_d(&self, center_of_mass_transform: DMat44, scale: Vec3) -> AABox {
        let mut bounds = self.get_world_space_bounds(center_of_mass_transform.get_rotation(), scale);
        bounds.translate_d(center_of_mass_transform.get_translation());
        bounds
    }

    /// [`Self::get_world_space_bounds`] or [`Self::get_world_space_bounds_d`].
    pub fn get_world_space_bounds_r(&self, center_of_mass_transform: RMat44, scale: Vec3) -> AABox {
        #[cfg(not(feature = "double-precision"))]
        return self.get_world_space_bounds(center_of_mass_transform, scale);
        #[cfg(feature = "double-precision")]
        return self.get_world_space_bounds_d(center_of_mass_transform, scale);
    }

    /// Restores a shape of [`Self::save_binary_state`]. The materials and children must follow. The factory of the stream
    /// creates the shapes of the application. C++ calls it `sRestoreFromBinaryState`.
    pub fn restore_from_binary_state(stream: &mut StreamIn) -> Result<Self> {
        let mut sub_type = 0;
        sub_type.restore_binary_state(stream)?;
        if let Some(result) = Self::restore_built_in(sub_type, stream) {
            return result;
        }
        let create = stream.factory().find_sub_type(sub_type).and_then(|rtti| rtti.create);
        let mut shape = create
            .and_then(|create| dynamic_cast::<dyn CustomShape>(create()))
            .ok_or_else(|| invalid("Unknown type of shape"))?;
        let new = Arc::get_mut(&mut shape).expect("a new object is not shared");
        stream.nested(|stream| new.restore_binary_state(stream))?;
        if shape.get_sub_type() as u8 != sub_type {
            return Err(invalid("The class has another type of shape"));
        }
        Self::custom(shape).map_err(invalid)
    }

    /// Sets the materials of a restored shape. It is an error when the shape has a clone.
    pub fn restore_material_state(&mut self, materials: &[Option<PhysicsMaterialRef>]) -> Result<()> {
        self.get_mut()?.restore_material_state(materials)
    }

    /// Sets the children of a restored shape. It is an error when the shape has a clone.
    pub fn restore_sub_shape_state(&mut self, sub_shapes: &[Option<Self>]) -> Result<()> {
        if sub_shapes.iter().flatten().any(|shape| shape.get_depth() >= StreamIn::MAX_DEPTH) {
            return Err(invalid(TOO_DEEP));
        }
        let result = self.get_mut()?.restore_sub_shape_state(sub_shapes);
        if let Self::Custom(shape) = self {
            shape.depth = shape.shape.get_depth();
        }
        result
    }

    /// Saves the shape, its children and materials. With the same maps, more shapes can go into the same stream without
    /// duplicates.
    ///
    /// It is an error when a restore would refuse the shape, for example more than 100 shapes in shapes. A part of the
    /// shape is in the stream then, and in the maps.
    pub fn save_with_children(
        &self,
        stream: &mut dyn Write,
        shapes: &mut ShapeToIDMap,
        materials: &mut MaterialToIDMap,
    ) -> Result<()> {
        self.save_nested(stream, shapes, materials, 0, &mut BTreeMap::new()).map(|_| ())
    }

    /// [`Self::save_with_children`] for a shape in `level` others.
    fn save_nested(
        &self,
        stream: &mut dyn Write,
        shapes: &mut ShapeToIDMap,
        materials: &mut MaterialToIDMap,
        level: u32,
        found: &mut FoundShapes,
    ) -> Result<Restored> {
        let new_id = shapes.len() as u32;
        let id = shapes.entry(self.as_ptr()).or_insert_with(|| (new_id, self.clone())).0;
        id.save_binary_state(stream)?;
        if id != new_id {
            return self.restored(level, found);
        }
        // As `StreamIn::nested` for the children
        if level >= StreamIn::MAX_DEPTH {
            return Err(invalid(TOO_DEEP));
        }
        found.insert(self.as_ptr(), (self.clone(), None));
        // Its bytes and children must be of one state, also when another thread edits it
        let snapshot = self.as_mutable_compound().map(|compound| Self::from(compound.clone_shape()));
        let shape = snapshot.as_ref().unwrap_or(self);
        shape.save_binary_state(stream)?;
        let sub_shapes = shape.save_sub_shape_state();
        (sub_shapes.len() as u32).save_binary_state(stream)?;
        let mut children = Vec::new();
        for shape in sub_shapes {
            match shape {
                Some(shape) => children.push(shape.save_nested(stream, shapes, materials, level + 1, found)?),
                None => NULL.save_binary_state(stream)?,
            }
        }
        save_object_array(&shape.save_material_state(), Some(materials), stream)?;
        let restored = Restored::new(shape, &children).map_err(invalid)?;
        found.insert(self.as_ptr(), (self.clone(), Some(restored)));
        Ok(restored)
    }

    /// What a restore computes for a shape that is already in the stream.
    fn restored(&self, level: u32, found: &mut FoundShapes) -> Result<Restored> {
        match found.get(&self.as_ptr()) {
            Some((_, Some(restored))) => return Ok(*restored),
            // Only edits during the save can do this
            Some((_, None)) => return Err(invalid("A shape contains itself")),
            None => {}
        }
        // It is from an earlier save
        if level > StreamIn::MAX_DEPTH {
            return Err(invalid(TOO_DEEP));
        }
        found.insert(self.as_ptr(), (self.clone(), None));
        let children = self.save_sub_shape_state().into_iter().flatten();
        let children = children.map(|child| child.restored(level + 1, found)).collect::<Result<Vec<_>>>()?;
        let restored = Restored::new(self, &children).map_err(invalid)?;
        found.insert(self.as_ptr(), (self.clone(), Some(restored)));
        Ok(restored)
    }

    /// Restores a shape of [`Self::save_with_children`]. `None` is a null reference. C++ calls it
    /// `sRestoreWithChildren`.
    pub fn restore_with_children(
        stream: &mut StreamIn,
        shapes: &mut IDToShapeMap,
        materials: &mut IDToMaterialMap,
    ) -> Result<Option<Self>> {
        let mut id = NULL;
        id.restore_binary_state(stream)?;
        if id == NULL {
            return Ok(None);
        }
        let id = id as usize;
        if id < shapes.len() {
            return shapes[id].clone().map(Some).ok_or_else(|| invalid("A shape contains itself"));
        }
        if id > shapes.len() {
            return Err(invalid("Shape number out of order"));
        }
        let mut shape = Self::restore_from_binary_state(stream)?;
        shapes.push(None);

        let mut length = 0_u32;
        length.restore_binary_state(stream)?;
        // `collect` reserves no memory for the length, which can be wrong
        let sub_shapes: Vec<_> = stream.nested(|stream| {
            (0..length).map(|_| Self::restore_with_children(stream, shapes, materials)).collect::<Result<_>>()
        })?;
        shape.restore_sub_shape_state(&sub_shapes)?;
        shape.restore_material_state(&restore_object_array(materials, stream)?)?;

        shapes[id] = Some(shape.clone());
        Ok(Some(shape))
    }

    /// The size with the children. `visited` has the addresses of the shapes that were counted, with the number of their
    /// triangles: the memory counts once, the triangles each time.
    pub fn get_stats_recursive(&self, visited: &mut BTreeMap<*const (), u32>) -> Stats {
        if let Some(&num_triangles) = visited.get(&self.as_ptr()) {
            return Stats { size_bytes: 0, num_triangles };
        }
        let mut stats = self.get_stats();
        for shape in self.save_sub_shape_state().into_iter().flatten() {
            let child = shape.get_stats_recursive(visited);
            stats.size_bytes += child.size_bytes;
            stats.num_triangles = stats.num_triangles.wrapping_add(child.num_triangles);
        }
        visited.insert(self.as_ptr(), stats.num_triangles);
        stats
    }
}

/// Implements [`CustomShape::collide_point`] for shapes that consist of triangles: a point is inside when a ray from it has
/// an odd number of hits. C++ calls it `Shape::sCollidePointUsingRayCast`.
pub fn collide_point_using_ray_cast(
    shape: &Shape,
    point: Vec3,
    id: SubShapeIDCreator,
    collector: &mut CollidePointCollector,
    filter: ShapeFilterArg,
) {
    let bounds = shape.get_local_bounds();
    if bounds.contains(point) {
        // A ray that is 10% longer than the height of the bounding box
        let ray = RayCast { origin: point, direction: 1.1 * bounds.get_size().get_y() * Vec3::axis_y() };
        let mut settings = RayCastSettings::default();
        settings.set_back_face_mode(EBackFaceMode::CollideWithBackFaces);
        let mut hits = AllHitCollisionCollector::default();
        shape.cast_ray_all(&ray, &settings, id, &mut hits, filter);

        if hits.hits.len() % 2 == 1 {
            let body_id = TransformedShape::get_body_id(collector.get_context());
            collector
                .add_hit(&CollidePointResult { body_id, sub_shape_id2: hits.hits[hits.hits.len() - 1].sub_shape_id2 });
        }
    }
}

/// The description of a shape, which can be saved with the ObjectStream.
pub trait ShapeSettings: SerializableObject {
    /// Creates the shape. The next calls return the same shape or error.
    fn create(&self) -> ShapeResult;

    /// The values that all settings have.
    fn base(&self) -> &ShapeSettingsBase;

    /// The values that all settings have.
    fn base_mut(&mut self) -> &mut ShapeSettingsBase;

    /// Lets [`Self::create`] create a new shape. Call it after a change.
    fn clear_cached_result(&mut self) {
        self.base_mut().cached = OnceLock::new();
    }
}

/// The values that all [`ShapeSettings`] have.
#[derive(Clone, Debug, Default)]
pub struct ShapeSettingsBase {
    /// See [`ShapeBase::get_user_data`].
    pub user_data: u64,
    cached: OnceLock<ShapeResult>,
}

rtti!(ShapeSettingsBase, "ShapeSettings" { "mUserData": user_data });
rtti!(dyn ShapeSettings, "ShapeSettings" { ..ShapeSettingsBase });

impl ShapeSettingsBase {
    /// Calls `create` the first time and returns the same result after that. For [`ShapeSettings::create`].
    pub fn cached(&self, create: impl FnOnce() -> ShapeResult) -> ShapeResult {
        self.cached.get_or_init(create).clone()
    }
}
