// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::soft_body::{IDToSharedSettingsMap, SharedSettingsToIDMap, SoftBodyCreationSettings};
use crate::*;
use rustyjolt_math::Vec3;
use rustyjolt_stream::{BinaryState, SerializableObject, StreamIn, dynamic_cast, rtti};
use std::collections::BTreeMap;
use std::io::{Error, ErrorKind, Result, Write};
use std::sync::Arc;

/// A constraint and how it is connected to the bodies in the scene. C++ calls it `PhysicsScene::ConnectedConstraint`.
#[derive(Clone, Default)]
pub struct ConnectedConstraint {
    /// `None` only when an object stream has no settings, which is an error where they are used.
    pub settings: Option<Arc<dyn TwoBodyConstraintSettings>>,
    /// Index of the first body in [`PhysicsScene::bodies`], or [`PhysicsScene::FIXED_TO_WORLD`].
    pub body1: u32,
    /// The same for the second body.
    pub body2: u32,
}

rtti!(ConnectedConstraint, "PhysicsScene::ConnectedConstraint" {
    "mSettings": settings,
    "mBody1": body1,
    "mBody2": body2,
});

/// Why a [`PhysicsScene`] and a [`PhysicsSystem`] do not fit.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum PhysicsSceneError {
    /// A body was not created.
    Body(CreateBodyError),
    /// The constraint with this index has no settings, a body that does not exist, or the same body twice.
    Constraint(usize),
}

impl std::fmt::Display for PhysicsSceneError {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        match self {
            Self::Body(error) => write!(f, "body: {error}"),
            Self::Constraint(index) => write!(f, "constraint {index} is not valid"),
        }
    }
}

impl std::error::Error for PhysicsSceneError {}

/// The creation settings of a set of bodies, constraints and soft bodies.
///
/// Read it from an object stream with [`read_object_complete`](rustyjolt_stream::read_object_complete):
/// [`read_object`](rustyjolt_stream::read_object) leaves out what has a class that the factory does not have.
#[derive(Clone, Default)]
pub struct PhysicsScene {
    /// The bodies.
    /// C++: `PhysicsScene::GetNumBodies` is the length.
    pub bodies: Vec<BodyCreationSettings>,
    /// The constraints between them.
    /// C++: `PhysicsScene::GetNumConstraints` is the length.
    pub constraints: Vec<ConnectedConstraint>,
    /// The soft bodies.
    /// C++: `PhysicsScene::GetNumSoftBodies` is the length.
    pub soft_bodies: Vec<SoftBodyCreationSettings>,
}

rtti!(PhysicsScene, "PhysicsScene" { "mBodies": bodies, "mConstraints": constraints, "mSoftBodies": soft_bodies });

impl PhysicsScene {
    /// The body index of a constraint that is attached to the fixed world. C++ calls it `cFixedToWorld`.
    pub const FIXED_TO_WORLD: u32 = u32::MAX;

    /// Adds a body.
    pub fn add_body(&mut self, body: BodyCreationSettings) {
        self.bodies.push(body);
    }

    /// Adds a soft body.
    pub fn add_soft_body(&mut self, soft_body: SoftBodyCreationSettings) {
        self.soft_bodies.push(soft_body);
    }

    /// Adds a constraint between the bodies with these indices.
    pub fn add_constraint(&mut self, settings: Arc<dyn TwoBodyConstraintSettings>, body1: u32, body2: u32) {
        self.constraints.push(ConnectedConstraint { settings: Some(settings), body1, body2 });
    }

    /// Creates, adds and activates all bodies and soft bodies, then the constraints. When one cannot be created, those
    /// before it of its kind and all of the other kind are added, and there are no constraints. After a wrong constraint
    /// the ones before it stay.
    ///
    /// A constraint cannot have a soft body. C++ does not check this, and then links the wrong bodies in an island.
    pub fn create_bodies(&self, system: &PhysicsSystem) -> std::result::Result<(), PhysicsSceneError> {
        let out_of_nodes = |_| PhysicsSceneError::Body(CreateBodyError::OutOfNodes);
        let body_interface = system.get_body_interface();
        let mut ids = Vec::with_capacity(self.bodies.len() + self.soft_bodies.len());
        let rigid = self.bodies.iter().try_for_each(|body| {
            ids.push(body_interface.create_body(body)?);
            Ok(())
        });
        let soft = self.soft_bodies.iter().try_for_each(|soft_body| {
            ids.push(body_interface.create_soft_body(soft_body)?);
            Ok(())
        });

        let mut shuffled = ids.clone(); // `add_bodies_prepare` changes the order
        let state = body_interface.add_bodies_prepare(&mut shuffled).map_err(out_of_nodes)?;
        body_interface.add_bodies_finalize(&mut shuffled, state, EActivation::Activate).map_err(out_of_nodes)?;
        rigid.and(soft).map_err(PhysicsSceneError::Body)?;

        let id = |index| match index {
            Self::FIXED_TO_WORLD => Some(BodyID::INVALID),
            _ => ids[..self.bodies.len()].get(index as usize).copied(),
        };
        for (i, c) in self.constraints.iter().enumerate() {
            let constraint = c.settings.as_deref().zip(id(c.body1)).zip(id(c.body2));
            let constraint = constraint.and_then(|((s, a), b)| body_interface.create_constraint(s, a, b));
            system.add_constraint(constraint.ok_or(PhysicsSceneError::Constraint(i))?);
        }
        Ok(())
    }

    /// Changes the shapes that have an invalid scale in their hierarchy. False when not all could be fixed.
    pub fn fix_invalid_scales(&mut self) -> bool {
        let mut success = true;
        for body in &mut self.bodies {
            match body.get_shape() {
                Ok(shape) if shape.is_valid_scale(Vec3::one()) => {}
                shape => match shape.and_then(|shape| shape.scale_shape(Vec3::one())) {
                    Ok(shape) => body.set_shape(shape),
                    Err(_) => success = false,
                },
            }
        }
        success
    }

    /// Saves the scene. Without the shapes or group filters, for example to share them between scenes, the restored
    /// bodies have none.
    pub fn save_binary_state(&self, stream: &mut dyn Write, save_shapes: bool, save_group_filter: bool) -> Result<()> {
        let (mut shapes, mut materials) = (ShapeToIDMap::new(), MaterialToIDMap::new());
        let mut group_filters = GroupFilterToIDMap::new();

        (self.bodies.len() as u32).save_binary_state(stream)?;
        for body in &self.bodies {
            body.save_with_children(
                stream,
                save_shapes.then_some(&mut shapes),
                save_shapes.then_some(&mut materials),
                save_group_filter.then_some(&mut group_filters),
            )?;
        }

        (self.constraints.len() as u32).save_binary_state(stream)?;
        for c in &self.constraints {
            let no_settings = || Error::new(ErrorKind::InvalidInput, "A constraint without settings");
            c.settings.as_ref().ok_or_else(no_settings)?.save_binary_state(stream)?;
            c.body1.save_binary_state(stream)?;
            c.body2.save_binary_state(stream)?;
        }

        let mut shared_settings = SharedSettingsToIDMap::new();
        (self.soft_bodies.len() as u32).save_binary_state(stream)?;
        for soft_body in &self.soft_bodies {
            soft_body.save_with_children(
                stream,
                Some(&mut shared_settings),
                Some(&mut materials),
                save_group_filter.then_some(&mut group_filters),
            )?;
        }
        Ok(())
    }

    /// Restores what [`save_binary_state`](Self::save_binary_state) saved. The factory of `stream` needs the classes of
    /// the materials, group filters and constraints. C++ calls it `sRestoreFromBinaryState`.
    ///
    /// The values are not checked, as in C++: a debug assertion can stop on a damaged number, and a huge
    /// `num_iterations` of a soft body makes a step slow. Check data from strangers yourself.
    pub fn restore_from_binary_state(stream: &mut StreamIn) -> Result<Self> {
        let invalid = |message| Error::new(ErrorKind::InvalidData, message);
        let (mut shapes, mut materials) = (IDToShapeMap::new(), IDToMaterialMap::new());
        let mut group_filters = IDToGroupFilterMap::new();
        // The vectors grow while the elements are read, because a length can be wrong
        let mut scene = Self::default();
        let mut length = 0_u32;

        length.restore_binary_state(stream)?;
        for _ in 0..length {
            let body =
                BodyCreationSettings::restore_with_children(stream, &mut shapes, &mut materials, &mut group_filters);
            scene.bodies.push(body?);
        }

        length.restore_binary_state(stream)?;
        for _ in 0..length {
            let settings: Arc<dyn SerializableObject> = restore_constraint_settings(stream)?;
            let settings = dynamic_cast::<dyn TwoBodyConstraintSettings>(settings)
                .ok_or_else(|| invalid("Not a constraint between two bodies"))?;
            let mut c = ConnectedConstraint { settings: Some(settings), ..Default::default() };
            c.body1.restore_binary_state(stream)?;
            c.body2.restore_binary_state(stream)?;
            scene.constraints.push(c);
        }

        let mut shared_settings = IDToSharedSettingsMap::new();
        length.restore_binary_state(stream)?;
        for _ in 0..length {
            let soft_body = SoftBodyCreationSettings::restore_with_children(
                stream,
                &mut shared_settings,
                &mut materials,
                &mut group_filters,
            );
            scene.soft_bodies.push(soft_body?);
        }
        Ok(scene)
    }

    /// Adds the bodies, soft bodies and constraints between two bodies of a system, for debugging. Do not call it in a
    /// callback.
    ///
    /// A constraint without settings (a path constraint) is left out: all others are added, and then the error has the
    /// index of the first one left out. C++ adds a null pointer, with which a later save or create crashes. A
    /// constraint with a body that is not a rigid body of the system gives the error at once, so the scene then has only
    /// the constraints before it.
    pub fn from_physics_system(&mut self, system: &PhysicsSystem) -> std::result::Result<(), PhysicsSceneError> {
        let mut index = BTreeMap::from([(BodyID::INVALID, Self::FIXED_TO_WORLD)]);
        let locks = system.get_body_lock_interface();
        for id in system.get_bodies() {
            if let Some(lock) = locks.read(id) {
                match lock.body().get_soft_body_creation_settings() {
                    Some(soft_body) => self.add_soft_body(soft_body),
                    None => {
                        index.insert(id, self.bodies.len() as u32);
                        self.add_body(lock.body().get_body_creation_settings());
                    }
                }
            }
        }

        let mut without_settings = None;
        for (i, id) in system.get_constraints().into_iter().enumerate() {
            let constraint = system.with_constraint(id, |constraint| {
                let c = constraint.as_two_body_constraint()?;
                Some((c.get_body1(), c.get_body2(), constraint.get_constraint_settings()))
            });
            let Some(Some((body1, body2, settings))) = constraint else { continue };
            // `index` has no soft bodies: constraints on them are not supported, and C++ gives them the index of the next
            // rigid body
            let (Some(&body1), Some(&body2)) = (index.get(&body1), index.get(&body2)) else {
                return Err(PhysicsSceneError::Constraint(i));
            };
            match settings.and_then(|s| dynamic_cast::<dyn TwoBodyConstraintSettings>(s.as_object())) {
                Some(settings) => self.add_constraint(settings, body1, body2),
                None => _ = without_settings.get_or_insert(i),
            }
        }
        without_settings.map_or(Ok(()), |i| Err(PhysicsSceneError::Constraint(i)))
    }
}
