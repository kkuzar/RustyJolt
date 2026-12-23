// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! A constraint of a user that does nothing, for the tests of `PhysicsScene`, and the classes of their files.

use rustyjolt_math::{Mat44, Real, Vec3};
use rustyjolt_physics::*;
use rustyjolt_stream::*;
use std::io::{Result, Write};
use std::sync::Arc;

#[derive(Clone, Default)]
pub struct PinSettings {
    pub base: TwoBodyConstraintSettingsBase,
    /// `false` makes a constraint that is not between two bodies.
    pub two_bodies: bool,
}

rtti!(PinSettings, "PinSettings": dyn ConstraintSettings, dyn TwoBodyConstraintSettings {
    ..base, "mTwoBodies": two_bodies
});

pub fn pin(number: u32) -> Arc<PinSettings> {
    let mut settings = PinSettings { two_bodies: true, ..Default::default() };
    settings.base.base.constraint_priority = number;
    Arc::new(settings)
}

impl ConstraintSettings for PinSettings {
    fn base(&self) -> &ConstraintSettingsBase {
        &self.base.base
    }

    fn base_mut(&mut self) -> &mut ConstraintSettingsBase {
        &mut self.base.base
    }

    fn save_binary_state(&self, stream: &mut dyn Write) -> Result<()> {
        self.base().save_binary_state(self.get_rtti().get_hash(), stream)?;
        self.two_bodies.save_binary_state(stream)
    }

    fn restore_binary_state(&mut self, stream: &mut StreamIn) -> Result<()> {
        self.base_mut().restore_binary_state(stream)?;
        self.two_bodies.restore_binary_state(stream)
    }
}

impl TwoBodyConstraintSettings for PinSettings {
    fn create(&self, body1: BodyRef, body2: BodyRef) -> Box<dyn TwoBodyConstraint> {
        let base = ConstraintBase::new(self.base());
        Box::new(Pin { base, settings: self.clone(), bodies: [body1.get_id(), body2.get_id()] })
    }

    fn clone_settings(&self) -> Arc<dyn TwoBodyConstraintSettings> {
        Arc::new(self.clone())
    }
}

struct Pin {
    base: ConstraintBase,
    settings: PinSettings,
    bodies: [BodyID; 2],
}

impl Constraint for Pin {
    fn base(&self) -> &ConstraintBase {
        &self.base
    }

    fn base_mut(&mut self) -> &mut ConstraintBase {
        &mut self.base
    }

    fn get_sub_type(&self) -> EConstraintSubType {
        EConstraintSubType::User1
    }

    fn as_two_body_constraint(&self) -> Option<&dyn TwoBodyConstraint> {
        if self.settings.two_bodies { Some(self) } else { None }
    }

    fn notify_shape_changed(&mut self, _: BodyID, _: Vec3) {}
    fn reset_warm_start(&mut self) {}

    fn is_active(&self, _: Bodies) -> bool {
        false
    }

    fn setup_velocity_constraint(&mut self, _: Bodies, _: f32) {}
    fn warm_start_velocity_constraint(&mut self, _: Bodies, _: f32) {}

    fn solve_velocity_constraint(&mut self, _: Bodies, _: f32) -> bool {
        false
    }

    fn solve_position_constraint(&mut self, _: Bodies, _: f32, _: f32) -> bool {
        false
    }

    fn build_islands(&self, _: &IslandBuilder, _: Bodies, _: &ActiveBodies) -> u32 {
        0
    }

    fn build_island_splits(&self, _: Bodies, _: &SplitMasks) -> u32 {
        0
    }

    fn save_state(&self, stream: &mut StateRecorder) -> Result<()> {
        self.base.save_state(stream)
    }

    fn restore_state(&mut self, stream: &mut StateRecorder) -> Result<()> {
        self.base.restore_state(stream)
    }

    fn get_constraint_settings(&self) -> Option<Arc<dyn ConstraintSettings>> {
        Some(Arc::new(self.settings.clone()))
    }
}

impl TwoBodyConstraint for Pin {
    fn get_body1(&self) -> BodyID {
        self.bodies[0]
    }

    fn get_body2(&self) -> BodyID {
        self.bodies[1]
    }

    fn get_constraint_to_body1_matrix(&self) -> Mat44 {
        Mat44::identity()
    }

    fn get_constraint_to_body2_matrix(&self) -> Mat44 {
        Mat44::identity()
    }
}

/// All layers collide and are in one broad phase layer, also the wrong ones of a hostile file.
struct Layers;

impl BroadPhaseLayerInterface for Layers {
    fn get_num_broad_phase_layers(&self) -> u32 {
        1
    }

    fn get_broad_phase_layer(&self, _: ObjectLayer) -> BroadPhaseLayer {
        BroadPhaseLayer(0)
    }
}

impl ObjectVsBroadPhaseLayerFilter for Layers {
    fn should_collide(&self, _: ObjectLayer, _: BroadPhaseLayer) -> bool {
        true
    }
}

impl ObjectLayerPairFilter for Layers {
    fn should_collide(&self, _: ObjectLayer, _: ObjectLayer) -> bool {
        true
    }
}

pub fn system(max_bodies: u32) -> PhysicsSystem {
    PhysicsSystem::new(PhysicsSystemSettings {
        max_bodies,
        num_body_mutexes: 0,
        max_body_pairs: 64,
        max_contact_constraints: 64,
        broad_phase_layer_interface: Arc::new(Layers),
        object_vs_broad_phase_layer_filter: Arc::new(Layers),
        object_layer_pair_filter: Arc::new(Layers),
    })
    .unwrap()
}

pub fn factory() -> Factory {
    let mut factory = Factory::new();
    for rtti in [
        PhysicsScene::RTTI,
        BodyCreationSettings::RTTI,
        PhysicsMaterialSimple::RTTI,
        GroupFilterTable::RTTI,
        BoxShapeSettings::RTTI,
        SphereShapeSettings::RTTI,
        PinSettings::RTTI,
        ConnectedConstraint::RTTI,
    ] {
        assert!(factory.register(rtti));
    }
    factory
}

fn body(shape: Arc<dyn ShapeSettings>, x: f32, motion_type: EMotionType) -> BodyCreationSettings {
    let position = rustyjolt_math::RVec3::new(Real::from(x), 0.0, 0.0);
    let rotation = rustyjolt_math::Quat::identity();
    BodyCreationSettings::with_shape_settings(shape, position, rotation, motion_type, ObjectLayer(1))
}

/// 3 bodies, the first two with one shape and group filter, and 2 constraints.
pub fn scene() -> PhysicsScene {
    let sphere: Arc<dyn ShapeSettings> = Arc::new(SphereShapeSettings::new(1.0, None));
    let cube: Arc<dyn ShapeSettings> = Arc::new(BoxShapeSettings::new(Vec3::new(1.0, 2.0, 1.0), 0.05, None));
    let mut scene = PhysicsScene::default();
    scene.add_body(body(sphere.clone(), 0.0, EMotionType::Dynamic));
    scene.add_body(body(sphere, 3.0, EMotionType::Dynamic));
    scene.add_body(body(cube, 6.0, EMotionType::Static));
    let filter: Arc<dyn GroupFilter> = Arc::new(GroupFilterTable::new(2));
    scene.bodies[..2].iter_mut().for_each(|b| b.collision_group.group_filter = Some(filter.clone()));
    scene.add_constraint(pin(1), 0, 1);
    scene.add_constraint(pin(2), 1, PhysicsScene::FIXED_TO_WORLD);
    scene
}

pub fn save(scene: &PhysicsScene) -> Vec<u8> {
    let mut data = Vec::new();
    scene.save_binary_state(&mut data, true, true).unwrap();
    data
}

pub fn restore(mut data: &[u8]) -> Result<PhysicsScene> {
    PhysicsScene::restore_from_binary_state(&mut StreamIn::new(&mut data, &factory()))
}
