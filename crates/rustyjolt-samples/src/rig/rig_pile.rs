// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::ragdoll_loader::{self, EConstraintOverride, read_human};
use crate::random::Random;
use crate::{Error, Sample, SampleContext, Setting, Value, assets, layers};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Real, Vec3};
use rustyjolt_physics::*;
use rustyjolt_stream::{HasRTTI, read_object_complete};
use std::sync::Arc;

const SCENES: [&str; 4] = ["PerlinMesh", "PerlinHeightField", "Terrain1", "Terrain2"];

/// Tests the performance of piles of ragdolls on a terrain.
pub struct RigPileTest {
    scene: usize,
    /// The number of ragdolls in a pile.
    pile_size: i32,
    num_piles_per_axis: i32,
    ragdolls: Vec<Ragdoll>,
}

/// C++ has a smaller scene in a debug build.
impl Default for RigPileTest {
    fn default() -> Self {
        Self { scene: 2, pile_size: 10, num_piles_per_axis: 4, ragdolls: Vec::new() }
    }
}

pub(crate) fn load_scene(name: &str, context: &SampleContext) -> Result<(), Error> {
    let mut factory = ragdoll_loader::factory();
    for rtti in [
        PhysicsScene::RTTI,
        BodyCreationSettings::RTTI,
        PhysicsMaterialSimple::RTTI,
        MeshShapeSettings::RTTI,
        HeightFieldShapeSettings::RTTI,
        ConvexHullShapeSettings::RTTI,
        ScaledShapeSettings::RTTI,
    ] {
        assert!(factory.register(rtti), "a class is there twice");
    }
    let data = assets::read_asset(&format!("{}.bof", name.to_ascii_lowercase()))?;
    let mut scene = Arc::unwrap_or_clone(read_object_complete::<PhysicsScene>(&data, &factory)?);
    scene.bodies.iter_mut().for_each(|body| body.object_layer = layers::NON_MOVING);
    scene.fix_invalid_scales();
    Ok(scene.create_bodies(&context.system)?)
}

impl Sample for RigPileTest {
    fn get_world_scale(&self) -> f32 {
        0.2
    }

    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        const HORIZONTAL_SEPARATION: f32 = 4.0;
        const VERTICAL_SEPARATION: f32 = 0.6;

        match self.scene {
            // Default terrain
            0 => drop(context.create_mesh_terrain()?),
            1 => drop(context.create_height_field_terrain()?),
            scene => load_scene(SCENES[scene], context)?,
        }

        // Load ragdoll
        let settings = ragdoll_loader::load("Human.tof", EMotionType::Dynamic, EConstraintOverride::Ragdoll)?;
        let settings = Arc::new(settings);
        let skeleton = settings.skeleton.clone().ok_or("no skeleton")?;

        // Load animation
        let mut animations: Vec<Arc<SkeletalAnimation>> = Vec::new();
        for name in ["dead_pose1", "dead_pose2", "dead_pose3", "dead_pose4"] {
            animations.push(read_human(name)?);
        }

        // Limit the size of the piles so we don't go over 160 ragdolls
        let num_piles = self.num_piles_per_axis;
        let pile_size = self.pile_size.min(160 / (num_piles * num_piles));

        // Create piles
        let mut random = Random::default();
        let mut group_id = 1;
        let offset = |i: i32| Real::from(HORIZONTAL_SEPARATION * (i as f32 - (num_piles - 1) as f32 / 2.0));
        for (row, col) in (0..num_piles).flat_map(|row| (0..num_piles).map(move |col| (row, col))) {
            // Determine start location of ray
            let mut start = RVec3::new(offset(col), 100.0, offset(row));

            // Cast ray down to terrain
            let ray = RRayCast { origin: start, direction: Vec3::new(0.0, -200.0, 0.0) };
            let hit = context.system.get_narrow_phase_query().cast_ray(
                &ray,
                RayCastResult::default().fraction,
                &SpecifiedBroadPhaseLayerFilter(layers::broad_phase_layers::NON_MOVING),
                &SpecifiedObjectLayerFilter(layers::NON_MOVING),
                &(),
            );
            if let Some(hit) = hit {
                start = ray.get_point_on_ray(hit.fraction);
            }

            for i in 0..pile_size {
                // Create ragdoll
                let mut ragdoll = settings.create_ragdoll(group_id, 0, &context.system)?;
                group_id += 1;

                // Sample pose
                let mut pose = SkeletonPose::default();
                pose.set_skeleton(skeleton.clone());
                animations[random.bits() as usize % animations.len()].sample(0.0, &mut pose);

                // Override root
                pose.root_offset = start;
                let root = &mut pose.joints[0];
                root.translation = Vec3::new(0.0, VERTICAL_SEPARATION * (i + 1) as f32, 0.0);
                root.rotation = Quat::rotation(Vec3::axis_y(), random.range(0.0, JPH_PI)) * root.rotation;
                pose.calculate_joint_matrices();

                // Drive to pose
                ragdoll.set_pose(&context.system, &pose);
                ragdoll.drive_to_pose_using_motors(&context.system, &pose);
                ragdoll.add_to_physics_system(&context.system, EActivation::Activate)?;

                self.ragdolls.push(ragdoll);
            }
        }
        Ok(())
    }

    fn settings(&mut self) -> Vec<Setting<'_>> {
        let scene = Value::Choice { value: &mut self.scene, names: &SCENES };
        let pile_size = Value::Int { value: &mut self.pile_size, min: 1, max: 160 };
        let num_piles = Value::Int { value: &mut self.num_piles_per_axis, min: 1, max: 4 };
        vec![
            Setting { name: "Select Scene".into(), value: scene, restart: true },
            Setting { name: "Num Ragdolls Per Pile".into(), value: pile_size, restart: false },
            Setting { name: "Num Piles Per Axis".into(), value: num_piles, restart: false },
        ]
    }
}
