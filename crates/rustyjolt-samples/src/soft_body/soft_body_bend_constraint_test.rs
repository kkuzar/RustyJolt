// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::soft_body_creator::{cloth_attributes, create_cloth, create_sphere, sphere_attributes};
use crate::random::Random;
use crate::{Error, PreUpdateParams, Sample, SampleContext, layers};
use rustyjolt_math::{Color, Quat, RVec3, Vec3};
use rustyjolt_physics::soft_body::*;
use rustyjolt_physics::*;
use std::sync::Arc;

const NUM_VERTICES_X: u32 = 10;
const NUM_VERTICES_Z: u32 = 10;
const VERTEX_SPACING: f32 = 0.5;

/// The index of the rod from `v0` to `v1`, which is made if it is not there.
fn get_rod(constraints: &mut Vec<RodStretchShear>, v0: u32, v1: u32, either_way: bool, compliance: f32) -> u32 {
    let same = |c: &RodStretchShear| c.vertex == [v0, v1] || (either_way && c.vertex == [v1, v0]);
    let i = constraints.iter().position(same).unwrap_or_else(|| {
        constraints.push(RodStretchShear::new(v0, v1, compliance));
        constraints.len() - 1
    });
    i as u32
}

/// Cloths and spheres with each type of bend constraint.
#[derive(Default)]
pub struct SoftBodyBendConstraintTest;

impl Sample for SoftBodyBendConstraintTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        context.create_floor(200.0)?;
        let bodies = context.body_interface();
        let add = |settings: SoftBodySharedSettings, x, z| {
            let position = RVec3::new(x, 5.0, z);
            let settings = Arc::new(settings);
            let body = SoftBodyCreationSettings::new(settings, position, Quat::identity(), layers::MOVING);
            bodies.create_and_add_soft_body(&body, EActivation::Activate)
        };

        let inv_mass = |_, z| if z < 2 { 0.0 } else { 1.0 };
        let cloth = |bend_type| {
            let mut random = Random::new(1234);
            let perturbation = move |_, z: u32| {
                let x = random.range(-0.1, 0.1);
                let y = if z & 1 != 0 { 0.1 } else { -0.1 };
                Vec3::new(x, y, random.range(-0.1, 0.1))
            };
            create_cloth(
                NUM_VERTICES_X,
                NUM_VERTICES_Z,
                VERTEX_SPACING,
                inv_mass,
                perturbation,
                bend_type,
                cloth_attributes(),
            )
        };

        // Cloth without bend constraints
        add(cloth(EBendType::None)?, -5.0, 0.0)?;

        // Cloth with distance bend constraints
        add(cloth(EBendType::Distance)?, 0.0, 0.0)?;

        // Cloth with dihedral bend constraints
        add(cloth(EBendType::Dihedral)?, 5.0, 0.0)?;

        {
            // Cloth with Cosserat rod constraints
            let mut cloth_settings = cloth(EBendType::None)?;

            // Get rid of created edges, we're replacing them with rods
            cloth_settings.edge_constraints.clear();

            // Copy of SoftBodyCreator::CreateCloth: Function to get the vertex index of a point on the cloth
            let vertex_index = |x: u32, y: u32| x + y * NUM_VERTICES_X;

            // Create bend twist constraints
            const COMPLIANCE: f32 = 1.0e-5;
            let rods = &mut cloth_settings.rod_stretch_shear_constraints;
            let mut get_rod = |x1, z1, x2, z2| {
                let (v0, v1) = (vertex_index(x1, z1), vertex_index(x2, z2));
                debug_assert!(v0 < v1);
                get_rod(rods, v0, v1, false, COMPLIANCE)
            };
            let bend_twist = &mut cloth_settings.rod_bend_twist_constraints;
            let mut add_bend_twist = |rod1, rod2| bend_twist.push(RodBendTwist::new(rod1, rod2, COMPLIANCE));
            for z in 1..NUM_VERTICES_Z - 1 {
                for x in 0..NUM_VERTICES_X - 1 {
                    if z > 1 && x < NUM_VERTICES_X - 2 {
                        add_bend_twist(get_rod(x, z, x + 1, z), get_rod(x + 1, z, x + 2, z));
                    }
                    if z < NUM_VERTICES_Z - 2 {
                        add_bend_twist(get_rod(x, z, x, z + 1), get_rod(x, z + 1, x, z + 2));
                    }
                    if x < NUM_VERTICES_X - 2 && z < NUM_VERTICES_Z - 2 {
                        add_bend_twist(get_rod(x, z, x + 1, z + 1), get_rod(x + 1, z + 1, x + 2, z + 2));
                        add_bend_twist(get_rod(x + 2, z, x + 1, z + 1), get_rod(x + 1, z + 1, x, z + 2));
                    }
                }
            }
            cloth_settings.calculate_rod_properties()?;

            // Optimize the settings
            cloth_settings.optimize()?;
            add(cloth_settings, 10.0, 0.0)?;
        }

        // Create sphere, with distance and with dihedral bend constraints
        for (x, bend_type) in [(-5.0, EBendType::None), (0.0, EBendType::Distance), (5.0, EBendType::Dihedral)] {
            add(create_sphere(1.0, 10, 20, bend_type, sphere_attributes())?, x, 10.0)?;
        }

        {
            // Create sphere with Cosserat rod constraints
            const NUM_THETA: u32 = 10;
            const NUM_PHI: u32 = 20;
            let mut sphere_settings = create_sphere(1.0, NUM_THETA, NUM_PHI, EBendType::None, sphere_attributes())?;

            // Get rid of created edges, we're replacing them with rods
            sphere_settings.edge_constraints.clear();

            // Copy of SoftBodyCreator::CreateSphere: Function to get the vertex index of a point on the sphere
            let vertex_index = |theta: u32, phi: u32| {
                if theta == 0 {
                    0
                } else if theta == NUM_THETA - 1 {
                    1
                } else {
                    2 + (theta - 1) * NUM_PHI + phi % NUM_PHI
                }
            };

            // Create bend twist constraints
            const COMPLIANCE: f32 = 1.0e-4;
            let rods = &mut sphere_settings.rod_stretch_shear_constraints;
            let mut get_rod = |theta1, phi1, theta2, phi2| {
                let (v0, v1) = (vertex_index(theta1, phi1), vertex_index(theta2, phi2));
                debug_assert!(v0 != v1);
                get_rod(rods, v0, v1, true, COMPLIANCE)
            };
            let bend_twist = &mut sphere_settings.rod_bend_twist_constraints;
            let mut add_bend_twist = |rod1, rod2| bend_twist.push(RodBendTwist::new(rod1, rod2, COMPLIANCE));

            // Rings along the side
            for phi in 0..NUM_PHI {
                for theta in 0..NUM_THETA - 1 {
                    if theta < NUM_THETA - 2 {
                        add_bend_twist(get_rod(theta, phi, theta + 1, phi), get_rod(theta + 1, phi, theta + 2, phi));
                    }
                    if theta > 0 && phi < NUM_PHI - 1 {
                        add_bend_twist(
                            get_rod(theta, phi, theta, phi + 1),
                            get_rod(theta, phi + 1, theta, (phi + 2) % NUM_PHI),
                        );
                    }
                }
            }

            // Close the caps
            let mut phi2 = NUM_PHI / 2;
            for phi1 in 0..NUM_PHI / 2 {
                add_bend_twist(get_rod(0, phi1, 1, phi1), get_rod(0, phi2, 1, phi2));
                add_bend_twist(
                    get_rod(NUM_THETA - 2, phi1, NUM_THETA - 1, phi1),
                    get_rod(NUM_THETA - 2, phi2, NUM_THETA - 1, phi2),
                );
                phi2 = (phi2 + 1) % NUM_PHI;
            }

            sphere_settings.calculate_rod_properties()?;

            // Optimize the settings
            sphere_settings.optimize()?;
            add(sphere_settings, 10.0, 10.0)?;
        }
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, _params: &PreUpdateParams) {
        for (x, text) in [
            (-5.0, "No bend constraints"),
            (0.0, "Distance bend constraints"),
            (5.0, "Dihedral angle bend constraints"),
            (10.0, "Cosserat rod constraints"),
        ] {
            context.renderer.draw_text_3d(RVec3::new(x, 7.5, 0.0), text, Color::WHITE, 0.5);
        }
    }
}
