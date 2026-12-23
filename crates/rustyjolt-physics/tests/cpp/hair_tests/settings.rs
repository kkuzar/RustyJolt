// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// `TestHairGradientAndMaterial`

use crate::common::{Approx, assert_approx};
use rustyjolt_math::Float4;
use rustyjolt_physics::hair::{Gradient, GradientSampler, Material, SStrand};

// CPP: HairTests::TestHairGradientAndMaterial
#[test]
fn test_hair_gradient_and_material() {
    // Sample a gradient
    let sampler = GradientSampler::new(&Gradient::with_fractions(1.0, 3.0, 0.25, 0.75));
    assert_approx!(sampler.sample(0.0), 1.0);
    assert_approx!(sampler.sample(0.25), 1.0);
    assert_approx!(sampler.sample(0.5), 2.0);
    assert_approx!(sampler.sample(0.75), 3.0);
    assert_approx!(sampler.sample(1.0), 3.0);
    assert!(sampler.to_float4() == Float4::new(4.0, 0.0, 1.0, 3.0));

    // Sample a decreasing gradient
    let reverse_sampler = GradientSampler::new(&Gradient::new(3.0, 1.0));
    assert_approx!(reverse_sampler.sample(-1.0), 3.0);
    assert_approx!(reverse_sampler.sample(0.0), 3.0);
    assert_approx!(reverse_sampler.sample(0.5), 2.0);
    assert_approx!(reverse_sampler.sample(1.0), 1.0);
    assert_approx!(reverse_sampler.sample(2.0), 1.0);

    // Sample along a strand
    let strand = SStrand::new(10, 15, 0);
    assert!(strand.vertex_count() == 5);
    assert_approx!(reverse_sampler.sample_strand(&strand, 10), 3.0);
    assert_approx!(reverse_sampler.sample_strand(&strand, 12), 2.0);
    assert_approx!(reverse_sampler.sample_strand(&strand, 14), 1.0);

    // Making a gradient step dependent with a ratio of 1 should not change it
    let g = Gradient::with_fractions(0.1, 0.5, 0.2, 0.8);
    let g1 = g.make_step_dependent(1.0);
    assert_approx!(g1.min, 0.1);
    assert_approx!(g1.max, 0.5);
    assert!(g1.min_fraction == 0.2);
    assert!(g1.max_fraction == 0.8);

    // Taking 2 steps of 0.1 should result in 1 - 0.9^2
    let g2 = g.make_step_dependent(2.0);
    assert_approx!(g2.min, 1.0 - 0.9f32 * 0.9);
    assert_approx!(g2.max, 1.0 - 0.5f32 * 0.5);

    // Bend compliance is interpolated between the 4 multipliers
    let mut m = Material {
        bend_compliance: 2.0,
        bend_compliance_multiplier: Float4::new(1.0, 3.0, 5.0, 7.0),
        ..Default::default()
    };
    assert_approx!(m.get_bend_compliance(0.0), 2.0);
    assert_approx!(m.get_bend_compliance(1.0 / 6.0), 4.0);
    assert_approx!(m.get_bend_compliance(1.0 / 3.0), 6.0, 1.0e-5);
    assert_approx!(m.get_bend_compliance(1.0), 14.0);

    // Default material needs the grid since the grid velocity factor is non zero
    assert!(m.needs_grid());
    assert!(!m.global_pose_only());
    m.grid_velocity_factor = Gradient::constant(0.0);
    assert!(!m.needs_grid());
    m.grid_density_force_factor = 0.1;
    assert!(m.needs_grid());

    // A material without collision that fully follows the global pose doesn't need to be simulated
    m.enable_collision = false;
    assert!(!m.global_pose_only());
    m.global_pose = Gradient::constant(1.0);
    assert!(m.global_pose_only());
}
