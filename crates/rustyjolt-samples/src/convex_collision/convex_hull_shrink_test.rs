// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use super::convex_hull_test::{predefined, read_hulls};
use crate::{Error, PreUpdateParams, Sample, SampleContext};
use rustyjolt_geometry::{AddConvexRadius, Support};
use rustyjolt_math::*;
use rustyjolt_physics::*;

/// The shapes that were problematic before, with the numbers as in C++.
#[allow(clippy::excessive_precision)]
const POINTS: [&[[f32; 3]]; 3] = [
    &[[1.0, 1.0, 1.0], [1.0, 1.0, -1.0], [1.0, -1.0, 1.0], [1.0, -1.0, -1.0]],
    &[
        [1.0, 1.0, 1.0],
        [1.0, 1.0, -1.0],
        [1.0, -1.0, 1.0],
        [1.0, -1.0, -1.0],
        [-1.0, 1.0, 1.0],
        [-1.0, 1.0, -1.0],
        [-1.0, -1.0, 1.0],
        [-1.0, -1.0, -1.0],
    ],
    &[
        [0.24055352, 0.42262089, 0.20811508],
        [0.23034751, 0.42984104, -0.21389426],
        [0.21995061, 0.43724900, 0.20929135],
        [0.18619442, 0.44122630, 0.10257969],
        [-0.22997921, 0.43706810, 0.21128670],
        [0.18488347, -0.44135576, 0.10415942],
        [-0.20950880, -0.43603044, 0.20873074],
        [-0.21230474, -0.43691945, -0.20506332],
        [0.23440370, -0.43392032, 0.20985059],
        [0.22406587, -0.43578571, -0.21132792],
        [0.24845430, -0.41821426, -0.21033705],
        [0.24780219, -0.42262548, 0.21058462],
        [-0.24866026, 0.41188520, 0.20908103],
        [-0.25144735, 0.41933101, -0.20718251],
        [-0.24799588, -0.20490804, 0.21178717],
        [0.01075744, -0.41775572, -0.22181017],
        [-0.18624404, -0.18736419, -0.21975047],
        [0.22080457, 0.01773871, -0.22080121],
        [-0.17988407, 0.40095943, -0.21670545],
        [-0.23094913, 0.42154532, 0.21846796],
        [0.23783659, 0.41114848, -0.20812420],
        [0.25242796, 0.00087111, 0.04875314],
        [0.20976084, 0.43694448, -0.20819492],
        [0.21914389, -0.42215359, -0.21839635],
        [0.22120973, 0.42172050, 0.21581716],
        [0.07287904, 0.40937370, 0.21898652],
        [-0.23638439, 0.42299985, -0.21391643],
        [0.25210538, -0.20603905, 0.20603551],
        [-0.22867783, -0.43080616, -0.21309699],
        [-0.22365719, 0.43650645, -0.20515810],
        [-0.23701435, 0.43320888, -0.20985882],
        [-0.24509817, 0.42541492, 0.21352110],
        [0.22803798, -0.41877448, 0.21590335],
        [-0.21627685, -0.41884291, 0.21908275],
        [-0.24125161, -0.13299965, -0.21386964],
        [-0.22310710, -0.43280768, 0.21368177],
        [-0.23707944, -0.41916745, 0.21170078],
        [-0.23729360, -0.42400050, -0.20905880],
        [-0.23056241, 0.44033193, -0.00191451],
        [-0.24118152, -0.41101628, -0.20855166],
        [0.21646300, 0.42087674, -0.21763385],
        [0.25090047, -0.41023433, 0.10248772],
        [0.03950108, -0.43627834, -0.21231101],
        [-0.22727611, -0.24993966, 0.21899925],
        [0.24388977, -0.07015021, -0.21204789],
    ],
];

/// Creates a convex hull, shrinks it with the convex radius and expands it again to check the error.
#[derive(Default)]
pub struct ConvexHullShrinkTest {
    points: Vec<Vec<Vec3>>,
    /// Which index in the list we're currently using.
    iteration: usize,
}

impl Sample for ConvexHullShrinkTest {
    fn get_world_scale(&self) -> f32 {
        0.2
    }

    fn initialize(&mut self, _context: &mut SampleContext) -> Result<(), Error> {
        // First add a list of shapes that were problematic before
        self.points = predefined(&POINTS);

        // The external file with hulls
        read_hulls(&mut self.points)
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, _params: &PreUpdateParams) {
        // Take one of the predefined shapes
        let Some(points) = self.points.get(self.iteration).or(self.points.last()) else {
            return;
        };
        self.iteration += 1;

        // Create shape
        let settings = ConvexHullShapeSettings::new(points.clone(), DEFAULT_CONVEX_RADIUS, None);
        let Ok(shape) = settings.create() else {
            return;
        };
        let Shape::ConvexHull(hull) = &shape else {
            return;
        };

        // Shape creation may have reduced the convex radius, fetch the result
        let renderer = &*context.renderer;
        let convex_radius = hull.get_convex_radius();
        if convex_radius > 0.0 {
            // Get the support function of the shape excluding convex radius and add the convex radius
            let mut buffer = SupportBuffer::default();
            let mode = ESupportMode::ExcludeConvexRadius;
            if let Some(object) = shape.get_support_function(mode, &mut buffer, Vec3::one()) {
                let add_convex_radius = AddConvexRadius { object, radius: convex_radius };

                // Calculate the error w.r.t. the original hull
                let mut max_error = -f32::MAX;
                let mut worst = None;
                for plane in hull.get_planes() {
                    let support_point = add_convex_radius.get_support(plane.get_normal());
                    let distance = plane.signed_distance(support_point);
                    if distance > max_error {
                        max_error = distance;
                        worst = Some((support_point, plane.get_normal()));
                    }
                }
                if max_error > settings.max_error_convex_radius
                    && let Some((point, normal)) = worst
                {
                    let (from, to) = (RVec3::from(point), RVec3::from(point - max_error * normal));
                    renderer.draw_marker(from, Color::PURPLE, 0.1);
                    renderer.draw_arrow(from, to, Color::PURPLE, 0.01);
                }
            }
        }

        // Draw the hulls
        let settings = ShapeDrawSettings {
            color: Color::RED,
            use_material_colors: false,
            wireframe: false,
            switches: Default::default(),
        };
        shape.draw(renderer, RMat44::identity(), Vec3::one(), &settings);
        shape.draw_get_support_function(renderer, RMat44::identity(), Vec3::one(), Color::LIGHT_GREY, false);
        hull.draw_shrunk_shape(renderer, RMat44::identity(), Vec3::one());
    }
}
