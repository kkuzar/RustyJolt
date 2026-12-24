// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::layers::NON_MOVING;
use crate::{Error, Sample, SampleContext};
use rustyjolt_math::*;
use rustyjolt_physics::*;

/// A value used as user data for a shape.
const BOX: u64 = 42;
const SPHERE: u64 = 43;
const COMPOUND: u64 = 44;

struct IgnoreShape {
    user_data: u64,
}

impl ShapeFilter for IgnoreShape {
    // We're not interested in the other function as it is not used by ray casts
    fn should_collide_pair(
        &self,
        shape1: &Shape,
        _id1: SubShapeID,
        _shape2: &Shape,
        _id2: SubShapeID,
        _body_id2: BodyID,
    ) -> bool {
        shape1.get_user_data() != self.user_data
    }
}

/// Filters out shapes during a collision query.
#[derive(Default)]
pub struct ShapeFilterTest {
    elapsed_time: f32,
    cast_shape: Option<Shape>,
}

impl Sample for ShapeFilterTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        let bodies = context.body_interface();

        // Create geometry to cast against
        for (half_extent, position) in
            [(Vec3::new(20.0, 1.0, 3.0), Vec3::new(0.0, -1.0, 0.0)), (Vec3::replicate(3.0), Vec3::new(0.0, 3.0, 0.0))]
        {
            let settings = BodyCreationSettings::new(
                BoxShape::new(half_extent, DEFAULT_CONVEX_RADIUS, None)?,
                RVec3::from(position),
                Quat::identity(),
                EMotionType::Static,
                NON_MOVING,
            );
            bodies.create_and_add_body(&settings, EActivation::Activate)?;
        }

        // Create shape to cast
        let mut box_shape = BoxShapeSettings::new(Vec3::replicate(1.0), DEFAULT_CONVEX_RADIUS, None);
        box_shape.base.base.user_data = BOX;

        let mut sphere_shape = SphereShapeSettings::new(1.0, None);
        sphere_shape.base.base.user_data = SPHERE;

        let mut cast_shape = StaticCompoundShapeSettings::default();
        cast_shape.base.add_shape(Vec3::new(3.0, 2.0, 0.0), Quat::identity(), box_shape, 0);
        cast_shape.base.add_shape(Vec3::new(0.0, 0.0, 0.0), Quat::identity(), sphere_shape, 0);
        cast_shape.base.base.user_data = COMPOUND;

        self.cast_shape = Some(cast_shape.create()?);
        Ok(())
    }

    fn post_physics_update(&mut self, context: &mut SampleContext, delta_time: f32) {
        self.elapsed_time += delta_time;
        let phase = self.elapsed_time;
        let Some(cast_shape) = &self.cast_shape else {
            return;
        };

        let cast_origin = RVec3::from(Vec3::new(cos(phase) * 10.0, 10.0, 0.0));
        let cast_motion = Vec3::new(0.0, -15.0, 0.0);

        let mut collector = ClosestHitCollisionCollector::<_, CollisionCollectorTraitsCastShape>::default();

        // Select which shape to ignore
        let shape_select = phase % (6.0 * JPH_PI);
        let (user_data, text) = if shape_select < 2.0 * JPH_PI {
            (BOX, "Box")
        } else if shape_select < 4.0 * JPH_PI {
            (SPHERE, "Sphere")
        } else {
            (COMPOUND, "Compound")
        };
        let shape_filter = IgnoreShape { user_data };
        let renderer = &*context.renderer;
        renderer.draw_text_3d(cast_origin, &format!("Ignoring shape: {text}"), Color::WHITE, 0.5);

        // Do the cast
        context.system.get_narrow_phase_query().cast_shape(
            &RShapeCast::new(cast_shape, Vec3::replicate(1.0), RMat44::translation(cast_origin), cast_motion),
            &ShapeCastSettings::default(),
            RVec3::zero(),
            &mut collector,
            &(),
            &(),
            &(),
            ShapeFilterArg::new(&shape_filter),
        );

        // Show the result
        let (cast_point, color) = match &collector.hit {
            Some(hit) => (cast_origin + cast_motion * hit.fraction, Color::GREEN),
            None => (cast_origin + cast_motion, Color::RED),
        };
        renderer.draw_arrow(cast_origin, cast_point, Color::ORANGE, 0.1);
        let settings =
            ShapeDrawSettings { color, use_material_colors: false, wireframe: true, switches: Default::default() };
        cast_shape.draw(renderer, RMat44::translation(cast_point), Vec3::one(), &settings);
    }
}
