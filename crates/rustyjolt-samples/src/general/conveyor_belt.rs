// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, Sample, SampleContext, layers};
use rustyjolt_math::{JPH_PI, Quat, RVec3, Real, Vec3, degrees_to_radians, std_max};
use rustyjolt_physics::*;
use std::sync::{Arc, OnceLock};

/// The belts, for the contacts.
#[derive(Default)]
struct Belts {
    linear: OnceLock<Vec<BodyID>>,
    angular: OnceLock<BodyID>,
}

/// Belts that move the bodies on them.
#[derive(Default)]
pub struct ConveyorBeltTest(Arc<Belts>);

impl Sample for ConveyorBeltTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        // Floor
        context.create_floor(200.0)?;
        let bodies = context.body_interface();
        let (identity, active) = (Quat::identity(), EActivation::Activate);
        let new_box = |size: Vec3, radius: f32| BoxShape::new(size, radius, None);
        let fixed = |shape: BoxShape, position| {
            BodyCreationSettings::new(shape, position, identity, EMotionType::Static, layers::NON_MOVING)
        };

        // Create conveyor belts
        const BELT_WIDTH: f32 = 10.0;
        const BELT_LENGTH: f32 = 50.0;
        let shape = new_box(Vec3::new(BELT_WIDTH, 0.1, BELT_LENGTH), DEFAULT_CONVEX_RADIUS)?;
        let mut belt = fixed(shape, RVec3::zero());
        let mut linear = Vec::new();
        for i in 0..4 {
            belt.friction = 0.25 * (i + 1) as f32;
            belt.rotation = Quat::rotation(Vec3::axis_y(), 0.5 * JPH_PI * i as f32)
                * Quat::rotation(Vec3::axis_x(), degrees_to_radians(1.0));
            belt.position = RVec3::from(belt.rotation * Vec3::new(BELT_LENGTH, 6.0, BELT_WIDTH));
            linear.push(bodies.create_and_add_body(&belt, EActivation::DontActivate)?);
        }

        // Bodies with decreasing friction
        let dynamic = |shape: Shape, position, rotation| {
            BodyCreationSettings::new(shape, position, rotation, EMotionType::Dynamic, layers::MOVING)
        };
        let cargo_shape = new_box(Vec3::replicate(2.0), DEFAULT_CONVEX_RADIUS)?;
        let mut cargo = dynamic(cargo_shape.into(), RVec3::zero(), identity);
        for i in 0..=10 {
            cargo.position = RVec3::new(Real::from(-BELT_LENGTH + i as f32 * 10.0), 10.0, Real::from(-BELT_LENGTH));
            cargo.friction = std_max(0.0, 1.0 - 0.1 * i as f32);
            bodies.create_and_add_body(&cargo, active)?;
        }

        // Create 2 cylinders
        let cylinder_shape = CylinderShape::new(6.0, 1.0, DEFAULT_CONVEX_RADIUS, None)?;
        let rotation = Quat::rotation(Vec3::axis_z(), 0.5 * JPH_PI);
        let mut cylinder = dynamic(cylinder_shape.into(), RVec3::new(-25.0, 1.0, -20.0), rotation);
        bodies.create_and_add_body(&cylinder, active)?;
        cylinder.position = RVec3::new(-25.0, 1.0, 20.0);
        bodies.create_and_add_body(&cylinder, active)?;

        // Let a dynamic belt rest on it
        let shape = new_box(Vec3::new(5.0, 0.1, 25.0), 0.0)?;
        let dynamic_belt = dynamic(shape.into(), RVec3::new(-25.0, 3.0, 0.0), identity);
        linear.push(bodies.create_and_add_body(&dynamic_belt, active)?);

        // Create cargo on the dynamic belt
        cargo.position = RVec3::new(-25.0, 6.0, 15.0);
        cargo.friction = 1.0;
        bodies.create_and_add_body(&cargo, active)?;

        // Create an angular belt
        let angular_belt = fixed(new_box(Vec3::new(20.0, 0.1, 20.0), 0.0)?, RVec3::new(10.0, 3.0, 0.0));
        _ = self.0.angular.set(bodies.create_and_add_body(&angular_belt, active)?);
        _ = self.0.linear.set(linear);

        // Bodies with decreasing friction dropping on the angular belt
        for i in 0..=6 {
            cargo.position = RVec3::new(10.0, 10.0, Real::from(-15.0 + 5.0 * i as f32));
            cargo.friction = std_max(0.0, 1.0 - 0.1 * i as f32);
            bodies.create_and_add_body(&cargo, active)?;
        }
        Ok(())
    }

    fn contact_listener(&self) -> Option<Arc<dyn ContactListener>> {
        Some(self.0.clone())
    }
}

impl ContactListener for Belts {
    fn on_contact_added(
        &self,
        _context: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        _manifold: &ContactManifold,
        settings: &mut ContactSettings,
    ) {
        let (linear, angular) = (self.linear.get().unwrap(), *self.angular.get().unwrap());
        // The velocity of the surface in the world, when a body is a belt
        let surface = |is_belt: bool, body: &BodyRef, local: Vec3| {
            if is_belt { body.get_rotation() * local } else { Vec3::zero() }
        };

        // Linear belts
        let belts = [linear.contains(&body1.get_id()), linear.contains(&body2.get_id())];
        if belts != [false; 2] {
            let local = Vec3::new(0.0, 0.0, -10.0);
            settings.relative_linear_surface_velocity =
                surface(belts[1], &body2, local) - surface(belts[0], &body1, local);
        }

        // Angular belt
        let belts = [body1.get_id() == angular, body2.get_id() == angular];
        if belts != [false; 2] {
            let local = Vec3::new(0.0, degrees_to_radians(10.0), 0.0);
            let (velocity1, velocity2) = (surface(belts[0], &body1, local), surface(belts[1], &body2, local));

            // The angular velocity is around the center of mass of body 1, so the linear velocity of that of body 2 is
            // needed too
            settings.relative_linear_surface_velocity = if belts[1] {
                velocity2.cross(Vec3::from(body1.get_center_of_mass_position() - body2.get_center_of_mass_position()))
            } else {
                Vec3::zero()
            };
            settings.relative_angular_surface_velocity = velocity2 - velocity1;
        }
    }

    fn on_contact_persisted(
        &self,
        context: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        manifold: &ContactManifold,
        settings: &mut ContactSettings,
    ) {
        // Same behavior as contact added
        self.on_contact_added(context, body1, body2, manifold, settings);
    }
}
