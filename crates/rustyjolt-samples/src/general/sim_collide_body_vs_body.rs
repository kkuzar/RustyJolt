// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2025 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::{Error, PreUpdateParams, Sample, SampleContext, layers};
use rustyjolt_debug::DebugRenderer;
use rustyjolt_geometry::IndexedTriangle;
use rustyjolt_math::{Color, Float3, Mat44, Quat, RMat44, RVec3, Real, Vec3};
use rustyjolt_physics::*;
use rustyjolt_stream::{BinaryState, StreamIn};
use std::sync::{Arc, OnceLock};

type AnyHit = AnyHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>;
type ClosestHit = ClosestHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>;

fn collide_body_vs_body_per_body<C: LeafCollector + 'static>() -> SimCollideBodyVsBody {
    Arc::new(|body1, body2, transform1, transform2, settings, collector, shape_filter| {
        if body1.is_sensor() || body2.is_sensor() {
            let mut leaf_collector = C::default();
            let id = SubShapeIDCreator::default();
            CollisionDispatch::collide_shape_vs_shape(
                body1.get_shape(),
                body2.get_shape(),
                Vec3::one(),
                Vec3::one(),
                &transform1,
                &transform2,
                id,
                id,
                settings,
                &mut leaf_collector,
                ShapeFilterArg::default(),
            );
            if let Some(hit) = leaf_collector.into_hit() {
                collector.add_hit(&hit);
            }
        } else {
            default(body1, body2, transform1, transform2, settings, collector, shape_filter);
        }
    })
}

fn collide_body_vs_body_per_leaf<C: LeafCollector + 'static>() -> SimCollideBodyVsBody {
    Arc::new(|body1, body2, transform1, transform2, settings, collector, shape_filter| {
        if body1.is_sensor() || body2.is_sensor() {
            let id = SubShapeIDCreator::default();
            collide_shape_vs_shape_per_leaf::<C>(
                body1.get_shape(),
                body2.get_shape(),
                Vec3::one(),
                Vec3::one(),
                &transform1,
                &transform2,
                id,
                id,
                settings,
                collector,
                shape_filter,
            );
        } else {
            default(body1, body2, transform1, transform2, settings, collector, shape_filter);
        }
    })
}

fn default(
    body1: BodyRef,
    body2: BodyRef,
    transform1: Mat44,
    transform2: Mat44,
    settings: &mut CollideShapeSettings,
    collector: &mut CollideShapeCollector,
    shape_filter: ShapeFilterArg,
) {
    PhysicsSystem::default_sim_collide_body_vs_body(
        body1,
        body2,
        transform1,
        transform2,
        settings,
        collector,
        shape_filter,
    );
}

/// Draws the contacts.
#[derive(Default)]
struct Contacts(OnceLock<Arc<dyn DebugRenderer>>);

/// Fewer contact points for a sensor.
pub struct SimCollideBodyVsBodyTest {
    contacts: Arc<Contacts>,
    prev_mode: i32,
    time: f32,
    sensor_id: BodyID,
    body_ids: Vec<BodyID>,
}

impl Default for SimCollideBodyVsBodyTest {
    fn default() -> Self {
        let (contacts, sensor_id, body_ids) = Default::default();
        Self { contacts, prev_mode: -1, time: 0.0, sensor_id, body_ids }
    }
}

impl Sample for SimCollideBodyVsBodyTest {
    fn contact_listener(&self) -> Option<Arc<dyn ContactListener>> {
        Some(self.contacts.clone())
    }

    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        _ = self.contacts.0.set(context.renderer.clone());

        let vertices = [
            [1.0, 0.0, 1.0],
            [1.0, 0.0, -1.0],
            [-1.0, 0.0, -1.0],
            [-1.0, 0.0, 1.0],
            [0.1, 1.0, 0.1],
            [0.1, 1.0, -0.1],
            [-0.1, 1.0, -0.1],
            [-0.1, 1.0, 0.1],
        ]
        .map(|[x, y, z]| Float3::new(x, y, z));
        let indices = [
            [0, 1, 4],
            [4, 1, 5],
            [1, 2, 5],
            [2, 6, 5],
            [2, 3, 6],
            [3, 7, 6],
            [3, 0, 7],
            [0, 4, 7],
            [4, 5, 6],
            [4, 6, 7],
        ]
        .map(|[a, b, c]| IndexedTriangle::new(a, b, c, 0, 0));
        let pyramid: Arc<dyn ShapeSettings> =
            Arc::new(MeshShapeSettings::from_indexed(vertices.to_vec(), indices.to_vec(), Vec::new()));

        let mut compound = StaticCompoundShapeSettings::default();
        for x in -10..=10 {
            for z in -10..=10 {
                let position = Vec3::new(x as f32 * 2.0, 0.0, z as f32 * 2.0);
                compound.base.add_shape(position, Quat::identity(), pyramid.clone(), 0);
            }
        }

        let floor = BodyCreationSettings::with_shape_settings(
            Arc::new(compound),
            RVec3::zero(),
            Quat::identity(),
            EMotionType::Static,
            layers::NON_MOVING,
        );
        context.body_interface().create_and_add_body(&floor, EActivation::DontActivate)?;

        let mut sensor_settings = BodyCreationSettings::new(
            BoxShape::new(Vec3::replicate(10.0), DEFAULT_CONVEX_RADIUS, None)?,
            RVec3::new(0.0, 5.0, 0.0),
            Quat::identity(),
            EMotionType::Kinematic,
            layers::MOVING, // Put in a layer that collides with static
        );
        sensor_settings.is_sensor = true;
        sensor_settings.collide_kinematic_vs_non_dynamic = true;
        sensor_settings.use_manifold_reduction = false;
        self.sensor_id = context.body_interface().create_and_add_body(&sensor_settings, EActivation::Activate)?;

        for _ in 0..10 {
            let shape = BoxShape::new(Vec3::new(0.1, 0.5, 0.2), DEFAULT_CONVEX_RADIUS, None)?;
            let (motion, layer) = (EMotionType::Dynamic, layers::MOVING);
            let settings = BodyCreationSettings::new(shape, RVec3::zero(), Quat::identity(), motion, layer);
            self.body_ids.push(context.body_interface().create_and_add_body(&settings, EActivation::Activate)?);
        }
        Ok(())
    }

    fn pre_physics_update(&mut self, context: &mut SampleContext, params: &PreUpdateParams) {
        self.time += params.delta_time;

        let mode = (self.time / 3.0) as i32 % 5;
        let (mode_string, function) = match mode {
            1 => ("Sensor: Collect any contact point per body", collide_body_vs_body_per_body::<AnyHit>()),
            2 => ("Sensor: Collect deepest contact point per body", collide_body_vs_body_per_body::<ClosestHit>()),
            3 => ("Sensor: Collect any contact point per leaf shape", collide_body_vs_body_per_leaf::<AnyHit>()),
            4 => {
                ("Sensor: Collect deepest contact point per leaf shape", collide_body_vs_body_per_leaf::<ClosestHit>())
            }
            _ => ("Sensor: Collect all contact points", Arc::new(default) as SimCollideBodyVsBody),
        };
        context.system.set_sim_collide_body_vs_body(function);
        context.renderer.draw_text_3d(RVec3::new(0.0, 5.0, 0.0), mode_string, Color::WHITE, 0.5);

        if mode != self.prev_mode {
            let bodies = context.body_interface();
            for (i, &id) in self.body_ids.iter().enumerate() {
                let position = RVec3::new(-4.9 + i as Real * 1.0, 5.0, 0.0);
                let (rotation, zero) = (Quat::identity(), Vec3::zero());
                bodies.set_position_rotation_and_velocity(id, position, rotation, zero, zero);
                bodies.activate_body(id);
            }

            bodies.invalidate_contact_cache(self.sensor_id);

            self.prev_mode = mode;
        }
    }

    fn save_state(&self, _: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        self.prev_mode.save_binary_state(stream)?;
        self.time.save_binary_state(stream)
    }

    fn restore_state(&mut self, _: &SampleContext, stream: &mut StateRecorder) -> std::io::Result<()> {
        let mut input = StreamIn::without_factory(stream);
        self.prev_mode.restore_binary_state(&mut input)?;
        self.time.restore_binary_state(&mut input)
    }
}

impl ContactListener for Contacts {
    fn on_contact_added(
        &self,
        _context: StepContext,
        body1: BodyRef,
        body2: BodyRef,
        manifold: &ContactManifold,
        _settings: &mut ContactSettings,
    ) {
        let renderer = self.0.get().unwrap();
        let points1 = &manifold.relative_contact_points_on1;
        let points2 = &manifold.relative_contact_points_on2;
        for (body, points, sign) in [(body1, points1, -1.0), (body2, points2, 1.0)] {
            if !body.is_sensor() {
                let transform = RMat44::translation(manifold.base_offset);
                renderer.draw_wire_polygon(transform, points, Color::GREEN, 0.01);
                let mut average = Vec3::zero();
                for &p in points.iter() {
                    average += p;
                }
                average /= points.len() as f32;
                let from = manifold.base_offset + average;
                let normal = manifold.world_space_normal;
                let to = if sign < 0.0 { from - normal } else { from + normal };
                renderer.draw_arrow(from, to, Color::YELLOW, 0.1);
            }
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
        self.on_contact_added(context, body1, body2, manifold, settings);
    }
}
