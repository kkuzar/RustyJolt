// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::soft_body::soft_body_creator::{create_sphere, sphere_attributes};
use crate::{Error, Sample, SampleContext, layers, perlin_noise3};
use rustyjolt_geometry::Triangle;
use rustyjolt_math::{Color, Float3, JPH_PI, Quat, RVec3, Vec3};
use rustyjolt_physics::soft_body::{EBendType, SoftBodyCreationSettings, SoftBodySharedSettings};
use rustyjolt_physics::*;
use rustyjolt_stream::{EStreamType, Factory, HasRTTI, read_object_complete, write_object};
use std::sync::Arc;

const MAX_HEIGHT: f32 = 4.0;

/// Creates a scene, saves it as text, loads it and makes its bodies.
#[derive(Default)]
pub struct LoadSaveSceneTest;

fn material(name: &str, color: Color) -> Option<PhysicsMaterialRef> {
    Some(Arc::new(PhysicsMaterialSimple { debug_name: name.into(), debug_color: color }))
}

fn create_mesh() -> MeshShapeSettings {
    const N: usize = 10;
    const CELL_SIZE: f32 = 2.0;

    let mut heights = [[0.0; N + 1]; N + 1];
    for (x, column) in heights.iter_mut().enumerate() {
        for (z, height) in column.iter_mut().enumerate() {
            *height = MAX_HEIGHT * perlin_noise3(x as f32 / N as f32, 0.0, z as f32 / N as f32, 256, 256, 256);
        }
    }

    for column in &mut heights {
        column[0] += 2.0;
        column[N] += 2.0;
    }

    for y in 1..N {
        heights[0][y] += 2.0;
        heights[N][y] += 2.0;
    }

    let mut max_material_index = 0;
    let mut triangles = Vec::new();
    for x in 0..N {
        for z in 0..N {
            let center = N as f32 * CELL_SIZE / 2.0;

            let x1 = CELL_SIZE * x as f32 - center;
            let z1 = CELL_SIZE * z as f32 - center;
            let x2 = x1 + CELL_SIZE;
            let z2 = z1 + CELL_SIZE;

            let v1 = Float3::new(x1, heights[x][z], z1);
            let v2 = Float3::new(x2, heights[x + 1][z], z1);
            let v3 = Float3::new(x1, heights[x][z + 1], z2);
            let v4 = Float3::new(x2, heights[x + 1][z + 1], z2);

            let sum = Vec3::from(v1) + Vec3::from(v2) + Vec3::from(v3) + Vec3::from(v4);
            let material_index = (sum.length() / 4.0 / CELL_SIZE) as u32;
            max_material_index = max_material_index.max(material_index);
            for [a, b, c] in [[v1, v3, v4], [v1, v4, v2]] {
                triangles.push(Triangle::new(a.into(), b.into(), c.into(), material_index, 0));
            }
        }
    }

    let materials = (0..=max_material_index)
        .map(|i| material(&format!("Mesh Material {i}"), Color::get_distinct_color(i as usize)));

    MeshShapeSettings::new(&triangles, materials.collect())
}

fn create_height_field() -> HeightFieldShapeSettings {
    const N: usize = 32;
    const CELL_SIZE: f32 = 1.0;

    let mut heights = vec![0.0; N * N];
    for y in 0..N {
        for x in 0..N {
            heights[y * N + x] =
                MAX_HEIGHT * perlin_noise3(x as f32 / N as f32, 0.0, y as f32 / N as f32, 256, 256, 256);
        }
    }

    heights[2 * N + 2] = HeightFieldShape::NO_COLLISION_VALUE;

    let mut max_material_index = 0;
    let mut material_indices = vec![0; (N - 1) * (N - 1)];
    for y in 0..N - 1 {
        for x in 0..N - 1 {
            let position = Vec3::new(x as f32 * CELL_SIZE, 0.0, y as f32 * CELL_SIZE);
            let center = Vec3::new(N as f32 * CELL_SIZE / 2.0, 0.0, N as f32 * CELL_SIZE / 2.0);
            let material_index = ((position - center).length() / 10.0).round() as u8;
            max_material_index = max_material_index.max(material_index);
            material_indices[y * (N - 1) + x] = material_index;
        }
    }

    let materials = (0..=max_material_index)
        .map(|i| material(&format!("HeightField Material {i}"), Color::get_distinct_color(i.into())));

    HeightFieldShapeSettings::new(
        heights,
        Vec3::new(-0.5 * CELL_SIZE * N as f32, 0.0, -0.5 * CELL_SIZE * N as f32),
        Vec3::new(CELL_SIZE, 1.0, CELL_SIZE),
        N as u32,
        material_indices,
        materials.collect(),
    )
}

/// The scene of this sample and of `LoadSaveBinaryTest`.
pub(super) fn create_scene() -> Result<PhysicsScene, Error> {
    let mut color = 0;
    let mut next_material = |name| {
        color += 1;
        material(name, Color::get_distinct_color(color - 1))
    };
    let mut y = MAX_HEIGHT;
    let mut next_pos = || {
        y += 1.0;
        RVec3::new(0.0, y.into(), 0.0)
    };

    let mut scene = PhysicsScene::default();
    let identity = Quat::identity();
    let along_x = Quat::rotation(Vec3::axis_x(), 0.5 * JPH_PI);
    let along_z = Quat::rotation(Vec3::axis_z(), 0.5 * JPH_PI);

    let mut add = |shape: Arc<dyn ShapeSettings>, position, rotation, motion, layer| {
        scene.add_body(BodyCreationSettings::with_shape_settings(shape, position, rotation, motion, layer));
    };
    let (fixed, dynamic) = (EMotionType::Static, EMotionType::Dynamic);
    let (non_moving, moving) = (layers::NON_MOVING, layers::MOVING);

    let mesh = ScaledShapeSettings::new(Arc::new(create_mesh()) as Arc<dyn ShapeSettings>, Vec3::new(2.5, 1.0, 1.5));
    add(Arc::new(mesh), RVec3::zero(), identity, fixed, non_moving);

    add(Arc::new(create_height_field()), RVec3::new(50.0, 0.0, 0.0), identity, fixed, non_moving);

    let (a, b, c) = (Vec3::new(-2.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0), Vec3::new(2.0, 0.0, 0.0));
    let triangle = TriangleShapeSettings::new(a, b, c, 0.0, next_material("Triangle Material"));
    add(Arc::new(triangle), next_pos(), along_x, fixed, non_moving);
    let sphere = SphereShapeSettings::new(0.2, next_material("Sphere Material"));
    add(Arc::new(sphere), next_pos(), identity, dynamic, moving);
    let box_shape = BoxShapeSettings::new(Vec3::new(0.2, 0.2, 0.4), 0.01, next_material("Box Material"));
    add(Arc::new(box_shape), next_pos(), identity, dynamic, moving);
    let capsule = CapsuleShapeSettings::new(1.5, 0.2, next_material("Capsule Material"));
    add(Arc::new(capsule), next_pos(), along_x, dynamic, moving);
    let tapered = TaperedCapsuleShapeSettings::new(0.5, 0.1, 0.2, next_material("Tapered Capsule Material"));
    add(Arc::new(tapered), next_pos(), along_z, dynamic, moving);
    let material = next_material("Cylinder Material");
    let cylinder = CylinderShapeSettings::new(0.5, 0.2, DEFAULT_CONVEX_RADIUS, material);
    add(Arc::new(cylinder), next_pos(), along_x, dynamic, moving);
    let material = next_material("Tapered Cylinder Material");
    let cylinder = TaperedCylinderShapeSettings::new(0.5, 0.2, 0.4, DEFAULT_CONVEX_RADIUS, material);
    add(Arc::new(cylinder), next_pos(), along_x, dynamic, moving);
    let cone = TaperedCylinderShapeSettings::new(0.5, 0.4, 0.0, 0.0, next_material("Cone Material"));
    add(Arc::new(cone), next_pos(), along_x, dynamic, moving);
    add(Arc::new(EmptyShapeSettings::new(Vec3::zero())), next_pos(), identity, dynamic, moving);

    let mut sub_compound = StaticCompoundShapeSettings::default();
    let half = Vec3::new(0.5, 0.1, 0.2);
    let material = next_material("Compound Box Material");
    let child: Arc<dyn ShapeSettings> = Arc::new(BoxShapeSettings::new(half, DEFAULT_CONVEX_RADIUS, material));
    sub_compound.base.add_shape(Vec3::new(0.0, 0.5, 0.0), along_z, child, 0);
    let material = next_material("Compound Cylinder Material");
    let child: Arc<dyn ShapeSettings> = Arc::new(CylinderShapeSettings::new(0.5, 0.2, DEFAULT_CONVEX_RADIUS, material));
    sub_compound.base.add_shape(Vec3::new(0.5, 0.0, 0.0), along_z, child, 0);
    let material = next_material("Compound Tapered Capsule Material");
    let child: Arc<dyn ShapeSettings> = Arc::new(TaperedCapsuleShapeSettings::new(0.5, 0.1, 0.2, material));
    sub_compound.base.add_shape(Vec3::new(0.0, 0.0, 0.5), along_x, child, 0);
    let sub_compound: Arc<dyn ShapeSettings> = Arc::new(sub_compound);
    let turn = |axis, angle| Quat::rotation(axis, angle * JPH_PI);
    let mut compound = StaticCompoundShapeSettings::default();
    let rotation = turn(Vec3::axis_x(), -0.25) * turn(Vec3::axis_z(), 0.25);
    compound.base.add_shape(Vec3::zero(), rotation, sub_compound.clone(), 0);
    let rotation = turn(Vec3::axis_x(), 0.25) * turn(Vec3::axis_z(), -0.75);
    compound.base.add_shape(Vec3::new(0.0, -0.1, 0.0), rotation, sub_compound, 0);
    add(Arc::new(compound), next_pos(), along_z, dynamic, moving);

    let tetrahedron = vec![
        Vec3::new(-0.5, 0.0, -0.5),
        Vec3::new(0.0, 0.0, 0.5),
        Vec3::new(0.5, 0.0, -0.5),
        Vec3::new(0.0, -0.5, 0.0),
    ];
    let material = next_material("Convex Hull Material");
    let convex_hull: Arc<dyn ShapeSettings> =
        Arc::new(ConvexHullShapeSettings::new(tetrahedron, DEFAULT_CONVEX_RADIUS, material));
    add(convex_hull.clone(), next_pos(), identity, dynamic, moving);

    let rotation = turn(Vec3::axis_z(), 0.25);
    let moved = RotatedTranslatedShapeSettings::new(Vec3::replicate(0.5), rotation, convex_hull);
    add(Arc::new(moved), next_pos(), identity, dynamic, moving);

    let mut mutable_compound = MutableCompoundShapeSettings::default();
    let material = next_material("MutableCompound Box Material");
    let child: Arc<dyn ShapeSettings> = Arc::new(BoxShapeSettings::new(half, DEFAULT_CONVEX_RADIUS, material));
    mutable_compound.base.add_shape(Vec3::new(0.0, 0.5, 0.0), along_z, child, 0);
    let material = next_material("MutableCompound Capsule Material");
    let child: Arc<dyn ShapeSettings> = Arc::new(CapsuleShapeSettings::new(0.5, 0.1, material));
    mutable_compound.base.add_shape(Vec3::new(0.5, 0.0, 0.0), along_z, child, 0);
    let material = next_material("MutableCompound Tapered Capsule Material");
    let child: Arc<dyn ShapeSettings> = Arc::new(TaperedCapsuleShapeSettings::new(0.5, 0.2, 0.1, material));
    mutable_compound.base.add_shape(Vec3::new(0.0, 0.0, 0.5), along_x, child, 0);
    add(Arc::new(mutable_compound), next_pos(), along_z, dynamic, moving);

    let dist_constraint = DistanceConstraintSettings { space: EConstraintSpace::LocalToBodyCOM, ..Default::default() };
    scene.add_constraint(Arc::new(dist_constraint), 3, 4);

    let mut cube = SoftBodySharedSettings::create_cube(5, 0.2)?;
    cube.materials = vec![next_material("Soft Body Cube Material")];
    let mut sb_cube = SoftBodyCreationSettings::new(Arc::new(cube), next_pos(), identity, moving);
    scene.add_soft_body(sb_cube.clone());

    sb_cube.position = next_pos();
    scene.add_soft_body(sb_cube);

    let mut sphere = create_sphere(0.5, 10, 20, EBendType::None, sphere_attributes())?;
    sphere.materials = vec![next_material("Soft Body Sphere Material")];
    let mut sb_sphere = SoftBodyCreationSettings::new(Arc::new(sphere), next_pos(), identity, moving);
    sb_sphere.pressure = 2000.0;
    scene.add_soft_body(sb_sphere);

    Ok(scene)
}

/// The classes that the scene has.
pub(super) fn factory() -> Factory {
    let mut factory = Factory::default();
    for rtti in [
        PhysicsScene::RTTI,
        BodyCreationSettings::RTTI,
        SoftBodyCreationSettings::RTTI,
        SoftBodySharedSettings::RTTI,
        PhysicsMaterialSimple::RTTI,
        DistanceConstraintSettings::RTTI,
        MeshShapeSettings::RTTI,
        HeightFieldShapeSettings::RTTI,
        TriangleShapeSettings::RTTI,
        SphereShapeSettings::RTTI,
        BoxShapeSettings::RTTI,
        CapsuleShapeSettings::RTTI,
        TaperedCapsuleShapeSettings::RTTI,
        CylinderShapeSettings::RTTI,
        TaperedCylinderShapeSettings::RTTI,
        EmptyShapeSettings::RTTI,
        StaticCompoundShapeSettings::RTTI,
        MutableCompoundShapeSettings::RTTI,
        ConvexHullShapeSettings::RTTI,
        RotatedTranslatedShapeSettings::RTTI,
        ScaledShapeSettings::RTTI,
    ] {
        assert!(factory.register(rtti), "a class is there twice");
    }
    factory
}

/// The scene, written as text and read back.
fn load_scene() -> Result<PhysicsScene, Error> {
    let mut data = Vec::new();
    write_object(&create_scene()?, EStreamType::Text, &mut data)?;

    let mut scene = Arc::unwrap_or_clone(read_object_complete::<PhysicsScene>(&data, &factory())?);

    // The text does not have what `optimize` makes. Settings that bodies share stay shared.
    let soft_bodies = &mut scene.soft_bodies;
    for i in 0..soft_bodies.len() {
        let mut settings = soft_bodies[i].settings.clone().ok_or("a soft body without settings")?;
        let mut sharing = Vec::new();
        for (j, other) in soft_bodies.iter_mut().enumerate() {
            if other.settings.as_ref().is_some_and(|other| Arc::ptr_eq(other, &settings)) {
                other.settings = None;
                sharing.push(j);
            }
        }
        Arc::make_mut(&mut settings).optimize()?;
        for j in sharing {
            soft_bodies[j].settings = Some(settings.clone());
        }
    }
    Ok(scene)
}

impl Sample for LoadSaveSceneTest {
    fn initialize(&mut self, context: &mut SampleContext) -> Result<(), Error> {
        Ok(load_scene()?.create_bodies(&context.system)?)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn soft_bodies_stay_shared_after_load() {
        let Ok(scene) = load_scene() else { panic!("the scene does not load") };
        let [first, second] = [0, 1].map(|i| scene.soft_bodies[i].settings.clone().unwrap());
        assert!(Arc::ptr_eq(&first, &second));
    }
}
