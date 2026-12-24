// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Creating height fields with few bits, and their queries.

use super::p066::{SinCosHeightField, create};
use crate::common::{Approx, assert_approx};
use rustyjolt_geometry::AABox;
use rustyjolt_math::{Color, Float3, Mat44, Quat, Vec3, std_max};
use rustyjolt_physics::{Face, *};
use rustyjolt_testkit::Random;
use std::sync::Arc;

const NO_COLLISION: f32 = HeightFieldShape::NO_COLLISION_VALUE;
const MIN_TRIANGLES: usize = Shape::GET_TRIANGLES_MIN_TRIANGLES_REQUESTED;

/// The `uniform_int_distribution` from 0 up to `count - 1` of libc++.
fn index(random: &mut Random, count: u32) -> u32 {
    if count == 1 {
        return 0;
    }
    loop {
        let value = random.bits() & (count.next_power_of_two() - 1);
        if value < count {
            return value;
        }
    }
}

fn randomize_materials(settings: &mut HeightFieldShapeSettings, max_materials: u32) {
    // Create materials
    for i in 0..max_materials {
        let material = PhysicsMaterialSimple {
            debug_name: format!("Material {i}"),
            debug_color: Color::get_distinct_color(i as usize),
        };
        settings.materials.push(Some(Arc::new(material)));
    }

    if max_materials > 1 {
        // Make random material indices
        let mut random = Random::default();
        let squares = (settings.sample_count - 1).pow(2);
        settings.material_indices = (0..squares).map(|_| index(&mut random, max_materials) as u8).collect();
    }
}

fn cast_ray(shape: &HeightFieldShape, ray: &RayCast) -> RayCastResult {
    let mut hit = RayCastResult::default();
    shape.cast_ray(ray, SubShapeIDCreator::default(), &mut hit);
    hit
}

/// Compares the positions, holes and materials of the shape with its settings.
fn validate_get_position(settings: &HeightFieldShapeSettings, max_error: f32) -> Arc<HeightFieldShape> {
    let shape = create(settings);

    let mut max_diff = -1.0_f32;
    let count = settings.sample_count;
    for y in 0..count {
        for x in 0..count {
            // Perform a ray cast from above the height field on this location
            let ray = RayCast {
                origin: settings.offset + settings.scale * Vec3::new(x as f32, 100.0, y as f32),
                direction: settings.scale.get_y() * Vec3::new(0.0, -200.0, 0.0),
            };
            let hit = cast_ray(&shape, &ray);

            // Get original (unscaled) height
            let height = settings.height_samples[(y * count + x) as usize];
            if height == NO_COLLISION {
                // Should be no collision here
                assert!(shape.is_no_collision(x, y));

                // Ray should not have given a hit
                assert!(hit.fraction > 1.0);
                continue;
            }
            // Check there is collision
            assert!(!shape.is_no_collision(x, y));

            // Calculate position
            let original_pos = settings.offset + settings.scale * Vec3::new(x as f32, height, y as f32);

            // Calculate position from the shape
            let shape_pos = shape.get_position(x, y);

            // Calculate delta
            max_diff = std_max(max_diff, (original_pos - shape_pos).length());

            // Materials are defined on the triangle, not on the sample points
            if x < count - 1 && y < count - 1 {
                let expected = if !settings.material_indices.is_empty() {
                    let index = settings.material_indices[(y * (count - 1) + x) as usize];
                    settings.materials[usize::from(index)].clone()
                } else {
                    settings.materials.first().cloned().flatten()
                };
                let expected = expected.unwrap_or_else(|| default_physics_material().clone());
                assert!(Arc::ptr_eq(&expected, &shape.get_material_at(x, y)));
            }

            // Don't test borders, the ray may or may not hit
            if x > 0 && y > 0 && x < count - 1 && y < count - 1 {
                // Check that the ray hit the height field
                assert_approx!(ray.get_point_on_ray(hit.fraction), shape_pos, 1.0e-3);
            }
        }
    }

    // Check error
    assert!(max_diff <= max_error, "{max_diff} {max_error}");
    shape
}

fn height_settings(sample_count: u32, block_size: u32, bits_per_sample: u32, height: f32) -> HeightFieldShapeSettings {
    HeightFieldShapeSettings {
        sample_count,
        block_size,
        bits_per_sample,
        height_samples: vec![height; (sample_count * sample_count) as usize],
        ..Default::default()
    }
}

// CPP: HeightFieldShapeTests::TestPlane
#[test]
fn test_plane() {
    // Create flat plane with offset and scale
    let mut settings = height_settings(32, 4, 1, 1.0);
    settings.offset = Vec3::new(3.0, 5.0, 7.0);
    settings.scale = Vec3::new(9.0, 13.0, 17.0);

    // Make some random holes
    let mut random = Random::default();
    for _ in 0..10 {
        let i = index(&mut random, settings.height_samples.len() as u32);
        settings.height_samples[i as usize] = NO_COLLISION;
    }

    // We should be able to encode a flat plane in 1 bit
    assert_eq!(settings.calculate_bits_per_sample_for_error(0.0), 1);

    randomize_materials(&mut settings, 256);
    validate_get_position(&settings, 0.0);
}

// CPP: HeightFieldShapeTests::TestPlaneCloseToOrigin
#[test]
fn test_plane_close_to_origin() {
    // Create flat plane very close to origin, this tests that we don't introduce a quantization error on a flat plane
    let mut settings = height_settings(32, 4, 1, 1.0e-6);

    // We should be able to encode a flat plane in 1 bit
    assert_eq!(settings.calculate_bits_per_sample_for_error(0.0), 1);

    randomize_materials(&mut settings, 50);
    validate_get_position(&settings, 0.0);
}

// CPP: HeightFieldShapeTests::TestRandomHeightField
#[test]
fn test_random_height_field() {
    const MIN_HEIGHT: f32 = -5.0;
    const MAX_HEIGHT: f32 = 10.0;

    // Check if bits per sample is ok
    for bits_per_sample in 1..=HeightFieldShape::MAX_BITS_PER_SAMPLE {
        let mut random = Random::default();

        // Create height field with random samples
        let mut settings = height_settings(32, 4, bits_per_sample, 0.0);
        settings.offset = Vec3::new(0.3, 0.5, 0.7);
        settings.scale = Vec3::new(1.1, 1.2, 1.3);
        for h in &mut settings.height_samples {
            *h = random.range(MIN_HEIGHT, MAX_HEIGHT);
        }

        // Calculate maximum error you can get if you quantize using bits_per_sample.
        // We ignore the fact that we have range blocks that give much better compression, although
        // with random input data there shouldn't be much benefit of that.
        let steps = ((1 << bits_per_sample) - 1) as f32;
        let max_error = 0.5 * (MAX_HEIGHT - MIN_HEIGHT) / steps;
        assert!(settings.calculate_bits_per_sample_for_error(max_error) <= bits_per_sample);

        randomize_materials(&mut settings, 1);
        validate_get_position(&settings, settings.scale.get_y() * (MAX_HEIGHT - MIN_HEIGHT) / steps);
    }
}

// CPP: HeightFieldShapeTests::TestEmptyHeightField
#[test]
fn test_empty_height_field() {
    // Create height field with no collision
    let mut settings = HeightFieldShapeSettings {
        sample_count: 32,
        height_samples: vec![NO_COLLISION; 32 * 32],
        ..Default::default()
    };

    // This should use the minimum amount of bits
    assert_eq!(settings.calculate_bits_per_sample_for_error(0.0), 1);

    randomize_materials(&mut settings, 50);
    let shape = validate_get_position(&settings, 0.0);

    // Check that we allocated the minimum amount of memory
    let stats = shape.get_stats();
    assert_eq!(stats.num_triangles, 0);
    assert_eq!(stats.size_bytes, size_of::<HeightFieldShape>());

    // Check that a clone also has no collision and also allocated the minimum amount of memory
    let clone = shape.clone_shape();
    assert_eq!(clone.get_sample_count(), shape.get_sample_count());
    for y in 0..clone.get_sample_count() {
        for x in 0..clone.get_sample_count() {
            assert!(clone.is_no_collision(x, y));
        }
    }
    let clone_stats = clone.get_stats();
    assert_eq!(clone_stats.num_triangles, 0);
    assert_eq!(clone_stats.size_bytes, size_of::<HeightFieldShape>());
}

// CPP: HeightFieldShapeTests::TestCalculateBitsPerSampleSampleCountNotMultipleOfBlockSize
#[test]
fn test_calculate_bits_per_sample_not_multiple_of_block_size() {
    const MIN_HEIGHT: f32 = 0.0;
    const MAX_HEIGHT: f32 = 10.0;

    // Create height field where the sample count is not a multiple of the block size
    let mut random = Random::default();
    let mut settings = height_settings(20, 8, 8, 0.0);
    for h in &mut settings.height_samples {
        *h = random.range(MIN_HEIGHT, MAX_HEIGHT);
    }

    // Test a small error and an error that allows any height (so that we visit all samples before returning)
    for max_error in [0.05, MAX_HEIGHT - MIN_HEIGHT] {
        // This should not read outside of the height samples
        let bits_per_sample = settings.calculate_bits_per_sample_for_error(max_error);
        assert!(bits_per_sample >= 1);
        assert!(bits_per_sample < HeightFieldShape::MAX_BITS_PER_SAMPLE);

        // Check that the calculated amount of bits is enough to reach the requested accuracy
        settings.bits_per_sample = bits_per_sample;
        let shape = validate_get_position(&settings, max_error);
        assert_eq!(shape.get_sample_count(), 24);
    }
}

/// 20 x 20 samples with a block size of 2, and heights from 0 to 200.
fn non_power_of_2_field() -> Arc<HeightFieldShape> {
    let settings = HeightFieldShapeSettings {
        sample_count: 20,
        block_size: 2,
        min_height_value: 0.0,
        max_height_value: 200.0,
        height_samples: vec![0.0; 20 * 20],
        ..Default::default()
    };
    create(&settings)
}

fn sphere_hits(shape: &Shape, radius: f32, position: Vec3) -> Vec<CollideShapeResult> {
    let sphere = SphereShape::new(radius, None).unwrap().into();
    let mut collector = AllHitCollisionCollector::<CollideShapeResult, _>::default();
    CollisionDispatch::collide_shape_vs_shape(
        &sphere,
        shape,
        Vec3::one(),
        Vec3::one(),
        &Mat44::translation(position),
        &Mat44::identity(),
        SubShapeIDCreator::default(),
        SubShapeIDCreator::default(),
        &CollideShapeSettings::default(),
        &mut collector,
        ShapeFilterArg::default(),
    );
    collector.hits
}

/// Raises a rectangle, and returns a function that tells if a sphere that dips into a cell collides with it.
fn raise(height_field: &Arc<HeightFieldShape>, x: u32, y: u32, size_x: u32, size_y: u32) -> impl Fn(u32, u32) -> bool {
    const COUNT: u32 = 20;
    let raised = vec![100.0; (size_x * size_y) as usize];
    height_field.set_heights(x, y, size_x, size_y, &raised, size_x as isize, 0.996195).unwrap();

    // Heights as the shape quantized them, so the sphere can be placed on the actual surface
    let mut heights = vec![0.0; (COUNT * COUNT) as usize];
    height_field.get_heights(0, 0, COUNT, COUNT, &mut heights, COUNT as isize).unwrap();

    let shape = Shape::HeightField(height_field.clone());
    move |x, y| {
        let at = |x: u32, y: u32| heights[(y * COUNT + x) as usize];
        let top = std_max(std_max(at(x, y), at(x + 1, y)), std_max(at(x, y + 1), at(x + 1, y + 1)));
        // A sphere that dips 0.25 below the highest corner of a cell must collide with that cell.
        // Its bounding box is 1 high, so it only overlaps the range of the node it is really under.
        const RADIUS: f32 = 0.5;
        let position = Vec3::new(x as f32 + 0.5, top + RADIUS - 0.25, y as f32 + 0.5);
        !sphere_hits(&shape, RADIUS, position).is_empty()
    }
}

// CPP: HeightFieldShapeTests::TestSetHeightsNonPowerOf2BlockCount
#[test]
fn test_set_heights_non_power_of_2_block_count() {
    // 20 x 20 samples with a block size of 2 gives 10 blocks per side, which is not a power of 2. The coarser levels of
    // the hierarchy are stored at stride 1 << level, only the most detailed level at stride (num_blocks + 1) / 2.
    const COUNT: u32 = 20;
    let height_field = non_power_of_2_field();

    // Raise a block aligned rectangle in one corner of the height field
    let (sx, sy, cx, cy) = (0, 16, 6, 4);
    let test_cell = raise(&height_field, sx, sy, cx, cy);

    // Every cell that was not raised must still collide
    for y in 0..COUNT - 1 {
        for x in 0..COUNT - 1 {
            // Skip the raised rectangle and the cells that connect to it
            if x < sx + cx && y + 1 >= sy {
                continue;
            }
            assert!(test_cell(x, y), "{x} {y}");
        }
    }

    // And the raised part must collide at its new height
    assert!(test_cell(sx + 1, sy + 1));
}

// CPP: HeightFieldShapeTests::TestSetHeightsOddBlockCountLastBlock
#[test]
fn test_set_heights_odd_block_count_last_block() {
    // Going up the hierarchy 10 blocks become 5 and then 3 blocks, so an edit that touches the last block of a level
    // with an odd number of blocks must also update the last block of the next level.
    const COUNT: u32 = 20;
    let height_field = non_power_of_2_field();

    // Raise the last rows over the full width of the height field
    let sy = 16;
    let test_cell = raise(&height_field, 0, sy, COUNT, 4);

    // Every raised cell must collide at its new height, including those under the last block of each level
    for y in sy..COUNT - 1 {
        for x in 0..COUNT - 1 {
            assert!(test_cell(x, y), "{x} {y}");
        }
    }
}

/// All triangles of the field in the box, taken `batch_size` at a time.
fn triangles_in_box(shape: &Shape, bounds: &AABox, batch_size: usize, limit: usize) -> Vec<[Vec3; 3]> {
    let mut context = shape.get_triangles_start(bounds, Vec3::zero(), Quat::identity(), Vec3::one());
    let mut vertices = vec![Float3::default(); 3 * batch_size];
    let mut triangles = Vec::new();
    loop {
        let count = context.get_triangles_next(batch_size, &mut vertices, None);
        if count == 0 {
            return triangles;
        }
        let to_vec3 = |v: &[Float3; 3]| std::array::from_fn(|i| Vec3::new(v[i].x, v[i].y, v[i].z));
        triangles.extend(vertices[..3 * count].as_chunks::<3>().0.iter().map(to_vec3));
        // Guard against get_triangles_next never finishing
        assert!(triangles.len() <= limit);
    }
}

// CPP: HeightFieldShapeTests::TestFlatHeightFieldNonPowerOf2BlockCount
#[test]
fn test_flat_height_field_non_power_of_2_block_count() {
    // The range block hierarchy is built as if there were 16 blocks per side, the blocks beyond the edge of the height
    // field get an inside-out height range. When the height field is flat, the height range is so small that it is no
    // longer inside-out after dequantizing it, so a query near the far edges must not visit these blocks.
    const COUNT: u32 = 20;
    const MAX_COORDINATE: f32 = (COUNT - 1) as f32;
    const HEIGHT: f32 = 100.0;

    let shape: Shape = Shape::HeightField(create(&height_settings(COUNT, 2, 8, HEIGHT)));

    // Collide spheres along the far edges, they overlap both the last cells and the blocks beyond the height field
    for i in 0..COUNT {
        for position in [
            Vec3::new(MAX_COORDINATE + 0.5, HEIGHT + 0.5, i as f32),
            Vec3::new(i as f32, HEIGHT + 0.5, MAX_COORDINATE + 0.5),
        ] {
            let hits = sphere_hits(&shape, 1.0, position);
            assert!(!hits.is_empty(), "{position:?}");
            for hit in hits {
                let contact = hit.contact_point_on2;
                assert!(contact.get_x() <= MAX_COORDINATE);
                assert!(contact.get_z() <= MAX_COORDINATE);
            }
        }
    }

    // Get the triangles in a box that overlaps the far corner and extends beyond the height field
    let bounds = AABox::new(
        Vec3::new(MAX_COORDINATE - 0.5, HEIGHT - 1.0, MAX_COORDINATE - 0.5),
        Vec3::new(MAX_COORDINATE + 10.0, HEIGHT + 1.0, MAX_COORDINATE + 10.0),
    );
    let triangles = triangles_in_box(&shape, &bounds, MIN_TRIANGLES, 1000);
    assert!(!triangles.is_empty());
    for v in triangles.as_flattened() {
        assert!(v.get_x() <= MAX_COORDINATE);
        assert!(v.get_z() <= MAX_COORDINATE);
    }
}

/// The analytic side of [`SinCosHeightField`].
impl SinCosHeightField {
    fn sample_position(&self, x: u32, y: u32) -> Vec3 {
        let height = Self::height(x, y);
        self.settings.offset + self.settings.scale * Vec3::new(x as f32, height, y as f32)
    }

    /// Triangle 0 is (x, y), (x, y + 1), (x + 1, y + 1) and triangle 1 is (x, y), (x + 1, y + 1), (x + 1, y). `false` if
    /// it has no collision because it touches the hole.
    fn triangle(&self, x: u32, y: u32, triangle: u32) -> ([Vec3; 3], bool) {
        let (x2, y2) = if triangle == 0 { (x, y + 1) } else { (x + 1, y) };
        let mut v = [self.sample_position(x, y), self.sample_position(x2, y2), self.sample_position(x + 1, y + 1)];
        if triangle == 1 {
            v.swap(1, 2); // Keeps the normal pointing up
        }
        (v, !Self::is_hole(x, y) && !Self::is_hole(x2, y2) && !Self::is_hole(x + 1, y + 1))
    }

    /// Calls `f(x, y, triangle, has_collision, centroid, normal)` for all triangles.
    fn for_each_triangle(&self, mut f: impl FnMut(u32, u32, u32, bool, Vec3, Vec3)) {
        for y in 0..self.settings.sample_count - 1 {
            for x in 0..self.settings.sample_count - 1 {
                for t in 0..2 {
                    let ([v0, v1, v2], has_collision) = self.triangle(x, y, t);
                    let centroid = (v0 + v1 + v2) / 3.0;
                    let normal = (v1 - v0).cross(v2 - v0).normalized();
                    assert!(normal.get_y() > 0.0); // Normal should point up
                    f(x, y, t, has_collision, centroid, normal);
                }
            }
        }
    }

    fn check_sub_shape_id(&self, id: SubShapeID, x: u32, y: u32, triangle: u32) {
        assert_eq!(self.shape.get_sub_shape_coordinates(id), (x, y, triangle));
    }

    fn dispatch_shape(&self) -> Shape {
        Shape::HeightField(self.shape.clone())
    }

    /// The hole removes 6 triangles.
    fn check_counts(&self, num_hits: u32, num_misses: u32) {
        assert_eq!(num_misses, 6);
        assert_eq!(num_hits, 2 * (self.settings.sample_count - 1).pow(2) - 6);
    }
}

// CPP: HeightFieldShapeTests::TestHeightFieldCastSphere
#[test]
fn test_height_field_cast_sphere() {
    const RADIUS: f32 = 0.1; // Small enough so that the sphere fits inside a triangle
    const DISTANCE: f32 = 0.5;

    let sphere: Shape = SphereShape::new(RADIUS, None).unwrap().into();

    for sample_count in [32, 33] {
        let height_field = SinCosHeightField::new(sample_count, 2);
        let shape = height_field.dispatch_shape();

        let (mut num_hits, mut num_misses) = (0, 0);
        height_field.for_each_triangle(|x, y, triangle, has_collision, centroid, normal| {
            // Cast the sphere along the normal towards the centroid, it should touch the triangle halfway
            let start = centroid + (RADIUS + DISTANCE) * normal;
            let direction = -2.0 * DISTANCE * normal;
            let shape_cast =
                ShapeCast::from_world_transform(&sphere, Vec3::one(), Mat44::translation(start), direction);
            let mut collector = ClosestHitCollisionCollector::<ShapeCastResult, _>::default();
            CollisionDispatch::cast_shape_vs_shape_world_space(
                &shape_cast,
                &ShapeCastSettings::default(),
                &shape,
                Vec3::one(),
                ShapeFilterArg::default(),
                &Mat44::identity(),
                SubShapeIDCreator::default(),
                SubShapeIDCreator::default(),
                &mut collector,
            );

            if has_collision {
                num_hits += 1;
                let hit = collector.hit.unwrap();
                assert_approx!(hit.fraction, 0.5, 1.0e-5);
                assert_approx!(hit.base.contact_point_on1, centroid, 1.0e-5);
                assert_approx!(hit.base.contact_point_on2, centroid, 1.0e-5);
                assert_approx!(-hit.base.penetration_axis.normalized(), normal, 1.0e-4);
                assert_eq!(hit.base.penetration_depth, 0.0);
                height_field.check_sub_shape_id(hit.base.sub_shape_id2, x, y, triangle);
                assert!(!hit.is_back_face_hit);
            } else {
                // Sphere passes through the hole
                num_misses += 1;
                assert!(collector.hit.is_none());
            }
        });
        height_field.check_counts(num_hits, num_misses);
    }
}

// CPP: HeightFieldShapeTests::TestHeightFieldCastRay
#[test]
fn test_height_field_cast_ray() {
    for sample_count in [32, 33] {
        let height_field = SinCosHeightField::new(sample_count, 2);
        let shape = height_field.dispatch_shape();

        let (mut num_hits, mut num_misses) = (0, 0);
        height_field.for_each_triangle(|x, y, triangle, has_collision, centroid, normal| {
            // Cast a ray along the normal towards the centroid of the triangle, it should hit halfway
            let ray = RayCast { origin: centroid + normal, direction: -2.0 * normal };

            // Cast ray without collector
            let mut hit = RayCastResult::default();
            let had_hit = height_field.shape.cast_ray(&ray, SubShapeIDCreator::default(), &mut hit);
            assert_eq!(had_hit, has_collision);
            if has_collision {
                assert_approx!(hit.fraction, 0.5, 1.0e-5);
            } else {
                assert!(hit.fraction > 1.0);
            }

            // Cast ray with collector
            let mut collector = AllHitCollisionCollector::<RayCastResult, _>::default();
            shape.cast_ray_all(
                &ray,
                &RayCastSettings::default(),
                SubShapeIDCreator::default(),
                &mut collector,
                ShapeFilterArg::default(),
            );
            if !has_collision {
                // Ray passes through the hole
                num_misses += 1;
                assert!(collector.hits.is_empty());
                return;
            }
            num_hits += 1;

            // Check result without collector, and with collector: back faces are ignored by default so we should only
            // hit the front face
            assert_eq!(collector.hits.len(), 1);
            for result in [hit, collector.hits[0]] {
                assert_approx!(result.fraction, 0.5, 1.0e-5);
                height_field.check_sub_shape_id(result.sub_shape_id2, x, y, triangle);
                let hit_pos = ray.get_point_on_ray(result.fraction);
                assert_approx!(hit_pos, centroid, 1.0e-5);
                let surface_normal = height_field.shape.get_surface_normal(result.sub_shape_id2, hit_pos);
                assert_approx!(surface_normal, normal, 1.0e-4);
            }
        });
        height_field.check_counts(num_hits, num_misses);
    }
}

// CPP: HeightFieldShapeTests::TestHeightFieldProjectOntoSurface
#[test]
fn test_height_field_project_onto_surface() {
    for sample_count in [32, 33] {
        let height_field = SinCosHeightField::new(sample_count, 2);

        let (mut num_hits, mut num_misses) = (0, 0);
        height_field.for_each_triangle(|x, y, triangle, has_collision, centroid, _| {
            // Project a point above the centroid onto the surface, it should land on the centroid
            let projected = height_field.shape.project_onto_surface(centroid + Vec3::new(0.0, 10.0, 0.0));
            assert_eq!(projected.is_some(), has_collision);

            if let Some((surface_pos, sub_shape_id)) = projected {
                num_hits += 1;
                assert_approx!(surface_pos, centroid, 1.0e-5);
                height_field.check_sub_shape_id(sub_shape_id, x, y, triangle);
            } else {
                // Point is above the hole
                num_misses += 1;
            }
        });
        height_field.check_counts(num_hits, num_misses);

        // Points outside of the height field should not project
        let settings = &height_field.settings;
        // For 33 samples, this tests the padding that is added internally to round up to a multiple of the block size
        let max_coord = (sample_count - 1) as f32 + 0.5;
        const INSIDE_COORD: f32 = 5.5; // Inside the height field and away from the hole
        for (x, z) in [(-0.5, INSIDE_COORD), (INSIDE_COORD, -0.5), (max_coord, INSIDE_COORD), (INSIDE_COORD, max_coord)]
        {
            let position = settings.offset + settings.scale * Vec3::new(x, 0.0, z);
            assert!(height_field.shape.project_onto_surface(position).is_none());
        }
    }
}

// CPP: HeightFieldShapeTests::TestHeightFieldCollideSoftBodyVertices
#[test]
fn test_height_field_collide_soft_body_vertices() {
    const DISTANCE: f32 = 0.05; // Small enough that the closest point is inside the triangle below the vertex
    const COLLIDING_SHAPE_INDEX: i32 = 3;

    for sample_count in [32, 33] {
        let height_field = SinCosHeightField::new(sample_count, 2);

        // Create a vertex slightly above the centroid of every triangle
        let mut expected = Vec::new();
        let mut vertices = Vec::new();
        height_field.for_each_triangle(|_, _, _, has_collision, centroid, normal| {
            expected.push((has_collision, centroid, normal));
            vertices.push(CollideSoftBodyVertex {
                position: centroid + DISTANCE * normal,
                inv_mass: 1.0,
                collision_plane: Default::default(),
                largest_penetration: -f32::MAX,
                colliding_shape_index: -1,
            });
        });

        let shape = height_field.dispatch_shape();
        shape.collide_soft_body_vertices(Mat44::identity(), Vec3::one(), &mut vertices, COLLIDING_SHAPE_INDEX);

        for (v, &(has_collision, centroid, normal)) in vertices.iter().zip(&expected) {
            // The vertex is always above the surface, so we should find a collision with a negative penetration
            assert_eq!(v.colliding_shape_index, COLLIDING_SHAPE_INDEX);
            assert!(v.largest_penetration < 0.0);
            assert!(v.collision_plane.signed_distance(v.position) > 0.0);

            if has_collision {
                // The vertex should collide with the plane of the triangle below it
                assert_approx!(v.collision_plane.get_normal(), normal, 1.0e-4);
                assert_approx!(v.collision_plane.signed_distance(centroid), 0.0, 1.0e-4);
                assert_approx!(v.largest_penetration, -DISTANCE, 1.0e-4);
            }
        }
    }
}

// CPP: HeightFieldShapeTests::TestHeightFieldGetSupportingFace
#[test]
fn test_height_field_get_supporting_face() {
    for sample_count in [32, 33] {
        let height_field = SinCosHeightField::new(sample_count, 2);
        let shape = height_field.dispatch_shape();

        height_field.for_each_triangle(|x, y, triangle, has_collision, centroid, _| {
            if !has_collision {
                return;
            }

            // Get the sub shape ID of this triangle
            let above = centroid + Vec3::new(0.0, 10.0, 0.0);
            let (_, sub_shape_id) = height_field.shape.project_onto_surface(above).unwrap();
            height_field.check_sub_shape_id(sub_shape_id, x, y, triangle);

            let ([v0, v1, v2], _) = height_field.triangle(x, y, triangle);

            // Get the supporting face in local space
            let mut face = Face::default();
            shape.get_supporting_face(sub_shape_id, Vec3::axis_y(), Vec3::one(), Mat44::identity(), &mut face);
            assert_eq!(face.len(), 3);
            for (actual, expected) in face.iter().zip([v0, v1, v2]) {
                assert_approx!(*actual, expected, 1.0e-5);
            }

            // Get the supporting face with a transform and an inside out scale, the winding order should be reversed
            let scale = Vec3::new(-1.0, 2.0, 3.0);
            let transform = Mat44::rotation_translation(Quat::rotation(Vec3::axis_y(), 0.3), Vec3::new(1.0, 2.0, 3.0));
            let scaled_transform = transform.pre_scaled(scale);
            let mut face = Face::default();
            shape.get_supporting_face(sub_shape_id, Vec3::axis_y(), scale, transform, &mut face);
            assert_eq!(face.len(), 3);
            for (actual, expected) in face.iter().zip([v0, v2, v1]) {
                assert_approx!(*actual, scaled_transform * expected, 1.0e-4);
            }
        });
    }
}

// CPP: HeightFieldShapeTests::TestHeightFieldGetTriangles
#[test]
fn test_height_field_get_triangles() {
    const HALF_EXTENT: f32 = 0.01; // Small enough that the box only overlaps with the quad that contains the centroid

    for sample_count in [32, 33] {
        let height_field = SinCosHeightField::new(sample_count, 2);
        let shape = height_field.dispatch_shape();

        height_field.for_each_triangle(|x, y, triangle, has_collision, centroid, _| {
            // The height field culls at the level of a quad, so we can get both triangles of the quad
            let quad = [0, 1].map(|t| height_field.triangle(x, y, t));

            // Collect triangles in a small box around the centroid
            let half = Vec3::replicate(HALF_EXTENT);
            let bounds = AABox::from_two_points(centroid - half, centroid + half);
            let mut context = shape.get_triangles_start(&bounds, Vec3::zero(), Quat::identity(), Vec3::one());
            let mut vertices = [Float3::default(); 3 * MIN_TRIANGLES];
            let num_triangles = context.get_triangles_next(MIN_TRIANGLES, &mut vertices, None);
            let mut rest = [Float3::default(); 3 * MIN_TRIANGLES];
            assert_eq!(context.get_triangles_next(MIN_TRIANGLES, &mut rest, None), 0);

            // Check that all returned triangles are in this quad
            let mut found = [false; 2];
            for v in vertices[..3 * num_triangles].as_chunks::<3>().0.iter() {
                let matches = (0..2).find(|&t| {
                    let (expected, has_collision) = quad[t];
                    has_collision && (0..3).all(|i| Vec3::new(v[i].x, v[i].y, v[i].z).is_close(expected[i], 1.0e-8))
                });
                let t = matches.expect("a triangle of this quad");
                assert!(!found[t]); // Each triangle should be returned only once
                found[t] = true;
            }

            // When the triangle has collision, it should be returned together with the other triangle of the quad
            if has_collision {
                assert!(found[triangle as usize]);
                assert_eq!(num_triangles, usize::from(quad[0].1) + usize::from(quad[1].1));
            } else {
                assert!(!found[triangle as usize]);
            }
        });
    }
}

// CPP: HeightFieldShapeTests::TestHeightFieldGetTrianglesInBatches
#[test]
fn test_height_field_get_triangles_in_batches() {
    // Block size 2 has up to 8 triangles per block so the batch ends in the middle of a block,
    // block size 8 has up to 128 triangles per block so a single block needs to be returned over multiple batches
    for block_size in [2, 8] {
        for sample_count in [32, 33] {
            let height_field = SinCosHeightField::new(sample_count, block_size);
            let shape = height_field.dispatch_shape();
            let num_quads = sample_count - 1;

            // Different batch sizes so that the output buffer fills up at different positions within a block
            for batch_size in [MIN_TRIANGLES, 33, 47, 100] {
                // Get all triangles in batches and count how often each triangle is returned
                let mut count = vec![0; (2 * num_quads * num_quads) as usize];
                let bounds = shape.get_local_bounds();
                for [v0, v1, v2] in triangles_in_box(&shape, &bounds, batch_size, count.len()) {
                    // Triangle 0 has its centroid at (x + 1/3, y + 2/3) and triangle 1 at (x + 2/3, y + 1/3)
                    let settings = &height_field.settings;
                    let sample = ((v0 + v1 + v2) / 3.0 - settings.offset) / settings.scale;
                    let (x, y) = (sample.get_x() as u32, sample.get_z() as u32);
                    let t = u32::from(sample.get_x() - x as f32 > 0.5);
                    assert!(x < num_quads && y < num_quads);
                    count[(2 * (y * num_quads + x) + t) as usize] += 1;
                }

                // Each triangle that has collision should be returned exactly once
                height_field.for_each_triangle(|x, y, t, has_collision, _, _| {
                    let index = (2 * (y * num_quads + x) + t) as usize;
                    assert_eq!(count[index], u32::from(has_collision), "{block_size} {sample_count} {batch_size}");
                });
            }
        }
    }
}
