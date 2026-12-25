// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
// The scene and the queries of examples/shape_hashes.rs, and the time of rays.

import Foundation

let rotated = Quat(x: 0.6, y: 0, z: 0, w: 0.8)

func testMesh() throws -> Shape {
    var (vertices, indices): ([Vec3], [UInt32]) = ([], [])
    for i in 0..<17 {
        for j in 0..<17 {
            vertices.append(Vec3(x: Float(2 * i - 16), y: Float((7 * i + 5 * j) % 4) * 0.25, z: Float(2 * j - 16)))
            if i < 16 && j < 16 {
                let a = UInt32(i * 17 + j)
                indices += [a, a + 1, a + 17, a + 17, a + 1, a + 18]
            }
        }
    }
    return try Shape.mesh(vertices: vertices, indices: indices)
}

func testShapesOfBodies() throws -> [Shape] {
    let hull = try Shape.convexHull(points: [
        Vec3(x: -0.5), Vec3(x: 0.5), Vec3(y: -0.75), Vec3(y: 0.75), Vec3(z: -0.5), Vec3(z: 0.5),
        Vec3(x: 0.375, y: 0.375, z: 0.375),
    ])
    let box = try Shape.box(halfExtent: Vec3(x: 0.5, y: 0.25, z: 0.375))
    let capsule = try Shape.capsule(halfHeight: 0.5, radius: 0.25)
    let cylinder = try Shape.cylinder(halfHeight: 0.5, radius: 0.25)
    return [
        try Shape.sphere(radius: 0.5),
        box,
        capsule,
        cylinder,
        try Shape.taperedCapsule(halfHeight: 0.5, topRadius: 0.25, bottomRadius: 0.375),
        try Shape.taperedCylinder(halfHeight: 0.5, topRadius: 0.25, bottomRadius: 0.5),
        try Shape.taperedCylinder(halfHeight: 0.5, topRadius: 0, bottomRadius: 0.5),
        hull,
        try Shape.compound(children: [
            ChildShape(shape: Shape.box(halfExtent: Vec3(x: 0.5, y: 0.125, z: 0.125))),
            ChildShape(shape: Shape.sphere(radius: 0.25), position: Vec3(x: 0.5, y: 0.25)),
            ChildShape(shape: cylinder, position: Vec3(x: -0.5), rotation: rotated),
        ]),
        try Shape.scaled(shape: hull, scale: Vec3(x: 1, y: -1.5, z: 0.5)),
        try Shape.moved(shape: capsule, position: Vec3(x: 0.25), rotation: rotated),
        try Shape.offsetCenterOfMass(shape: box, offset: Vec3(y: -0.125)),
    ]
}

func shapeScene(numThreads: UInt32) throws -> World {
    let world = try makeWorld(numThreads: numThreads, floorSize: 50)
    let ground = { (shape: Shape, x: Double) in
        let id = try world.createBody(settings: BodySettings(
            shape: shape, motionType: .static, objectLayer: 0, position: RVec3(x: x, y: 0.5)))
        try world.addBody(id: id, activate: false)
    }
    var samples: [Float] = []
    for z in 0..<16 {
        for x in 0..<16 { samples.append(Float((3 * x + 5 * z) % 4) * 0.25) }
    }
    samples[3 * 16 + 3] = .greatestFiniteMagnitude
    try ground(testMesh(), 0)
    try ground(
        Shape.heightField(
            sampleCount: 16, samples: samples, offset: Vec3(x: -8, z: -8), scale: Vec3(x: 1, y: 1, z: 1)), 30)
    try ground(Shape.plane(normal: Vec3(y: 1), halfExtent: 12), -30)
    let triangle = try world.createBody(settings: BodySettings(
        shape: Shape.triangle(v1: Vec3(x: -2, z: -2), v2: Vec3(x: -2, z: 2), v3: Vec3(x: 2)),
        motionType: .kinematic, objectLayer: 1, position: RVec3(y: 3)))
    try world.addBody(id: triangle)
    try world.setVelocity(id: triangle, linear: Vec3(x: 0.25), angular: Vec3())
    let shapes = try testShapesOfBodies()
    for x in [0.0, 30, -30] {
        for (i, shape) in shapes.enumerated() {
            let (column, row) = (Double(i % 4), Double(i / 4))
            _ = try add(world, shape, RVec3(x: x + column * 3 - 4.5, y: 4 + Double(i) * 0.5, z: row * 3 - 3))
        }
    }
    return world
}

func testRays() -> [(origin: RVec3, direction: Vec3)] {
    (0..<1024).map { i in
        let origin = RVec3(x: Double(i % 32) * 2.5 - 38.75, y: 20, z: Double(i / 32) * 0.5 - 7.75)
        return (origin: origin, direction: Vec3(x: 1, y: -30, z: 0.5))
    }
}

/// FNV-1a of numbers.
struct Hash {
    var value: UInt64 = 0xcbf2_9ce4_8422_2325

    mutating func add<T: BitwiseCopyable>(_ numbers: T...) {
        for number in numbers {
            withUnsafeBytes(of: number) { for byte in $0 { value = (value ^ UInt64(byte)) &* 0x100_0000_01b3 } }
        }
    }

    mutating func add(_ hits: [ShapeHit]) {
        for hit in hits {
            add(UInt32(truncatingIfNeeded: hit.id), hit.subShape, hit.querySubShape)
            add(hit.fraction, hit.penetrationDepth)
            add(hit.point.x, hit.point.y, hit.point.z)
        }
    }
}

func testShapes() throws {
    for numThreads: UInt32 in [1, 4] {
        let world = try shapeScene(numThreads: numThreads)
        try world.optimizeBroadPhase()
        for _ in 0..<600 {
            try world.step(deltaTime: 1.0 / 60.0)
        }
        var (rays, casts) = (Hash(), Hash())
        let hits = try world.castRays(testRays())
        for (hit, ray) in zip(hits, testRays()) {
            let hit = hit ?? RayEntry(id: 0, subShape: 0, fraction: 0, normal: Vec3())
            rays.add(UInt32(truncatingIfNeeded: hit.id), hit.subShape)
            rays.add(hit.fraction, hit.normal.x, hit.normal.y, hit.normal.z)
            let one = try world.castRay(origin: ray.origin, direction: ray.direction)
            check((one?.id ?? 0) == hit.id && (one?.fraction ?? 0) == hit.fraction, "castRays and castRay")
        }
        let shape = try testShapesOfBodies()[8]
        for i in 0..<64 {
            let place = { (y: Double) in RVec3(x: Double(i) * 1.25 - 39.375, y: y, z: Double(i % 8) * 1.5 - 5.25) }
            let cast = try world.castShapeAll(
                shape: shape, position: place(10), direction: Vec3(y: -12), rotation: rotated)
            let first = try world.castShape(shape: shape, position: place(10), direction: Vec3(y: -12), rotation: rotated)
            check(cast.first == first, "castShape and castShapeAll")
            casts.add(cast)
            casts.add(try world.collideShape(shape: shape, position: place(1), rotation: rotated, maxDistance: 0.25))
            for hit in try world.collidePoint(point: place(0.875)) {
                casts.add(UInt32(truncatingIfNeeded: hit.id), hit.subShape)
            }
        }
        for result in ["shapes=\(try world.stateHash())", "rays=\(rays.value)", "casts=\(casts.value)"] {
            print("Swift, \(numThreads) threads: \(result)")
            check(CommandLine.arguments.contains(result), "Rust has another hash: \(CommandLine.arguments.dropFirst())")
        }

        guard let body = hits.compactMap({ $0 }).first else { return check(false, "no hits") }
        let (origin, direction) = (testRays()[0].origin, testRays()[0].direction)
        let filter = QueryFilter(objectLayers: [0], ignoredBodies: [body.id])
        check(try world.castRay(origin: origin, direction: direction, filter: filter)?.id != body.id, "the filter")
        isInvalid("a layer") { _ = try world.castRay(origin: origin, direction: direction, filter: QueryFilter(objectLayers: [2])) }
        isInvalid("a wrong length") { _ = try world.castRays(rays: Data(count: 25)) }
        isInvalid("a wrong length to read") { _ = try readRayHits(Data(count: 27)) }
    }
    let mesh = try testMesh()
    let saved = try mesh.save()
    check(try Shape.load(data: saved).save() == saved, "save and load")
    isInvalid("damaged") { _ = try Shape.load(data: saved.dropLast()) }
    isInvalid("an index") { _ = try Shape.mesh(vertices: [Vec3(), Vec3(x: 1), Vec3(y: 1)], indices: [0, 1, 3]) }
    isInvalid("a dynamic mesh") { _ = try add(makeWorld(numThreads: 1, floorSize: 10), mesh, RVec3()) }
}

/// Only prints: the times depend on the machine.
func printRayTimes() throws {
    let world = try shapeScene(numThreads: 1)
    try world.optimizeBroadPhase()
    for _ in 0..<600 {
        try world.step(deltaTime: 1.0 / 60.0)
    }
    let rays = Array(testRays().prefix(1000))
    let line = { (name: String, time: Double) in print("Time of 1000 rays in us: \(name) \((time * 10).rounded() / 10)") }
    line("castRays", try time { check(try world.castRays(rays).count == 1000, "rays") })
    var data = Data()
    let isSingle = try positionSize() == 4
    for (o, d) in rays {
        for x: Double in [o.x, o.y, o.z] {
            if isSingle { withUnsafeBytes(of: Float(x)) { data.append(contentsOf: $0) } } else { withUnsafeBytes(of: x) { data.append(contentsOf: $0) } }
        }
        for x: Float in [d.x, d.y, d.z] { withUnsafeBytes(of: x) { data.append(contentsOf: $0) } }
    }
    line("castRays, only the bytes", try time { _ = try world.castRays(rays: data) })
    line("1000 castRay", try time { for ray in rays { _ = try world.castRay(origin: ray.origin, direction: ray.direction) } })
}
