// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
// The scene of examples/soft_body_hashes.rs.

import Foundation

/// A square of `n * n` vertices in the plane of X and Z. The masses are for the first vertex and for the others.
func grid(_ n: Int, spacing: Float, firstMass: Float, mass: Float, constraints: FaceConstraints) throws
    -> SoftBodySharedSettings
{
    let place = { (i: Int) -> Float in spacing * (Float(i) - 0.5 * Float(n - 1)) }
    var (vertices, faces): ([(Vec3, Float)], [UInt32]) = ([], [])
    for z in 0..<n {
        for x in 0..<n {
            vertices.append((Vec3(x: place(x), z: place(z)), x + z == 0 ? firstMass : mass))
            if x < n - 1 && z < n - 1 {
                let i = UInt32(z * n + x)
                let below = i + UInt32(n)
                faces += [i, below, below + 1, i, below + 1, i + 1]
            }
        }
    }
    return try SoftBodySharedSettings(vertices: vertices, faces: faces, constraints: constraints)
}

func addSoftBodies(_ world: World) throws -> [UInt64] {
    let cloth = try grid(
        25, spacing: 0.125, firstMass: 0.125, mass: 0.125,
        constraints: FaceConstraints(
            compliance: 1e-5, shearCompliance: 1e-4, bendType: .distance, bendCompliance: 1e-3,
            longRangeAttachment: .none))
    let flag = try grid(
        10, spacing: 0.25, firstMass: 0, mass: 0.25,
        constraints: FaceConstraints(
            compliance: 2e-4, shearCompliance: 1e-4, bendType: .dihedral, bendCompliance: 1e-3,
            longRangeAttachment: .alongEdges, longRangeFactor: 1.0625))

    var corners: [(Vec3, Float)] = []
    for i in 0..<8 {
        corners.append((Vec3(x: Float(i & 1) - 0.5, y: Float(i >> 1 & 1) - 0.5, z: Float(i >> 2) - 0.5), 1))
    }
    let squares: [[UInt32]] = [[0, 4, 6, 2], [1, 3, 7, 5], [0, 1, 5, 4], [2, 6, 7, 3], [0, 2, 3, 1], [4, 5, 7, 6]]
    let ball = try SoftBodySharedSettings(
        vertices: corners, faces: squares.flatMap { [$0[0], $0[1], $0[2], $0[0], $0[2], $0[3]] },
        constraints: FaceConstraints(
            compliance: 1e-4, shearCompliance: 1e-4, bendType: .none, longRangeAttachment: .none))

    let rope = try SoftBodySharedSettings(
        vertices: (0..<12).map { (Vec3(x: 0.25 * Float($0)), $0 == 0 ? 0 : 0.5) },
        edges: (0..<11).map { ($0, $0 + 1, 1e-5) })
    let tetrahedron = try SoftBodySharedSettings(
        vertices: [(Vec3(), 1), (Vec3(x: 1), 1), (Vec3(y: 1), 1), (Vec3(z: 1), 1)],
        edges: [(0, 1, 1e-3), (0, 2, 1e-3), (0, 3, 1e-3)], volumes: [(0, 1, 2, 3, 1e-4)])

    let all = [
        SoftBodySettings(
            shared: cloth, objectLayer: 1, position: RVec3(y: 2.5), linearDamping: 0.25, friction: 0.5,
            vertexRadius: 0.03),
        SoftBodySettings(
            shared: flag, objectLayer: 1, position: RVec3(x: 6, y: 4), rotation: Quat(x: 0.6, y: 0, z: 0, w: 0.8),
            allowSleeping: false, userData: 7),
        SoftBodySettings(
            shared: ball, objectLayer: 1, position: RVec3(x: -5, y: 2), numIterations: 8, restitution: 0.5,
            pressure: 250),
        SoftBodySettings(
            shared: try SoftBodySharedSettings.cube(gridSize: 4, gridSpacing: 0.25), objectLayer: 1,
            position: RVec3(x: -5, y: 4, z: 0.25), gravityFactor: 1.25, facesDoubleSided: true),
        SoftBodySettings(shared: rope, objectLayer: 1, position: RVec3(y: 4, z: 5)),
        SoftBodySettings(shared: tetrahedron, objectLayer: 1, position: RVec3(x: -10, y: 2)),
    ]
    return try all.map { settings in
        let id = try world.createSoftBody(settings: settings)
        try world.addBody(id: id)
        return id
    }
}

func testSoftBodies() throws {
    for numThreads: UInt32 in [1, 4] {
        let world = try makeWorld(numThreads: numThreads, floorSize: 50)
        let sphere = try world.createBody(settings: BodySettings(
            shape: Shape.sphere(radius: 1), motionType: .static, objectLayer: 0, position: RVec3(y: 1)))
        try world.addBody(id: sphere, activate: false)
        let ids = try addSoftBodies(world)
        try world.optimizeBroadPhase()

        // FNV-1a
        var hash: UInt64 = 0xcbf2_9ce4_8422_2325
        for step in 0..<300 {
            if step == 100 {
                try world.setSoftBodyMasses(id: ids[1], masses: [Float](repeating: 0.25, count: 100))
            }
            if step == 150 {
                var vertices = try world.softBodyVertexEntries(id: ids[0])
                for i in vertices.indices { vertices[i].velocity.y += 4 }
                try world.setSoftBodyVertices(id: ids[0], vertices: vertices)
            }
            if step == 200 {
                try world.setSoftBodyPressure(id: ids[2], pressure: 100)
            }
            try world.step(deltaTime: 1.0 / 60.0)
            if step % 10 == 9 {
                for id in ids {
                    for byte in try world.softBodyVertices(id: id) { hash = (hash ^ UInt64(byte)) &* 0x100_0000_01b3 }
                }
            }
        }
        for result in ["softBodies=\(try world.stateHash())", "vertices=\(hash)"] {
            print("Swift, \(numThreads) threads: \(result)")
            check(CommandLine.arguments.contains(result), "Rust has another hash: \(CommandLine.arguments.dropFirst())")
        }
        check(try world.activeSoftBodies().contains(ids[1]), "activeSoftBodies")
        isInvalid("a rigid body") { _ = try world.softBodyVertices(id: sphere) }
        isInvalid("a wrong number of masses") { try world.setSoftBodyMasses(id: ids[1], masses: [1]) }
    }
    isInvalid("an edge without a length") {
        _ = try SoftBodySharedSettings(vertices: [(Vec3(), 1), (Vec3(), 1)], edges: [(0, 1, 0)])
    }
}
