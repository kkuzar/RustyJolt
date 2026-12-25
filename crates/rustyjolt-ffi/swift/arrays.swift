// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
// The arrays of `World` as Swift values. Copy this file into your project, next to the generated rustyjolt.swift.

import Foundation

/// What a body is doing.
public struct BodyEntry: Sendable, Equatable {
    public var id: UInt64
    public var isActive: Bool
    public var isAdded: Bool
    public var position: RVec3
    public var rotation: Quat
    public var linearVelocity: Vec3
    public var angularVelocity: Vec3
}

/// Reads numbers from bytes without a pointer that can be wrong: `loadUnaligned` checks the range.
private struct ArrayReader {
    let bytes: UnsafeRawBufferPointer
    let positionSize: Int
    var offset = 0

    mutating func next<T: BitwiseCopyable>(_: T.Type) -> T {
        defer { offset += MemoryLayout<T>.size }
        return bytes.loadUnaligned(fromByteOffset: offset, as: T.self)
    }

    mutating func real() -> Double {
        positionSize == 4 ? Double(next(Float.self)) : next(Double.self)
    }

    mutating func vec3() -> Vec3 {
        Vec3(x: next(Float.self), y: next(Float.self), z: next(Float.self))
    }

    mutating func body() -> BodyEntry {
        let id = next(UInt64.self)
        let flags = next(UInt32.self)
        return BodyEntry(
            id: id, isActive: flags & 1 != 0, isAdded: flags & 2 != 0,
            position: RVec3(x: real(), y: real(), z: real()),
            rotation: Quat(x: next(Float.self), y: next(Float.self), z: next(Float.self), w: next(Float.self)),
            linearVelocity: vec3(), angularVelocity: vec3())
    }
}

/// Where a ray of `World.castRays` hits a body.
public struct RayEntry: Sendable, Equatable {
    public var id: UInt64
    public var subShape: UInt32
    public var fraction: Float
    public var normal: Vec3
}

private struct ArrayWriter {
    var data = Data()

    mutating func add<T: BitwiseCopyable>(_ values: T...) {
        for value in values {
            withUnsafeBytes(of: value) { data.append(contentsOf: $0) }
        }
    }

    mutating func add(_ v: Vec3) {
        add(v.x, v.y, v.z)
    }

    mutating func add(_ p: RVec3, isSingle: Bool) {
        if isSingle { add(Float(p.x), Float(p.y), Float(p.z)) } else { add(p.x, p.y, p.z) }
    }

    init() {}

    init(_ transforms: [(id: UInt64, position: RVec3, rotation: Quat)]) throws {
        let isSingle = try positionSize() == 4
        for (id, p, q) in transforms {
            add(id)
            add(p, isSingle: isSingle)
            add(q.x, q.y, q.z, q.w)
        }
    }

    init(_ vertices: [Vec3]) {
        data.reserveCapacity(vertices.count * 12)
        for vertex in vertices { add(vertex) }
    }
}

/// Reads the bytes of `World.activeBodies()` and `World.bodies(ids:)`.
public func readBodies(_ data: Data) throws -> [BodyEntry] {
    let positionSize = Int(try positionSize())
    let size = 52 + 3 * positionSize
    guard data.count % size == 0 else { throw JoltError.InvalidArgument(text: "the length is not a multiple of \(size)") }
    return data.withUnsafeBytes { bytes in
        var reader = ArrayReader(bytes: bytes, positionSize: positionSize)
        return (0..<data.count / size).map { _ in reader.body() }
    }
}

/// Reads the bytes of `World.castRays(rays:)`: `nil` for a ray without a hit.
public func readRayHits(_ data: Data) throws -> [RayEntry?] {
    guard data.count % 28 == 0 else { throw JoltError.InvalidArgument(text: "the length is not a multiple of 28") }
    return data.withUnsafeBytes { bytes in
        var reader = ArrayReader(bytes: bytes, positionSize: 4)
        return (0..<data.count / 28).map { _ in
            let hit = RayEntry(
                id: reader.next(UInt64.self), subShape: reader.next(UInt32.self), fraction: reader.next(Float.self),
                normal: reader.vec3())
            return hit.id == 0 ? nil : hit
        }
    }
}

extension Shape {
    /// Three indices for each triangle, counter clockwise when you look at its front.
    public static func mesh(vertices: [Vec3], indices: [UInt32]) throws -> Shape {
        try mesh(vertices: ArrayWriter(vertices).data, indices: indices.withUnsafeBytes { Data($0) })
    }

    public static func convexHull(points: [Vec3], maxConvexRadius: Float = 0.05) throws -> Shape {
        try convexHull(points: ArrayWriter(points).data, maxConvexRadius: maxConvexRadius)
    }

    /// `.greatestFiniteMagnitude` is a hole.
    public static func heightField(sampleCount: UInt32, samples: [Float], offset: Vec3, scale: Vec3) throws -> Shape {
        let samples = samples.withUnsafeBytes { Data($0) }
        return try heightField(sampleCount: sampleCount, samples: samples, offset: offset, scale: scale)
    }
}

/// A vertex of a soft body. Both values are relative to the position and rotation of the body.
public struct SoftBodyVertex: Sendable, Equatable {
    public var position: Vec3
    public var velocity: Vec3
}

extension SoftBodySharedSettings {
    /// A vertex with a mass of 0 is pinned. Three indices for each face, and a compliance after the indices of an edge or a
    /// volume.
    public convenience init(
        vertices: [(position: Vec3, mass: Float)], faces: [UInt32] = [],
        edges: [(UInt32, UInt32, compliance: Float)] = [],
        volumes: [(UInt32, UInt32, UInt32, UInt32, compliance: Float)] = [], constraints: FaceConstraints? = nil
    ) throws {
        var (vertexWriter, edgeWriter, volumeWriter) = (ArrayWriter(), ArrayWriter(), ArrayWriter())
        for (position, mass) in vertices {
            vertexWriter.add(position)
            vertexWriter.add(mass)
        }
        for (a, b, compliance) in edges {
            edgeWriter.add(a, b)
            edgeWriter.add(compliance)
        }
        for (a, b, c, d, compliance) in volumes {
            volumeWriter.add(a, b, c, d)
            volumeWriter.add(compliance)
        }
        try self.init(
            vertices: vertexWriter.data, faces: faces.withUnsafeBytes { Data($0) }, edges: edgeWriter.data,
            volumes: volumeWriter.data, constraints: constraints)
    }
}

extension World {
    public func softBodyVertexEntries(id: UInt64) throws -> [SoftBodyVertex] {
        let data = try softBodyVertices(id: id)
        return data.withUnsafeBytes { bytes in
            var reader = ArrayReader(bytes: bytes, positionSize: 4)
            return (0..<data.count / 24).map { _ in SoftBodyVertex(position: reader.vec3(), velocity: reader.vec3()) }
        }
    }

    public func setSoftBodyVertices(id: UInt64, vertices: [SoftBodyVertex], activate: Bool = true) throws {
        let vertices = ArrayWriter(vertices.flatMap { [$0.position, $0.velocity] }).data
        try setSoftBodyVertices(id: id, vertices: vertices, activate: activate)
    }

    public func setSoftBodyMasses(id: UInt64, masses: [Float], activate: Bool = true) throws {
        try setSoftBodyMasses(id: id, masses: masses.withUnsafeBytes { Data($0) }, activate: activate)
    }

    /// The first hit of each ray, in the order of the rays.
    public func castRays(_ rays: [(origin: RVec3, direction: Vec3)], filter: QueryFilter? = nil) throws -> [RayEntry?] {
        let isSingle = try positionSize() == 4
        var writer = ArrayWriter()
        writer.data.reserveCapacity(rays.count * 36)
        for (origin, direction) in rays {
            writer.add(origin, isSingle: isSingle)
            writer.add(direction)
        }
        return try readRayHits(castRays(rays: writer.data, filter: filter))
    }

    /// The bodies that move, in the order of their IDs.
    public func activeBodyEntries() throws -> [BodyEntry] {
        try readBodies(activeBodies())
    }

    public func bodyEntries(ids: [UInt64]) throws -> [BodyEntry] {
        try readBodies(bodies(ids: ids.withUnsafeBytes { Data($0) }))
    }

    public func setTransforms(
        _ transforms: [(id: UInt64, position: RVec3, rotation: Quat)], activate: Bool = true
    ) throws {
        try setTransforms(transforms: ArrayWriter(transforms).data, activate: activate)
    }

    public func moveKinematic(
        _ transforms: [(id: UInt64, position: RVec3, rotation: Quat)], deltaTime: Float
    ) throws {
        try moveKinematic(transforms: ArrayWriter(transforms).data, deltaTime: deltaTime)
    }

    public func setVelocities(_ velocities: [(id: UInt64, linear: Vec3, angular: Vec3)]) throws {
        var writer = ArrayWriter()
        for (id, linear, angular) in velocities {
            writer.add(id)
            writer.add(linear)
            writer.add(angular)
        }
        try setVelocities(velocities: writer.data)
    }

    public func addForces(_ forces: [(id: UInt64, force: Vec3)]) throws {
        var writer = ArrayWriter()
        for (id, force) in forces {
            writer.add(id)
            writer.add(force)
        }
        try addForces(forces: writer.data)
    }
}
