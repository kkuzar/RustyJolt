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

    init() {}

    init(_ transforms: [(id: UInt64, position: RVec3, rotation: Quat)]) throws {
        let isSingle = try positionSize() == 4
        for (id, p, q) in transforms {
            add(id)
            if isSingle { add(Float(p.x), Float(p.y), Float(p.z)) } else { add(p.x, p.y, p.z) }
            add(q.x, q.y, q.z, q.w)
        }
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

extension World {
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
