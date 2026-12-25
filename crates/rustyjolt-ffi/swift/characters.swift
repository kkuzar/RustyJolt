// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
// The scene of examples/character_hashes.rs.

import Foundation

/// A capsule with its bottom at 0.
func standing(_ halfHeight: Float) throws -> Shape {
    let capsule = try Shape.capsule(halfHeight: halfHeight, radius: 0.3)
    return try Shape.moved(shape: capsule, position: Vec3(y: halfHeight + 0.3))
}

func addStairsAndBodies(_ world: World) throws {
    for i in 0..<12 {
        let height = 0.125 * Float(i < 6 ? i + 1 : 12 - i)
        let step = try world.createBody(settings: BodySettings(
            shape: Shape.box(halfExtent: Vec3(x: 0.25, y: height, z: 2)), motionType: .static, objectLayer: 0,
            position: RVec3(x: 2.25 + 0.5 * Double(i), y: Double(height))))
        try world.addBody(id: step, activate: false)
    }
    let corners: [(Float, Float)] = [(-10, -5), (-10, 10), (18, -5), (18, 10)]
    let vertices = corners.map { Vec3(x: $0.0, y: 0.015625, z: $0.1) }
    let mesh = try world.createBody(settings: BodySettings(
        shape: Shape.mesh(vertices: vertices, indices: [0, 1, 2, 2, 1, 3]), motionType: .static, objectLayer: 0))
    try world.addBody(id: mesh, activate: false)
    let box = try Shape.box(halfExtent: Vec3(x: 0.5, y: 0.5, z: 0.5))
    let heavy = try world.createBody(settings: BodySettings(
        shape: box, motionType: .dynamic, objectLayer: 1, position: RVec3(x: 3, y: 0.5, z: 4.25), mass: 20,
        linearDamping: 0.5, angularDamping: 1, freedom: Freedom(turnX: false, turnZ: false)))
    try world.addBody(id: heavy)
    let light = try world.createBody(settings: BodySettings(
        shape: box, motionType: .dynamic, objectLayer: 1, position: RVec3(x: 10, y: 0.5, z: 0.25), mass: 20,
        linearDamping: 0.5, angularDamping: 1))
    try world.addBody(id: light)
    _ = try add(world, Shape.sphere(radius: 0.125), RVec3(x: 1, y: 0.15625, z: 0.125))
    let plate = try Shape.box(halfExtent: Vec3(x: 0.125, y: 0.0625, z: 0.5))
    _ = try add(world, plate, RVec3(x: 9, y: 0.09375, z: 0.125))
    let ball = try world.createBody(settings: BodySettings(
        shape: Shape.sphere(radius: 0.1), motionType: .dynamic, objectLayer: 1, position: RVec3(y: 1, z: 20),
        linearVelocity: Vec3(x: 10, z: -100), restitution: 0.5, linearCast: true, enhancedInternalEdgeRemoval: true))
    try world.addBody(id: ball)
}

func testCharacters() throws {
    for numThreads: UInt32 in [1, 4] {
        let world = try makeWorld(numThreads: numThreads, floorSize: 50)
        try addStairsAndBodies(world)
        let first = try CharacterVirtual(world: world, settings: CharacterVirtualSettings(
            base: CharacterBaseSettings(shape: standing(0.5), objectLayer: 1, supportHeight: 0.1),
            maxStrength: 500, innerBodyLayer: 1))
        let second = try CharacterVirtual(world: world, settings: CharacterVirtualSettings(
            base: CharacterBaseSettings(
                shape: standing(0.5), objectLayer: 1, position: RVec3(x: 9, y: 0.15625, z: 0.125), enhancedInternalEdgeRemoval: true),
            mass: 90, padding: 0.03, predictiveContactDistance: 0.15, penetrationRecoverySpeed: 0.75))
        let pusher = try Character(world: world, settings: CharacterSettings(
            base: CharacterBaseSettings(
                shape: standing(0.5), objectLayer: 1, position: RVec3(z: 4), enhancedInternalEdgeRemoval: true),
            mass: 60, friction: 0.5, gravityFactor: 1.25))
        try world.optimizeBroadPhase()

        let update = ExtendedUpdateSettings(maxAngleToStep: 1.25, stepDownExtra: 0.125)
        var hash = Hash()
        var highest = 0.0
        var isPusherOnGround = false
        for step in 0..<400 {
            for (walker, speed) in [(first, Float(3)), (second, Float(-2.5))] {
                let state = try walker.state()
                let y = state.ground.state == .onGround ? 0 : state.linearVelocity.y
                try walker.setLinearVelocity(velocity: Vec3(x: speed, y: y - 0.1635))
                try walker.extendedUpdate(deltaTime: 1.0 / 60.0, settings: update)
                if step == 200 {
                    check(try walker.setShape(shape: standing(0.2)), "setShape")
                }
                hash.add(try walker.stateHash())
                highest = max(highest, try walker.state().position.y)
            }
            let id = try pusher.bodyId()
            if isPusherOnGround {
                let y = try world.bodyState(id: id).linearVelocity.y
                try world.setVelocity(id: id, linear: Vec3(x: 2, y: y), angular: Vec3())
            }
            try world.step(deltaTime: 1.0 / 60.0)
            let ground = try pusher.updateGround()
            isPusherOnGround = ground.state == .onGround
            hash.add(ground.normal.x, ground.normal.y, ground.normal.z)
        }
        check(highest > 1.4, "no character is on the stairs: \(highest)")
        for result in ["characters=\(try world.stateHash())", "walk=\(hash.value)"] {
            print("Swift, \(numThreads) threads: \(result)")
            check(CommandLine.arguments.contains(result), "Rust has another hash: \(CommandLine.arguments.dropFirst())")
        }
        check(try first.contacts().contains { $0.body != nil }, "contacts")
        isInvalid("a wrong time") { try first.update(deltaTime: -1) }
        try first.setRotation(rotation: Quat(x: 0, y: 1, z: 0, w: 0))
        guard let inner = try first.innerBodyId() else { return check(false, "no inner body") }
        try second.setIgnoredBodies(ids: [inner])
        isInvalid("the body of a character") { try world.removeBody(id: inner) }
    }

    // The body goes with the character
    let world = try makeWorld(numThreads: 1, floorSize: 10)
    let hash = try world.stateHash()
    do {
        let settings = try CharacterSettings(base: CharacterBaseSettings(shape: standing(0.5), objectLayer: 1))
        let character = try Character(world: world, settings: settings)
        check(try world.bodyState(id: character.bodyId()).isAdded, "the body of a character")
    }
    check(try world.stateHash() == hash, "the body is still there")
}
