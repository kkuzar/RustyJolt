// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// The scenes of examples/scene_hashes.rs in Swift. The arguments are the hashes of Rust: `helloWorld=1 pile=2 constraints=3`....

import Foundation

func check(_ isTrue: Bool, _ text: String) {
    if !isTrue {
        print("FAILED: \(text)")
        exit(1)
    }
}

func isInvalid(_ text: String, _ body: () throws -> Void) {
    do {
        try body()
        check(false, "\(text): no error")
    } catch JoltError.InvalidArgument {
    } catch {
        check(false, "\(text): \(error)")
    }
}

func makeWorld(numThreads: UInt32, floorSize: Float) throws -> World {
    let world = try World(settings: WorldSettings(
        broadPhaseLayers: [0, 1],
        collidingLayers: [LayerPair(layer1: 0, layer2: 1), LayerPair(layer1: 1, layer2: 1)],
        numThreads: numThreads, maxBodies: 1024, maxBodyPairs: 4096, maxContactConstraints: 4096))
    let floor = try world.createBody(settings: BodySettings(
        shape: Shape.box(halfExtent: Vec3(x: floorSize, y: 1, z: floorSize)),
        motionType: .static, objectLayer: 0, position: RVec3(y: -1)))
    try world.addBody(id: floor, activate: false)
    return world
}

func add(_ world: World, _ shape: Shape, _ position: RVec3) throws -> UInt64 {
    let id = try world.createBody(settings: BodySettings(
        shape: shape, motionType: .dynamic, objectLayer: 1, position: position))
    try world.addBody(id: id)
    return id
}

func helloWorld(numThreads: UInt32) throws -> World {
    let world = try makeWorld(numThreads: numThreads, floorSize: 100)
    let sphere = try add(world, Shape.sphere(radius: 0.5), RVec3(y: 2))
    try world.setVelocity(id: sphere, linear: Vec3(y: -5), angular: Vec3())
    return world
}

func pile(numThreads: UInt32) throws -> World {
    let world = try makeWorld(numThreads: numThreads, floorSize: 50)
    let shapes = [
        try Shape.sphere(radius: 0.5),
        try Shape.box(halfExtent: Vec3(x: 0.5, y: 0.25, z: 0.375)),
        try Shape.capsule(halfHeight: 0.5, radius: 0.25),
    ]
    var last: UInt64 = 0
    for i in 0..<250 {
        let (x, y, z) = (Double(i % 5), i / 25, Double(i / 5 % 5))
        let position = RVec3(x: x + 0.125 * Double(y % 3), y: 1 + 1.5 * Double(y), z: z)
        last = try add(world, shapes[i % 3], position)
    }
    try world.addImpulse(id: last, impulse: Vec3(x: 1000, z: -500))
    return world
}

func constraints(numThreads: UInt32) throws -> World {
    try makeConstraints(numThreads: numThreads).0
}

let scenes = [("helloWorld", helloWorld), ("pile", pile), ("constraints", constraints), ("vehicles", vehicles),
    ("ragdolls", ragdolls)]
// The hash of `testArrays`, the three of `testShapes` and the two of `testCharacters` and `testSoftBodies` have no entry in `scenes`
check(CommandLine.arguments.count == scenes.count + 9, "give the hashes of all scenes")
for (name, scene) in scenes {
    for numThreads: UInt32 in [1, 4] {
        let world = try scene(numThreads)
        try world.optimizeBroadPhase()
        for _ in 0..<600 {
            try world.step(deltaTime: 1.0 / 60.0)
        }
        let result = "\(name)=\(try world.stateHash())"
        print("Swift, \(numThreads) threads: \(result)")
        check(CommandLine.arguments.contains(result), "Rust has another hash: \(CommandLine.arguments.dropFirst())")
    }
}

try testShapes()
try testCharacters()
try testSoftBodies()
try testArrays()
try testEvents()
try testListener()
try testConstraints()
try testVehicles()
try testRagdolls()
try printTimes()
try printRayTimes()

// Wrong input
let world = try makeWorld(numThreads: 2, floorSize: 10)
let sphere = try Shape.sphere(radius: 0.5)
let id = try add(world, sphere, RVec3(y: 2))
isInvalid("step") { try world.step(deltaTime: .nan) }
isInvalid("no steps") { try world.step(deltaTime: 0.01, collisionSteps: 0) }
isInvalid("radius") { _ = try Shape.sphere(radius: -1) }
isInvalid("world") { _ = try World(settings: WorldSettings(broadPhaseLayers: [], collidingLayers: [])) }
isInvalid("added twice") { try world.addBody(id: id) }
isInvalid("destroyed too early") { try world.destroyBody(id: id) }
try world.removeBody(id: id)
try world.destroyBody(id: id)
do {
    _ = try world.bodyState(id: id)
    check(false, "an old ID gives no error")
} catch JoltError.NoSuchBody {}

// Several threads of Swift use one world
DispatchQueue.concurrentPerform(iterations: 4) { i in
    do {
        for _ in 0..<50 {
            let id = try add(world, sphere, RVec3(x: Double(i), y: 2))
            try world.step(deltaTime: 1.0 / 60.0)
            _ = try world.bodyState(id: id)
            try world.removeBody(id: id)
            try world.destroyBody(id: id)
        }
    } catch {
        check(false, "threads: \(error)")
    }
}
print("Swift: all passed")
