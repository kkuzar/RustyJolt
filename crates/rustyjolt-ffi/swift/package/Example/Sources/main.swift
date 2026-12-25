// RustyJolt (https://github.com/kkuzar/RustyJolt)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// A ball falls on a floor: swift run

import RustyJolt

// Layer 0 is for bodies that never move, and layer 1 for the others
let world = try World(settings: WorldSettings(
    broadPhaseLayers: [0, 1],
    collidingLayers: [LayerPair(layer1: 0, layer2: 1), LayerPair(layer1: 1, layer2: 1)]))
let floor = try world.createBody(settings: BodySettings(
    shape: Shape.box(halfExtent: Vec3(x: 10, y: 1, z: 10)),
    motionType: .static, objectLayer: 0, position: RVec3(y: -1)))
try world.addBody(id: floor, activate: false)
let ball = try world.createBody(settings: BodySettings(
    shape: Shape.sphere(radius: 0.5),
    motionType: .dynamic, objectLayer: 1, position: RVec3(y: 5), restitution: 0.5))
try world.addBody(id: ball)

for step in 1...180 {
    try world.step(deltaTime: 1.0 / 60.0)
    if step % 15 == 0 {
        print("\(Double(step) / 60) s: \(try world.bodyState(id: ball).position.y) m")
    }
}
