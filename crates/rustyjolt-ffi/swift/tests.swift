// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
// The tests of the arrays, the events and the contact listener, and their times.

import Foundation
import Synchronization

func testArrays() throws {
    for numThreads: UInt32 in [1, 4] {
        let world = try pile(numThreads: numThreads)
        try world.optimizeBroadPhase()
        for _ in 0..<100 {
            try world.step(deltaTime: 1.0 / 60.0)
        }
        // FNV-1a, without the upper half of the IDs: the number of the world
        let data = try world.activeBodies()
        let size = 52 + 3 * Int(try positionSize())
        var hash: UInt64 = 0xcbf2_9ce4_8422_2325
        for (i, byte) in data.enumerated() where !(4..<8).contains(i % size) {
            hash = (hash ^ UInt64(byte)) &* 0x100_0000_01b3
        }
        let result = "activeBodies=\(hash)"
        print("Swift, \(numThreads) threads: \(result)")
        check(CommandLine.arguments.contains(result), "Rust has another hash")

        let entries = try readBodies(data)
        check(entries.count > 200, "active bodies")
        for entry in entries {
            let state = try world.bodyState(id: entry.id)
            let same = entry.position == state.position && entry.rotation == state.rotation
                && entry.linearVelocity == state.linearVelocity && entry.angularVelocity == state.angularVelocity
            check(same && entry.isActive && entry.isAdded, "the entry and the state of a body")
        }
        let id = entries[0].id
        let place = (id: id, position: RVec3(x: 1.5, y: 30, z: -2), rotation: Quat(x: 0, y: 0.6, z: 0, w: 0.8))
        try world.setTransforms([place])
        try world.setVelocities([(id: id, linear: Vec3(x: 1), angular: Vec3(y: 2))])
        let entry = try world.bodyEntries(ids: [id])[0]
        check(entry.position == place.position && entry.rotation == place.rotation, "setTransforms")
        check(entry.linearVelocity == Vec3(x: 1) && entry.angularVelocity == Vec3(y: 2), "setVelocities")
        try world.addForces([(id: id, force: Vec3(y: 100))])
        try world.moveKinematic([place], deltaTime: 1)
        check(try world.bodyEntries(ids: [id])[0].linearVelocity == Vec3(), "moveKinematic")

        isInvalid("a wrong length") { try world.setVelocities(velocities: Data(count: 31)) }
        isInvalid("a wrong length") { _ = try world.bodies(ids: Data(count: 7)) }
        isInvalid("a wrong length to read") { _ = try readBodies(Data(count: 65)) }
    }
}

/// The events of each step without the numbers of the worlds.
func pileEvents(numThreads: UInt32) throws -> [String] {
    let world = try pile(numThreads: numThreads)
    return try (0..<300).map { _ in
        try world.step(deltaTime: 1.0 / 60.0)
        let low = { (id: UInt64) in id & 0xffff_ffff }
        return try world.takeEvents().map { event in
            switch event {
            case .contactAdded(let c):
                "added \(low(c.body1)) \(low(c.body2)) \(c.normal) \(c.penetrationDepth) \(c.points1) \(c.points2)"
            case .contactPersisted: "persisted"
            case .contactRemoved(let body1, let body2, let part1, let part2):
                "removed \(low(body1)) \(low(body2)) \(part1) \(part2)"
            case .bodyActivated(let id, let userData): "activated \(low(id)) \(userData)"
            case .bodyDeactivated(let id, let userData): "deactivated \(low(id)) \(userData)"
            }
        }.joined(separator: "\n")
    }
}

func testEvents() throws {
    let events = try pileEvents(numThreads: 1)
    check(events == (try pileEvents(numThreads: 4)), "events with 1 and 4 threads")
    let num = { (kind: String) in events.joined(separator: "\n").split(separator: "\n").filter { $0.hasPrefix(kind) }.count }
    check(num("added") > 250 && num("removed") > 100 && num("activated") >= 250, "kinds of events")
    check(num("persisted") == 0, "persisted contacts are off")
}

/// Counts its calls. `mode` says what it does.
final class Listener: ContactListener {
    enum Mode { case same, reject, fail, failWithOther, useWorld }
    struct Other: Error {}

    let mode: Mode
    let world: World
    let numCalls = Atomic(0)

    init(_ mode: Mode, _ world: World) {
        self.mode = mode
        self.world = world
    }

    func validate(contact: Contact) throws -> Bool {
        numCalls.add(1, ordering: .relaxed)
        switch mode {
        case .same: return true
        case .reject: return false
        case .fail: throw JoltError.InvalidArgument(text: "from Swift")
        case .failWithOther: throw Other()
        case .useWorld:
            _ = try world.bodyState(id: contact.body1)
            return true
        }
    }

    func adjust(contact: Contact, settings: ContactSettings) throws -> ContactSettings {
        numCalls.add(1, ordering: .relaxed)
        return settings
    }
}

func testListener() throws {
    var hashes: [Listener.Mode?: UInt64] = [:]
    for mode: Listener.Mode? in [nil, .same, .reject, .fail, .failWithOther, .useWorld] {
        let world = try pile(numThreads: 4)
        let listener = mode.map { Listener($0, world) }
        try world.setContactListener(listener: listener, objectLayers: [1])
        var errors: [String] = []
        for _ in 0..<100 {
            do {
                try world.step(deltaTime: 1.0 / 60.0)
            } catch JoltError.Callback(let text, _) {
                errors.append(text)
            }
        }
        // Without this the listener and the world keep each other alive
        try world.setContactListener(listener: nil)
        hashes[mode] = try world.stateHash()
        let expected: String? = switch mode {
        case .fail: "from Swift"
        case .failWithOther: "Other"
        case .useWorld: "Busy"
        default: nil
        }
        check(errors.isEmpty == (expected == nil), "\(String(describing: mode)): \(errors.count) errors")
        check(errors.allSatisfy { $0.contains(expected ?? "") }, "\(String(describing: mode)): \(errors.first ?? "")")
        check((listener?.numCalls.load(ordering: .relaxed) ?? 1000) >= 250, "calls of the listener")
    }
    for mode: Listener.Mode in [.same, .fail, .failWithOther, .useWorld] {
        check(hashes[mode] == hashes[nil], "\(mode) changes the simulation")
    }
    check(hashes[.reject] != hashes[nil], "reject changes nothing")

    // A listener without the world is freed with it
    weak var old: Listener?
    do {
        let world = try pile(numThreads: 1)
        let listener = Listener(.same, try pile(numThreads: 1))
        old = listener
        try world.setContactListener(listener: listener, objectLayers: [1])
    }
    check(old == nil, "the listener is not freed")
}

/// The best time in µs.
func time(_ runs: Int = 15, _ body: () throws -> Void) rethrows -> Double {
    var best = Duration.seconds(1000)
    for _ in 0..<runs {
        best = min(best, try ContinuousClock().measure(body))
    }
    return Double(best.components.attoseconds) / 1e12 + Double(best.components.seconds) * 1e6
}

/// Only prints: the times depend on the machine.
func printTimes() throws {
    let world = try makeWorld(numThreads: 1, floorSize: 100)
    let shape = try Shape.sphere(radius: 0.5)
    let settings = (0..<1000).map { i in
        BodySettings(
            shape: shape, motionType: .dynamic, objectLayer: 1,
            position: RVec3(x: Double(i % 32) * 2, y: 0.49, z: Double(i / 32) * 2), allowSleeping: false)
    }
    let ids = try world.createAndAddBodies(settings: settings)
    try world.step(deltaTime: 1.0 / 60.0)
    let line = { (name: String, time: Double) in print("Time of 1000 bodies in us: \(name) \((time * 10).rounded() / 10)") }

    let events = try world.takeEvents().count
    check(events == 2000, "\(events) events")
    line("activeBodies", try time { _ = try world.activeBodies() })
    line("activeBodyEntries", try time { _ = try world.activeBodyEntries() })
    line("1000 bodyState", try time { for id in ids { _ = try world.bodyState(id: id) } })
    let velocities = ids.map { (id: $0, linear: Vec3(), angular: Vec3()) }
    line("setVelocities", try time { try world.setVelocities(velocities) })
    line("1000 setVelocity", try time { for id in ids { try world.setVelocity(id: id, linear: Vec3(), angular: Vec3()) } })
    let places = try world.activeBodyEntries().map { (id: $0.id, position: $0.position, rotation: $0.rotation) }
    line("setTransforms", try time { try world.setTransforms(places) })

    // 1000 contacts are new in each run
    let many = try world.bodyEntries(ids: ids)
    let contacts = { (isTaken: Bool) in
        var best = 1e9
        for _ in 0..<15 {
            try world.setTransforms(many.map { (id: $0.id, position: RVec3(x: $0.position.x, y: 50, z: $0.position.z), rotation: $0.rotation) })
            try world.step(deltaTime: 1.0 / 60.0)
            try world.setTransforms(places)
            _ = try world.takeEvents()
            let step = try time(1) { try world.step(deltaTime: 1.0 / 60.0) }
            let take = try time(1) { check(try world.takeEvents().count == 1000, "new contacts") }
            best = min(best, isTaken ? take : step)
        }
        return best
    }
    line("takeEvents of 1000 contacts", try contacts(true))
    let without = try contacts(false)
    line("step with 1000 new contacts", without)
    let listener = Listener(.same, world)
    try world.setContactListener(listener: listener, objectLayers: [1])
    let numCalls = listener.numCalls.load(ordering: .relaxed)
    let with = try contacts(false)
    let calls = (listener.numCalls.load(ordering: .relaxed) - numCalls) / 15
    try world.setContactListener(listener: nil)
    line("the same with \(calls) calls of a listener", with)
    print("One call of a listener in us: \(((with - without) / Double(calls) * 100).rounded() / 100)")
}
