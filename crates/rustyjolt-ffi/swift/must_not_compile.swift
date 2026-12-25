// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT
// This file must not compile: several threads call a listener, so it cannot have a variable without a lock.

final class Counter: ContactListener {
    var n = 0

    func validate(contact: Contact) throws -> Bool { true }

    func adjust(contact: Contact, settings: ContactSettings) throws -> ContactSettings {
        n += 1
        return settings
    }
}
