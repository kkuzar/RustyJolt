// swift-tools-version: 6.0
// RustyJolt (https://github.com/kkuzar/RustyJolt)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

import PackageDescription

let package = Package(
    name: "Example",
    platforms: [.macOS(.v11), .iOS(.v13)],
    dependencies: [.package(path: "..")],
    targets: [.executableTarget(name: "Example", dependencies: ["RustyJolt"], path: "Sources")]
)
