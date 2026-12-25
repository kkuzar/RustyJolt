// swift-tools-version: 6.0
// RustyJolt (https://github.com/kkuzar/RustyJolt)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

import PackageDescription

let package = Package(
    name: "RustyJolt",
    platforms: [.macOS(.v11), .iOS(.v13)],
    products: [.library(name: "RustyJolt", targets: ["RustyJolt"])],
    targets: [
        .target(name: "RustyJolt", dependencies: ["rustyjoltFFI"], path: "Sources"),
        .binaryTarget(name: "rustyjoltFFI", path: "rustyjoltFFI.xcframework"),
    ]
)
