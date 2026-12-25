// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

pluginManagement { repositories { google(); mavenCentral(); gradlePluginPortal() } }
dependencyResolutionManagement {
    // The app takes the AAR from the folder that `publish` writes, as from a server
    repositories { google(); mavenCentral(); maven(File(providers.gradleProperty("out").get(), "maven")) }
}
rootProject.name = "rustyjolt"
include("app")
