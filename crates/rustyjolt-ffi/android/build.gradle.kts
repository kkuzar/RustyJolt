// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

// The library. `build.sh` writes its sources into the folder `out`.
plugins {
    id("com.android.library") version "9.5.3"
    id("com.android.application") version "9.5.3" apply false
    `maven-publish`
}

val out: String by project
allprojects { layout.buildDirectory = File(out, "build/$name") }

android {
    namespace = "rustyjolt"
    compileSdk = 36
    defaultConfig {
        minSdk = 28 // For `Reference.reachabilityFence`
        consumerProguardFiles("consumer-rules.pro")
    }
    sourceSets["main"].kotlin.directories.add("$out/kotlin")
    sourceSets["main"].jniLibs.directories.add("$out/jni")
    publishing { singleVariant("release") }
}

dependencies { api("net.java.dev.jna:jna:5.19.1@aar") }

publishing {
    repositories { maven(File(out, "maven")) }
    publications.register<MavenPublication>("release") {
        groupId = "rustyjolt"
        version = "0.0.0"
        afterEvaluate { from(components["release"]) }
    }
}
