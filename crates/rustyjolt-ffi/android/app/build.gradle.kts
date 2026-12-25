// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

plugins { id("com.android.application") }

val out: String by project

android {
    namespace = "rustyjolt.test"
    compileSdk = 36
    defaultConfig { minSdk = 28 }
    // With R8, because it breaks a library that does not give the right rules
    buildTypes.named("debug") {
        isMinifyEnabled = true
        proguardFiles(getDefaultProguardFile("proguard-android-optimize.txt"))
    }
    sourceSets["main"].kotlin.directories.add("$out/scenes")
}

dependencies { implementation("rustyjolt:rustyjolt:0.0.0") }
