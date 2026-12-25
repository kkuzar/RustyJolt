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
    buildTypes.named("release") {
        isMinifyEnabled = true
        signingConfig = signingConfigs.getByName("debug")
        proguardFiles(getDefaultProguardFile("proguard-android-optimize.txt"))
    }
    lint.checkReleaseBuilds = false
    sourceSets["main"].kotlin.directories.add("$out/scenes")
}

dependencies { implementation("rustyjolt:rustyjolt:0.1.0") }
