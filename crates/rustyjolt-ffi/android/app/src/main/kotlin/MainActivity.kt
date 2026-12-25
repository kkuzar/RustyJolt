// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

package scenes

import android.app.Activity
import android.os.Bundle
import kotlin.concurrent.thread

/** Runs the scenes of `kotlin/main.kt`. The log has their result. */
class MainActivity : Activity() {
    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        thread { main(intent.getStringArrayExtra("hashes")!!) }
    }
}
