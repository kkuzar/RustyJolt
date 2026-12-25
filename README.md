# RustyJolt

[![CI](https://github.com/kkuzar/RustyJolt/actions/workflows/ci.yml/badge.svg?branch=master)](https://github.com/kkuzar/RustyJolt/actions/workflows/ci.yml)
[![Proofs](https://github.com/kkuzar/RustyJolt/actions/workflows/proofs.yml/badge.svg?branch=master)](docs/verification.md)
[![Bindings](https://github.com/kkuzar/RustyJolt/actions/workflows/bindings.yml/badge.svg?branch=master)](crates/rustyjolt-ffi/README.md)
[![Docs](https://img.shields.io/badge/docs-guide%20and%20API-blue)](https://kkuzar.github.io/RustyJolt/)
[![Release](https://img.shields.io/github/v/release/kkuzar/RustyJolt)](https://github.com/kkuzar/RustyJolt/releases/latest)
[![Android](https://github.com/kkuzar/RustyJolt/actions/workflows/android.yml/badge.svg?branch=master)](https://github.com/kkuzar/RustyJolt/actions/workflows/android.yml)
[![Rust version](https://img.shields.io/badge/rust-1.93%2B-orange)](Cargo.toml)
[![Unsafe code](https://img.shields.io/badge/unsafe-forbidden-success)](docs/verification.md)
[![Licence](https://img.shields.io/github/license/kkuzar/RustyJolt)](LICENSE)

A pure Rust port of [Jolt Physics](https://github.com/jrouwe/JoltPhysics) by Jorrit Rouwe, for games and simulations. It gives the same results as the C++ library, bit for bit.

Read the [guide](https://kkuzar.github.io/RustyJolt/guide/) and the [API documentation](https://kkuzar.github.io/RustyJolt/api/).

| What | State |
|---|---|
| Physics | Shapes, rigid bodies, constraints, ragdolls, characters, vehicles, soft bodies and hair |
| Results | Equal bits to Jolt built with `CROSS_PLATFORM_DETERMINISTIC=ON`, in single and double precision |
| Unit tests of Jolt | 689 of 694 are ported. The other 5 test C++ allocators and the floating point mode, which RustyJolt does not have |
| Samples of Jolt | All 145 are ported. The state of 144 is compared with C++ after each frame, and `MultithreadedTest` has its own test |
| Safety | No `unsafe` in our code. Only the macros of UniFFI write some, into `rustyjolt-ffi`. The physics crates depend only on `std` and the crate `wide` |
| Speed | Slower than C++: with one thread a step takes 1.00 to 1.45 times as long, and with 8 threads up to 1.49 times. [BENCHMARKS.md](BENCHMARKS.md) has the numbers |
| Other languages | [Swift, and Kotlin (experimental)](crates/rustyjolt-ffi/README.md): worlds, bodies, shapes, queries, constraints, characters, vehicles, ragdolls, soft bodies and events |

The version is 0.1.0. It is on GitHub and not on crates.io, and the API can change. The [roadmap](ROADMAP.md) says what can come next. Not there yet:

- Swift and Kotlin: hair, skinned vertices and rods of soft bodies, compounds that can change, saving a world, and published packages (`make swift-package` makes one for Xcode, and `crates/rustyjolt-ffi/android/build.sh` one for Android). Other languages: everything.
- The window of the samples: "Use GPU Compute System" in the physics settings. Hair runs on the CPU there.

## Install

You need Rust 1.93 or newer. Only the window (`rustyjolt-testbed`) needs 1.95.

    cargo add rustyjolt --git https://github.com/kkuzar/RustyJolt --tag v0.1.0

| Feature | What it does |
|---|---|
| `double-precision` | Positions have `f64`, for large worlds |
| `object-layer-32` | An object layer has 32 bits and not 16 |
| `debug-renderer` | The `draw` functions |
| `profile` | Measures the parts of a step in each thread |

On x86-64, do not use Rust 1.95 or 1.96 with `-C target-feature=+avx`: the compiler gives wrong results in the ray casts of shapes. Rust 1.93, 1.94 and 1.97 to 1.100 pass the tests with this flag. With `-C target-cpu=x86-64-v3` (AVX2), Rust 1.95 and 1.96 pass the tests too.

CI runs the tests on Linux (x86-64 and arm64), macOS (arm64) and Windows (x86-64), and those of the engine also on Android (x86-64, in an emulator) and in WebAssembly (`wasm32-wasip1`). For iOS, Android on arm64 and `wasm32-unknown-unknown`, CI only checks that the library compiles. A job that is started by hand also tests the Swift package in the iOS simulator.

## Use

Make a world, add bodies and call `update` for each frame. The documentation of the crate starts with a complete example:

    cargo doc --open -p rustyjolt

The [examples](crates/rustyjolt/examples) are `hello_world`, `character`, `vehicle`, `ragdoll` and `save_restore`:

    cargo run --release -p rustyjolt --example vehicle

If you know Jolt, read [docs/migration.md](docs/migration.md).

## Crates

| Crate | What it has |
|---|---|
| `rustyjolt` | All crates that you need, as modules |
| `rustyjolt-physics` | Shapes, bodies, constraints, characters, vehicles, soft bodies, hair |
| `rustyjolt-geometry` | GJK, EPA, convex hulls, triangle trees |
| `rustyjolt-math` | Vectors, matrices, trigonometry |
| `rustyjolt-core` | Job systems, containers, sorts |
| `rustyjolt-stream` | Saving and loading |
| `rustyjolt-debug` | The debug renderer interface |
| `rustyjolt-compute` | Compute shaders on the CPU, for hair |
| `rustyjolt-compute-wgpu` | Compute shaders on the GPU with `wgpu`. Only for applications that want it. Its results are close to those of the CPU, but not bit-equal |
| `rustyjolt-ffi` | The interface for other languages, now Swift and Kotlin (experimental) |
| `rustyjolt-testbed` | A window that shows the samples and plays recordings. Not for users |
| `rustyjolt-samples`, `rustyjolt-perf`, `rustyjolt-testkit` | Samples, speed measurements and test helpers. Not for users |

## Test

You need Rust: `rustup` installs the right version by itself. The tests, the samples and the window read files of Jolt, which is a submodule. Get it once, start with the quick test, then run all tests:

    git submodule update --init
    make test-quick
    make test

| Command | What it tests | Needs |
|---|---|---|
| `make test-quick` | The physics engine, in single precision | |
| `make test` | All tests of the workspace, in single and then in double precision. The results of C++ are in `golden/`, so it builds no C++ | A graphics adapter. On Linux without one, install `mesa-vulkan-drivers` |
| `make test-cpp` | Builds the C++ Jolt and compares the engine with it on new inputs, in single precision | `cmake` 3.23 or newer, `ninja` and `clang` |
| `make test-loom` | The orders of the threads in the lock-free code | |
| `make test-swift` | The interface for Swift | macOS with Xcode |
| `make test-kotlin` | The interface for Kotlin | kotlinc and Java |
| `crates/rustyjolt-ffi/android/test.sh` | An app with the AAR for Android | Linux with JDK 17, the Android SDK and NDK, and a running emulator or device |
| `make lint` | Format, `clippy`, that no ported C++ test is lost, and the rules of the interface for other languages | |

`make` lists all commands. Without `make`, copy the command from the [Makefile](Makefile): `make test` is only

    cargo test --workspace
    cargo test --workspace --features double-precision

To run one test, give a part of its name: `cargo test -p rustyjolt-physics hinge`. The build output is in `target/` and can become several GB: `cargo clean` removes it.

## Samples

A window shows the samples with a menu and most keys of the C++ samples. It starts with `HelloWorld`, `Pyramid`, or the class of a sample. The menu starts another one, and has its settings and the drawing options. C++ hides the menu at the start, here Esc hides it: then the mouse looks around. Some samples use the camera, for example `TankTest`: there the mouse also changes the simulation. `HairTest` needs files that its error names, and `LoadSnapshotTest` the file `snapshot.bin`, which "Take Snapshot" writes in the current folder. This crate needs Rust 1.95:

    make window SCENE=Pyramid

The window can also drag bodies, go back to earlier frames that it recorded, and run all samples one after the other. With the feature `profile`, the key T writes `profile.json`: how long the parts of the next step take. Open it with https://ui.perfetto.dev.

The command `samples` needs no window. `check` compares one with C++, and `dump` writes the state of its frames to a file:

    cargo run --release -p rustyjolt-samples -- list
    cargo run --release -p rustyjolt-samples -- check StackTest
    cargo run --release -p rustyjolt-samples -- dump StackTest 60 1 stack.jgt

### Recordings

The window also plays a `.jor` file, as `JoltViewer` does: forwards, backwards and frame by frame. `dump` writes one when it gets a second file, and `world` adds the bodies and constraints:

    cargo run --release -p rustyjolt-samples -- dump StackTest 300 1 stack.jgt stack.jor world
    make viewer FILE=stack.jor

In your own program, turn on the feature `debug-renderer` and draw with a `DebugRendererRecorder`. Call `end_frame` after each frame, and append the bytes of `take_bytes` to the file. Files of C++ work too. A file of the double precision needs a viewer with `--features double-precision`.

## How the results are checked

- **Recorded results of C++.** `golden/` has them, and the tests compare each bit. For each pull request, CI also builds Jolt and compares new inputs, on arm64 and x86-64.
- **Proofs.** Some parts have proofs with Lean or Kani, or a model check with loom. [docs/verification.md](docs/verification.md) says what is proved, what is only tested and what is not covered.
- **The list of tests.** `tests/manifest.txt` has the number of ported tests. A lost test fails CI.

`third_party/JoltPhysics` is a submodule: the original C++ source at commit `44fbfa7b`. It is the reference that every Rust module is compared with. The tests, the samples and the window need it, the engine does not.

## Licence

MIT, as Jolt Physics. See [LICENSE](LICENSE).
