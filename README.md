# RustyJolt

A pure Rust port of [Jolt Physics](https://github.com/jrouwe/JoltPhysics) by Jorrit Rouwe.

## Status

- There is no release. Nothing is on crates.io. The API can change.
- The library is ported: shapes, rigid bodies, constraints, ragdolls, characters, vehicles, soft bodies and hair. Its tests compare results with C++ bit for bit.
- Not there yet: most of the bindings for other languages ([a first part for Swift](crates/rustyjolt-ffi/README.md) works). In the window of the samples: physics settings, the mouse probe, "Run All Tests", the options of "Shoot Object", dragging a body with Space, playback with comma and period, and Alt+H.
- Rust 1.93 or newer. Only the window (`rustyjolt-testbed`) needs 1.95.
- On x86-64, do not use Rust 1.95 or 1.96 with `-C target-feature=+avx`: the compiler gives wrong results in the ray casts of shapes. Rust 1.93, 1.94 and 1.97 to 1.100 pass the tests with this flag. With `-C target-cpu=x86-64-v3` (AVX2), Rust 1.95 and 1.96 pass the tests too.

## Use it

    cargo add rustyjolt --git https://github.com/kkuzar/RustyJolt

The documentation of the crate (`cargo doc --open`) starts with an example. More are in [crates/rustyjolt/examples](crates/rustyjolt/examples): `hello_world`, `character`, `vehicle`, `ragdoll` and `save_restore`. If you know Jolt, read [docs/migration.md](docs/migration.md).

    cargo run --release -p rustyjolt --example vehicle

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
| `rustyjolt-compute-wgpu` | Compute shaders on the GPU with `wgpu`. Only for applications that want it |
| `rustyjolt-ffi` | The interface for other languages. Swift works; it has worlds, bodies, three shapes, arrays and events |
| `rustyjolt-testbed` | A window that shows the samples. Not for users |
| `rustyjolt-samples`, `rustyjolt-perf`, `rustyjolt-testkit` | Samples, speed measurements and test helpers. Not for users |

## Tests and samples

You need Rust: `rustup` installs the right version by itself. Start with the quick test, then run all tests:

    make test-quick
    make test

| Command | What it tests | Needs |
|---|---|---|
| `make test-quick` | The physics engine, in single precision | |
| `make test` | All tests of the workspace, in single and then in double precision. The results of C++ are in `golden/`, so it needs no C++ | A graphics adapter. On Linux without one, install `mesa-vulkan-drivers` |
| `make test-cpp` | Builds the C++ Jolt and compares the engine with it on new inputs, in single precision | `cmake` 3.23 or newer, `ninja` and `clang` |
| `make test-loom` | The orders of the threads in the lock-free code | |
| `make test-swift` | The interface for Swift | macOS with Xcode |
| `make lint` | Format, `clippy`, that no ported C++ test is lost, and the rules of the interface for other languages | |

`make` lists all commands. Without `make`, copy the command from the [Makefile](Makefile): `make test` is only

    cargo test --workspace
    cargo test --workspace --features double-precision

To run one test, give a part of its name: `cargo test -p rustyjolt-physics hinge`. The build output is in `target/` and can become several GB: `cargo clean` removes it.

A window shows the samples with a menu and most keys of the C++ samples. It starts with `HelloWorld`, `Pyramid`, or the class of a sample. The menu starts another one, and has its settings and the drawing options. C++ hides the menu at the start, here Esc hides it: then the mouse looks around. Some samples use the camera, for example `TankTest`: there the mouse also changes the simulation. `HairTest` needs files that its error names, and `LoadSnapshotTest` the file `snapshot.bin`, which "Take Snapshot" writes in the current folder. This crate needs Rust 1.95:

    make window SCENE=Pyramid

The command `samples` needs no window. `check` compares one with C++, and `dump` writes the state of its frames to a file:

    cargo run --release -p rustyjolt-samples -- list
    cargo run --release -p rustyjolt-samples -- check StackTest
    cargo run --release -p rustyjolt-samples -- dump StackTest 60 1 stack.jgt

[docs/verification.md](docs/verification.md) says what is proved, what is only tested and what is not covered.

## Goals

- No `unsafe` in our code. Only the macros of UniFFI write some, into `rustyjolt-ffi`. The physics core depends only on `std` and the crate `wide`.
- Bit-equal results to Jolt built with `CROSS_PLATFORM_DETERMINISTIC=ON`, in single and double precision.
- All Jolt unit tests and samples pass (the goal; `tests/manifest.txt` lists the tests).

[BENCHMARKS.md](BENCHMARKS.md) compares the results and the speed with C++.

`legacy/` holds the original C++ source, unchanged. It is the reference that every Rust module is compared with.

## License

MIT, as Jolt Physics. See [LICENSE](LICENSE).
