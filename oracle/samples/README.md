# The C++ samples as reference

`jolt-samples` compiles the samples of `third_party/JoltPhysics/Samples` without a change and runs them without a window. `oracle/samples.sh` builds it in both precisions and writes `oracle/samples/golden/{f,d}/<class>.jsh`. Golden files come only from this script. The Rust port of a sample must give the same hashes.

    oracle/samples.sh                              # all, about 5 minutes with 4 processes
    oracle/samples.sh /tmp/golden StackTest        # some, into another folder
    target/samples-f/jolt-samples dump StackTest 10 1 a.jgt [a.jor [world]]

`dump` runs a sample for some frames with some threads and writes the full state. `cargo xtask diff a.jgt b.jgt` finds the first field that differs. The second file is the recorded drawing; with `world` it also has all bodies and constraints.

## Golden file

Little endian: `JSH1`, then `u32` numbers, the lower halves of `HashBytes`:

| Count | Hash |
|---|---|
| 600 | the state after each frame |
| 600 | what the sample itself draws in each frame, as bytes of `DebugRendererRecorder`. Frame 0 has all from the start of the program |
| 60 | the picture: `HashBytes` over the 8 byte hashes of 10 frames each, from a second run that also draws bodies, constraints and limits |

The bounds of a drawn mesh have no -0 (`-0.0 + 0.0` is 0): for -0 and 0, `Vec3::sMin` and `sMax` give another zero on arm64 than on x86. `check.rs` of rustyjolt-samples does the same.

The state has the bytes of a step of `jolt-oracle trace` with 0 callbacks and the empty hash of the scene, then `SaveInputState` and `SaveState` of the sample.

Before it writes a file, the program runs the sample five times and stops when one of these is wrong:

- The state is the same with 1 and 4 threads, with and without the drawing of the world.
- State, drawing and picture are the same when all new memory has another content.

`ZeroUnsetFields` sets the fields that C++ saves or draws before it gives them a value: the contact of a wheel, five vectors of `PathConstraint`, and three bytes of padding in its motor settings (they come from the stack, where the program does not see them; the comparison with Linux does). No other memory is changed.

## A frame

As `SamplesApp`: keys, drawing of the world, labels, `PrePhysicsUpdate`, `Update(1/60, 1)`, `PostPhysicsUpdate`, end of the frame, state. All menus have their default values. The camera stays where the sample puts it, relative to its pivot. `keys.txt` has the keys, the same for all samples.

## What is not the same as in the C++ program

`Portable.h` replaces what each standard library does in its own way, for the samples only. Rust needs the same:

| C++ | Here |
|---|---|
| `default_random_engine` | `mt19937`, that is `Random` of rustyjolt-testkit |
| `uniform_real_distribution` | `Random::range` |
| `uniform_int_distribution`, `shuffle` | the remainder of the next 32 bits, see the file |
| `exp`, `pow` | a series with `f64` |
| `shuffle` of `HairSettings` | that of libc++, see `LibcxxShuffle.h` |

## Samples without a golden file

| Sample | Reason |
|---|---|
| MultithreadedTest | Three threads of its own that sleep in real time: C++ does not give the same result twice. It gets its own test in Rust |

`HairTest` reads a hair model of cemyuksel.com, which is for personal and research use: it is never in the repository and never downloaded here. Its golden file is for the small grooms that the program writes into its current folder (`TestGroom`; `hair/groom_file.rs` of rustyjolt-samples makes the same bytes). The program reads no `.hair` file of the assets. The three samples of the menu "Hair" simulate on the CPU backend, and their state also has the positions, rotations and velocities of the strands, the render positions, the scalp and, when a material needs it, the grid (`HairState`).

The other 144 come from the list in `SamplesApp.cpp`. For BroadPhaseCastRay, BroadPhaseInsertion, CapsuleVsBox, ClosestPoint, ConvexHull, ConvexHullShrink, EPA, InteractivePairs, RandomRay, ShapeFilter and SoftBodyCustomUpdate the state never changes. Only the hash of the drawing shows that a port is right. LoadSnapshotTest reads `snapshot.bin`, which the program makes from SimpleTest after 600 frames.
