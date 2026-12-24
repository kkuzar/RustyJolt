# RustyJolt compared with Jolt Physics

RustyJolt gives the same results as Jolt, bit for bit, but it is slower. A physics step takes 1.00 to 1.45 times as long as in C++ with one thread, and up to 1.49 times with 8 threads. Our target is at most 1.10. With one thread, 3 of 12 scenes reach it on arm64, and 2 of 12 on x86-64.

## Same results

C++ here is Jolt built with `CROSS_PLATFORM_DETERMINISTIC=ON`.

| Check | Result |
|---|---|
| Unit tests of Jolt | 685 of 694 are ported. 4 need a GPU and are not ported yet. 5 test C++ allocators or the floating point mode, which RustyJolt does not have |
| Samples of Jolt | All 145 are ported. For 144, a hash of the full state is compared with C++ after each of 600 frames. `MultithreadedTest` depends on the timing of its threads and has its own test |
| Scenes on this page | After the last step, a hash of the positions and rotations of all bodies (without the vertices of soft bodies) is the same in C++ and Rust, with 1 and 8 threads, on arm64 and x86-64 |

## Speed

Each number is the time of Rust divided by the time of C++: 1.00 is the speed of C++, and more is slower. It is the median of three machines, with the smallest and the largest in brackets.

### 1 thread

| Scene | What happens | arm64 | x86-64 |
|---|---|---|---|
| Ragdoll | 160 ragdolls with motors fall on a level | 1.29 (1.29 to 1.30) | 1.45 (1.42 to 1.49) |
| ConvexVsMesh | 1,764 convex bodies fall on a mesh | 1.27 (1.26 to 1.28) | 1.29 (1.29 to 1.31) |
| Cars | 200 cars, 800 wheels | 1.23 (1.23 to 1.23) | 1.30 (1.30 to 1.39) |
| LargeMesh | 4,410 boxes on a mesh of 8 million triangles | 1.18 (1.18 to 1.18) | 1.27 (1.26 to 1.31) |
| HeightFieldTerrain | Boxes and spheres on two height fields | 1.20 (1.20 to 1.20) | 1.24 (1.24 to 1.28) |
| HighSpeed | 5,000 fast shapes in a closed box | 1.14 (1.12 to 1.14) | 1.24 (1.23 to 1.33) |
| Tanks | 100 tracked vehicles, 1,800 wheels | 1.18 (1.18 to 1.18) | 1.20 (1.19 to 1.24) |
| MeshTerrain | Boxes and spheres on two meshes, never asleep | 1.15 (1.15 to 1.15) | 1.21 (1.21 to 1.22) |
| Pyramid | A pyramid of 1,240 boxes | 1.12 (1.11 to 1.12) | 1.15 (1.14 to 1.22) |
| CharacterVirtual | 100 virtual characters among boxes and stairs | 1.08 (1.08 to 1.08) | 1.12 (1.09 to 1.13) |
| SoftMany | 40 soft bodies of different sizes | 1.06 (1.06 to 1.06) | 1.08 (1.08 to 1.08) |
| Cloth | A cloth of 100 x 100 and 9 boxes | 1.00 (1.00 to 1.00) | 1.06 (1.06 to 1.06) |

### 8 threads on 4 processors

There are more threads than processors here, so this table does not show how well the programs scale.

| Scene | What happens | arm64 | x86-64 |
|---|---|---|---|
| Ragdoll | 160 ragdolls with motors fall on a level | 1.22 (1.21 to 1.24) | 1.49 (1.49 to 1.49) |
| ConvexVsMesh | 1,764 convex bodies fall on a mesh | 1.14 (1.14 to 1.15) | 1.41 (1.36 to 1.41) |
| Cars | 200 cars, 800 wheels | 1.22 (1.20 to 1.25) | 1.42 (1.42 to 1.47) |
| LargeMesh | 4,410 boxes on a mesh of 8 million triangles | 1.07 (1.05 to 1.07) | 1.36 (1.36 to 1.36) |
| HeightFieldTerrain | Boxes and spheres on two height fields | 1.17 (1.17 to 1.18) | 1.37 (1.33 to 1.37) |
| HighSpeed | 5,000 fast shapes in a closed box | 0.93 (0.90 to 0.94) | 1.25 (1.25 to 1.30) |
| Tanks | 100 tracked vehicles, 1,800 wheels | 1.02 (0.98 to 1.07) | 1.31 (1.30 to 1.33) |
| MeshTerrain | Boxes and spheres on two meshes, never asleep | 1.14 (1.14 to 1.15) | 1.34 (1.29 to 1.34) |
| Pyramid | A pyramid of 1,240 boxes | 1.16 (1.15 to 1.16) | 1.29 (1.27 to 1.31) |
| CharacterVirtual | 100 virtual characters among boxes and stairs | 1.08 (1.08 to 1.09) | 1.13 (1.10 to 1.13) |
| SoftMany | 40 soft bodies of different sizes | 1.33 (1.31 to 1.33) | 1.18 (1.16 to 1.19) |
| Cloth | A cloth of 100 x 100 and 9 boxes | 1.06 (1.05 to 1.07) | 1.21 (1.20 to 1.22) |

## Memory

The peak of the resident memory of the whole program, in MiB.

| Scene | What it holds | C++ | Rust | Rust / C++ |
|---|---|---|---|---|
| MaxBodies / 8 | 1.05 million boxes | 1695 | 2117 | 1.25 |
| MaxBodies / 4 | 2.1 million boxes | 3360 | 4358 | 1.30 |
| LargeMesh, n = 1000 | a mesh of 2 million triangles | 276 | 290 | 1.05 |
| LargeMesh, n = 2000 | a mesh of 8 million triangles | 1072 | 1154 | 1.08 |

`MaxBodies` needs 25 to 30% more memory than in C++. RustyJolt makes all nodes of the broad phase tree when the world is made, and C++ makes them when it needs them. A contact has a fixed size of 672 bytes in RustyJolt, and at most 504 bytes in C++, which gives a contact only the room for its points. These are the two largest causes that we found, from the sizes of the buffers.

- Commit `4c3ae961`, 24 December 2026. Single precision, 4 threads. One arm64 machine of GitHub (Neoverse N2, 4 virtual processors, 16 GB), Ubuntu 24.04. One run of each program.
- C++: clang 18.1.3, `Distribution` **without** LTO. Rust: rustc 1.95.0, `cargo build --release`.
- `MaxBodies / 8` is the scene of `PerformanceTest` with the limits for bodies, body pairs and contacts, and the temporary memory of C++, divided by 8. `n` is the number of cells along a side of the mesh.
- Peak of `VmHWM` in `/proc`. 10 steps of `MaxBodies`, 120 steps of `LargeMesh`.
- Not measured: x86-64, double precision, and `MaxBodies` with its full limits. `run.py` does not measure memory.

## How it was measured

- Date: 24 December 2026. Single precision. Ubuntu 24.04.
- Machines: hosted runners of GitHub with 4 virtual processors. arm64: three Neoverse N2. x86-64: two AMD EPYC 7763 and one EPYC 9V74.
- Commit: `c978c46d`.
- Scenes: six come from `PerformanceTest` of Jolt, and six are files in `oracle/scenes`. The mesh of `LargeMesh` has a fixed size of 8 million triangles. `RagdollSinglePile`, `ConvexHullPile` and `MaxBodies` of `PerformanceTest` were not measured.
- Steps: 120 to 300 for each scene, each 1/60 of a second. `run.py` has the number of steps, and the motion quality of the six scenes of Jolt. The files set their own.
- C++: clang 18.1.3, build type `Distribution` with link-time optimization (LTO), as Jolt sets it by default.
- Rust: rustc 1.95.0, `cargo build --release` with thin LTO.
- The programs run in turn, three times. For each step, the fastest of the three counts. The time to load a scene does not count.
- A ratio compares two programs on one machine.

## What the numbers do not say

- On x86-64, C++ uses AVX2 and Rust uses SSE2. Each is the default of its build. With `-C target-cpu=x86-64-v3`, most scenes in Rust are up to 5% faster, but `HeightFieldTerrain` with one thread is 9% slower. We do not know why, and we do not promise equal results for that setting yet.
- Jolt without `CROSS_PLATFORM_DETERMINISTIC` was not measured.
- macOS, Windows and phones were not measured.
- The machines are virtual and shared. Compare the ratios, not the milliseconds.

## Repeat it

    python3 oracle/speed/run.py

It needs Python 3, cmake 3.23, ninja, clang and cargo, and takes about 15 minutes. It builds both programs, runs all scenes, compares the hashes and prints the ratios. It was tried only on Ubuntu 24.04.

The measurements behind this page are in [oracle/speed/results/2026-12-24.csv](oracle/speed/results/2026-12-24.csv).
