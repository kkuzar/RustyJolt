# Roadmap

What can come after 0.1.0. Nothing here has a date, and the order can change.

## Languages

- Python, C# and Go, one after the other. C# and Go wait for generators that support UniFFI 0.33.
- Kotlin: end the state "experimental". UniFFI does not check yet that an object which is an argument is still open.
- Swift and Kotlin: hair, skinned vertices and rods of soft bodies, compounds that can change, saving a world.
- Published packages for Swift and Android. For Swift, first check if Apple wants a privacy manifest.

## Tests

- Android on a real arm64 device. Now CI has only an x86-64 emulator.
- Open a recording of RustyJolt in the `JoltViewer` of C++. In the tests, the bytes of the files are equal to those of C++.

## Speed

[BENCHMARKS.md](BENCHMARKS.md) has the present numbers.

- Compare the time of each job with C++, with 1, 4 and all threads.
- Fewer locks and atomic reads for the velocities in the constraint solver. This changes the trait `Constraint`.
- The collision tests of wheels, and shape queries against soft bodies.

## Proofs

[docs/verification.md](docs/verification.md) says what is proved now.

- Kani: the loops of EPA and of the convex hull builder.
- The rounding errors of the solver formulas in `f32`, with Gappa or Flocq.

## Window of the samples

- "Use GPU Compute System" in the physics settings.

## Jolt

- Follow each official release of Jolt. [docs/new-jolt-version.md](docs/new-jolt-version.md) has the steps, and a workflow looks for new releases once a week. This version is compared with commit `44fbfa7b`, which is 51 commits after v5.7.0.
