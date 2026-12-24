# RustyJolt

A pure Rust port of [Jolt Physics](https://github.com/jrouwe/JoltPhysics) by Jorrit Rouwe.

## Status

- There is no release. Nothing is on crates.io. The API can change.
- The library is ported: shapes, rigid bodies, constraints, ragdolls, characters, vehicles, soft bodies and hair. Its tests compare results with C++ bit for bit.
- Not there yet: bindings for other languages, a window with graphics, a GPU backend for compute shaders.
- Rust 1.93 or newer.
- On x86-64, do not use Rust 1.95 or 1.96 with `-C target-feature=+avx`: the compiler gives wrong results in the ray casts of shapes. Rust 1.93, 1.94 and 1.97 to 1.100 pass the tests with this flag. With `-C target-cpu=x86-64-v3` (AVX2), Rust 1.95 and 1.96 pass the tests too.

Start with the example in the documentation of `rustyjolt-physics` (`cargo doc --open`) or run `cargo run -p rustyjolt-physics --example hello_world`. If you know Jolt, read [docs/migration.md](docs/migration.md).

Goals:

- No `unsafe` in our code. The physics core depends only on `std` and the crate `wide`.
- Bit-equal results to Jolt built with `CROSS_PLATFORM_DETERMINISTIC=ON`, in single and double precision.
- All Jolt unit tests and samples pass (the goal; `tests/manifest.txt` lists the tests).

[BENCHMARKS.md](BENCHMARKS.md) compares the results and the speed with C++.

`legacy/` holds the original C++ source, unchanged. It is the reference that every Rust module is compared with.

## License

MIT, as Jolt Physics. See [LICENSE](LICENSE).
