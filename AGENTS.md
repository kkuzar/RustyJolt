# RustyJolt

A Rust port of Jolt Physics. The C++ source in `third_party/JoltPhysics` (a submodule) is the specification: do not change it. Move it only to an official release of Jolt, with the steps in `docs/new-jolt-version.md`.

## Commands

- `cargo test --workspace`, then again with `--features double-precision`. Both must pass.
- `RUSTFLAGS="--cfg loom" cargo test --profile loom -p rustyjolt-core -p rustyjolt-compute -p rustyjolt-physics --test 'loom*'`: model checks of the lock-free code.
- The jobs `kani` (`ci.yml`) and `lean` (`proofs.yml`) check the proofs. Only in CI: Kani needs much memory. `docs/verification.md` says what is proved.
- `cargo clippy --workspace --all-targets -- -D warnings` and `cargo fmt --all`.
- `cargo xtask manifest --check`: which C++ tests are ported. `--todo` lists the rest.
- `oracle/golden.sh`: builds the C++ reference program and writes `golden/`. Needs cmake, ninja and clang.
- `jolt-oracle trace <scene> ...` records the world state per step. `cargo xtask diff a.jgt b.jgt` compares two records.

## Rules

- No `unsafe`, in every crate. The physics crates depend only on `std` and `wide`. Outer crates can use `wgpu`, `winit`, `egui` and `pollster`, and `rustyjolt-ffi` can use `uniffi`, whose macros write `unsafe` code there. Ask the owner before you add another dependency.
- Results are bit-equal to C++ with `CROSS_PLATFORM_DETERMINISTIC`. Port the SSE4.1 branch, not the scalar `#else`: they differ (for example `Mat44::Inversed`).
- Keep the C++ order of operations. `Vec3` sums as `(x + y) + (z + 0.0)`, `Vec4` as `(x + y) + (z + w)`.
- `clippy.toml` bans functions that give other bits (`f32::min`, `mul_add`, `sin`) or another order (`sort`, `HashMap`). Do not silence it.
- Write every min and max as `sse_min`, `sse_max`, `std_min` or `std_max`, also `if x < 0.0 { x } else { 0.0 }`. LLVM 22 compiles the plain form wrongly on arm64 for -0.
- Never change a golden file or a test to make a build pass. Goldens come only from `oracle/golden.sh`.
- `JPH_ASSERT` becomes `debug_assert!`. Atomics and locks come from `rustyjolt_core::sync`, so that loom can replace them.
- Type names are Jolt's; functions are snake_case without the `s` prefix. The doc comment gives the C++ name when it differs.
- Each file starts with the two copyright lines and the SPDX line.

## Tests

- A ported test has `// CPP: File::Case` directly above `#[test]`. If a C++ file has two tests with one name, the second is `File::Case#2`.
- Set `ported` in `tests/manifest.txt` to the new count. A new `waived` line needs the approval of the owner.
- A new module gets an oracle module in `oracle/src/` and a golden test that uses `rustyjolt-testkit`.

## Web site

- `site/index.html` and `site/scene.js` are copies of the Claude artifact "RustyJolt physics engine" of the owner. Change the artifact first, then copy its files here without a change.
- `cargo run --release -p rustyjolt --example site_scene` writes `site/scene.js`: the animation is a real simulation.
- The guide comes from `docs/guide/`, whose Rust code is tested. `site/build.sh` makes the full site, and `pages.yml` puts `master` on GitHub Pages.
