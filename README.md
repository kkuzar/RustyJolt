# RustyJolt

A pure Rust port of [Jolt Physics](https://github.com/jrouwe/JoltPhysics) by Jorrit Rouwe. Work in progress: nothing is usable yet.

Goals:

- No `unsafe` in our code. The physics core depends only on `std` and the crate `wide`.
- Bit-equal results to Jolt built with `CROSS_PLATFORM_DETERMINISTIC=ON`, in single and double precision.
- All Jolt unit tests and samples pass.

[BENCHMARKS.md](BENCHMARKS.md) compares the results and the speed with C++.

`legacy/` holds the original C++ source, unchanged. It is the reference that every Rust module is compared with.

## License

MIT, as Jolt Physics. See [LICENSE](LICENSE).
