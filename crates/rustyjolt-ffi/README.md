# rustyjolt-ffi

The interface of RustyJolt for other languages, made with [UniFFI](https://mozilla.github.io/uniffi-rs/). Only Swift is tested now.

It has `World` with bodies, `Shape` with a sphere, a box and a capsule, and `state_hash`. Constraints, queries, contact events, characters and vehicles are not there yet.

    swift/test.sh
    swift/test.sh --features double-precision

This writes the Swift files to `target/swift`, builds a test program with them and compares the hashes of its scenes with Rust. The files are not in git. The library with double precision is another library with the same interface.

## Rules

- Every function returns a `Result`. Wrong input gives an error and changes nothing. `cargo xtask ffi` checks the first part, `tests/world.rs` the second.
- All threads can use a `World` at the same time. While a step runs, all calls wait, except `gravity` and `set_gravity`.
- An ID of a destroyed body or of another world gives the error `NoSuchBody`. After 256 bodies had the same place, an old ID can name a new body.
- Do not save IDs and do not compare them between runs: they contain the number of the world, so the same body has another ID in the next world or run. `state_hash` does not depend on it.
- Numbers have limits, so that no product of them becomes infinite:

| Value | Limit |
|---|---|
| Position | 1e12 m |
| Velocity, gravity, the forces of a step or an impulse divided by the mass | 1e5 m/s, rad/s or m/s² |
| Friction, restitution, gravity factor | 10 |
| Radius, half extent | 1e-4 to 1e5 m |
| Mass of a dynamic body | 1e9 kg |
| Length of a dynamic rod | about 1000 times its thickness |
| `delta_time` | 1 s, and at least 1e-6 s for each collision step |

A body itself moves with at most 500 m/s and about 47 rad/s: the engine lowers a higher velocity.

## `unsafe`

RustyJolt has no `unsafe` code of its own, and `forbid(unsafe_code)` is on in this crate too. But the macros of UniFFI write `unsafe` code into this crate, because no other language can call Rust without it. The compiler does not report code of such macros. So for this crate, and only for this one, you also trust UniFFI. The physics crates do not use it.

## Licence

This crate is MIT. UniFFI has the [Mozilla Public License 2.0](https://www.mozilla.org/MPL/2.0/) (MPL-2.0), and its code is in the library that you build. In short, and not as legal advice:

- Your own code can keep its licence, also when it is closed.
- When you give the library or an app with it to others, tell them that it has UniFFI under MPL-2.0, and where its source is: <https://github.com/mozilla/uniffi-rs>, version 0.32.2. The notice file of your app is the place for this, next to the MIT texts of RustyJolt and the licences of the other crates.
- When you change the files of UniFFI itself, publish the changed files under MPL-2.0. RustyJolt does not change them.
