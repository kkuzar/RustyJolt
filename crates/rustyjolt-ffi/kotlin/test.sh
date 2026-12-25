#!/bin/bash
# RustyJolt (https://github.com/kkuzar/RustyJolt)
# SPDX-FileCopyrightText: 2026 kuzar
# SPDX-License-Identifier: MIT

# Writes the Kotlin file and compares the scenes in Kotlin with Rust: kotlin/test.sh [--features double-precision]
set -euo pipefail
cd "$(dirname "$0")/.."
target=${CARGO_TARGET_DIR:-../../target}
out=$target/kotlin
rm -rf "$out" && mkdir -p "$out"
jna=$target/jna-5.19.1.jar
check() { echo "4fb141dd8ef6b0585ffceea4bc49602fbc6312fa977e2c488794ea3e6aafecae  $jna" | shasum -a 256 -c -; }
check 2> /dev/null || curl -sSf --retry 3 -o "$jna" https://repo1.maven.org/maven2/net/java/dev/jna/jna/5.19.1/jna-5.19.1.jar
check

hashes=$(cargo run --release --example scene_hashes "$@")
hashes+=" $(cargo run --release --example shape_hashes "$@")"
hashes+=" $(cargo run --release --example character_hashes "$@")"
hashes+=" $(cargo run --release --example soft_body_hashes "$@")"
# Only Kotlin needs a dynamic library, so it is not in Cargo.toml
cargo rustc --release --lib --crate-type cdylib "$@"
library=librustyjolt_ffi.so
[ "$(uname)" != Darwin ] || library=librustyjolt_ffi.dylib
cp "$target/release/$library" "$out/"
cargo run --release --features bindgen --bin uniffi-bindgen "$@" -- generate --language kotlin --no-format \
    --config kotlin/uniffi.toml --out-dir "$out" "$out/$library"
kotlinc -cp "$jna" "$out/rustyjolt/rustyjolt.kt" kotlin/*.kt -include-runtime -d "$out/test.jar"
# shellcheck disable=SC2086 # One argument for each hash
java -Djna.library.path="$out" -cp "$out/test.jar:$jna" MainKt $hashes
