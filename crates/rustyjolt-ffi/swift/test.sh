#!/bin/bash
# RustyJolt (https://github.com/kkuzar/RustyJolt)
# SPDX-FileCopyrightText: 2026 kuzar
# SPDX-License-Identifier: MIT

# Writes the Swift files and compares the scenes in Swift with Rust: swift/test.sh [--features double-precision]
set -euo pipefail
shopt -s extglob
cd "$(dirname "$0")/.."
target=${CARGO_TARGET_DIR:-../../target}
out=$target/swift
rm -rf "$out" && mkdir -p "$out"

hashes=$(for file in examples/*_hashes.rs; do cargo run --release --example "$(basename "$file" .rs)" "$@" || exit; done)
cargo build --release --lib "$@"
# The next command overwrites the library with one that has the generator
cp "$target/release/librustyjolt_ffi.a" "$out/"
cargo run --release --features bindgen --bin uniffi-bindgen-swift "$@" -- "$out/librustyjolt_ffi.a" "$out" \
    --swift-sources --headers --modulemap --module-name rustyjoltFFI --modulemap-filename module.modulemap
sources=("$out/rustyjolt.swift" swift/arrays.swift)
swiftc -swift-version 6 -warnings-as-errors -O -I "$out" swift/!(arrays|must_not_compile).swift "${sources[@]}" \
    -L "$out" -lrustyjolt_ffi -o "$out/test"
if errors=$(swiftc -swift-version 6 -typecheck -I "$out" swift/must_not_compile.swift "${sources[@]}" 2>&1) ||
    [[ $errors != *"stored property 'n' of 'Sendable'-conforming class 'Counter' is mutable"* ]]; then
    echo "must_not_compile.swift: $errors"
    exit 1
fi
# shellcheck disable=SC2086 # One argument for each hash
"$out/test" $hashes
