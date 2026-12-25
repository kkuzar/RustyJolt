#!/bin/bash
# RustyJolt (https://github.com/kkuzar/RustyJolt)
# SPDX-FileCopyrightText: 2026 kuzar
# SPDX-License-Identifier: MIT

# Makes the Swift packages target/swift-package/RustyJolt.zip and RustyJoltDouble.zip. Needs Xcode. Publishes nothing.
set -euo pipefail
cd "$(dirname "$0")/.."
target=${CARGO_TARGET_DIR:-../../target}
out=$target/swift-package
export MACOSX_DEPLOYMENT_TARGET=11.0 IPHONEOS_DEPLOYMENT_TARGET=13.0
cargo=${CARGO_HOME:-$HOME/.cargo}
root=$(cd ../.. && pwd)
# Without this, the texts of panics have the folders of this computer
export RUSTFLAGS="${RUSTFLAGS:-} --remap-path-prefix=$cargo=/cargo --remap-path-prefix=$root=/rustyjolt"
platforms=(aarch64-apple-darwin aarch64-apple-ios aarch64-apple-ios-sim)
rustup target add "${platforms[@]}"
rm -rf "$out"

for name in RustyJolt RustyJoltDouble; do
    features=()
    [[ $name == RustyJolt ]] || features=(--features double-precision)
    package=$out/$name
    work=$out/work/$name
    mkdir -p "$work/headers/rustyjoltFFI" "$package"
    # Not the results of a build in this folder
    git -C swift/package ls-files | tar -C swift/package -cT - | tar -xC "$package"

    libraries=()
    for platform in "${platforms[@]}"; do
        cargo build --locked --release --lib --target "$platform" ${features[@]+"${features[@]}"}
        mkdir "$work/$platform"
        cp "$target/$platform/release/librustyjolt_ffi.a" "$work/$platform/"
        libraries+=(-library "$work/$platform/librustyjolt_ffi.a" -headers "$work/headers")
    done
    cargo run --locked --release --features bindgen --bin uniffi-bindgen-swift ${features[@]+"${features[@]}"} -- \
        "$work/aarch64-apple-darwin/librustyjolt_ffi.a" "$work/headers/rustyjoltFFI" \
        --swift-sources --headers --modulemap --module-name rustyjoltFFI --modulemap-filename module.modulemap
    mkdir "$package/Sources"
    mv "$work/headers/rustyjoltFFI/rustyjolt.swift" "$package/Sources/"
    cp swift/arrays.swift "$package/Sources/"

    # Only now, because the generator reads symbols. Most of the size is the bitcode for the LTO of Rust, which Xcode cannot
    # read. The machine code stays the same: `strip` of Xcode would give the functions another order
    for library in "$work"/*/librustyjolt_ffi.a; do
        DYLD_FALLBACK_LIBRARY_PATH=$(rustc --print sysroot)/lib "$(rustc --print target-libdir)/../bin/rust-objcopy" \
            --strip-debug --discard-all --remove-section=__LLVM,__bitcode --remove-section=__LLVM,__cmdline "$library"
    done
    xcodebuild -create-xcframework "${libraries[@]}" -output "$package/rustyjoltFFI.xcframework"

    cp ../../LICENSE "$package/"
    cp "$(rustc --print sysroot)/share/doc/rust/COPYRIGHT-library.html" "$package/RUST.html"
    echo "Sources/rustyjolt.swift and rustyjoltFFI.h are made from templates of UniFFI." > "$package/THIRD_PARTY.txt"
    cargo tree --locked -e normal,no-proc-macro "${platforms[@]/#/--target=}" --no-dedupe --prefix none \
        --format '{p}|{l}|{r}' | grep '|' | grep -v '(/' | sort -u |
        while IFS='|' read -r crate licence source; do
            printf '\n=== %s, %s, %s\n' "$crate" "$licence" "$source"
            # UniFFI has no such file: the readme tells where its licence is. For another crate, `cat` stops the script
            [[ $crate == uniffi* ]] || cat "$cargo"/registry/src/*/"${crate/ v/-}"/LICENSE*
        done >> "$package/THIRD_PARTY.txt"
    if [[ $name == RustyJoltDouble ]]; then
        sed -i '' '/^\/\//!s/RustyJolt/RustyJoltDouble/g' "$package"/{,Example/}Package.swift "$package/Example/Sources/main.swift"
        sed -i '' -E '/^[0-9]\.|\.package\(/s/RustyJolt/RustyJoltDouble/g' "$package/README.md"
    fi
    if grep -raF -m 1 -e "$HOME" -e "$cargo" -e "$root" -e "$(rustc --print sysroot)" "$package"; then
        echo "$package has a path of this computer"
        exit 1
    fi
    (cd "$out" && zip -qry "$name.zip" "$name")
done
du -h "$out"/*.zip "$out"/*/rustyjoltFFI.xcframework/*/*.a
