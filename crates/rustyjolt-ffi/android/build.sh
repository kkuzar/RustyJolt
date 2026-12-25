#!/bin/bash
# RustyJolt (https://github.com/kkuzar/RustyJolt)
# SPDX-FileCopyrightText: 2026 kuzar
# SPDX-License-Identifier: MIT

# Writes the AAR for arm64 and x86-64 into target/android/maven: android/build.sh [--features double-precision]
# Needs Linux, JDK 17 and the Android SDK (ANDROID_HOME) with its NDK (ANDROID_NDK_HOME).
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p "${CARGO_TARGET_DIR:-../../target}"
target=$(cd "${CARGO_TARGET_DIR:-../../target}" && pwd)
out=$target/android
cargo=${CARGO_HOME:-$HOME/.cargo}
root=$(cd ../.. && pwd)
# Without this, the texts of panics have the folders of this computer
export RUSTFLAGS="${RUSTFLAGS:-} --remap-path-prefix=$cargo=/cargo --remap-path-prefix=$root=/rustyjolt"
rm -rf "$out" && mkdir -p "$out/kotlin"

tools=$ANDROID_NDK_HOME/toolchains/llvm/prebuilt/linux-x86_64/bin
export CARGO_TARGET_AARCH64_LINUX_ANDROID_LINKER=$tools/aarch64-linux-android28-clang
export CARGO_TARGET_X86_64_LINUX_ANDROID_LINKER=$tools/x86_64-linux-android28-clang
for abi in arm64-v8a:aarch64 x86_64:x86_64; do
    triple=${abi#*:}-linux-android
    jni=$out/jni/${abi%:*}
    rustup target add "$triple"
    # New devices have memory pages of 16 KB
    cargo rustc --locked --release --lib --crate-type cdylib --target "$triple" "$@" -- \
        -C link-arg=-Wl,-z,max-page-size=16384
    mkdir -p "$jni" && cp "$target/$triple/release/librustyjolt_ffi.so" "$jni/"
done
cargo run --locked --release --features bindgen --bin uniffi-bindgen "$@" -- generate --language kotlin --no-format \
    --config kotlin/uniffi.toml --out-dir "$out/kotlin" "$out/jni/x86_64/librustyjolt_ffi.so"
cp kotlin/arrays.kt "$out/kotlin/"
"$tools/llvm-strip" "$out"/jni/*/*.so # Only now: the generator needs the symbols
if grep -raF -m 1 -e "$HOME" -e "$cargo" -e "$root" -e "$(rustc --print sysroot)" "$out"/{jni,kotlin}; then
    echo "The AAR would have a path of this computer"
    exit 1
fi

# The texts that an app with the AAR must show, as in swift/package.sh
cp ../../LICENSE "$out/"
cp "$(rustc --print sysroot)/share/doc/rust/COPYRIGHT-library.html" "$out/RUST.html"
echo "rustyjolt.kt is made from templates of UniFFI." > "$out/THIRD_PARTY.txt"
cargo tree --locked -e normal,no-proc-macro --target={aarch64,x86_64}-linux-android --no-dedupe --prefix none \
    --format '{p}|{l}|{r}' | grep '|' | grep -v '(/' | sort -u |
    while IFS='|' read -r crate licence source; do
        printf '\n=== %s, %s, %s\n' "$crate" "$licence" "$source"
        [[ $crate == uniffi* ]] || cat "$cargo"/registry/src/*/"${crate/ v/-}"/LICENSE*
    done >> "$out/THIRD_PARTY.txt"

gradle=$target/gradle-9.9.4
if [ ! -d "$gradle" ]; then
    curl -sSfL --retry 3 -o "$out/gradle.zip" https://services.gradle.org/distributions/gradle-9.9.4-bin.zip
    echo "b2e9488498a2495d12f499d55c9a16fc48b1961ef051d384e13276e333de9f9b  $out/gradle.zip" | sha256sum -c -
    unzip -q "$out/gradle.zip" -d "$out" && mv "$out/gradle-9.9.4" "$gradle"
fi
"$gradle/bin/gradle" -p android "-Pout=$out" --no-daemon -q publish
ls -l "$out"/maven/rustyjolt/rustyjolt/*/*.aar
