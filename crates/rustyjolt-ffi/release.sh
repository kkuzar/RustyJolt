#!/bin/bash
# RustyJolt (https://github.com/kkuzar/RustyJolt)
# SPDX-FileCopyrightText: 2026 kuzar
# SPDX-License-Identifier: MIT

# Writes files of a release into target/release-files. Publishes nothing.
#   release.sh linux-x86_64|linux-aarch64|macos-aarch64|macos-x86_64|windows-x86_64
#       The libraries of one system in both precisions, on that system (macos-x86_64: on an arm64 Mac, not run there).
#       Needs a JDK and kotlinc; macOS needs Xcode, Windows needs clang, MSVC, 7z and Git Bash.
#   release.sh swift          The Swift packages of swift/package.sh, tested by swift/test_package.sh (macOS)
#   release.sh android        The AARs of android/build.sh
#   release.sh check v1.2.3   Fails if the tag does not fit the version
set -euo pipefail
shopt -s extglob nocaseglob # Some crates call it `license-mit`
cd "$(dirname "$0")"
version=$(sed -nE 's/^version = "(.*)"$/\1/p' ../../Cargo.toml)

if [[ $1 == check ]]; then
    [[ $2 == "v$version" ]] || { echo "The tag $2 is not v$version of Cargo.toml"; exit 1; }
    grep -qF "version = \"$version\"" android/build.gradle.kts || { echo "android/build.gradle.kts has another version"; exit 1; }
    exit
fi

target=${CARGO_TARGET_DIR:-../../target}
mkdir -p "$target/release-files"
files=$(cd "$target/release-files" && pwd)

# What these libraries are: for the README.txt of each archive
about() {
    cat <<EOF
RustyJolt $version: $1
https://github.com/kkuzar/RustyJolt

These libraries are the crate rustyjolt-ffi: the interface of UniFFI for Swift and Kotlin. They are NOT a hand-made
C API. Their C symbols are those that UniFFI generates, and they can change with each version. Use the bindings of the
same release. Rust programs do not need these files: they use the crate \`rustyjolt\`.

The library contains UniFFI 0.33.0 under the Mozilla Public License 2.0, source: https://github.com/mozilla/uniffi-rs
See LICENSE, RUST.html and THIRD_PARTY.txt, and "Licence" in crates/rustyjolt-ffi/README.md.
EOF
}

if [[ $1 == swift ]]; then
    swift/package.sh
    swift/test_package.sh
    cp "$target/swift-package/RustyJolt.zip" "$files/rustyjolt-$version-swift.zip"
    cp "$target/swift-package/RustyJoltDouble.zip" "$files/rustyjolt-$version-swift-double.zip"
    ls -l "$files"
    exit
fi

if [[ $1 == android ]]; then
    for suffix in "" -double; do
        features=()
        [[ -z $suffix ]] || features=(--features double-precision)
        android/build.sh ${features[@]+"${features[@]}"} # Removes what it wrote before
        {
            about "Android, arm64-v8a and x86_64${suffix:+, double precision}"
            echo
            echo "maven/ is a Maven repository with the AAR rustyjolt:rustyjolt:$version, for Android 9 (API 28) or later."
            echo "The AARs of both precisions have this name, so use one of them."
        } > "$target/android/README.txt"
        archive=$files/rustyjolt-$version-android$suffix.zip
        rm -f "${archive:?}"
        (cd "$target/android" && zip -qr "$archive" maven LICENSE RUST.html THIRD_PARTY.txt README.txt)
    done
    ls -l "$files"
    exit
fi

system=$1
run=true
case $system in
    linux-x86_64) triple=x86_64-unknown-linux-gnu ;;
    linux-aarch64) triple=aarch64-unknown-linux-gnu ;;
    macos-aarch64) triple=aarch64-apple-darwin ;;
    macos-x86_64) triple=x86_64-apple-darwin run=false ;;
    windows-x86_64) triple=x86_64-pc-windows-msvc ;;
    *) echo "Unknown system: $system"; exit 1 ;;
esac
rustup target add "$triple"

cargo=${CARGO_HOME:-$HOME/.cargo}
root=$(cd ../.. && pwd)
sysroot=$(rustc --print sysroot)
remap=("$cargo" "$root")
secret=("$HOME" "$cargo" "$root" "$sysroot")
rustc_args=(--print native-static-libs)
static=librustyjolt_ffi.a
separator=:
case $system in
    linux-*)
        dynamic=librustyjolt_ffi.so
        rustc_args+=(-C "link-arg=-Wl,-soname,$dynamic")
        ;;
    macos-*)
        export MACOSX_DEPLOYMENT_TARGET=11.0
        dynamic=librustyjolt_ffi.dylib
        rustc_args+=(-C "link-arg=-Wl,-install_name,@rpath/$dynamic")
        ;;
    windows-*)
        dynamic=rustyjolt_ffi.dll static=rustyjolt_ffi.lib separator=';'
        # Else the DLL has the full path of its PDB
        rustc_args+=(-C "link-arg=/PDBALTPATH:%_PDB%")
        # The compiler sees paths of Windows, not of Git Bash
        remap=("$(cygpath -w "$cargo")" "$(cygpath -w "$root")")
        secret+=("${remap[@]}" "$(cygpath -w "$HOME")" "$(cygpath -m "$HOME")" "$(cygpath -m "$cargo")" "$(cygpath -m "$root")")
        cargo=$(cygpath -u "$cargo")
        ;;
esac
# Without this, the texts of panics have the folders of this computer
export RUSTFLAGS="${RUSTFLAGS:-} --remap-path-prefix=${remap[0]}=/cargo --remap-path-prefix=${remap[1]}=/rustyjolt"

jna=$target/jna-5.19.1.jar
if $run; then
    [[ -f $jna ]] || curl -sSf --retry 3 -o "$jna" https://repo1.maven.org/maven2/net/java/dev/jna/jna/5.19.1/jna-5.19.1.jar
    echo "4fb141dd8ef6b0585ffceea4bc49602fbc6312fa977e2c488794ea3e6aafecae  $jna" |
        if command -v sha256sum > /dev/null; then sha256sum -c -; else shasum -a 256 -c -; fi
fi

for suffix in "" -double; do
    features=()
    precision=single
    [[ -z $suffix ]] || { features=(--features double-precision) precision=double; }
    name=rustyjolt-$version-$system$suffix
    work=$target/release-work/$name
    out=$work/$name
    rm -rf "${work:?}"
    mkdir -p "$out/lib" "$out/swift" "$out/kotlin"

    cargo rustc --color never --locked --release --lib --crate-type cdylib,staticlib --target "$triple" \
        ${features[@]+"${features[@]}"} -- "${rustc_args[@]}" 2>&1 | tee "$work/build.log"
    native=$(sed -n 's/.*native-static-libs: //p' "$work/build.log" | tail -1 | tr -d '\r')
    [[ -n $native ]]
    built=$target/$triple/release
    cp "$built/$dynamic" "$built/$static" "$out/lib/"
    [[ $system != windows-* ]] || cp "$built/$dynamic.lib" "$out/lib/"

    # From the unstripped library: the generator reads its symbols
    cargo run --locked --release --features bindgen --bin uniffi-bindgen-swift ${features[@]+"${features[@]}"} -- \
        "$built/$dynamic" "$out/swift" \
        --swift-sources --headers --modulemap --module-name rustyjoltFFI --modulemap-filename module.modulemap
    cargo run --locked --release --features bindgen --bin uniffi-bindgen ${features[@]+"${features[@]}"} -- \
        generate --language kotlin --no-format --config kotlin/uniffi.toml --out-dir "$work/kotlin" "$built/$dynamic"
    cp "$work/kotlin/rustyjolt/rustyjolt.kt" kotlin/arrays.kt "$out/kotlin/"
    cp swift/arrays.swift "$out/swift/"

    # Release builds have no debug information of their own, but the standard library of Rust has it
    objcopy="$(rustc --print target-libdir)/../bin/rust-objcopy"
    case $system in
        linux-*)
            LD_LIBRARY_PATH=$sysroot/lib "$objcopy" --strip-debug "$out/lib/$dynamic"
            LD_LIBRARY_PATH=$sysroot/lib "$objcopy" --strip-debug --remove-section=.llvmbc --remove-section=.llvmcmd "$out/lib/$static"
            ;;
        macos-*)
            strip -S "$out/lib/$dynamic"
            # As in swift/package.sh
            DYLD_FALLBACK_LIBRARY_PATH=$sysroot/lib "$objcopy" --strip-debug --discard-all \
                --remove-section=__LLVM,__bitcode --remove-section=__LLVM,__cmdline "$out/lib/$static"
            ;;
    esac # Windows: the debug information of a DLL is in the PDB, which is not in the archive

    case $system in
        linux-*)
            glibc=$(objdump -T "$out/lib/$dynamic" | grep -o 'GLIBC_[0-9.]*' | sort -Vu | tail -1)
            needs="The dynamic library needs glibc ${glibc#GLIBC_} or later (measured with objdump). The static library was
built with $(getconf GNU_LIBC_VERSION); it gets its glibc functions from your link."
            ;;
        macos-*)
            minos=$(otool -l "$out/lib/$dynamic" | awk '$1 == "minos" { print $2 }')
            needs="macOS $minos or later (measured with otool)."
            $run || needs+=$'\n'"These files were cross-compiled on an arm64 Mac and were never run."
            ;;
        windows-*) needs="The static library uses the dynamic C runtime of MSVC (/MD)." ;;
    esac
    {
        about "$system, $precision precision"
        cat <<EOF

lib/     the dynamic library and the static library$([[ $system != windows-* ]] || echo ", and $dynamic.lib to link with the DLL")
swift/   rustyjolt.swift, arrays.swift, rustyjoltFFI.h, module.modulemap
kotlin/  rustyjolt.kt, arrays.kt (package rustyjolt; needs JNA: net.java.dev.jna:jna:5.19.1)

$needs
System libraries that the static library needs (rustc --print native-static-libs):
    $native
The libraries with single and with double precision have the same names and symbols: use one of them.
EOF
    } > "$out/README.txt"

    cp ../../LICENSE "$out/"
    cp "$sysroot/share/doc/rust/COPYRIGHT-library.html" "$out/RUST.html"
    echo "rustyjolt.swift, rustyjoltFFI.h and rustyjolt.kt are made from templates of UniFFI." > "$out/THIRD_PARTY.txt"
    # As in swift/package.sh
    cargo tree --locked -e normal,no-proc-macro "--target=$triple" ${features[@]+"${features[@]}"} --no-dedupe \
        --prefix none --format '{p}|{l}|{r}' | tr -d '\r' | grep '|' | grep -v ' (.*[/\\]crates[/\\]' | sort -u |
        while IFS='|' read -r crate licence source; do
            printf '\n=== %s, %s, %s\n' "$crate" "$licence" "$source"
            # UniFFI has no such file: the readme tells where its licence is. For another crate, `cat` stops the script
            [[ $crate == uniffi* ]] || cat "$cargo"/registry/src/*/"${crate/ v/-}"/LICENSE*
        done >> "$out/THIRD_PARTY.txt"

    for text in "${secret[@]}"; do
        if grep -raF -m 1 -e "$text" "$out"; then
            echo "$name has a path of this computer: $text"
            exit 1
        fi
    done

    if [[ $system == windows-* ]]; then
        archive=$files/$name.zip
        rm -f "${archive:?}"
        (cd "$work" && 7z a -bso0 -tzip "$archive" "$name")
    else
        archive=$files/$name.tar.gz
        COPYFILE_DISABLE=1 tar -czf "$archive" -C "$work" "$name"
    fi
    ls -l "$out/lib"
    cat "$out/README.txt"
    $run || continue

    # The tests use only what comes out of the archive
    mkdir "$work/test"
    if [[ $system == windows-* ]]; then
        7z x -bso0 "$archive" "-o$work/test"
    else
        tar -xzf "$archive" -C "$work/test"
    fi
    got=$work/test/$name
    cp "$jna" "$work/test/jna.jar"
    hashes=$(for file in examples/*_hashes.rs; do
        cargo run --locked --release --example "$(basename "$file" .rs)" ${features[@]+"${features[@]}"} || exit
    done | tr -d '\r')

    # The dynamic library: the scenes in Kotlin
    kotlinc -cp "$work/test/jna.jar" "$got/kotlin/rustyjolt.kt" "$got/kotlin/arrays.kt" kotlin/!(arrays).kt \
        -include-runtime -d "$work/test/test.jar"
    # shellcheck disable=SC2086 # One argument for each hash
    java "-Djna.library.path=$got/lib" -cp "$work/test/test.jar$separator$work/test/jna.jar" MainKt $hashes

    # The static library, alone in its folder
    mkdir "$work/test/static"
    cp "$got/lib/$static" "$work/test/static/"
    if [[ $system == macos-* ]]; then
        # The scenes in Swift
        env -u MACOSX_DEPLOYMENT_TARGET swiftc -swift-version 6 -O -I "$got/swift" swift/!(arrays|must_not_compile).swift \
            "$got/swift/rustyjolt.swift" "$got/swift/arrays.swift" -L "$work/test/static" -lrustyjolt_ffi -o "$work/test/swift"
        # shellcheck disable=SC2086 # One argument for each hash
        "$work/test/swift" $hashes
        continue
    fi
    # On the other systems a C program, with the libraries of README.txt
    contract=$(sed -n 's/.*bindings_contract_version = \([0-9]*\).*/\1/p' "$got/kotlin/rustyjolt.kt")
    cat > "$work/test/contract.c" <<EOF
#include <stdint.h>
#include <stdio.h>
uint32_t ffi_rustyjolt_ffi_uniffi_contract_version(void);
int main(void) {
    uint32_t version = ffi_rustyjolt_ffi_uniffi_contract_version();
    printf("contract version %u\n", (unsigned)version);
    return version != $contract;
}
EOF
    if [[ $system == linux-* ]]; then
        # shellcheck disable=SC2086 # One argument for each library
        cc "$work/test/contract.c" "$work/test/static/$static" $native -o "$work/test/contract"
        "$work/test/contract"
    else
        libraries=()
        for library in $native; do
            case $library in
                /*) libraries+=(-Xlinker "$library") ;;
                *) libraries+=("-l${library%.lib}") ;;
            esac
        done
        MSYS2_ARG_CONV_EXCL='*' clang -fms-runtime-lib=dll "$work/test/contract.c" "$work/test/static/$static" \
            "${libraries[@]}" -o "$work/test/contract.exe"
        "$work/test/contract.exe"
        # And the import library of the DLL
        clang "$work/test/contract.c" "$got/lib/$dynamic.lib" -o "$got/lib/contract.exe"
        "$got/lib/contract.exe"
    fi
done
ls -l "$files"
