#!/bin/bash
# RustyJolt (https://github.com/kkuzar/RustyJolt)
# SPDX-FileCopyrightText: 2026 kuzar
# SPDX-License-Identifier: MIT

# Uses the files of package.sh in a new project, outside of the repository: the tests of swift/ must pass and give the
# hashes of Rust, on macOS and in the iOS simulator. For an iPhone it only builds.
set -euo pipefail
shopt -s extglob
cd "$(dirname "$0")/.."
packages=$(cd "${CARGO_TARGET_DIR:-../../target}/swift-package" && pwd)
new=$(mktemp -d)
devices=$(xcrun simctl list devices available)
phone=$(sed -nE 's/^ *iPhone.*\(([0-9A-F-]{36})\).*/\1/p' <<< "$devices" | tail -1)
trap '[[ $devices == *"$phone) (Booted)"* ]] || xcrun simctl shutdown "$phone" 2> /dev/null || true; rm -rf "$new"' EXIT

for name in RustyJolt RustyJoltDouble; do
    features=()
    [[ $name == RustyJolt ]] || features=(--features double-precision)
    hashes=$(for file in examples/*_hashes.rs; do
        cargo run --locked --release --example "$(basename "$file" .rs)" ${features[@]+"${features[@]}"} || exit
    done)

    unzip -q "$packages/$name.zip" -d "$new"
    check=$new/Check$name
    mkdir -p "$check/Sources"
    for file in swift/!(arrays|must_not_compile).swift; do
        { echo "import $name"; cat "$file"; } > "$check/Sources/$(basename "$file")"
    done
    cat > "$check/Package.swift" <<EOF
// swift-tools-version: 6.0
import PackageDescription
let package = Package(
    name: "Check", platforms: [.macOS(.v15), .iOS(.v18)], dependencies: [.package(path: "../$name")],
    targets: [.executableTarget(name: "Check", dependencies: ["$name"], path: "Sources")])
EOF
    # shellcheck disable=SC2086 # One argument for each hash
    (
        cd "$check"
        swift run -c release Check $hashes
        build=(xcodebuild build -quiet -scheme Check -configuration Release -derivedDataPath build)
        "${build[@]}" -destination "id=$phone"
        "${build[@]}" -destination generic/platform=iOS CODE_SIGNING_ALLOWED=NO
        xcrun simctl bootstatus "$phone" -b > /dev/null
        xcrun simctl spawn "$phone" "$PWD/build/Build/Products/Release-iphonesimulator/Check" $hashes
        cd "../$name/Example" && swift run -c release
    )
done
echo "The packages work"
