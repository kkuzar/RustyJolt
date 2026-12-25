#!/bin/bash
# RustyJolt (https://github.com/kkuzar/RustyJolt)
# SPDX-FileCopyrightText: 2026 kuzar
# SPDX-License-Identifier: MIT

# Runs the scenes of kotlin/main.kt in an app with the AAR, on the device of adb: android/test.sh [--features double-precision]
set -euo pipefail
cd "$(dirname "$0")/.."
android/build.sh "$@"
target=$(cd "${CARGO_TARGET_DIR:-../../target}" && pwd)
out=$target/android
hashes=$(for file in examples/*_hashes.rs; do cargo run --locked --release --example "$(basename "$file" .rs)" "$@" || exit; done)

mkdir "$out/scenes"
for file in kotlin/*.kt; do
    [ "$file" = kotlin/arrays.kt ] || { echo "package scenes" && cat "$file"; } > "$out/scenes/$(basename "$file")"
done
"$target/gradle-9.9.4/bin/gradle" -p android "-Pout=$out" --no-daemon -q :app:assembleRelease
adb install -r "$out/build/app/outputs/apk/release/app-release.apk"
adb logcat -c
# shellcheck disable=SC2086,SC2116 # One line of all hashes
adb shell -n am start -W -n rustyjolt.test/scenes.MainActivity --esa hashes "$(echo $hashes | tr ' ' ,)"
for _ in {1..200}; do
    sleep 3
    log=$(adb logcat -d -s System.out AndroidRuntime libc DEBUG)
    [[ $log != *"Kotlin: all passed"* ]] || { echo "$log"; exit 0; }
    [[ $log != *"FATAL EXCEPTION"* && $log != *"Fatal signal"* ]] || break
done
echo "$log"
exit 1
