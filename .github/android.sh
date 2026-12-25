#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 kuzar
# SPDX-License-Identifier: MIT
# The tests of the libraries, and an app with the AAR, on x86-64 Android, with bionic, in an emulator, on an x86-64 Linux runner of GitHub.
# This is not arm64 Android: the emulator of the SDK for Linux exists only for x86-64 and does not run arm64 images there,
# so arm64 is only type-checked (job `targets` of ci.yml).
set -euo pipefail

# As the runner of cargo: `android.sh run <program> <arguments>`. The device prints the exit code.
if [ "${1-}" = run ]; then
    program=$2
    shift 2
    copy=/data/local/tmp/$(basename "$program")-$$
    adb push "$program" "$copy" >/dev/null
    log=$(mktemp)
    timeout 600 adb shell -n "cd '$PWD' && $copy $*; code=\$?; rm $copy; echo EXIT=\$code" | tee "$log"
    code=$(sed -n 's/^EXIT=//p' "$log" | tail -n 1)
    exit "${code:-1}"
fi

# The tests find their files with the path of the crate at compile time, so the build and the device use the same one
root=/data/local/tmp/rustyjolt
sudo mkdir -p $root
sudo chown -R "$USER" /data/local/tmp
cp -a . $root
cd $root

echo 'KERNEL=="kvm", GROUP="kvm", MODE="0666", OPTIONS+="static_node=kvm"' | sudo tee /etc/udev/rules.d/99-kvm.rules
sudo udevadm control --reload-rules
sudo udevadm trigger --name-match=kvm
export PATH=$ANDROID_HOME/cmdline-tools/latest/bin:$ANDROID_HOME/platform-tools:$ANDROID_HOME/emulator:$PATH
export ANDROID_AVD_HOME=$HOME/avd
image='system-images;android-34;default;x86_64'
sdkmanager --install platform-tools emulator "$image" < <(yes) >/dev/null
mkdir -p "$ANDROID_AVD_HOME"
echo no | avdmanager create avd --force -n test -k "$image" >/dev/null
emulator -avd test -no-window -no-audio -no-boot-anim -no-snapshot -wipe-data -gpu swiftshader_indirect \
    -cores 4 -memory 4096 >/tmp/emulator.log 2>&1 &
trap 'adb emu kill >/dev/null 2>&1 || true' EXIT
timeout 300 adb wait-for-device shell 'while [ "$(getprop sys.boot_completed)" != 1 ]; do sleep 2; done' ||
    { tail -n 50 /tmp/emulator.log; exit 1; }

# The crate folders are the working directories of the tests
for folder in crates/*/ third_party/JoltPhysics/Jolt oracle; do adb shell -n mkdir -p "$root/$folder"; done
for folder in golden third_party/JoltPhysics/Assets third_party/JoltPhysics/Jolt/Shaders oracle/scenes; do adb push "$folder" "$root/$folder" >/dev/null; done

rustup target add x86_64-linux-android
export CARGO_TARGET_X86_64_LINUX_ANDROID_LINKER=$ANDROID_NDK_HOME/toolchains/llvm/prebuilt/linux-x86_64/bin/x86_64-linux-android34-clang
export CARGO_TARGET_X86_64_LINUX_ANDROID_RUNNER="$root/.github/android.sh run"
export CARGO_PROFILE_DEV_DEBUG=0
cargo test --target x86_64-linux-android -p rustyjolt-math -p rustyjolt-core -p rustyjolt-geometry -p rustyjolt-physics
crates/rustyjolt-ffi/android/test.sh
