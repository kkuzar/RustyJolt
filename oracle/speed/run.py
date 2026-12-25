#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 kuzar
# SPDX-License-Identifier: MIT
"""Measures the step time of Jolt (C++) and of RustyJolt on this machine: oracle/speed/run.py [options]

Builds the programs in target/speed, runs them in turns, checks that all give the same result, prints the ratios and
writes target/speed/raw.csv. Needs cmake, ninja, clang++ and cargo (and lld if the linker cannot do LTO).

Programs: cpp-lto (Jolt as it ships), cpp (without LTO), rust, and on x86-64 rust-v3 (-C target-cpu=x86-64-v3).
A time is the mean step time, where each step is the smallest of the rounds. A ratio above 1 means: slower."""
import argparse, csv, json, os, platform, re, shutil, statistics, subprocess, sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "target" / "speed"
X86 = platform.machine().lower() in ("x86_64", "amd64")
# name: (steps, motion quality; None for a file of oracle/scenes, which decides itself)
SCENES = {
    "HighSpeed": (150, "LinearCast"), "Tanks": (300, None), "Cars": (300, None), "Ragdoll": (250, "LinearCast"),
    "ConvexVsMesh": (300, "LinearCast"), "MeshTerrain": (120, None), "LargeMesh": (300, "LinearCast"),
    "HeightFieldTerrain": (120, None), "CharacterVirtual": (300, "Discrete"), "Cloth": (200, None),
    "SoftMany": (120, None), "Pyramid": (250, "LinearCast"),
}
# Scenes that are a file for both programs. Pyramid is built into both (RustyJolt reads it from oracle/scenes itself)
FILES = {name for name, (_, quality) in SCENES.items() if quality is None}
PROGRAMS = ["cpp-lto", "cpp", "rust"] + (["rust-v3"] if X86 else [])
RATIOS = [("rust", "cpp-lto"), ("rust", "cpp"), ("cpp", "cpp-lto")] + ([("rust-v3", "cpp-lto"), ("rust-v3", "rust")] if X86 else [])


def output(*command, **options):
    return subprocess.run(command, check=True, capture_output=True, text=True, cwd=ROOT, **options).stdout


def build(program):
    """Builds a program and returns its path."""
    folder = OUT / program
    if program.startswith("cpp"):
        lto = "ON" if program == "cpp-lto" else "OFF"
        output("cmake", "-S", "oracle/speed", "-B", str(folder), "-G", "Ninja",
               "-DCMAKE_CXX_COMPILER=" + os.environ.get("CXX", "clang++"), "-DINTERPROCEDURAL_OPTIMIZATION=" + lto)
        commands = json.loads((folder / "compile_commands.json").read_text())
        # CMake only warns when it cannot do LTO, so look at what it does
        if any(("-flto" in c["command"]) != (lto == "ON") for c in commands):
            sys.exit(f"{program}: LTO should be {lto}")
        subprocess.run(["cmake", "--build", str(folder)], check=True, stdout=sys.stderr)
        jolt = next(c["command"] for c in commands if c["file"].endswith("PhysicsSystem.cpp"))
        flags = lambda command: " ".join(w for w in command.split()[1:] if w.startswith(("-O", "-f", "-m", "-std", "-D")))
        print(f"{program}: compile {flags(jolt)}")
        link = output("ninja", "-C", str(folder), "-t", "commands", "speed").strip().splitlines()[-1]
        print(f"{program}: link {flags(link)}")
        if shutil.which("readelf"):
            comment = output("readelf", "-p", ".comment", str(folder / "speed"))
            print(f"{program}: linked by " + ("lld" if "LLD" in comment else "the system linker"))
        return folder / "speed"
    env = dict(os.environ, CARGO_TARGET_DIR=str(folder))
    if program == "rust-v3":
        env["RUSTFLAGS"] = "-C target-cpu=x86-64-v3"
    subprocess.run(["cargo", "build", "--release", "-p", "rustyjolt-perf"], check=True, cwd=ROOT, env=env)
    print(f"{program}: cargo build --release, RUSTFLAGS={env.get('RUSTFLAGS', '')!r}")
    return folder / "release" / "rustyjolt-perf"


def run(program, path, scene, threads):
    """One run: the time of each step in ms and the hash."""
    steps, quality = SCENES[scene]
    cpp = program.startswith("cpp")
    name = scene
    if scene in FILES:
        name = str(ROOT / "oracle" / "scenes" / f"{scene}.scene") if cpp else f"{scene}.scene"
    quality = quality or "Discrete"
    folder = OUT / "run" / program
    folder.mkdir(parents=True, exist_ok=True)
    result = subprocess.run([str(path), f"-s={name}", f"-t={threads}", f"-i={steps}", f"-q={quality}", "-f"], cwd=folder,
                            env=dict(os.environ, RUSTYJOLT_LARGE_MESH_MAX_N="2000"), capture_output=True, text=True)
    found = re.search(r"^(?:Discrete|LinearCast), .*(0x\w+)", result.stdout, re.M)
    if result.returncode or not found:
        sys.exit(f"{program} {scene} failed:\n{result.stdout[-2000:]}{result.stderr[-2000:]}")
    lines = (folder / f"per_frame_{quality.lower()}_th{threads}.csv").read_text().split("\n")[1:]
    times = [float(line.split(",")[1]) for line in lines if line]
    assert len(times) == steps, (program, scene, len(times))
    return times, found[1]


def cpu_model():
    if shutil.which("lscpu"):
        return re.search(r"Model name:\s*(.*)", output("lscpu"))[1]
    if sys.platform == "darwin":
        return output("sysctl", "-n", "machdep.cpu.brand_string").strip()
    return platform.processor()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--rounds", type=int, default=3)
    parser.add_argument("--threads", default="1,8")
    parser.add_argument("--scenes", default=",".join(SCENES))
    parser.add_argument("--programs", default=",".join(PROGRAMS))
    parser.add_argument("--runner", default="local", help="the name of this machine in the CSV")
    options = parser.parse_args()
    programs, scenes = options.programs.split(","), options.scenes.split(",")
    threads = [int(t) for t in options.threads.split(",")]
    arch, cpu = "x86-64" if X86 else platform.machine(), cpu_model()

    print(f"CPU: {cpu}, {arch}, {os.cpu_count()} threads")
    for command in ([os.environ.get("CXX", "clang++"), "--version"], ["rustc", "-vV"], ["cmake", "--version"],
                    ["ld.lld", "--version"], ["ld", "--version"]):
        if shutil.which(command[0]):
            text = subprocess.run(command, capture_output=True, text=True, cwd=ROOT).stdout.strip()
            if text:
                print(text if command[0] == "rustc" else text.splitlines()[0])
    print(re.search(r"\[profile\.release\][^\[]*", (ROOT / "Cargo.toml").read_text())[0].strip())

    OUT.mkdir(parents=True, exist_ok=True)
    # PerformanceTest looks for Assets above its own folder
    if not (OUT / "Assets").exists():
        (OUT / "Assets").symlink_to(ROOT / "third_party" / "JoltPhysics" / "Assets")
    paths = {program: build(program) for program in programs}
    sys.stdout.flush()

    rows, hashes = [], {}
    for scene in scenes:
        times = {}
        for round_ in range(options.rounds):
            for t in threads:
                for program in programs if round_ % 2 == 0 else programs[::-1]:
                    steps, hash_ = run(program, paths[program], scene, t)
                    times.setdefault((t, program), []).append(steps)
                    hashes.setdefault(scene, {}).setdefault(hash_, set()).add(f"{program}/{t}")
        for t in threads:
            for program in programs:
                ms = statistics.fmean(map(min, zip(*times[t, program])))
                found = ",".join(sorted(h for h, who in hashes[scene].items() if f"{program}/{t}" in who))
                rows.append([options.runner, cpu, arch, t, scene, program, f"{ms:.3f}", found])
                print("R", ",".join(map(str, rows[-1])), flush=True)

    with open(OUT / "raw.csv", "w", newline="") as file:
        writer = csv.writer(file, lineterminator="\n")
        writer.writerow("runner cpu_model arch threads scene program ms_per_step hash".split())
        writer.writerows(rows)

    ratios = [(a, b) for a, b in RATIOS if a in programs and b in programs]
    ms = {(row[3], row[4], row[5]): float(row[6]) for row in rows}
    for t in threads:
        print(f"\n{t} thread(s), {cpu}\n\n| Scene | " + " | ".join(f"{a} / {b}" for a, b in ratios) + " |")
        print("|---" * (len(ratios) + 1) + "|")
        for scene in scenes:
            print(f"| {scene} | " + " | ".join(f"{ms[t, scene, a] / ms[t, scene, b]:.2f}" for a, b in ratios) + " |")
    different = {scene: found for scene, found in hashes.items() if len(found) > 1}
    print(f"\nWrote {OUT / 'raw.csv'}")
    if different:
        for scene, found in different.items():
            print(f"DIFFERENT RESULTS in {scene}:", {h: sorted(who) for h, who in found.items()})
        sys.exit(1)
    print("All programs and thread counts give the same hash in each scene.")


if __name__ == "__main__":
    main()
