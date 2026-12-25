# A new version of Jolt

How to bring RustyJolt to a new official release of Jolt. The text is for people and for coding agents.

RustyJolt follows only official releases, not the `master` branch of Jolt. Once a week the workflow [`jolt-release.yml`](../.github/workflows/jolt-release.yml) looks for a release that has commits which `third_party/JoltPhysics` does not have. If there is one, it opens an issue, or it fails with the name of the release if the issues of the repository are off. That starts this work. The first version of RustyJolt is the exception: commit `44fbfa7b` is 51 commits after v5.7.0.

## 1. See what changed

Set `OLD` to the commit of the submodule and `NEW` to the tag of the release.

    OLD=$(git rev-parse HEAD:third_party/JoltPhysics)
    NEW=v5.8.0
    git -C third_party/JoltPhysics fetch --tags --unshallow || git -C third_party/JoltPhysics fetch --tags
    git -C third_party/JoltPhysics log --oneline $OLD..$NEW -- Jolt UnitTests Samples PerformanceTest
    git -C third_party/JoltPhysics diff --stat $OLD $NEW -- Jolt

Read `Docs/ReleaseNotes.md` and `Docs/APIChanges.md` of the new version. Then write one line for each commit into the issue or the pull request:

| Kind | What to do |
|---|---|
| Changes results | Port it. The golden files change |
| New function or class | Port it, with an oracle module and a golden test |
| Changes the format of saved data | Port it, and say it in the release notes |
| Only speed | Port it if the bits stay equal and it helps Rust. Else write why not |
| Only for a compiler, a platform, the build or the C++ allocators | Nothing. Write why not |

## 2. Move the submodule

Make a branch. In its first commit, change only the submodule and what C++ gives. Before `golden.sh`, put the new `Pyramid` hashes of `third_party/JoltPhysics/.github/workflows/determinism_check.yml` into the `expect` line of `oracle/scenes/Pyramid.scene` (single, then double precision): on another hash the script stops.

    git -C third_party/JoltPhysics checkout $NEW
    oracle/golden.sh        # writes golden/
    oracle/samples.sh       # writes oracle/samples/golden/
    cargo xtask wgsl        # if a shader changed. Needs slangc
    cargo xtask manifest --todo

- Now tests fail. That is right: the failures and the list of `--todo` are the work.
- The golden files that did not change show which modules need nothing.
- If the oracle does not compile, correct `oracle/src/`, never the submodule.
- The hashes in `crates/rustyjolt-perf/tests` come from the same file of Jolt. Take the new ones.

## 3. Port

Work in the order of the crates: math, core, geometry, physics, then the samples. Use one commit for each change of Jolt, and name the commit or the pull request of Jolt in the message. For each one:

1. Port the C++ tests first, with `// CPP: File::Case`. They must fail.
2. Port the code. The rules are in [AGENTS.md](../AGENTS.md).
3. Compare with C++ in single and double precision, also with random inputs.
4. If the change touches a proved part, change the Lean model, the Kani proof or the loom test too. [verification.md](verification.md) names them.
5. Someone else reviews it.

If C++ corrected a fault that RustyJolt already handles in another way, look at "What is different on purpose" in [migration.md](migration.md): the special case may go away.

## 4. Finish

- [ ] `cargo xtask manifest --check` has nothing to do, and `ported` in `tests/manifest.txt` is the new number. A new `waived` line needs the approval of the owner.
- [ ] All jobs of CI are green, also `reference`, which compares new inputs with the new C++.
- [ ] The workflows `Samples`, `Android` and `Bindings` are green.
- [ ] The speed is measured again if a hot part changed: `oracle/speed/run.py`, then `BENCHMARKS.md`.
- [ ] The commit of Jolt is new in `README.md` and `ROADMAP.md`, and the number of tests and samples in `README.md`.
- [ ] `migration.md` names new and changed functions.
- [ ] The version in `Cargo.toml` is higher. The release notes say which release of Jolt it follows, and if results or saved data changed.

Do not merge a part of this work: `master` always follows one version of Jolt completely.
