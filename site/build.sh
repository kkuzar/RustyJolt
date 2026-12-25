#!/usr/bin/env bash
# RustyJolt (https://github.com/kkuzar/RustyJolt)
# SPDX-FileCopyrightText: 2026 kuzar
# SPDX-License-Identifier: MIT

# Makes the site in target/site: the landing page, the guide (mdBook) and the API (rustdoc). Needs mdbook and python3.
set -euo pipefail
cd "$(dirname "$0")/.."

out=$PWD/target/site
target=${CARGO_TARGET_DIR:-target}
rm -rf "$out" target/site-book "$target/doc"

python3 site/links.py prepare target/site-book/src
cp site/book.toml target/site-book/
cp site/SUMMARY.md target/site-book/src/
"${MDBOOK:-mdbook}" build target/site-book -d "$out/guide"

# The crates that users need: `rustyjolt`, the crates that it gives a name, the GPU backend and the FFI
crates=(rustyjolt rustyjolt-compute rustyjolt-core rustyjolt-debug rustyjolt-geometry rustyjolt-math
    rustyjolt-physics rustyjolt-stream rustyjolt-compute-wgpu rustyjolt-ffi)
RUSTDOCFLAGS="-D warnings" cargo doc --no-deps "${crates[@]/#/--package=}" --features rustyjolt/debug-renderer,rustyjolt/profile
cp -R "$target/doc" "$out/api"
rm -f "$out/api/.lock"
echo '<!doctype html><meta charset="utf-8"><meta http-equiv="refresh" content="0; url=rustyjolt/index.html"><title>RustyJolt API</title><a href="rustyjolt/index.html">RustyJolt API</a>' > "$out/api/index.html"

cp site/index.html site/scene.js "$out/"
python3 site/links.py check "$out"
du -sh "$out"
