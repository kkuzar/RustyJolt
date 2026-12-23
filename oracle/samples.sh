#!/bin/bash
# Builds the C++ samples and writes their golden files: oracle/samples.sh [output root = oracle/samples/golden] [class ...]
set -euo pipefail
cd "$(dirname "$0")/.."
OUT=${1:-oracle/samples/golden}
shift || true
WORK=$(mktemp -d)
trap 'rm -r "$WORK"' EXIT
for P in f:OFF d:ON; do
	DIR=$PWD/target/samples-${P%:*}
	cmake -S oracle/samples -B "$DIR" -G Ninja -DCMAKE_CXX_COMPILER="${CXX:-clang++}" -DDOUBLE_PRECISION=${P#*:} > /dev/null
	cmake --build "$DIR"
	mkdir -p "$OUT/${P%:*}"
	FOLDER=$(cd "$OUT/${P%:*}" && pwd)
	# 4 processes at once. Each has its own folder, because LoadSnapshotTest reads a file that SimpleTest writes
	if [ $# -gt 0 ]; then printf '%s\n' "$@"; else cat "$DIR/samples.txt"; fi |
		xargs -P 4 -I NAME sh -c 'mkdir -p "$2/NAME" && cd "$2/NAME" && "$0" golden NAME "$1"' "$DIR/jolt-samples" "$FOLDER" "$WORK"
done
