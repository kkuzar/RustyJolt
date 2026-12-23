#!/bin/bash
# Builds the oracle and writes the golden files: oracle/golden.sh [output root = golden] [records = 32] [seed = 1] [byte]
# byte: fills new memory. Files of 0 and of 255 that differ show that C++ reads memory that it did not write.
set -euo pipefail
cd "$(dirname "$0")/.."
OUT=${1:-golden}
JOBS=()
trap 'kill ${JOBS[@]+"${JOBS[@]}"} 2> /dev/null || true' EXIT
for P in f:OFF d:ON; do
	DIR=target/oracle-${P%:*}
	FLAGS=()
	# The CPU compute loader needs CoreFoundation, which Jolt only links together with Metal
	[ "$(uname)" = Darwin ] && FLAGS+=(-DCMAKE_EXE_LINKER_FLAGS="-framework CoreFoundation")
	cmake -S oracle -B "$DIR" -G Ninja -DCMAKE_CXX_COMPILER="${CXX:-clang++}" -DDOUBLE_PRECISION=${P#*:} ${FLAGS[@]+"${FLAGS[@]}"} > /dev/null
	cmake --build "$DIR"
	mkdir -p "$OUT/${P%:*}"
	"$DIR/jolt-oracle" "$OUT/${P%:*}" "${2:-32}" "${3:-1}" ${4+"$4"} & # It uses one thread
	JOBS+=($!)
	# What is drawn needs a library with the debug renderer
	cmake -S oracle -B "$DIR-draw" -G Ninja -DCMAKE_CXX_COMPILER="${CXX:-clang++}" -DDOUBLE_PRECISION=${P#*:} -DORACLE_DRAW=ON ${FLAGS[@]+"${FLAGS[@]}"} > /dev/null
	cmake --build "$DIR-draw"
	"$DIR-draw/jolt-oracle" "$OUT/${P%:*}" "${2:-32}" "${3:-1}" ${4+"$4"}
	for SCENE in oracle/scenes/*.scene; do
		EXTENSION=jgt
		grep -q '^hashes' "$SCENE" && EXTENSION=jgh
		"$DIR/jolt-oracle" trace "$SCENE" 0 4 "$OUT/${P%:*}/$(basename "$SCENE" .scene).$EXTENSION"
	done
done
for JOB in "${JOBS[@]}"; do wait "$JOB"; done
