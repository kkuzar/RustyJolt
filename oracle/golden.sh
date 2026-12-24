#!/bin/bash
# Builds the oracle and writes the golden files: oracle/golden.sh [output root = golden] [records = 32] [seed = 1] [byte]
# PRECISION=f or d: only that precision, for a job that reads only one.
# byte: fills new memory. Files of 0 and of 255 that differ show that C++ reads memory that it did not write.
set -euo pipefail
cd "$(dirname "$0")/.."
OUT=${1:-golden}
CORES=$(getconf _NPROCESSORS_ONLN)
for P in f:OFF d:ON; do
	[[ ${PRECISION:-${P%:*}} == "${P%:*}" ]] || continue
	DIR=target/oracle-${P%:*}
	FLAGS=()
	# The CPU compute loader needs CoreFoundation, which Jolt only links together with Metal
	[ "$(uname)" = Darwin ] && FLAGS+=(-DCMAKE_EXE_LINKER_FLAGS="-framework CoreFoundation")
	cmake -S oracle -B "$DIR" -G Ninja -DCMAKE_CXX_COMPILER="${CXX:-clang++}" -DDOUBLE_PRECISION=${P#*:} ${FLAGS[@]+"${FLAGS[@]}"} > /dev/null
	cmake --build "$DIR"
	# What is drawn needs a library with the debug renderer
	cmake -S oracle -B "$DIR-draw" -G Ninja -DCMAKE_CXX_COMPILER="${CXX:-clang++}" -DDOUBLE_PRECISION=${P#*:} -DORACLE_DRAW=ON ${FLAGS[@]+"${FLAGS[@]}"} > /dev/null
	cmake --build "$DIR-draw"
	mkdir -p "$OUT/${P%:*}"
	# A process for each module of both programs, at most one per core. It fails when one of them fails
	export FOLDER="$OUT/${P%:*}" RECORDS="${2:-32}" SEED="${3:-1}" BYTE="${4-}"
	for BIN in "$DIR/jolt-oracle" "$DIR-draw/jolt-oracle"; do "$BIN" modules | sed "s|^|$BIN |"; done |
		xargs -n 2 -P "$CORES" sh -c 'ORACLE_MODULE=$1 "$0" "$FOLDER" "$RECORDS" "$SEED" ${BYTE:+"$BYTE"}'
	for SCENE in oracle/scenes/*.scene; do
		EXTENSION=jgt
		grep -q '^hashes' "$SCENE" && EXTENSION=jgh
		"$DIR/jolt-oracle" trace "$SCENE" 0 4 "$OUT/${P%:*}/$(basename "$SCENE" .scene).$EXTENSION"
	done
done
