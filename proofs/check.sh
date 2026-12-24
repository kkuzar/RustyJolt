#!/usr/bin/env bash
# Checks the Lean proofs. It needs elan (https://github.com/leanprover/elan). `check.sh --bless` writes the vectors.
set -euo pipefail
cd "$(dirname "$0")/lean"

# All files directly in this folder (models do not go into subfolders), so that none can be left out: lake fails when one is not in lakefile.toml
modules=$(ls ./*.lean | sed 's/^..//; s/\.lean$//; /^Vectors$/d')
# shellcheck disable=SC2086 # a list of words
lake build $modules
{ sed 's/^/import /' <<< "$modules"; printf '#audit\n#coverage "../coverage.toml"\n'; } | lake env lean --stdin
# The kernel checks all again, so `debug.skipKernelTC` does not help
# shellcheck disable=SC2086
lake env leanchecker $modules
echo "the kernel accepts all modules"

# Each of these files must be rejected, for the reason in its line `-- expect:`
tmp=$(mktemp -d)
trap 'rm -r "$tmp"' EXIT
check() {
    lake env lean -DwarningAsError=true -R ../rejected -o "$tmp/$1.olean" "../rejected/$1.lean" &&
        lake env bash -c 'LEAN_PATH=$0:$LEAN_PATH leanchecker "$1"' "$tmp" "$1"
}
for file in ../rejected/*.lean; do
    expected=$(sed -n 's/^-- expect: //p' "$file")
    if output=$(check "$(basename "$file" .lean)" 2>&1) || [[ -z $expected || $output != *"$expected"* ]]; then
        printf 'not rejected with "%s": %s\n%s\n' "$expected" "$file" "$output"
        exit 1
    fi
    echo "rejected: $file"
done

vectors=../vectors
if [[ ${1:-} != --bless ]]; then
    vectors=$tmp/vectors
    mkdir "$vectors"
fi
for name in constraints free_list hash_table islands large_island_splitter limits quad_tree sorts triangle_tree; do
    lake env lean --run Vectors.lean "$name" > "$vectors/$name.txt"
done
diff -r ../vectors "$vectors"
echo "the vectors are equal"
