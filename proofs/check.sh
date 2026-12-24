#!/usr/bin/env bash
# Checks the Lean proofs. It needs elan (https://github.com/leanprover/elan). `check.sh --bless` writes the vectors.
set -euo pipefail
cd "$(dirname "$0")/lean"

lake build
printf 'import Audit\nimport LargeIslandSplitter\n#audit\n#coverage "../coverage.toml"\n' | lake env lean --stdin

# Lean must reject each of these files, for the reason in its first line
for file in ../rejected/*.lean; do
    expected=$(sed -n '1s/^-- expect: //p' "$file")
    if output=$(lake env lean -DwarningAsError=true "$file" 2>&1) || [[ -z $expected || $output != *"$expected"* ]]; then
        printf 'not rejected with "%s": %s\n%s\n' "$expected" "$file" "$output"
        exit 1
    fi
    echo "rejected: $file"
done

vectors=../vectors/large_island_splitter.txt
if [[ ${1:-} == --bless ]]; then
    lake env lean --run Vectors.lean > "$vectors"
else
    lake env lean --run Vectors.lean | diff "$vectors" - && echo "the vectors are equal"
fi
