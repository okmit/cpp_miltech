#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
BUILD="${1:-$ROOT/../build/debug/homework_20}"
OUT="$ROOT/out"
HW15="$ROOT/../homework_15/data"

mkdir -p "$OUT"
summary="$OUT/summary.txt"
printf '%s\t%s\t%s\t%s\t%s\n' "test" "rc" "drops" "hits" "down" | tee "$summary"

for t in T01 T02 T03 T04 T05 T06 T07 T08 T09 T10; do
    src="$HW15/$t"
    dst="$OUT/$t"
    mkdir -p "$dst"
    echo "===== $t =====" >&2
    set +e
    "$ROOT/scripts/run_sim.sh" "$src" "$BUILD" "$dst/simulation.json" >"$dst/run.log" 2>&1
    rc=$?
    set -e
    drops="-"
    hits="-"
    down="-"
    if [[ -f "$dst/simulation.json" ]]; then
        read -r drops hits down < <(python3 -c '
import json,sys
m=json.load(open(sys.argv[1])).get("metrics",{})
print(m.get("drops","-"), m.get("hits","-"), m.get("targetsDown","-"))
' "$dst/simulation.json")
    fi
    printf '%s\t%s\t%s\t%s\t%s\n' "$t" "$rc" "$drops" "$hits" "$down" | tee -a "$summary"
done

echo "wrote $summary" >&2
