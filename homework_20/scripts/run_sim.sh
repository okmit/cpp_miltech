#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SCENARIO="${1:-$ROOT/data/S01}"
BUILD="${2:-$ROOT/../build/debug/homework_20}"
OUTPUT="${3:-$SCENARIO/simulation.json}"

if [[ ! -x "$BUILD/homework20" || ! -x "$BUILD/homework20_checker" ]]; then
    echo "build first:" >&2
    echo "  cmake --preset debug && cmake --build --preset debug --target homework20 homework20_checker" >&2
    exit 1
fi

if ! command -v socat >/dev/null; then
    echo "need socat" >&2
    exit 1
fi

rm -f /tmp/hw20_ttyA /tmp/hw20_ttyB
socat pty,raw,echo=0,link=/tmp/hw20_ttyA pty,raw,echo=0,link=/tmp/hw20_ttyB >/dev/null 2>&1 &
SOCAT_PID=$!
sleep 0.4

cleanup() {
    if [[ -n "${CHECKER_PID:-}" ]]; then
        kill "$CHECKER_PID" 2>/dev/null || true
    fi
    if [[ -n "${STUDENT_PID:-}" ]]; then
        kill "$STUDENT_PID" 2>/dev/null || true
    fi
    kill "$SOCAT_PID" 2>/dev/null || true
    rm -f /tmp/hw20_ttyA /tmp/hw20_ttyB
}
trap cleanup EXIT

set +e
mkdir -p "$(dirname "$OUTPUT")"
timeout 200 "$BUILD/homework20" --uart /tmp/hw20_ttyA --output "$OUTPUT" -v &
STUDENT_PID=$!
sleep 0.4
timeout 200 "$BUILD/homework20_checker" "$SCENARIO" /tmp/hw20_ttyB &
CHECKER_PID=$!
wait "$STUDENT_PID"
STUDENT_RC=$?
kill "$CHECKER_PID" 2>/dev/null || true
wait "$CHECKER_PID" 2>/dev/null || true
set -e
exit "$STUDENT_RC"
