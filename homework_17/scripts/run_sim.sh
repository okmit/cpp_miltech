#!/usr/bin/env bash
#
# Запуск симуляції ДЗ17 (розширення ДЗ11 + MAVLink/UDP) однією командою.
#
# Скрипт сам піднімає socat (віртуальний UART ttyA/ttyB), checker і програму
# student. Раніше це робилось вручну в трьох терміналах — тепер достатньо:
#
#   cmake --build ../build --target homework17
#   ./scripts/run_sim.sh 1        # місія 1..10
#
# Потрібні: socat, sudo (checker і GPIO), modprobe gpio-sim.
#
set -euo pipefail

MISSION="${1:-1}"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"

SOCAT_PID=""
CHECKER_PID=""
CHECKER_LOG=""

kill_stale() {
    pkill -f "socat.*link=.*/ttyA" 2>/dev/null || true
    pkill -f "socat.*link=.*/ttyB" 2>/dev/null || true
    sudo pkill -f "checker_linux_x86_64" 2>/dev/null || true
    sleep 0.2
}

cleanup() {
    if [[ -n "$CHECKER_PID" ]] && kill -0 "$CHECKER_PID" 2>/dev/null; then
        sudo kill "$CHECKER_PID" 2>/dev/null || true
    fi
    if [[ -n "$SOCAT_PID" ]] && kill -0 "$SOCAT_PID" 2>/dev/null; then
        kill "$SOCAT_PID" 2>/dev/null || true
    fi
    rm -f "$HOME/ttyA" "$HOME/ttyB"
}

reset_gpio_sim() {
    if [[ ! -d /sys/kernel/config/gpio-sim ]]; then
        return 0
    fi
    if [[ -d /sys/kernel/config/gpio-sim/dz22 ]]; then
        echo "resetting stale gpio-sim/dz22..."
        echo 0 | sudo tee /sys/kernel/config/gpio-sim/dz22/live >/dev/null 2>&1 || true
        sudo rmdir /sys/kernel/config/gpio-sim/dz22/bank0 2>/dev/null || true
        sudo rmdir /sys/kernel/config/gpio-sim/dz22 2>/dev/null || true
        sleep 0.2
    fi
}

read_gpiochip() {
    local chip_file="/sys/kernel/config/gpio-sim/dz22/bank0/chip_name"
    if [[ -r "$chip_file" ]]; then
        tr -d '[:space:]' <"$chip_file"
        return 0
    fi
    if [[ -e /dev/gpiochip1 ]]; then
        echo gpiochip1
        return 0
    fi
    if [[ -n "$CHECKER_LOG" && -s "$CHECKER_LOG" ]]; then
        grep -oE 'gpiochip[0-9]+' "$CHECKER_LOG" | head -1 || true
    fi
}

wait_for_checker() {
    local chip=""
    for _ in $(seq 1 150); do
        chip="$(read_gpiochip || true)"
        if [[ -n "$chip" ]]; then
            echo "$chip"
            return 0
        fi
        if ! kill -0 "$CHECKER_PID" 2>/dev/null; then
            local rc=0
            wait "$CHECKER_PID" 2>/dev/null || rc=$?
            echo "error: checker exited early (code $rc):" >&2
            if [[ -s "$CHECKER_LOG" ]]; then
                cat "$CHECKER_LOG" >&2
            else
                echo "(no checker output)" >&2
            fi
            return 1
        fi
        sleep 0.1
    done
    echo "error: checker did not report gpiochip (see $CHECKER_LOG)" >&2
    if [[ -s "$CHECKER_LOG" ]]; then
        tail -20 "$CHECKER_LOG" >&2
    fi
    return 1
}

start_socat() {
    rm -f "$HOME/ttyA" "$HOME/ttyB"
    socat pty,raw,echo=0,link="$HOME/ttyA" pty,raw,echo=0,link="$HOME/ttyB" >/dev/null 2>&1 &
    SOCAT_PID=$!
    sleep 0.5
    if [[ ! -e "$HOME/ttyA" || ! -e "$HOME/ttyB" ]]; then
        echo "error: socat failed to create $HOME/ttyA / $HOME/ttyB" >&2
        exit 1
    fi
}

start_checker() {
    CHECKER_LOG="$(mktemp /tmp/checker.XXXXXX.log)"
    sudo stdbuf -oL -eL "./tools/checker_linux_x86_64" "$MISSION" \
        --uart "$HOME/ttyB" --start-line 24 --drop-line 23 >"$CHECKER_LOG" 2>&1 &
    CHECKER_PID=$!
}

trap cleanup EXIT INT TERM

if [[ ! -t 0 ]]; then
    echo "error: run this script in an interactive terminal (needs sudo password)" >&2
    exit 1
fi

if ! command -v socat >/dev/null; then
    echo "error: socat not found (sudo apt install socat)" >&2
    exit 1
fi

if [[ ! -x "$ROOT/../build/homework_17/homework17" ]]; then
    echo "error: build homework17 first:" >&2
    echo "  cmake --build ../build --target homework17" >&2
    exit 1
fi

kill_stale
reset_gpio_sim
sudo modprobe gpio-sim 2>/dev/null || true

start_socat
start_checker

CHIP=""
if ! CHIP="$(wait_for_checker)"; then
    sudo kill "$CHECKER_PID" 2>/dev/null || true
    CHECKER_PID=""
    kill "$SOCAT_PID" 2>/dev/null || true
    SOCAT_PID=""
    sleep 0.3
    reset_gpio_sim
    start_socat
    start_checker
    if ! CHIP="$(wait_for_checker)"; then
        echo >&2
        echo "manual gpio-sim reset:" >&2
        echo "  echo 0 | sudo tee /sys/kernel/config/gpio-sim/dz22/live" >&2
        echo "  sudo rmdir /sys/kernel/config/gpio-sim/dz22/bank0" >&2
        echo "  sudo rmdir /sys/kernel/config/gpio-sim/dz22" >&2
        exit 1
    fi
fi

echo "socat pid=$SOCAT_PID  checker pid=$CHECKER_PID  gpio=$CHIP"
sudo chmod 666 "/dev/${CHIP}" 2>/dev/null || true

set +e
sudo "$ROOT/../build/homework_17/homework17" \
    --dest 127.0.0.1:14550 \
    --uart "$HOME/ttyA" \
    --gpiochip "$CHIP" \
    --start-line 24 \
    --drop-line 23 \
    -v
STUDENT_RC=$?
set -e

echo "--- checker log ---"
if [[ -s "$CHECKER_LOG" ]]; then
    cat "$CHECKER_LOG"
else
    echo "(empty)"
fi

exit "$STUDENT_RC"
