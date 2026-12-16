#!/usr/bin/env bash
# Host-only PX4 lifecycle pilot. See docs/analysis/tla-evaluation.md.
set -euo pipefail

SCRIPT=$(realpath "$0")
ROOT=$(dirname "$(dirname "$SCRIPT")")
JAR_SHA256=b6cd3c359d6b9f5ee8af6699fb8e0e87606cbbff644954fbe79fd8f4b68da6f7

run_worker()
{
    local GROUP PEAK CODE=0
    GROUP="/sys/fs/cgroup$(cut -d: -f3 /proc/self/cgroup)"
    grep -Fx "$$" "$GROUP/cgroup.procs"
    grep -Fx 6442450944 "$GROUP/memory.max"
    grep -Fx 0 "$GROUP/memory.swap.max"
    systemctl --user show "$(basename "$GROUP")" -p KillMode -p RuntimeMaxUSec -p TimeoutStopUSec > limits
    grep -Fx 'RuntimeMaxUSec=3min' limits
    grep -Fx 'TimeoutStopUSec=5s' limits
    grep -Fx 'KillMode=control-group' limits
    echo "$JAR_SHA256  ../tla2tools.jar" | sha256sum -c -
    java -version
    /usr/bin/time -v -o time.log java -XX:+UseParallelGC -XX:ActiveProcessorCount=2 -Xmx1g \
        -cp ../tla2tools.jar tlc2.TLC -workers 1 -fp 0 -coverage 1 -metadir states \
        -config model.cfg PX4Lifecycle > tlc.log 2>&1 || CODE=$?
    cat "$GROUP/memory.events"
    grep -Fx 'oom_kill 0' "$GROUP/memory.events"
    grep -Fx 0 "$GROUP/memory.swap.current"
    test -s time.log
    PEAK=$(cat "$GROUP/memory.peak")
    printf 'Peak bytes: %s\n' "$PEAK"
    printf '%s\n' "$CODE" > exit-code
}

check_result()
{
    local NAME="$1" EXPECTED="$2"
    case "$EXPECTED" in
        safety|progress)
            grep -Fx 0 exit-code
            grep -F 'Model checking completed. No error has been found' tlc.log
            grep -E '^[0-9]+ states generated, [1-9][0-9]* distinct states found, 0 states left on queue\.' tlc.log
            if [[ "$EXPECTED" == progress ]]; then
                grep -F 'Finished checking temporal properties' tlc.log
            fi
            ;;
        *)
            sed -n '/^State 1:/,/^The coverage statistics/p' tlc.log > trace
            grep -F 'State 1: <Initial predicate>' trace
            case "$NAME" in
                deleteOnTimeout) grep -F '<Abort(' trace ;;
                skipTail) grep -F 'dispatch = "tail"' trace ;;
                skipReader) grep -F 'reader = TRUE' trace ;;
                skipFinalClear) grep -F '<Clear line' trace ;;
                reuseWaiter) grep -F '<Poll(' trace ;;
                lostWake) grep -F '<Request(' trace ;;
                joinFailure) grep -F '<JoinFailure line' trace ;;
            esac
            grep -F "Error: $EXPECTED" tlc.log
            case "$EXPECTED" in
                'Invariant '*) grep -Fx 12 exit-code ;;
                *) grep -Fx 13 exit-code ;;
            esac
            ;;
    esac
}

run_case()
(
    local NAME="$1" CONFIG="$2" EXPECTED="$3"
    mkdir "$NAME"
    cd "$NAME"
    trap 'echo "Check $PWD/service.log and $PWD/tlc.log" >&2' ERR
    cp ../PX4Lifecycle.tla .
    case "$NAME" in
        safety|progress) cp "../$CONFIG.cfg" model.cfg ;;
        joinFailure) sed 's/JoinCanFail = FALSE/JoinCanFail = TRUE/' ../progress.cfg > model.cfg ;;
        *) sed "s/Fault = \"none\"/Fault = \"$NAME\"/" "../$CONFIG.cfg" > model.cfg ;;
    esac
    sha256sum PX4Lifecycle.tla model.cfg > inputs.sha256
    awk '/^MemAvailable:/ {print; enough = $2 >= 10485760} END {exit !enough}' /proc/meminfo > headroom
    systemd-run --user --pipe --wait --collect --working-directory="$PWD" \
        -p MemoryMax=6G -p MemorySwapMax=0 -p RuntimeMaxSec=180 -p TimeoutStopSec=5 \
        -p KillMode=control-group "$SCRIPT" --worker > service.log 2>&1
    check_result "$NAME" "$EXPECTED" > verdict
    sha256sum -c inputs.sha256 > /dev/null
    if [[ "$NAME" == "$EXPECTED" ]]; then
        printf '[Pass] %s\n' "$NAME"
    else
        printf '[Expected counterexample] %s\n' "$NAME"
    fi
)

if [[ "$#" != 1 ]]; then
    echo "Usage: $0 /path/to/tla2tools.jar" >&2
    exit 2
fi
if [[ "$1" == --worker ]]; then
    run_worker
    exit
fi

mkdir -p "$ROOT/output"
DIR=$(mktemp -d "$ROOT/output/tlc.XXXXXXXX")
echo "TLC output: $DIR"
cp "$1" "$DIR/tla2tools.jar"
cp "$ROOT"/formal/tla/{PX4Lifecycle.tla,safety.cfg,progress.cfg} "$DIR/"
cd "$DIR"
echo "$JAR_SHA256  tla2tools.jar" | sha256sum -c -
sha256sum PX4Lifecycle.tla safety.cfg progress.cfg tla2tools.jar "$SCRIPT" "$(realpath "$(command -v java)")" > inputs.sha256
git -C "$ROOT" rev-parse HEAD > revision
sha256sum "$ROOT"/apps/px4/module/{FormalEskf.cpp,FormalEskf.hpp,FormalEskfOutput.cpp} \
    "$ROOT/apps/px4/patches/px4-v1.16.2.patch" "$ROOT"/tests/integration/px4/Scheduling{Probe,Test}.cpp \
    "$ROOT"/docs/spec/requirements/integration/px4/{ownership,lifecycle}.md > correspondence.sha256
run_case safety safety safety
run_case progress progress progress
run_case deleteOnTimeout safety 'Invariant NoDangling is violated.'
run_case skipTail safety 'Invariant NoDangling is violated.'
run_case skipReader safety 'Invariant NoDangling is violated.'
run_case skipFinalClear safety 'Invariant NoDangling is violated.'
run_case reuseWaiter safety 'Action property WaiterBound is violated.'
run_case lostWake progress 'Temporal property Cleanup was violated.'
run_case joinFailure progress 'Temporal property Cleanup was violated.'
sha256sum -c inputs.sha256 correspondence.sha256 > /dev/null
