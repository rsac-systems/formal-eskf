#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd -- "${SCRIPT_DIR}/.." && pwd)"
PROOF_DIR="${REPO_DIR}/formal/cpp/esbmc"
SOURCE_FILE="${PROOF_DIR}/quaternion.cpp"
SUITE=current
PREFLIGHT_ONLY=0
LIST_ONLY=0
SHARD_INDEX=1
SHARD_COUNT=1
PLANNED_CHECKS=0
PROFILE=quaternion-binary32
FAILED_CHECKS=0
LOCAL_ESBMC="${REPO_DIR}/tools/esbmc-8.4.0/bin/esbmc"
ESBMC_COMMAND="${FORMAL_ESKF_ESBMC:-}"
ESBMC_ARGUMENTS=(
    --std c++20
    -I "${PROOF_DIR}/include"
    -I "${REPO_DIR}/include"
    --assign-param-nondet
    # Existing producer/caller summaries cover dense core arithmetic.
    -D ESKF_CODEGEN=0
    --quiet
)

parse_arguments()
{
    local SELECTED=0
    while (($#)); do
        case "$1" in
            current|all|quaternion|rotation|prediction|prediction32|prediction64|noise|injection|jacobian|reset|reset-generated|pcov|pcov-generated|step|solve|session-solve|session-correction|session-height-process|session-navigation|session-numerical|session-height-update|session-noise|session-aiding|session-height|correction|correction-generated|step-correction|step-generated|linalg|scalar|power|height-datum|barometric-altitude|frame-helpers|origin-rebase|observations|innovation|bias|magnetic|fusion|imu-policies|vertical-health|imu-inhibition|imu-prediction|gnss-quality|gnss-lifecycle|navigation-reset|navigation-recovery|height|height-process|delayed-input|delayed-views|delayed-seed|delayed-storage|delayed-history|delayed-observations|delayed-output|output-prediction|output-feedback|output-reset|session-output-feedback|session-output-reset|session-output-prediction|session-output-rebase|startup|session-seed|session-admission|session-startup|session-control|session-construction|session-reporting|session-feedback|session-coordinate|session-origin|session-frames|session-geography|session-selection|session-prediction|session-handoff|session-transitions|module-flow|module-callers|accelerometer|magnetic-runtime|ring-buffer|codegen|bias-reset|bias-stability|aggregate-prediction|imu-accumulation|sensor-input|geodesy|zero-velocity)
                ((SELECTED == 0)) || fail "select only one suite"
                SUITE="$1"
                SELECTED=1
                ;;
            --list) LIST_ONLY=1 ;;
            --preflight) PREFLIGHT_ONLY=1 ;;
            --shard)
                [[ "${2:-}" =~ ^([1-9][0-9]{0,2})/([1-9][0-9]{0,2})$ ]] || fail "--shard requires INDEX/COUNT, starting at 1"
                SHARD_INDEX="${BASH_REMATCH[1]}"
                SHARD_COUNT="${BASH_REMATCH[2]}"
                ((SHARD_INDEX <= SHARD_COUNT)) || fail "shard index exceeds shard count"
                shift
                ;;
            --help|-h)
                printf 'Usage: %s [current|all|quaternion|rotation|prediction|prediction32|prediction64|noise|injection|jacobian|reset|reset-generated|pcov|pcov-generated|step|solve|session-solve|session-correction|session-height-process|session-navigation|session-numerical|session-height-update|session-noise|session-aiding|session-height|correction|correction-generated|step-correction|step-generated|linalg|scalar|power|height-datum|barometric-altitude|frame-helpers|origin-rebase|observations|innovation|bias|magnetic|fusion|imu-policies|vertical-health|imu-inhibition|imu-prediction|gnss-quality|gnss-lifecycle|navigation-reset|navigation-recovery|height|height-process|delayed-input|delayed-views|delayed-seed|delayed-storage|delayed-history|delayed-observations|delayed-output|output-prediction|output-feedback|output-reset|session-output-feedback|session-output-reset|session-output-prediction|session-output-rebase|startup|session-seed|session-admission|session-startup|session-control|session-construction|session-reporting|session-feedback|session-coordinate|session-origin|session-frames|session-geography|session-selection|session-prediction|session-handoff|session-transitions|module-flow|module-callers|accelerometer|magnetic-runtime|ring-buffer|codegen|bias-reset|bias-stability|aggregate-prediction|imu-accumulation|sensor-input|geodesy|zero-velocity] [--list|--preflight] [--shard INDEX/COUNT]\n' "${0##*/}"
                printf 'Core producer/caller profiles select ESKF_CODEGEN=0 except the *-generated, delayed-views, delayed-seed, delayed-storage, delayed-history, delayed-observations and delayed-output suites (ESKF_CODEGEN=1); codegen checks emitted kernels directly.\n'
                printf 'Defaults to current. all --list includes historical and pending rows. --preflight checks inputs and tool models only.\n'
                printf 'Shards are partial, disjoint inventories. Combine every shard before claiming full coverage.\n'
                printf 'injection selects caller proofs; all also runs their quaternion producer dependencies.\n'
                printf 'jacobian selects flow, entries, final predicate and boundary witnesses; all also runs its norm/scalar dependencies.\n'
                printf 'reset selects covariance-reset callers and matrix producers; all also runs their right-Jacobian dependencies.\n'
                printf 'pcov-generated selects INS generated covariance routing, actual kernel frames/mirroring and finite publication in both formats/modes/aliases; reuse pcov and its producer dependencies. Numerical accuracy remains separate; step-generated checks transaction composition.\n'
                printf 'reset-generated selects INS kernel frames/mirroring and checked callers for both reset modes and aliases; reuse jacobian/reset producers and pcov-generated publication.\n'
                printf 'correction-generated selects all five explicit model dispatches, kernel frames/mirroring, separate gain/apply callers, preparation and same-type publication; reuse correction/solve/observation producers.\n'
                printf 'step-generated selects INS prediction, injection/reset and model-specific correction transactions, plus same-type reset frames; component producers remain mandatory.\n'
                printf 'pcov selects covariance prediction and its new exact-type producers; all also runs its Exp and reset matrix dependencies.\n'
                printf 'step selects prediction, injection/reset and correction transactions; all also runs their component dependencies.\n'
                printf 'solve selects scalar producers, every Cholesky coefficient/column, orchestration and public solve/alias proofs. Root accuracy and numerical residual bounds are outside this source-level claim.\n'
                printf 'session-solve checks the same Cholesky obligations with the direct binary64 session backend; all shapes, columns and aliases remain required.\n'
                printf 'session-correction binds INS gain/Joseph validation, generated routing and matrix producers to that same session backend; injection/reset remain separate dependencies.\n'
                printf 'session-numerical checks same-session quaternion/transition/noise frames, injection/reset and correction transactions; numerical accuracy and remaining producer contracts remain separate.\n'
                printf 'session-noise checks exact-session INS noise equations and their actual 12x12 storage producer; physical noise calibration remains separate.\n'
                printf 'correction selects pre-injection validation, gain/Joseph routing, unpack and exact-type matrix producers. all also runs F-SOLVE and the finite-mean dependency; correction publication through injection/reset remains E-STEP.\n'
                printf 'step-correction selects full correction transactions and same-type injection/reset input frames. Mode-independent callers reuse both reset-mode producers; all also runs E-CORRECT/F-SOLVE dependencies.\n'
                printf 'linalg selects actual storage/access, block/segment, arithmetic and reduction producers for the enumerated shapes. all also runs the reused normalization, product and covariance dependencies.\n'
                printf 'origin-rebase selects frame admission, complete state/covariance transactions and precision forwarding; normalization, rotation, linalg products, finite means and precision producers remain required.\n'
                printf 'frame-helpers selects checked precision conversion, fixed-frame transforms and Cartesian/MSL observation preparation; geodesy producers and numerical accuracy remain separate dependencies.\n'
                printf 'barometric-altitude selects configure/cache publication and both raw-pressure/supplied-altitude paths with arbitrary power returns; atmosphere and libm accuracy remain separate.\n'
                printf 'height-datum selects actual binary64 timestamp/filter updates, conversions, reset and complete owner/output frames; geographic validity and datum accuracy remain caller obligations.\n'
                printf 'power selects actual positive-base power wrapper status, full IEEE results, aliases and StandardMath forwarding; libm accuracy is outside the claim.\n'
                printf 'scalar selects IEEE primitives, observed StandardMath dispatch and checked wrappers/aliases, plus reused wrapper/root dependencies. Pure libm summaries do not prove target library accuracy.\n'
                printf 'aggregate-prediction checks integrated INS nominal and joint transitions in both scalar formats.\n'
                printf 'imu-accumulation checks integrated windows, timing, transport, source continuity and atomic emission.\n'
                printf 'sensor-input checks IMU windows and typed GNSS, magnetic and barometer admission.\n'
                printf 'zero-velocity checks stationary eligibility, source continuity, cadence and the in-place velocity call.\n'
                printf 'observations selects eight sensor models/Jacobians and checked wrappers with ESKF_MAG_TILT=0 and all state/covariance aliases. all also runs the matching E-STEP-CORRECT/E-CORRECT/F-SOLVE dependencies; physical model validity and magnetic tilt protection are not claimed.\n'
                printf 'innovation selects the actual componentwise gate for binary32/64, sizes 1/2/3 and all five vector alias partitions. No arithmetic summaries or restricted input ranges.\n'
                printf 'bias selects actual row constraints, controlled INS correction transactions and M0 sensor forwarding, with all six permissions symbolic. M1 magnetic projection is a separate obligation.\n'
                printf 'magnetic selects M1 projector/gain producers and AHRS/INS caller paths with symbolic INS bias masks, plus the reused rotation producer. E-CORRECT/F-SOLVE/injection/reset dependencies and numerical bounds remain separate.\n'
                printf 'fusion selects public covariance preparation, portable check/fuse control flow and four navigation wrappers. It reuses E-INNOV/E-CORRECT/E-STEP/E-BIAS producer contracts; replay/module wiring remains separate.\n'
                printf 'imu-policies selects actual portable fault-noise replacement, bias-noise inhibition and bias-value limits for both scalar formats and legal aliases. Detector policy, calibration and module/replay wiring are separate.\n'
                printf 'vertical-health selects actual signed ratios, reference classification, initialization/reset, clipping recurrence and inductive timestamp/hold safety. Caller wiring and root accuracy remain separate.\n'
                printf 'accelerometer selects actual magnitude history, tilt alignment, fusion conditions and AHRS/INS fusion callers with all state/P aliases; 10 ms adaptive sample history and timing compose same-type numerical contracts; module/replay wiring remains separate.\n'
                printf 'magnetic-runtime selects actual magnetic filtering, reference adoption and their inductive histories; instantaneous field plausibility and conditional bounded heading history are included; magnetic lifecycle authority is included; adapter wiring remains separate.\n'
                printf 'session-transitions checks direct binary64 session routing and observation clocks.\n'
                printf 'session-handoff selects the actual direct binary64 begin/view/ring chain; proves exact reference routing, guards and history frames up to prediction entry.\n'
                printf 'delayed-views selects actual 64-slot IMU/output borrowed views and scalar metadata for binary32/64 with 64-bit words. Requires reference-address tool qualification; history mutation/induction and numerical tracking remain separate.\n'
                printf 'delayed-seed checks actual 64-slot IMU construction and complete seed publication/failure/storage frames in binary32/64. Requires matching delayed-input producers; push/completion/reset remain separate.\n'
                printf 'delayed-storage checks actual 64-slot IMU ring insertion, source preservation and complete backing frames in binary32/64. Every destination partition and equality profile is required; owner admission/completion/reset remain separate.\n'
                printf 'delayed-observations selects typed storage, source control, complete owner/caller frames and context source steps; acceptance also requires Lean loop induction, reviewed source correspondence and the matching storage producers.\n'
                printf 'delayed-output selects typed output storage, owner/caller contracts and source steps; every frame/position profile, Lean induction and producer dependency is required.\n'
                printf 'output-prediction selects the current non-integrated predictor, both scalar formats, all storage/frame positions and its startup/IMU producers. It does not require feedback/reset source-step extraction or claim integrated-mode coverage.\n'
                printf 'output-feedback selects current non-integrated feedback, interval, complete frames and history translation/commit steps in both formats; matching prediction/storage/quaternion producers and loop induction remain required.\n'
                printf 'output-reset selects current non-integrated reset admission/publication, every history/seed transform and complete frames in both formats; matching feedback commit, prediction/quaternion producers and loop induction remain required.\n'
                printf 'module-callers selects current PX4 ingress/protocol/providers/publications and replay callers. PX4_DIR supplies the pinned checkout and generated wire headers. External OS/STL/numerical contracts and matching session producers remain explicit.\n'
                printf 'module-flow selects source-composed PX4 startup/callback/timeline/reset/publication and replay temporal callers for the pinned default binary64 profile. Numeric producers, source frames, native bindings and external scheduler/STL contracts remain required.\n'
                printf 'startup selects actual binary64 InsStartup collection/readiness, seed publication and matching arithmetic producers. Session/caller closure and libm accuracy remain separate.\n'
                printf 'session-startup selects ordinary and external-prior startup routing, matching producers and model checks. Matching startup, session-seed and construction evidence remains required.\n'
                printf 'session-construction checks cold metadata, static parameter admission, complete profile copies and fault precedence with matching dependencies; unrelated session frames remain separate. The owner profile needs the documented 6 GiB aggregate execution budget.\n'
                printf 'session-reporting selects diagnostic event replacement, source/reset accounting and gate payload copying.\n'
                printf 'session-feedback selects direct binary64 reset reporting, capability and continuity caller/owner contracts. Numerical guards, output history and geographic producers remain separately required.\n'
                printf 'session-control selects scoped configuration/fault/phase guards, timing coordinator/producers and actual cold-frame retention. The cold-frame query needs the documented 6 GiB aggregate budget; this is not full-session proof.\n'
                printf 'session-admission selects binary64 startup admission, reset producer and caller frame checks. Ordinary/prior callers remain separate.\n'
                printf 'session-seed selects binary64 seed participants, context storage and the private seed transaction. Constructor, ordinary startup and prior-caller closure remain separate.\n'
                printf 'height-process selects the current flat process owners and their scoped producer dependencies; historical public-update/selection bindings remain fail-closed.\n'
                printf 'height selects scalar producers and complete height-owner transactions/invariants in both formats; numerical producer dependencies and live module publication require separate evidence.\n'
                printf 'navigation-recovery selects actual gate diagnostic contracts, vertical limiter and both public recovery callers with every state/P alias. Same-type correction frames are reused; root accuracy and caller health/permission remain separate.\n'
                printf 'navigation-reset selects exact-type validation, symmetry-pair arithmetic and all four numerical reset callers with independent state/P aliases. Real PSD is proved separately in Lean; source permission and target backends remain separate.\n'
                printf 'ring-buffer selects actual fixed-storage operations and inductive history invariants for capacities 1/3/8 and 32/64-bit word models. Caller admission, deployed sample types, other capacities and target timing remain separate.\n'
                printf 'codegen selects memory/access safety of pinned INS prediction/reset/innovation/Joseph kernels with actual Matrix and fixed-array storage for binary32/64. No arithmetic accuracy or production integration is claimed.\n'
                printf 'bias-reset checks actual selected INS bias/P replacement, ignored priors and complete failure frames over all IEEE inputs in both formats. Caller policy and PSD evidence remain separate.\n'
                printf 'geodesy selects binary64 WGS84 conversion and fixed-origin NED source contracts with arbitrary libm returns; exact geometry is separate Lean evidence, not a uniform floating-point bound.\n'
                printf 'gnss-lifecycle selects actual integer/Boolean lifecycle transitions and inductive permission/history safety. Estimator repair, external timestamps and actual caller scheduling remain separate.\n'
                printf 'gnss-quality selects parameter/sample domains, actual motion filters, health timers and composed public-update invariants. Caller metadata, geographic projection and accurate libm remain separate.\n'
                printf 'imu-prediction selects actual module clipping admission and noise-policy/prediction composition; E-STEP supplies the same-type terminal frame. Full module sequencing and target backend remain separate.\n'
                printf 'imu-inhibition selects actual norm/rotation/decay producers, learning permissions and inductive public-update frames. Replay/module sequencing and physical observability are separate.\n'
                exit 0
                ;;
            *) fail "unknown argument: $1" ;;
        esac
        shift
    done
}

fail()
{
    printf 'error: %s\n' "$*" >&2
    exit 127
}

select_esbmc()
{
    if [[ -z "${ESBMC_COMMAND}" && -x "${LOCAL_ESBMC}" ]]; then
        ESBMC_COMMAND="${LOCAL_ESBMC}"
    elif [[ -z "${ESBMC_COMMAND}" ]] && command -v esbmc >/dev/null 2>&1; then
        ESBMC_COMMAND="$(command -v esbmc)"
    fi

    if [[ -z "${ESBMC_COMMAND}" || ! -x "${ESBMC_COMMAND}" ]]; then
        fail "ESBMC was not found; install ESBMC 8.4 or set FORMAL_ESKF_ESBMC"
    fi
}

check_esbmc_version()
{
    if ! "${ESBMC_COMMAND}" --version 2>&1 | grep -q "ESBMC version 8.4.0"; then
        fail "this proof suite requires ESBMC 8.4.0"
    fi
}

check_reference_support()
{
    local DETAILS ENTRY
    for ENTRY in identity constructor scalar choice_epoch implicit_member; do
        if ! DETAILS="$("${ESBMC_COMMAND}" "${REPO_DIR}/tests/esbmc/reference_checks.cpp" \
            --std c++20 --64 --assign-param-nondet --quiet --unwind 70 --timeout 15s --memlimit 1g \
            --function "verify_reference_${ENTRY}" --z3 2>&1)" ||
            ! grep -q 'VERIFICATION SUCCESSFUL' <<<"${DETAILS}"; then
            printf '%s\n' "${DETAILS}" >&2
            fail "reference ${ENTRY} tool preflight failed; see docs/spec/verification/proofs/esbmc-models.md"
        fi
    done
}

check_frame_support()
{
    local DETAILS BINARY64
    for BINARY64 in 0 1; do
        if ! DETAILS="$("${ESBMC_COMMAND}" "${REPO_DIR}/tests/esbmc/frame_checks.cpp" \
            --std c++20 --64 --assign-param-nondet --quiet --unwind 10 --timeout 15s --memlimit 1g \
            -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" --function verify_literals --z3 2>&1)"; then
            printf '%s\n' "${DETAILS}" >&2
            fail 'IEEE frame tool preflight failed; see docs/guides/verification.md'
        fi
    done
}

check_lambda_support()
{
    local DETAILS
    if ! DETAILS="$("${ESBMC_COMMAND}" "${REPO_DIR}/tests/esbmc/lambda_checks.cpp" \
        --std c++20 --64 --assign-param-nondet --quiet --unwind 5 --timeout 15s --memlimit 1g \
        --function verify_lambda_identity --z3 2>&1)"; then
        printf '%s\n' "${DETAILS}" >&2
        fail 'template-local lambda tool preflight failed; see docs/spec/verification/proofs/esbmc-models.md'
    fi
}

check_comparison_support()
{
    local DETAILS ENTRY
    for ENTRY in flags nested temporary; do
        if ! DETAILS="$("${ESBMC_COMMAND}" "${REPO_DIR}/tests/esbmc/comparison_checks.cpp" \
            --std c++20 --64 --assign-param-nondet --quiet --unwind 5 --timeout 15s --memlimit 1g \
            --function "verify_comparison_${ENTRY}" --z3 2>&1)"; then
            printf '%s\n' "${DETAILS}" >&2
            fail 'defaulted member comparison tool preflight failed; see docs/spec/verification/proofs/esbmc-models.md'
        fi
        [[ "${DETAILS}" == *'VERIFICATION SUCCESSFUL'* ]] || fail 'comparison preflight lacks a complete success result'
    done
}

check_array_copy_support()
{
    local DETAILS
    if ! DETAILS="$("${ESBMC_COMMAND}" "${REPO_DIR}/tests/esbmc/array_copy_checks.cpp" \
        --std c++20 --64 --assign-param-nondet --quiet --unwind 128 --timeout 15s --memlimit 1g \
        --function verify_array_copy_members --tuple-node-flattener --z3 --fp2bv 2>&1)"; then
        printf '%s\n' "${DETAILS}" >&2
        fail 'record-array copy tool preflight failed; see docs/spec/verification/proofs/esbmc-models.md'
    fi
    [[ "${DETAILS}" == *'VERIFICATION SUCCESSFUL'* ]] || fail 'array copy preflight lacks a complete success result'
}

check_prediction_storage_support()
{
    local ENTRY DETAILS RESULT EXPECTED LABEL
    for ENTRY in '' _index _const _fill; do
        RESULT=0
        DETAILS="$("${ESBMC_COMMAND}" "${REPO_DIR}/tests/esbmc/session_prediction_storage_checks.cpp" \
            --std c++20 -I "${REPO_DIR}/include" -I "${PROOF_DIR}/include" \
            --64 --assign-param-nondet --quiet --unwind 5 --timeout 30s --memlimit 1g \
            --array-flattener --tuple-node-flattener --z3 --fp2bv \
            -D FORMAL_ESKF_PROOF_BINARY64=1 --function "verify_prediction_storage${ENTRY}" 2>&1)" || RESULT=$?
        EXPECTED=1
        LABEL='Prediction caller cannot index abstracted ring storage'
        case "${ENTRY}" in
            '') EXPECTED=0; LABEL='VERIFICATION SUCCESSFUL' ;;
            _fill) LABEL='Prediction caller cannot fill abstracted ring storage' ;;
        esac
        if [[ "${RESULT}" != "${EXPECTED}" || "${DETAILS}" != *"${LABEL}"* ]] ||
            [[ -n "${ENTRY}" && "${DETAILS}" != *'Violated property:'* ]]; then
            printf '%s\n' "${DETAILS}" >&2
            fail "prediction storage model preflight ${ENTRY:-witness} failed"
        fi
    done
}

check_temporary_support()
{
    local DETAILS
    if ! DETAILS="$("${ESBMC_COMMAND}" "${REPO_DIR}/tests/esbmc/temporary_checks.cpp" \
        --std c++20 --64 --assign-param-nondet --quiet --unwind 25 --timeout 15s --memlimit 1g \
        --function verify_temporary_pairs --z3 2>&1)"; then
        printf '%s\n' "${DETAILS}" >&2
        fail 'materialized pointer tool preflight failed; see docs/spec/verification/proofs/esbmc-models.md'
    fi
    [[ "${DETAILS}" == *'VERIFICATION SUCCESSFUL'* ]] || fail 'temporary preflight lacks a complete success result'
}

check_initialization_support()
{
    local DETAILS BINARY64
    for BINARY64 in 0 1; do
        if ! DETAILS="$("${ESBMC_COMMAND}" "${REPO_DIR}/tests/esbmc/initialization_checks.cpp" \
            --std c++20 --64 --quiet --unwind 70 --timeout 30s --memlimit 1g \
            -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" --function verify_initialization --z3 2>&1)"; then
            printf '%s\n' "${DETAILS}" >&2
            fail 'aggregate initialization tool preflight failed; see docs/guides/verification.md'
        fi
    done
}

check_caller_optional_support()
{
    local DETAILS RESULT=0
    DETAILS="$("${ESBMC_COMMAND}" "${PROOF_DIR}/callers/optional.cpp" --std c++20 --64 --quiet \
        --unwind 5 --timeout 15s --memlimit 1g --z3 --function reject_caller_optional 2>&1)" || RESULT=$?
    if [[ "${RESULT}" != 1 || "${DETAILS}" != *'Violated property:'* ||
          "${DETAILS}" != *'Caller optional access requires a value'* ]]; then
        printf '%s\n' "${DETAILS}" >&2
        fail 'caller optional negative control did not reach its named assertion'
    fi
}

check_solver_arguments()
{
    local ARGUMENT MULTI=0 INCREMENTAL=0
    for ARGUMENT in "$@"; do
        case "${ARGUMENT}" in
            --multi-property) MULTI=1 ;;
            --smt-during-symex|--smt-symex-guard|--smt-symex-assume|--smt-symex-assert|--smt-thread-guard) INCREMENTAL=1 ;;
        esac
    done
    # ESBMC 8.4.0 can miss a known coefficient mismatch with this combination.
    # Keep incremental single-query and non-incremental multi-property separate.
    ((MULTI == 0 || INCREMENTAL == 0)) || fail 'ESBMC 8.4.0: do not combine --multi-property with incremental SMT'
}

check_property_summary()
{
    # ESBMC 8.4 can report SUCCESSFUL after a solver returns unknown in
    # multi-property mode. Require every property to have a positive result.
    awk '
        { gsub(/\033\[[0-9;]*m/, "") }
        /^VERIFICATION SUCCESSFUL$/ { SUCCESS++ }
        /^Generated [0-9]+ VCC\(s\), [0-9]+ remaining after simplification/ {
            GENERATIONS++
            SIMPLIFIED=($4 == 0)
        }
        /^Properties: / {
            SUMMARIES++
            TOTAL=$2
            PASSED=0
            for (I=4; I<=NF; I++)
                if ($I == "passed" || $I == "passed,") PASSED=$(I-1)
            if ($0 !~ /^Properties: [0-9]+ verified ✓ [0-9]+ passed$/ || TOTAL <= 0 || PASSED != TOTAL) INCOMPLETE=1
        }
        END {
            if (SUCCESS != 1) exit 1
            if (SUMMARIES) exit (SUMMARIES != 1 || INCOMPLETE)
            # Fully simplified runs return before the per-property solver.
            exit (GENERATIONS != 1 || !SIMPLIFIED)
        }
    '
}

run_verifier()
{
    local ARGUMENT MULTI=0 RESULT=0 LOG
    for ARGUMENT in "$@"; do
        [[ "${ARGUMENT}" != --multi-property ]] || MULTI=1
    done
    if ((MULTI == 0)); then
        "${ESBMC_COMMAND}" "$@"
        return
    fi
    LOG="$(mktemp)"
    "${ESBMC_COMMAND}" "$@" >"${LOG}" 2>&1 || RESULT=$?
    cat "${LOG}"
    if ((RESULT == 0)) && ! check_property_summary <"${LOG}"; then
        printf 'error: incomplete multi-property results; the success banner is insufficient\n' >&2
        RESULT=1
    fi
    rm -f -- "${LOG}"
    return "${RESULT}"
}

profile_loop_unwind()
{
    local ZERO_BOUND="$1" EVENT_BOUND="$2" LOG RESULT=0
    shift 2
    local ARGUMENT
    local -a INVENTORY_ARGUMENTS=()
    for ARGUMENT in "$@"; do
        [[ "${ARGUMENT}" == --quiet ]] || INVENTORY_ARGUMENTS+=("${ARGUMENT}")
    done
    LOG="$(mktemp)"
    "${ESBMC_COMMAND}" "${INVENTORY_ARGUMENTS[@]}" --show-loops >"${LOG}" 2>&1 || RESULT=$?
    if ((RESULT != 6)); then
        cat "${LOG}" >&2
        rm -f -- "${LOG}"
        printf 'error: proof loop inventory failed (status %s)\n' "${RESULT}" >&2
        return 1
    fi
    # IDs are obtained from this exact source/configuration/tool, never fixed ordinals.
    # Bounds apply only to the named source loops. Unwinding assertions remain enabled.
    # Session event arrays have two or three entries; four covers both exits.
    python3 - "${LOG}" "${PROOF_DIR}/support.hpp" "${ZERO_BOUND}" \
        "${REPO_DIR}/include/formal_eskf/runtime/session/ins_session.hpp" "${EVENT_BOUND}" <<'PYTHON'
from pathlib import Path
import re
import sys

LINES = Path(sys.argv[1]).read_text().splitlines()
SOURCES = {'set_zero': Path(sys.argv[2]).resolve(), 'clear_innovations': Path(sys.argv[4]).resolve()}
BOUNDS = {'set_zero': int(sys.argv[3]), 'clear_innovations': int(sys.argv[5])}
if BOUNDS['set_zero'] not in (0, 226) or BOUNDS['clear_innovations'] not in (0, 4) or not any(BOUNDS.values()):
    raise SystemExit('error: unsupported proof loop bounds')
MATCHES = {NAME: [] for NAME in BOUNDS}
for INDEX, LINE in enumerate(LINES):
    LOOP = re.fullmatch(r'goto-loop Loop (\d+) \((.*):\d+\):', LINE)
    if not LOOP:
        continue
    NAME = None
    if 'FixedArrayLinalg' in LOOP[2] and '@set_zero<' in LOOP[2]:
        NAME = 'set_zero'
    elif '@InsSession>' in LOOP[2] and '@clear_innovations<' in LOOP[2]:
        NAME = 'clear_innovations'
    if NAME is None or not BOUNDS[NAME]:
        continue
    LOCATION = re.fullmatch(r' file (.+) line \d+ column \d+ function ' + NAME, LINES[INDEX + 1]) if INDEX + 1 < len(LINES) else None
    if LOCATION is None or Path(LOCATION[1]).resolve() != SOURCES[NAME]:
        raise SystemExit('error: unrecognized proof loop source')
    MATCHES[NAME].append(int(LOOP[1]))
IDS = [LOOP for ITEMS in MATCHES.values() for LOOP in ITEMS]
if len(IDS) != len(set(IDS)) or any(BOUND and not MATCHES[NAME] for NAME, BOUND in BOUNDS.items()):
    raise SystemExit('error: incomplete proof loop inventory')
if BOUNDS['clear_innovations'] and len(MATCHES['clear_innovations']) != 2:
    raise SystemExit('error: expected both session innovation array loops')
print(','.join(f'{LOOP}:{BOUNDS[NAME]}' for NAME, ITEMS in MATCHES.items() for LOOP in ITEMS))
PYTHON
    RESULT=$?
    cat "${LOG}" >&2
    rm -f -- "${LOG}"
    return "${RESULT}"
}

verify()
{
    local FUNCTION_NAME="$1"
    local UNWIND_COUNT=10
    local TIME_LIMIT=120s
    local MEMORY_LIMIT=4g ZERO_UNWIND=0 EVENT_UNWIND=0
    shift

    PLANNED_CHECKS=$((PLANNED_CHECKS + 1))
    if (((PLANNED_CHECKS - 1) % SHARD_COUNT + 1 != SHARD_INDEX)); then
        return
    fi

    while (($#)); do
        case "$1" in
            --proof-unwind) UNWIND_COUNT="$2" ; shift 2 ;;
            --proof-timeout) TIME_LIMIT="$2" ; shift 2 ;;
            --proof-memory) MEMORY_LIMIT="$2" ; shift 2 ;;
            --proof-zero-unwind) ZERO_UNWIND="$2" ; shift 2 ;;
            --proof-event-unwind) EVENT_UNWIND="$2" ; shift 2 ;;
            *) break ;;
        esac
    done
    check_solver_arguments "${ESBMC_ARGUMENTS[@]}" "$@"
    if ((LIST_ONLY)); then
        printf 'PLAN\t%s\t%s\t%s\n' "${SOURCE_FILE#"${REPO_DIR}/"}" "${PROFILE}" "${FUNCTION_NAME}"
        return
    fi

    local RESULT=0
    printf '==> %s [%s]\n' "${FUNCTION_NAME}" "${PROFILE}"
    local -a ARGUMENTS=("${SOURCE_FILE}" "${ESBMC_ARGUMENTS[@]}" --unwind "${UNWIND_COUNT}"
                        --timeout "${TIME_LIMIT}" --memlimit "${MEMORY_LIMIT}" --function "${FUNCTION_NAME}" "$@")
    if ((ZERO_UNWIND || EVENT_UNWIND)); then
        local BOUNDS
        BOUNDS="$(profile_loop_unwind "${ZERO_UNWIND}" "${EVENT_UNWIND}" "${ARGUMENTS[@]}")" || RESULT=$?
        if ((RESULT == 0)); then
            printf 'LOOP-BOUNDS\t%s\t%s\n' "${PROFILE}" "${BOUNDS}"
            ARGUMENTS+=(--unwindset "${BOUNDS}")
        fi
    fi
    if ((RESULT == 0)); then
        run_verifier "${ARGUMENTS[@]}" || RESULT=$?
    fi
    # Machine-readable execution evidence in the same log as the verifier.
    # A symbol in the traceability map is not evidence that it was executed.
    printf 'RESULT\t%s\t%s\t%s\t%d\n' "${SOURCE_FILE#"${REPO_DIR}/"}" "${PROFILE}" "${FUNCTION_NAME}" "${RESULT}"
    if ((RESULT != 0)); then
        FAILED_CHECKS=$((FAILED_CHECKS + 1))
    fi
}

run_quaternion_suite()
{
    # Retained success/axis/native-math witnesses, not general-domain coverage.
    SOURCE_FILE="${PROOF_DIR}/quaternion.cpp"
    PROFILE=quaternion-binary32-witness
    verify verify_construction_success
    verify verify_construction_failures
    verify verify_construction_basis
    verify verify_construction_below_threshold
    verify verify_composition --proof-unwind 5 --smt-symex-guard

    verify verify_rotate_zero --multi-property
    verify verify_exp_zero --proof-unwind 5
    verify verify_exp_taylor_branch --proof-unwind 5
    verify verify_exp_closed_form --proof-unwind 5
    verify verify_exp_failures --proof-unwind 5
    verify verify_log_zero --proof-unwind 5
    verify verify_log_taylor_branch --proof-unwind 5
    verify verify_log_closed_form --proof-unwind 5
    verify verify_log_pi_boundary --proof-unwind 5
}

run_algebra_suite()
{
    local BINARY64 ROW FUNCTION_NAME BASE_PROFILE
    local -a PROFILE_ARGUMENTS
    SOURCE_FILE="${PROOF_DIR}/algebra.cpp"
    for BINARY64 in 0 1; do
        BASE_PROFILE="algebra-binary$((32 + 32 * BINARY64))-all-ieee"
        PROFILE_ARGUMENTS=(-D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}")
        PROFILE="${BASE_PROFILE}"
        if [[ "${SUITE}" == output-prediction ]]; then
            verify verify_product "${PROFILE_ARGUMENTS[@]}" --multi-property
            continue
        fi
        for FUNCTION_NAME in verify_representation verify_product verify_hat_entries verify_principal_representative; do
            verify "${FUNCTION_NAME}" "${PROFILE_ARGUMENTS[@]}" --multi-property
        done
        verify verify_rotation_comparison "${PROFILE_ARGUMENTS[@]}" --cvc5 --multi-property
        for ROW in 0 1 2; do
            PROFILE="${BASE_PROFILE}-finite-sign-row${ROW}"
            verify verify_matrix_sign "${PROFILE_ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_AXIS=${ROW}" --z3
        done
    done
}

run_normalization_suite()
{
    local BINARY64 ALIAS BASE_PROFILE FUNCTION_NAME
    local -a PROFILE_ARGUMENTS
    SOURCE_FILE="${PROOF_DIR}/normalization.cpp"
    for BINARY64 in 0 1; do
        BASE_PROFILE="normalization-binary$((32 + 32 * BINARY64))-all-ieee"
        PROFILE_ARGUMENTS=(-D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}")
        PROFILE="${BASE_PROFILE}-actual-producer"
        for FUNCTION_NAME in verify_norm_producer verify_division_producer; do
            verify "${FUNCTION_NAME}" "${PROFILE_ARGUMENTS[@]}" --multi-property
        done
        PROFILE="${BASE_PROFILE}-actual-constructor"
        verify verify_constructor "${PROFILE_ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_NORMALIZATION_BOUNDARY=2 --multi-property
        for ALIAS in 0 1; do
            [[ "${SUITE}" != output-prediction || "${ALIAS}" == 0 ]] || continue
            PROFILE="${BASE_PROFILE}-checked-vector-alias${ALIAS}"
            verify verify_checked_normalization "${PROFILE_ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}" \
                -D FORMAL_ESKF_PROOF_NORMALIZATION_BOUNDARY=1 --multi-property
            [[ "${SUITE}" != output-prediction ]] || continue
            PROFILE="${BASE_PROFILE}-quaternion-wrapper-alias${ALIAS}"
            verify verify_normalize_wrapper "${PROFILE_ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}" \
                -D FORMAL_ESKF_PROOF_CONSTRUCTOR_CONTRACT=1 --multi-property
        done
        for ALIAS in 0 1 2 3 4; do
            [[ "${SUITE}" != output-prediction || "${ALIAS}" == 0 ]] || continue
            PROFILE="${BASE_PROFILE}-composition-alias${ALIAS}"
            verify verify_composition_general "${PROFILE_ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}" \
                -D FORMAL_ESKF_PROOF_CONSTRUCTOR_CONTRACT=1 --multi-property
        done
    done
}

run_maps_suite()
{
    local BINARY64
    local -a PROFILE_ARGUMENTS
    SOURCE_FILE="${PROOF_DIR}/maps.cpp"
    for BINARY64 in 0 1; do
        PROFILE="maps-binary$((32 + 32 * BINARY64))-all-ieee"
        PROFILE_ARGUMENTS=(-D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}")
        verify verify_scalar_wrappers "${PROFILE_ARGUMENTS[@]}" --multi-property
        if [[ "${SUITE}" != output-prediction ]]; then
            verify verify_log_arithmetic "${PROFILE_ARGUMENTS[@]}" --multi-property
        fi
        verify verify_squared_norm_producer "${PROFILE_ARGUMENTS[@]}" --multi-property
        if [[ "${SUITE}" != output-prediction ]]; then
            verify verify_log_behavior "${PROFILE_ARGUMENTS[@]}" --cvc5 --multi-property
        fi
        verify verify_exp_behavior "${PROFILE_ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_CONSTRUCTOR_CONTRACT=1 \
            -D FORMAL_ESKF_PROOF_SQUARED_NORM_CONTRACT=1 --cvc5 --multi-property
    done
}

run_rotation_suite()
{
    local BINARY64 ROW BASE_PROFILE
    local -a PROFILE_ARGUMENTS
    SOURCE_FILE="${PROOF_DIR}/rotation.cpp"
    for BINARY64 in 0 1; do
        BASE_PROFILE="rotation-binary$((32 + 32 * BINARY64))"
        PROFILE_ARGUMENTS=(-D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}")
        # The caller's opaque return is supported by all actual producer rows.
        # The basis lemma plus bounded-q finiteness retains the old basis claims.
        for ROW in 0 1 2; do
            PROFILE="${BASE_PROFILE}-actual-matrix-row${ROW}"
            verify verify_rotation_matrix "${PROFILE_ARGUMENTS[@]}" \
                -D "FORMAL_ESKF_PROOF_AXIS=${ROW}" --multi-property
        done
        PROFILE="${BASE_PROFILE}-matrix-contract-action"
        verify verify_rotation_action "${PROFILE_ARGUMENTS[@]}" \
            -D FORMAL_ESKF_PROOF_ROTATION_CONTRACT=1 --multi-property
        PROFILE="${BASE_PROFILE}-actual-matvec-basis"
        verify verify_matvec_basis "${PROFILE_ARGUMENTS[@]}" --multi-property
    done
}

run_prediction_callers()
{
    local BINARY64="$1" APPROX="$2" PREDICTION_UNWIND="$3" TIME_LIMIT="$4" MEMORY_LIMIT="$5"
    local COEFFICIENT ALIAS
    local BASE_PROFILE="prediction-binary$((32 + 32 * BINARY64))-approx${APPROX}-scalar-contract-full-domain"
    local -a PROFILE_ARGUMENTS=(-D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "ESKF_QUAT_APPROX=${APPROX}"
        -D FORMAL_ESKF_PROOF_SCALAR_BOUNDARY=1)

    # Verify both modes independently. ESBMC's human-readable GOTO/symbol dumps
    # round floating constants; identical printed programs do not justify reuse.
    for COEFFICIENT in 0 1 2; do
        for ALIAS in 0 1; do
            PROFILE="${BASE_PROFILE}-attitude-summary-translation${COEFFICIENT}-alias${ALIAS}"
            verify verify_ins_translation --proof-unwind "${PREDICTION_UNWIND}" \
                --proof-timeout "${TIME_LIMIT}" --proof-memory "${MEMORY_LIMIT}" \
                "${PROFILE_ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_AXIS=${COEFFICIENT}" \
                -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}" \
                -D FORMAL_ESKF_PROOF_ATTITUDE_CONTRACT=1 --bitwuzla --multi-property
        done
    done
    for ALIAS in 0 1; do
        PROFILE="${BASE_PROFILE}-attitude-summary-ahrs-alias${ALIAS}"
        verify verify_ahrs_attitude_contract --proof-unwind "${PREDICTION_UNWIND}" \
            --proof-timeout "${TIME_LIMIT}" --proof-memory "${MEMORY_LIMIT}" \
            "${PROFILE_ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}" \
            -D FORMAL_ESKF_PROOF_ATTITUDE_CONTRACT=1 --cvc5
    done
}

run_prediction_suite()
{
    local BINARY64 APPROX FUNCTION_NAME COEFFICIENT ALIAS BASE_PROFILE PREDICTION_UNWIND TAYLOR TIME_LIMIT MEMORY_LIMIT
    local -a PROFILE_ARGUMENTS
    SOURCE_FILE="${PROOF_DIR}/prediction.cpp"

    for BINARY64 in 0 1; do
        [[ "${SUITE}" != prediction32 || "${BINARY64}" == 0 ]] || continue
        [[ "${SUITE}" != prediction64 || "${BINARY64}" == 1 ]] || continue
        # Fixed bounds cover storage loops and retained library models.
        # Unwinding assertions remain enabled and reject insufficient bounds.
        PREDICTION_UNWIND=$((17 + 16 * BINARY64))
        # General helper and caller queries use an explicit compositional
        # boundary. A timeout or memory failure is never treated as PASS.
        TIME_LIMIT=900s
        MEMORY_LIMIT=8g
        PROFILE="state-binary$((32 + 32 * BINARY64))"
        verify verify_state_defaults --proof-unwind 129 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
        verify verify_state_unpack --proof-unwind 129 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
        verify verify_storage_copy --proof-unwind 129 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
        verify verify_prediction_parameters --proof-unwind "${PREDICTION_UNWIND}" -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
        verify verify_prediction_quaternion --proof-unwind "${PREDICTION_UNWIND}" -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" --cvc5
        PROFILE="scalar-contract-binary$((32 + 32 * BINARY64))-actual-ieee"
        verify verify_sqrt_envelope --proof-unwind "${PREDICTION_UNWIND}" -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" --64 --cvc5
        verify verify_sqrt_squared_envelope --proof-unwind "${PREDICTION_UNWIND}" -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" --64 --cvc5
        verify verify_sqrt_special_values --proof-unwind "${PREDICTION_UNWIND}" -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" --64 --cvc5
        PROFILE="scalar-contract-binary$((32 + 32 * BINARY64))-dispatch"
        verify verify_scalar_boundary_dispatch --proof-unwind "${PREDICTION_UNWIND}" \
            -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D FORMAL_ESKF_PROOF_SCALAR_BOUNDARY=1
        for APPROX in 0 1; do
            PROFILE="prediction-binary$((32 + 32 * BINARY64))-approx${APPROX}-standard"
            # SMT checks prune only infeasible paths. Unwinding assertions,
            # bounds/pointer checks, and IEEE arithmetic remain enabled.
            PROFILE_ARGUMENTS=(-D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "ESKF_QUAT_APPROX=${APPROX}"
                --smt-symex-guard)
            for FUNCTION_NAME in verify_prediction_parameter_rejection verify_ins_non_finite_input \
                verify_attitude_non_finite verify_prediction_attitude_non_finite \
                verify_ahrs_zero_rate verify_ins_gyro_bias verify_attitude_norm_failure; do
                if [[ "${FUNCTION_NAME}" == verify_prediction_attitude_non_finite ]]; then
                    # Pair the public rejection path with the actual private
                    # non-finite-rate producer above; retain all caller assertions.
                    verify "${FUNCTION_NAME}" --proof-unwind "${PREDICTION_UNWIND}" "${PROFILE_ARGUMENTS[@]}" \
                        -D FORMAL_ESKF_PROOF_ATTITUDE_CONTRACT=1 --cvc5
                else
                    verify "${FUNCTION_NAME}" --proof-unwind "${PREDICTION_UNWIND}" "${PROFILE_ARGUMENTS[@]}"
                fi
            done
            # Z3 prunes the concrete boundary/overflow/translation fixtures without Bitwuzla's
            # symex memory exhaustion. The obligations are unchanged.
            verify verify_prediction_boundary_success --proof-unwind "${PREDICTION_UNWIND}" "${PROFILE_ARGUMENTS[@]}" --z3
            BASE_PROFILE="${PROFILE}"
            for COEFFICIENT in 0 1 2 3 4 5; do
                PROFILE="${BASE_PROFILE}-overflow${COEFFICIENT}"
                verify verify_prediction_overflow --proof-unwind "${PREDICTION_UNWIND}" "${PROFILE_ARGUMENTS[@]}" \
                    -D "FORMAL_ESKF_PROOF_SCENARIO=${COEFFICIENT}" --z3
            done
            PROFILE="${BASE_PROFILE}"
            verify verify_ins_translation_execution --proof-unwind "${PREDICTION_UNWIND}" "${PROFILE_ARGUMENTS[@]}" --z3
            if [[ "${APPROX}" == 1 ]]; then
                verify verify_attitude_euler_execution --proof-unwind "${PREDICTION_UNWIND}" "${PROFILE_ARGUMENTS[@]}"
            else
                verify verify_attitude_exp --proof-unwind "${PREDICTION_UNWIND}" "${PROFILE_ARGUMENTS[@]}"
                PROFILE="${BASE_PROFILE}-taylor"
                verify verify_attitude_exp --proof-unwind "${PREDICTION_UNWIND}" "${PROFILE_ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_TAYLOR=1
            fi
            BASE_PROFILE="prediction-binary$((32 + 32 * BINARY64))-approx${APPROX}-scalar-contract-full-domain"
            run_prediction_callers "${BINARY64}" "${APPROX}" "${PREDICTION_UNWIND}" "${TIME_LIMIT}" "${MEMORY_LIMIT}"
            PROFILE_ARGUMENTS=(-D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "ESKF_QUAT_APPROX=${APPROX}"
                -D FORMAL_ESKF_PROOF_SCALAR_BOUNDARY=1)
            # Full-domain helper proofs: arbitrary IEEE q/rates/output and all
            # positive finite time/threshold parameters accepted by prediction.
            # Exp and its composition caller are separate obligations. Every
            # summary depends on the matching actual-callee coefficient proofs.
            for COEFFICIENT in 0 1 2 3; do
                # Separate whole-object aliases keep pointer selection out of the FP query.
                for ALIAS in 0 1; do
                    if [[ "${APPROX}" == 1 ]]; then
                        PROFILE="${BASE_PROFILE}-actual-helper-coefficient${COEFFICIENT}-alias${ALIAS}"
                        verify verify_attitude_euler --proof-unwind "${PREDICTION_UNWIND}" \
                            --proof-timeout "${TIME_LIMIT}" --proof-memory "${MEMORY_LIMIT}" "${PROFILE_ARGUMENTS[@]}" \
                            -D "FORMAL_ESKF_PROOF_COEFFICIENT=${COEFFICIENT}" -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}" --cvc5
                    else
                        PROFILE="${BASE_PROFILE}-exp-summary-helper-coefficient${COEFFICIENT}-alias${ALIAS}"
                        verify verify_attitude_exp_general --proof-unwind "${PREDICTION_UNWIND}" \
                            --proof-timeout "${TIME_LIMIT}" --proof-memory "${MEMORY_LIMIT}" "${PROFILE_ARGUMENTS[@]}" \
                            -D "FORMAL_ESKF_PROOF_COEFFICIENT=${COEFFICIENT}" -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}" \
                            -D FORMAL_ESKF_PROOF_EXP_CONTRACT=1 --bitwuzla --multi-property
                    fi
                done
                if [[ "${APPROX}" == 1 ]]; then continue; fi
                for TAYLOR in 0 1; do
                    PROFILE="${BASE_PROFILE}-actual-exp-coefficient${COEFFICIENT}-taylor${TAYLOR}"
                    verify verify_exp_general --proof-unwind "${PREDICTION_UNWIND}" \
                        --proof-timeout "${TIME_LIMIT}" --proof-memory "${MEMORY_LIMIT}" "${PROFILE_ARGUMENTS[@]}" \
                        -D "FORMAL_ESKF_PROOF_COEFFICIENT=${COEFFICIENT}" -D "FORMAL_ESKF_PROOF_TAYLOR=${TAYLOR}" --cvc5
                done
            done
        done
    done
}

run_noise_suite()
{
    local BINARY64 INS_TIME_LIMIT
    SOURCE_FILE="${PROOF_DIR}/process_noise.cpp"
    for BINARY64 in 0 1; do
        INS_TIME_LIMIT=180s
        if ((BINARY64)); then INS_TIME_LIMIT=300s; fi
        PROFILE="noise-binary$((32 + 32 * BINARY64))-ahrs-all-ieee"
        verify verify_ahrs_process_noise -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" --multi-property
        # The actual 12x12 backing store has 144 recursively stored cells.
        # Keep unwinding assertions enabled, including initialization/copy.
        PROFILE="noise-binary$((32 + 32 * BINARY64))-ins-actual-storage"
        verify verify_ins_storage --proof-unwind 145 --proof-timeout 180s \
            -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" --multi-property
        PROFILE="noise-binary$((32 + 32 * BINARY64))-ins-all-ieee"
        verify verify_ins_process_noise --proof-unwind 145 --proof-timeout "${INS_TIME_LIMIT}" \
            -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D FORMAL_ESKF_PROOF_STORAGE_CONTRACT=1 --cvc5 --multi-property
    done
}

run_injection_suite()
{
    # Exact IEEE bit encoding keeps aggregate copies and coefficient comparisons explicit.
    local -a ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]}" --64 --fp2bv --tuple-node-flattener --z3)
    local BINARY64 ALIAS CONFIGURATION
    SOURCE_FILE="${PROOF_DIR}/injection.cpp"
    # Existing maps/normalization/algebra profiles close these callee summaries
    # in all. Nominal injection depends on neither approximation-mode macro.
    for BINARY64 in 0 1; do
        for ALIAS in 0 1; do
            for CONFIGURATION in ahrs ins; do
                PROFILE="injection-binary$((32 + 32 * BINARY64))-${CONFIGURATION}-all-ieee-alias${ALIAS}"
                verify "verify_${CONFIGURATION}_injection" -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                    -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}" -D FORMAL_ESKF_PROOF_INJECTION_CONTRACT=1 --multi-property
            done
        done
    done
}

run_jacobian_suite()
{
    local -a ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]}" --64 --tuple-node-flattener)
    local BINARY64 BRANCH BASE_PROFILE
    local -a PROFILE_ARGUMENTS
    SOURCE_FILE="${PROOF_DIR}/right_jacobian.cpp"
    for BINARY64 in 0 1; do
        BASE_PROFILE="jacobian-binary$((32 + 32 * BINARY64))"
        PROFILE_ARGUMENTS=(-D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}")
        PROFILE="${BASE_PROFILE}-actual-finite-producer"
        verify verify_right_jacobian_finite "${PROFILE_ARGUMENTS[@]}" --multi-property
        PROFILE="${BASE_PROFILE}-actual-boundary-witnesses"
        verify verify_right_jacobian_boundaries "${PROFILE_ARGUMENTS[@]}" --multi-property
        PROFILE="${BASE_PROFILE}-all-ieee-flow"
        verify verify_right_jacobian "${PROFILE_ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_SQUARED_NORM_CONTRACT=1 \
            -D FORMAL_ESKF_PROOF_FINITE_CONTRACT=1 --multi-property --bitwuzla
        # Flow proves eligibility without input restrictions. These two
        # coefficient profiles cover exactly the eligible Taylor/regular paths.
        # Guard solving prunes infeasible paths before encoding FP arithmetic.
        for BRANCH in 0 1; do
            PROFILE="${BASE_PROFILE}-entries-branch${BRANCH}"
            verify verify_right_jacobian "${PROFILE_ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_SQUARED_NORM_CONTRACT=1 \
                -D FORMAL_ESKF_PROOF_FINITE_CONTRACT=1 -D "FORMAL_ESKF_PROOF_JACOBIAN_BRANCH=${BRANCH}" \
                --z3 --smt-symex-guard
        done
    done
}

run_reset_suite()
{
    local BINARY64 INS ALIAS APPROX BASE_PROFILE UNWIND ROW
    local -a PROFILE_ARGUMENTS FINISH_ARGUMENTS
    SOURCE_FILE="${PROOF_DIR}/reset.cpp"
    for BINARY64 in 0 1; do
        for INS in 0 1; do
            BASE_PROFILE="reset-binary$((32 + 32 * BINARY64))-ahrs"
            UNWIND=10
            if ((INS)); then
                BASE_PROFILE="reset-binary$((32 + 32 * BINARY64))-ins"
                # Actual initialization visits all 225 cells; keep its unwind assertion.
                UNWIND=226
            fi
            PROFILE_ARGUMENTS=(-D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_INS=${INS}")
            if ((INS)); then
                PROFILE_ARGUMENTS+=(--64 --fp2bv --tuple-node-flattener)
                PROFILE="${BASE_PROFILE}-actual-storage"
                verify verify_reset_storage --proof-unwind "${UNWIND}" "${PROFILE_ARGUMENTS[@]}"
                for ROW in {0..14}; do
                    PROFILE="${BASE_PROFILE}-actual-access-row${ROW}"
                    verify verify_reset_access --proof-unwind "${UNWIND}" "${PROFILE_ARGUMENTS[@]}" \
                        -D "FORMAL_ESKF_PROOF_RESET_ROW=${ROW}"
                done
                PROFILE="${BASE_PROFILE}-actual-entry"
                verify verify_covariance_entry --proof-unwind "${UNWIND}" "${PROFILE_ARGUMENTS[@]}" \
                    -D FORMAL_ESKF_PROOF_DOT_CONTRACT=1 -D FORMAL_ESKF_PROOF_ACCESS_CONTRACT=1 --multi-property
            fi
            PROFILE="${BASE_PROFILE}-actual-product"
            verify verify_covariance_product --proof-unwind "${UNWIND}" "${PROFILE_ARGUMENTS[@]}" \
                -D "FORMAL_ESKF_PROOF_PRODUCT_ENTRY_CONTRACT=${INS}" --multi-property
            PROFILE="${BASE_PROFILE}-product-contract-sandwich"
            verify verify_reset_sandwich --proof-unwind "${UNWIND}" "${PROFILE_ARGUMENTS[@]}" \
                -D FORMAL_ESKF_PROOF_PRODUCT_CONTRACT=1 --multi-property
            PROFILE="${BASE_PROFILE}-actual-finite"
            verify verify_reset_finite --proof-unwind "${UNWIND}" "${PROFILE_ARGUMENTS[@]}" --multi-property
            for ALIAS in 0 1; do
                PROFILE="${BASE_PROFILE}-actual-finalizer-alias${ALIAS}"
                # Share all constant-cell equations in one INS query; AHRS keeps its small property set.
                FINISH_ARGUMENTS=(--multi-property)
                if ((INS)); then FINISH_ARGUMENTS=(); fi
                verify verify_reset_finish --proof-unwind "${UNWIND}" "${PROFILE_ARGUMENTS[@]}" \
                    -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}" -D FORMAL_ESKF_PROOF_FINITE_CONTRACT=1 "${FINISH_ARGUMENTS[@]}"
                for APPROX in 0 1; do
                    PROFILE="${BASE_PROFILE}-approx${APPROX}-all-ieee-alias${ALIAS}"
                    verify verify_reset --proof-unwind "${UNWIND}" "${PROFILE_ARGUMENTS[@]}" \
                        -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}" -D "ESKF_RESET_APPROX=${APPROX}" \
                        -D FORMAL_ESKF_PROOF_RESET_CONTRACT=1 -D FORMAL_ESKF_PROOF_FINITE_CONTRACT=1 --multi-property
                done
            done
        done
        PROFILE="reset-binary$((32 + 32 * BINARY64))-mean-all-ieee"
        verify verify_covariance_mean -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" --multi-property
        PROFILE="reset-binary$((32 + 32 * BINARY64))-actual-dot"
        verify verify_covariance_dot --proof-unwind 16 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
            --64 --tuple-node-flattener --z3 --multi-property
    done
    SOURCE_FILE="${PROOF_DIR}/covariance_storage.cpp"
    for BINARY64 in 0 1; do
        PROFILE="reset-binary$((32 + 32 * BINARY64))-ins-actual-vector-storage"
        verify verify_covariance_vector_storage --proof-unwind 16 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
            --64 --tuple-node-flattener --z3 --multi-property
    done
}

run_pcov_suite()
{
    local BINARY64 INS ALIAS APPROX BASE_PROFILE UNWIND INS_TIME_LIMIT CALLER_TIME_LIMIT
    local -a PROFILE_ARGUMENTS CALLER_ARGUMENTS
    for BINARY64 in 0 1; do
        INS_TIME_LIMIT=180s
        if ((BINARY64)); then INS_TIME_LIMIT=300s; fi
        BASE_PROFILE="pcov-binary$((32 + 32 * BINARY64))"
        PROFILE_ARGUMENTS=(-D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}")
        SOURCE_FILE="${PROOF_DIR}/covariance_transition.cpp"
        PROFILE="${BASE_PROFILE}-actual-rotation"
        verify verify_covariance_rotation "${PROFILE_ARGUMENTS[@]}" --multi-property
        PROFILE="${BASE_PROFILE}-actual-quaternion-validation"
        verify verify_covariance_quaternion_validation "${PROFILE_ARGUMENTS[@]}" --multi-property
        for APPROX in 0 1; do
            PROFILE="${BASE_PROFILE}-approx${APPROX}-actual-transition"
            # Bit-encoded IEEE operations for coefficient/rollback comparisons.
            verify verify_covariance_transition "${PROFILE_ARGUMENTS[@]}" -D "ESKF_QUAT_APPROX=${APPROX}" \
                -D FORMAL_ESKF_PROOF_TRANSITION_CONTRACT=1 --64 --fp2bv --tuple-node-flattener --multi-property
        done
        SOURCE_FILE="${PROOF_DIR}/process_noise.cpp"
        PROFILE="${BASE_PROFILE}-ahrs-actual-noise"
        verify verify_ahrs_process_noise "${PROFILE_ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_OPAQUE_MATH=1 --multi-property
        PROFILE="${BASE_PROFILE}-ins-actual-noise-storage"
        verify verify_ins_storage --proof-unwind 145 --proof-timeout 180s "${PROFILE_ARGUMENTS[@]}" \
            -D FORMAL_ESKF_PROOF_OPAQUE_MATH=1 --64 --fp2bv --tuple-node-flattener
        PROFILE="${BASE_PROFILE}-ins-actual-noise"
        verify verify_ins_process_noise --proof-unwind 145 --proof-timeout "${INS_TIME_LIMIT}" "${PROFILE_ARGUMENTS[@]}" \
            -D FORMAL_ESKF_PROOF_OPAQUE_MATH=1 -D FORMAL_ESKF_PROOF_STORAGE_CONTRACT=1 --cvc5 --multi-property
        SOURCE_FILE="${PROOF_DIR}/covariance_prediction.cpp"
        for INS in 0 1; do
            UNWIND=10
            CALLER_TIME_LIMIT=180s
            CALLER_ARGUMENTS=()
            BASE_PROFILE="pcov-binary$((32 + 32 * BINARY64))-ahrs"
            if ((INS)); then
                UNWIND=226
                CALLER_TIME_LIMIT="${INS_TIME_LIMIT}"
                BASE_PROFILE="pcov-binary$((32 + 32 * BINARY64))-ins"
                CALLER_ARGUMENTS=(--64 --fp2bv --tuple-node-flattener)
            fi
            for APPROX in 0 1; do
                for ALIAS in 0 1; do
                    PROFILE="${BASE_PROFILE}-approx${APPROX}-all-ieee-alias${ALIAS}"
                    verify verify_predict_covariance --proof-unwind "${UNWIND}" --proof-timeout "${CALLER_TIME_LIMIT}" \
                        "${PROFILE_ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_INS=${INS}" \
                        -D "ESKF_QUAT_APPROX=${APPROX}" -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}" \
                        -D FORMAL_ESKF_PROOF_PCOV_CONTRACT=1 "${CALLER_ARGUMENTS[@]}" --multi-property
                done
            done
        done
    done
}


run_pcov_generated_suite()
{
    local BINARY64 APPROX ALIAS BASE_PROFILE
    # Use bit-encoded IEEE operations and flattened aggregate frames for the
    # generated DAG. Inputs, arithmetic and assertions remain unchanged.
    local -a ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}"
        --64 --fp2bv --tuple-node-flattener)
    local -a PROFILE_ARGUMENTS
    for BINARY64 in 0 1; do
        BASE_PROFILE="pcov-generated-binary$((32 + 32 * BINARY64))"
        PROFILE_ARGUMENTS=(-D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}")
        SOURCE_FILE="${PROOF_DIR}/covariance_generated.cpp"
        PROFILE="${BASE_PROFILE}-actual-kernel"
        # One query shares the emitted DAG across all mirror assertions.
        verify verify_generated_covariance --proof-unwind 226 --proof-timeout 300s "${PROFILE_ARGUMENTS[@]}"
        for ALIAS in 0 1; do
            PROFILE="${BASE_PROFILE}-actual-publisher-alias${ALIAS}"
            verify verify_publish_covariance --proof-unwind 226 --proof-timeout 300s "${PROFILE_ARGUMENTS[@]}" \
                -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}" --multi-property
        done
        SOURCE_FILE="${PROOF_DIR}/covariance_prediction.cpp"
        for APPROX in 0 1; do
            for ALIAS in 0 1; do
                PROFILE="${BASE_PROFILE}-approx${APPROX}-caller-alias${ALIAS}"
                verify verify_predict_covariance --proof-unwind 226 --proof-timeout 300s "${PROFILE_ARGUMENTS[@]}" \
                    -D FORMAL_ESKF_PROOF_INS=1 -D "ESKF_QUAT_APPROX=${APPROX}" \
                    -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}" -D FORMAL_ESKF_PROOF_PCOV_CONTRACT=1 --multi-property
            done
        done
    done
}

run_reset_generated_suite()
{
    local BINARY64 APPROX ALIAS BASE_PROFILE
    local -a ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}"
        --64 --fp2bv --tuple-node-flattener)
    local -a PROFILE_ARGUMENTS
    for BINARY64 in 0 1; do
        BASE_PROFILE="reset-generated-binary$((32 + 32 * BINARY64))"
        PROFILE_ARGUMENTS=(-D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}")
        SOURCE_FILE="${PROOF_DIR}/covariance_generated.cpp"
        PROFILE="${BASE_PROFILE}-actual-kernel"
        verify verify_generated_reset --proof-unwind 226 --proof-timeout 300s "${PROFILE_ARGUMENTS[@]}"
        SOURCE_FILE="${PROOF_DIR}/reset.cpp"
        for APPROX in 0 1; do
            for ALIAS in 0 1; do
                PROFILE="${BASE_PROFILE}-approx${APPROX}-caller-alias${ALIAS}"
                verify verify_reset --proof-unwind 226 --proof-timeout 300s "${PROFILE_ARGUMENTS[@]}" \
                    -D FORMAL_ESKF_PROOF_INS=1 -D "ESKF_RESET_APPROX=${APPROX}" \
                    -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}" -D FORMAL_ESKF_PROOF_RESET_CONTRACT=1 \
                    -D FORMAL_ESKF_PROOF_FINITE_CONTRACT=1 --multi-property
            done
        done
    done
}

run_correction_generated_suite()
{
    local FAMILY="${1:-correction-generated}" BINARY64 MODEL SIZE BOUNDARY KIND ALIAS BASE_PROFILE
    local -a SCALARS=(0 1)
    if [[ "${FAMILY}" == session-correction ]]; then
        FAMILY=session-generated-update
        SCALARS=(1)
    fi
    local -a ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}"
        --64 --fp2bv --tuple-node-flattener)
    local -a ARGUMENTS
    if [[ "${FAMILY}" == session-generated-update ]]; then
        ESBMC_ARGUMENTS+=(-D FORMAL_ESKF_PROOF_SESSION_SOLVE=1)
    fi
    for BINARY64 in "${SCALARS[@]}"; do
        for MODEL in 1 2 3 4 5; do
            case "${MODEL}" in
                1|3) SIZE=2 ;;
                2) SIZE=1 ;;
                4|5) SIZE=3 ;;
            esac
            BASE_PROFILE="${FAMILY}-binary$((32 + 32 * BINARY64))-model${MODEL}"
            ARGUMENTS=(--proof-unwind 226 --proof-timeout 300s -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
                -D FORMAL_ESKF_PROOF_STATE_SIZE=15 -D "FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=${SIZE}"
                -D "FORMAL_ESKF_PROOF_CORRECTION_MODEL=${MODEL}")
            SOURCE_FILE="${PROOF_DIR}/correction_generated.cpp"
            for BOUNDARY in 0 1; do
                for KIND in cross innovation joseph; do
                    PROFILE="${BASE_PROFILE}-${KIND}-boundary${BOUNDARY}"
                    verify "verify_generated_${KIND}" "${ARGUMENTS[@]}" \
                        -D "FORMAL_ESKF_PROOF_GENERATED_BOUNDARY=${BOUNDARY}"
                done
            done
            SOURCE_FILE="${PROOF_DIR}/correction.cpp"
            for KIND in gain apply; do
                PROFILE="${BASE_PROFILE}-${KIND}"
                verify "verify_generated_${KIND}" "${ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_CORRECTION_CONTRACT=1
            done
            PROFILE="${BASE_PROFILE}-preparation"
            verify verify_covariance_preparation "${ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_CORRECTION_CONTRACT=1
        done
        SOURCE_FILE="${PROOF_DIR}/correction_generated.cpp"
        for ALIAS in 0 1; do
            PROFILE="${FAMILY}-binary$((32 + 32 * BINARY64))-publisher-alias${ALIAS}"
            verify verify_generated_publisher --proof-unwind 226 --proof-timeout 300s \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D FORMAL_ESKF_PROOF_STATE_SIZE=15 \
                -D FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=3 -D FORMAL_ESKF_PROOF_CORRECTION_MODEL=5 \
                -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}" --multi-property
        done
    done
}

run_step_generated_suite()
{
    local BINARY64 MODEL SIZE APPROX ALIAS KIND BASE_PROFILE
    local -a ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}"
        --64 --fp2bv --tuple-node-flattener)
    local -a ARGUMENTS
    for BINARY64 in 0 1; do
        BASE_PROFILE="step-generated-binary$((32 + 32 * BINARY64))"
        ARGUMENTS=(--proof-unwind 226 --proof-timeout 300s -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
            -D FORMAL_ESKF_PROOF_STATE_SIZE=15 -D FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=3)
        SOURCE_FILE="${PROOF_DIR}/correction_generated.cpp"
        PROFILE="${BASE_PROFILE}-reset-kernel-frame"
        verify verify_generated_reset_frame "${ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_CORRECTION_MODEL=5
        SOURCE_FILE="${PROOF_DIR}/step_correction_frames.cpp"
        PROFILE="${BASE_PROFILE}-jacobian-frame"
        verify verify_correction_jacobian_frame "${ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_STEP_FRAME=3 --multi-property
        for APPROX in 0 1; do
            PROFILE="${BASE_PROFILE}-reset${APPROX}-frame"
            verify verify_correction_reset_frame "${ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_STEP_FRAME=2 \
                -D "ESKF_RESET_APPROX=${APPROX}" -D FORMAL_ESKF_PROOF_JACOBIAN_FRAME_CONTRACT=1 --multi-property
        done
        SOURCE_FILE="${PROOF_DIR}/step_correction.cpp"
        for MODEL in 0 1 2 3 4 5; do
            case "${MODEL}" in
                1|3) SIZE=2 ;;
                2) SIZE=1 ;;
                0|4|5) SIZE=3 ;;
            esac
            for ALIAS in 0 1 2 3; do
                PROFILE="${BASE_PROFILE}-correction-model${MODEL}-alias${ALIAS}"
                verify verify_correction_step --proof-unwind 226 --proof-timeout 300s \
                    -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D FORMAL_ESKF_PROOF_STATE_SIZE=15 \
                    -D "FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=${SIZE}" -D "FORMAL_ESKF_PROOF_CORRECTION_MODEL=${MODEL}" \
                    -D FORMAL_ESKF_PROOF_BIAS_CONTROL=1 -D "FORMAL_ESKF_PROOF_STEP_ALIAS=${ALIAS}" \
                    -D FORMAL_ESKF_PROOF_STEP_CONTRACT=1
            done
        done
        SOURCE_FILE="${PROOF_DIR}/step.cpp"
        for APPROX in 0 1; do
            for KIND in prediction injection_reset; do
                for ALIAS in 0 1 2 3 4 5 6 7; do
                    if [[ "${KIND}" == prediction ]] && ((ALIAS > 3)); then continue; fi
                    PROFILE="${BASE_PROFILE}-${KIND}-approx${APPROX}-alias${ALIAS}"
                    verify "verify_${KIND}_step" --proof-unwind 226 --proof-timeout 300s \
                        -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D FORMAL_ESKF_PROOF_INS=1 \
                        -D "ESKF_QUAT_APPROX=${APPROX}" -D "ESKF_RESET_APPROX=${APPROX}" \
                        -D "FORMAL_ESKF_PROOF_STEP_ALIAS=${ALIAS}" -D FORMAL_ESKF_PROOF_STEP_CONTRACT=1
                done
            done
        done
    done
}

run_step_suite()
{
    local BINARY64 INS APPROX ALIAS CONFIGURATION UNWIND BASE_PROFILE
    local -a PROFILE_ARGUMENTS
    SOURCE_FILE="${PROOF_DIR}/step.cpp"
    for BINARY64 in 0 1; do
        for INS in 0 1; do
            [[ "${SUITE}" != output-prediction || "${INS}" == 1 ]] || continue
            CONFIGURATION=ahrs
            UNWIND=10
            if ((INS)); then CONFIGURATION=ins; UNWIND=226; fi
            BASE_PROFILE="step-binary$((32 + 32 * BINARY64))-${CONFIGURATION}"
            PROFILE_ARGUMENTS=(-D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_INS=${INS}")
            if ((INS)); then
                PROFILE="${BASE_PROFILE}-rotation-frame"
                verify verify_nominal_rotation_frame --proof-unwind "${UNWIND}" "${PROFILE_ARGUMENTS[@]}" --multi-property
            fi
            for APPROX in 0 1; do
                [[ "${SUITE}" != output-prediction || "${APPROX}" == 0 ]] || continue
                PROFILE="${BASE_PROFILE}-quat${APPROX}-nominal-frame"
                verify verify_nominal_prediction_frame --proof-unwind "${UNWIND}" "${PROFILE_ARGUMENTS[@]}" \
                    -D "ESKF_QUAT_APPROX=${APPROX}" -D FORMAL_ESKF_PROOF_STEP_FRAME=1 --multi-property
                if ((INS)); then
                    PROFILE="${BASE_PROFILE}-quat${APPROX}-nominal-transaction"
                    verify verify_nominal_prediction_transaction --proof-unwind "${UNWIND}" --proof-timeout 180s "${PROFILE_ARGUMENTS[@]}" \
                        -D "ESKF_QUAT_APPROX=${APPROX}" -D FORMAL_ESKF_PROOF_STEP_FRAME=1 --multi-property --fp2bv --array-flattener --tuple-sym-flattener --z3
                fi
                [[ "${SUITE}" != output-prediction ]] || continue
                # Partition alias arrangements, not coefficients or numeric
                # domains. Dynamic aggregate references mis-model/expand badly
                # in ESBMC 8.4; every legal arrangement is still mandatory.
                for ALIAS in 0 1 2 3; do
                    PROFILE="${BASE_PROFILE}-quat${APPROX}-prediction-alias${ALIAS}"
                    verify verify_prediction_step --proof-unwind "${UNWIND}" "${PROFILE_ARGUMENTS[@]}" \
                        -D "ESKF_QUAT_APPROX=${APPROX}" -D "FORMAL_ESKF_PROOF_STEP_ALIAS=${ALIAS}" \
                        -D FORMAL_ESKF_PROOF_STEP_CONTRACT=1 --multi-property
                done
                for ALIAS in 0 1 2 3 4 5 6 7; do
                    PROFILE="${BASE_PROFILE}-reset${APPROX}-injection-alias${ALIAS}"
                    verify verify_injection_reset_step --proof-unwind "${UNWIND}" "${PROFILE_ARGUMENTS[@]}" \
                        -D "ESKF_RESET_APPROX=${APPROX}" -D "FORMAL_ESKF_PROOF_STEP_ALIAS=${ALIAS}" \
                        -D FORMAL_ESKF_PROOF_STEP_CONTRACT=1 --multi-property
                done
            done
        done
    done
}

run_step_correction_suite()
{
    local BINARY64 SIZE MEASUREMENT ALIAS APPROX BASE_PROFILE
    local -a PROFILE_ARGUMENTS
    for BINARY64 in 0 1; do
        for SIZE in 3 15; do
            for MEASUREMENT in 1 2 3; do
                BASE_PROFILE="step-correction-binary$((32 + 32 * BINARY64))-${SIZE}x${MEASUREMENT}"
                PROFILE_ARGUMENTS=(--proof-unwind 226 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                    -D "FORMAL_ESKF_PROOF_STATE_SIZE=${SIZE}" -D "FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=${MEASUREMENT}" \
                    -D "FORMAL_ESKF_PROOF_SIZE=${MEASUREMENT}")
                SOURCE_FILE="${PROOF_DIR}/step_correction.cpp"
                # The reset summary admits every result/status, independent of
                # the approximation macro. Prove routing/aliases once; both
                # actual reset-mode frame producers below remain mandatory.
                for ALIAS in 0 1 2 3; do
                    PROFILE="${BASE_PROFILE}-caller-alias${ALIAS}"
                    verify verify_correction_step "${PROFILE_ARGUMENTS[@]}" \
                        -D "FORMAL_ESKF_PROOF_STEP_ALIAS=${ALIAS}" -D FORMAL_ESKF_PROOF_STEP_CONTRACT=1
                done
                SOURCE_FILE="${PROOF_DIR}/step_correction_frames.cpp"
                PROFILE="${BASE_PROFILE}-injection-frame"
                verify verify_correction_injection_frame "${PROFILE_ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_STEP_FRAME=1
                for APPROX in 0 1; do
                    PROFILE="${BASE_PROFILE}-reset${APPROX}-frame"
                    verify verify_correction_reset_frame "${PROFILE_ARGUMENTS[@]}" \
                        -D "ESKF_RESET_APPROX=${APPROX}" -D FORMAL_ESKF_PROOF_STEP_FRAME=2
                done
            done
        done
    done
}

run_session_height_process_suite()
{
    local GEOGRAPHIC SOURCE KIND COLUMNS
    local -a ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}"
        --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1
        -D FORMAL_ESKF_PROOF_SESSION_SOLVE=1 -D FORMAL_ESKF_PROOF_STATE_SIZE=15
        -D FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=1 -D FORMAL_ESKF_PROOF_HEIGHT_LIBRARY=1
        -D "FORMAL_ESKF_PROOF_HEIGHT_HEADER=\"${REPO_DIR}/output/esbmc/height-producers/HeightAiding.hpp\"")
    SOURCE_FILE="${PROOF_DIR}/height_process.cpp"
    for GEOGRAPHIC in 0 1; do
        for SOURCE in 0 1; do
            PROFILE="session-height-process-binary64-geo${GEOGRAPHIC}-source${SOURCE}"
            verify verify_height_process --proof-memory 4g --proof-unwind 230 --proof-timeout 300s --multi-property --z3 \
                -D "FORMAL_ESKF_PROOF_HEIGHT_SOURCE=${SOURCE}" -D "FORMAL_ESKF_PROOF_HEIGHT_GEOGRAPHIC=${GEOGRAPHIC}"
        done
    done
    local -a ARGUMENTS=(--proof-memory 4g --proof-unwind 230 --proof-timeout 300s --multi-property --z3)
    SOURCE_FILE="${PROOF_DIR}/height_admission.cpp"
    for KIND in stop admission; do
        for SOURCE in 0 1; do
            PROFILE="session-height-process-binary64-${KIND}${SOURCE}"
            verify "verify_height_${KIND}" "${ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_HEIGHT_SOURCE=${SOURCE}"
        done
    done
    SOURCE_FILE="${PROOF_DIR}/height_filter.cpp"
    PROFILE=session-height-process-binary64-filter
    verify verify_height_filter "${ARGUMENTS[@]}"
    SOURCE_FILE="${PROOF_DIR}/height_preparation.cpp"
    for KIND in prediction observation; do
        PROFILE="session-height-process-binary64-${KIND}"
        verify "verify_height_${KIND}" "${ARGUMENTS[@]}"
    done
    SOURCE_FILE="${PROOF_DIR}/linalg.cpp"
    for COLUMNS in 15 1; do
        PROFILE="session-height-process-binary64-product${COLUMNS}"
        verify verify_linalg_product "${ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_LINALG_BACKEND=1 \
            -D FORMAL_ESKF_PROOF_ROWS=1 -D FORMAL_ESKF_PROOF_PRODUCT_COLUMNS=15 \
            -D "FORMAL_ESKF_PROOF_OTHER_COLUMNS=${COLUMNS}"
    done
    SOURCE_FILE="${PROOF_DIR}/height_reset.cpp"
    for KIND in reset recovery; do
        for SOURCE in 0 1; do
            PROFILE="session-height-process-binary64-${KIND}${SOURCE}"
            verify "verify_height_${KIND}" "${ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_HEIGHT_SOURCE=${SOURCE}"
        done
    done

    SOURCE_FILE="${PROOF_DIR}/session/height_recovery.cpp"
    for SOURCE in 0 1; do
        PROFILE="session-height-process-binary64-geographic-recovery${SOURCE}"
        verify verify_session_geographic_height_recovery --proof-memory 4g --proof-unwind 230 --proof-timeout 300s \
            --bitwuzla --fp2bv -D "FORMAL_ESKF_PROOF_HEIGHT_SOURCE=${SOURCE}"
    done

    SOURCE_FILE="${PROOF_DIR}/height_admission.cpp"
    for KIND in initialization configuration; do
        PROFILE="session-height-process-binary64-${KIND}"
        verify "verify_height_${KIND}" "${ARGUMENTS[@]}"
    done
    for SOURCE in 0 1; do
        PROFILE="session-height-process-binary64-queries${SOURCE}"
        verify verify_height_queries "${ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_HEIGHT_SOURCE=${SOURCE}"
    done
}

run_session_height_update_suite()
{
    local MODE
    local -a ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}"
        --64 --tuple-node-flattener --bitwuzla --fp2bv -D FORMAL_ESKF_PROOF_BINARY64=1
        -D FORMAL_ESKF_PROOF_SESSION_SOLVE=1 -D FORMAL_ESKF_PROOF_STATE_SIZE=15
        -D FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=1 -D FORMAL_ESKF_PROOF_HEIGHT_LIBRARY=1
        -D "FORMAL_ESKF_PROOF_HEIGHT_HEADER=\"${REPO_DIR}/output/esbmc/height-producers/HeightAiding.hpp\"")
    SOURCE_FILE="${PROOF_DIR}/session/height_update.cpp"
    for MODE in 0 1 2; do
        PROFILE="session-height-update-binary64-mode${MODE}"
        verify verify_session_height_update --proof-memory 4g --proof-unwind 230 --proof-timeout 300s \
            -D "FORMAL_ESKF_PROOF_HEIGHT_GNSS_MODE=${MODE}"
    done
}

run_session_numerical_suite()
{
    local KIND ALIAS MODEL SIZE
    local -a ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}"
        --64 --fp2bv --tuple-node-flattener --z3 -D FORMAL_ESKF_PROOF_BINARY64=1)
    local -a ARGUMENTS=(--proof-memory 4g --proof-unwind 230 --proof-timeout 240s --multi-property)
    SOURCE_FILE="${PROOF_DIR}/session/numerical_frames.cpp"
    for KIND in quaternion_constructor exp composition log jacobian transition noise rotation_matrix inverse_rotation matrix_scale; do
        PROFILE="session-numerical-binary64-${KIND//_/-}-frame"
        if [[ "${KIND}" == exp || "${KIND}" == log || "${KIND}" == jacobian || "${KIND}" == transition || "${KIND}" == noise ]]; then
            ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/--z3/--bitwuzla}")
        fi
        verify "verify_session_${KIND}_frame" "${ARGUMENTS[@]}"
        ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/--bitwuzla/--z3}")
    done
    SOURCE_FILE="${PROOF_DIR}/covariance_generated.cpp"
    PROFILE=session-numerical-binary64-reset-kernel
    verify verify_generated_reset "${ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_SESSION=1
    SOURCE_FILE="${PROOF_DIR}/reset.cpp"
    for ALIAS in 0 1; do
        PROFILE="session-numerical-binary64-reset-alias${ALIAS}"
        verify verify_reset "${ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_SESSION=1 \
            -D FORMAL_ESKF_PROOF_INS=1 -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}" \
            -D FORMAL_ESKF_PROOF_RESET_CONTRACT=1 -D FORMAL_ESKF_PROOF_FINITE_CONTRACT=1
    done
    SOURCE_FILE="${PROOF_DIR}/step.cpp"
    for ALIAS in 0 1; do
        PROFILE="session-numerical-binary64-injection-alias${ALIAS}"
        verify verify_nominal_injection_frame "${ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_SESSION=1 \
            -D FORMAL_ESKF_PROOF_INS=1 -D FORMAL_ESKF_PROOF_STEP_FRAME=1 \
            -D "FORMAL_ESKF_PROOF_STEP_ALIAS=${ALIAS}"
    done
    SOURCE_FILE="${PROOF_DIR}/step_correction.cpp"
    local SHAPE
    for SHAPE in 0:1 0:2 0:3 1:2 2:1 3:2 4:3 5:3; do
        MODEL="${SHAPE%:*}"; SIZE="${SHAPE#*:}"
        for ALIAS in 0 1 2 3; do
            PROFILE="session-numerical-binary64-correction-model${MODEL}-size${SIZE}-alias${ALIAS}"
            verify verify_correction_step "${ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_SESSION_SOLVE=1 \
                -D FORMAL_ESKF_PROOF_STATE_SIZE=15 -D "FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=${SIZE}" \
                -D "FORMAL_ESKF_PROOF_CORRECTION_MODEL=${MODEL}" -D FORMAL_ESKF_PROOF_BIAS_CONTROL=1 \
                -D "FORMAL_ESKF_PROOF_STEP_ALIAS=${ALIAS}" -D FORMAL_ESKF_PROOF_STEP_CONTRACT=1
        done
    done
}

run_session_noise_suite()
{
    local -a ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}"
        --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_SESSION=1)
    SOURCE_FILE="${PROOF_DIR}/process_noise.cpp"
    PROFILE=session-noise-binary64-storage
    verify verify_ins_storage --proof-memory 4g --proof-unwind 145 --proof-timeout 300s --z3 --fp2bv
    PROFILE=session-noise-binary64-coefficients
    verify verify_ins_process_noise --proof-memory 4g --proof-unwind 145 --proof-timeout 300s \
        -D FORMAL_ESKF_PROOF_STORAGE_CONTRACT=1 --cvc5 --multi-property
}

run_session_aiding_suite()
{
    local SIZE KIND
    local -a ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}"
        --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_SESSION_SOLVE=1
        -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_STATE_SIZE=15 -D ESKF_MAG_TILT=1)
    local -a ARGUMENTS=(--proof-memory 4g --proof-unwind 230 --proof-timeout 240s --multi-property)
    for SIZE in 1 2 3; do
        SOURCE_FILE="${PROOF_DIR}/innovation.cpp"
        PROFILE="session-aiding-binary64-innovation${SIZE}"
        verify verify_innovation "${ARGUMENTS[@]}" --cvc5 -D "FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=${SIZE}" \
            -D "FORMAL_ESKF_PROOF_SIZE=${SIZE}" -D FORMAL_ESKF_PROOF_ALIAS=0
        SOURCE_FILE="${PROOF_DIR}/measurement_fusion.cpp"
        PROFILE="session-aiding-binary64-measurement${SIZE}"
        verify verify_measurement_fusion "${ARGUMENTS[@]}" --z3 --fp2bv -D "FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=${SIZE}" \
            -D "FORMAL_ESKF_PROOF_SIZE=${SIZE}" -D FORMAL_ESKF_PROOF_STEP_ALIAS=3
    done
    ARGUMENTS+=(--z3 --fp2bv -D FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=3 -D FORMAL_ESKF_PROOF_SIZE=3)
    SOURCE_FILE="${PROOF_DIR}/measurement_fusion.cpp"
    PROFILE=session-aiding-binary64-body-check
    verify verify_measurement_fusion "${ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_FUSION_MODEL=5 \
        -D FORMAL_ESKF_PROOF_STEP_ALIAS=0
    SOURCE_FILE="${PROOF_DIR}/magnetic_geometry.cpp"
    for KIND in observation projector gain; do
        PROFILE="session-aiding-binary64-magnetic-${KIND}"
        verify "verify_magnetic_${KIND}" "${ARGUMENTS[@]/--z3/--bitwuzla}"
    done
    SOURCE_FILE="${PROOF_DIR}/magnetic_correction.cpp"
    PROFILE=session-aiding-binary64-magnetic-correction
    verify verify_magnetic_correction "${ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_STEP_ALIAS=3
    SOURCE_FILE="${PROOF_DIR}/observation_models.cpp"
    PROFILE=session-aiding-binary64-accelerometer-jacobian
    verify verify_observation_jacobian "${ARGUMENTS[@]/--z3/--bitwuzla}" -D FORMAL_ESKF_PROOF_OBSERVATION=7 \
        -D FORMAL_ESKF_PROOF_OBSERVATION_ROTATION=1
    SOURCE_FILE="${PROOF_DIR}/observations.cpp"
    PROFILE=session-aiding-binary64-accelerometer-correction
    verify verify_observation "${ARGUMENTS[@]/--z3/--bitwuzla}" -D FORMAL_ESKF_PROOF_OBSERVATION=7 \
        -D FORMAL_ESKF_PROOF_OBSERVATION_ROTATION=1 -D FORMAL_ESKF_PROOF_OBSERVATION_CONTRACT=1 \
        -D FORMAL_ESKF_PROOF_BIAS_CONTROL=1 -D FORMAL_ESKF_PROOF_ALIAS=3
    SOURCE_FILE="${PROOF_DIR}/accelerometer_fusion.cpp"
    PROFILE=session-aiding-binary64-accelerometer-fusion
    verify verify_accelerometer_fusion "${ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_STEP_ALIAS=3
    SOURCE_FILE="${PROOF_DIR}/magnetic_fusion.cpp"
    PROFILE=session-aiding-binary64-magnetic-fusion
    verify verify_magnetic_fusion "${ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_STEP_ALIAS=3
}

run_session_height_suite()
{
    local KIND SOURCE STAGE
    local -a ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}"
        --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1
        -D FORMAL_ESKF_PROOF_SESSION_SOLVE=1 -D FORMAL_ESKF_PROOF_STATE_SIZE=15
        -D FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=1 -D FORMAL_ESKF_PROOF_HEIGHT_LIBRARY=1
        -D "FORMAL_ESKF_PROOF_HEIGHT_HEADER=\"${REPO_DIR}/output/esbmc/height-producers/HeightAiding.hpp\"")
    local -a ARGUMENTS=(--proof-memory 4g --proof-unwind 230 --proof-timeout 300s)
    for KIND in dispatch geometry; do
        SOURCE_FILE="${PROOF_DIR}/session/height_${KIND}.cpp"
        PROFILE="session-height-binary64-${KIND}"
        verify "verify_session_height_${KIND}" "${ARGUMENTS[@]}" --multi-property --z3
    done
    SOURCE_FILE="${PROOF_DIR}/session/height_geographic_reset.cpp"
    for SOURCE in 0 1; do
        for STAGE in 0 1 2 3; do
            PROFILE="session-height-binary64-geographic-reset${SOURCE}-stage${STAGE}"
            verify verify_session_geographic_height_reset "${ARGUMENTS[@]}" --bitwuzla --fp2bv \
                -D "FORMAL_ESKF_PROOF_HEIGHT_SOURCE=${SOURCE}" -D "FORMAL_ESKF_PROOF_HEIGHT_STAGE=${STAGE}"
        done
    done
}

run_session_navigation_suite()
{
    local SIZE MODEL BRANCH ROW COLUMNS
    local -a ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}"
        --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1)
    local -a ARGUMENTS=(--proof-memory 4g --proof-unwind 230 --proof-timeout 300s --multi-property)
    local -a SHAPE
    SOURCE_FILE="${PROOF_DIR}/navigation_recovery.cpp"
    for SIZE in 1 3; do
        SHAPE=(-D FORMAL_ESKF_PROOF_SESSION_SOLVE=1 -D FORMAL_ESKF_PROOF_STATE_SIZE=15
            -D "FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=${SIZE}")
        if ((SIZE == 1)); then SHAPE+=(-D FORMAL_ESKF_PROOF_FRAME_HEIGHT=1)
        else SHAPE+=(-D FORMAL_ESKF_PROOF_FRAME_VELOCITY=1); fi
        PROFILE="session-navigation-binary64-diagnostics${SIZE}"
        verify verify_navigation_diagnostics "${ARGUMENTS[@]}" --cvc5 "${SHAPE[@]}" \
            -D FORMAL_ESKF_PROOF_RECOVERY_BOUNDARY=1
        PROFILE="session-navigation-binary64-limit${SIZE}"
        verify verify_navigation_limit "${ARGUMENTS[@]}" --cvc5 "${SHAPE[@]}"
        PROFILE="session-navigation-binary64-fusion${SIZE}"
        verify verify_navigation_recovery "${ARGUMENTS[@]}" --bitwuzla --fp2bv "${SHAPE[@]}" \
            -D FORMAL_ESKF_PROOF_RECOVERY_BOUNDARY=2 -D FORMAL_ESKF_PROOF_STEP_ALIAS=3
    done
    SOURCE_FILE="${PROOF_DIR}/navigation_reset.cpp"
    SHAPE=(-D FORMAL_ESKF_PROOF_SESSION_SOLVE=1 -D FORMAL_ESKF_PROOF_NAVIGATION_SOLVE_BACKEND=1)
    for MODEL in 0 1 3; do
        PROFILE="session-navigation-binary64-validation${MODEL}"
        verify verify_navigation_validation "${ARGUMENTS[@]}" --z3 "${SHAPE[@]}" \
            -D "FORMAL_ESKF_PROOF_NAVIGATION_RESET=${MODEL}"
    done
    for MODEL in 0 1 2 3; do
        PROFILE="session-navigation-binary64-reset${MODEL}"
        verify verify_navigation_reset "${ARGUMENTS[@]}" --bitwuzla --fp2bv "${SHAPE[@]}" \
            -D "FORMAL_ESKF_PROOF_NAVIGATION_RESET=${MODEL}" -D FORMAL_ESKF_PROOF_NAVIGATION_CALLER=1 \
            -D FORMAL_ESKF_PROOF_ALIAS=3
    done
    SOURCE_FILE="${PROOF_DIR}/session/frame_reset.cpp"
    PROFILE=session-navigation-binary64-frame-reset
    verify verify_frame_navigation_reset "${ARGUMENTS[@]}" --bitwuzla --fp2bv
    SOURCE_FILE="${PROOF_DIR}/origin_rebase.cpp"
    PROFILE=session-navigation-binary64-rebase
    verify verify_origin_rebase --proof-memory 4g --proof-unwind 230 --proof-timeout 360s --multi-property --z3 \
        -D FORMAL_ESKF_PROOF_SESSION=1 -D FORMAL_ESKF_PROOF_REBASE_CALLER=1 -D FORMAL_ESKF_PROOF_ALIAS=0
    for BRANCH in 0 1 2 3; do
        PROFILE="session-navigation-binary64-rotation${BRANCH}"
        verify verify_frame_rotation --proof-memory 4g --proof-unwind 50 --proof-timeout 300s \
            --z3 --smt-during-symex --smt-symex-guard \
            -D FORMAL_ESKF_PROOF_SESSION=1 -D "FORMAL_ESKF_PROOF_ROTATION_BRANCH=${BRANCH}"
    done
    SOURCE_FILE="${PROOF_DIR}/origin_rotation.cpp"
    for ROW in 0 1 2; do
        PROFILE="session-navigation-binary64-matrix-row${ROW}"
        verify verify_origin_rotation_matrix "${ARGUMENTS[@]}" --z3 -D FORMAL_ESKF_PROOF_SESSION=1 \
            -D "FORMAL_ESKF_PROOF_AXIS=${ROW}"
    done
    SOURCE_FILE="${PROOF_DIR}/linalg.cpp"
    SHAPE=(-D FORMAL_ESKF_PROOF_SESSION_SOLVE=1 -D FORMAL_ESKF_PROOF_LINALG_BACKEND=1
        -D FORMAL_ESKF_PROOF_ROWS=3 -D FORMAL_ESKF_PROOF_PRODUCT_COLUMNS=3)
    PROFILE=session-navigation-binary64-reductions
    verify verify_linalg_reductions "${ARGUMENTS[@]}" --z3 "${SHAPE[@]}"
    for COLUMNS in 1 15; do
        PROFILE="session-navigation-binary64-product3x3x${COLUMNS}"
        verify verify_linalg_product "${ARGUMENTS[@]}" --z3 "${SHAPE[@]}" \
            -D "FORMAL_ESKF_PROOF_OTHER_COLUMNS=${COLUMNS}"
    done
}

run_solve_suite()
{
    # Exact IEEE bit encoding keeps aggregate copies and coefficient comparisons explicit.
    local -a ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]}" --64 --fp2bv --tuple-node-flattener --z3)
    local FAMILY="${1:-solve}" BINARY64 SIZE COLUMNS COLUMN ALIAS BASE_PROFILE
    local -a PROFILE_ARGUMENTS SHAPE_ARGUMENTS SCALARS=(0 1)
    if [[ "${FAMILY}" == session-solve ]]; then
        SCALARS=(1)
        ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}"
            -D FORMAL_ESKF_PROOF_SESSION_SOLVE=1)
    fi
    [[ "${FAMILY}" != session-solve ]] || FAMILY=session-cholesky
    for BINARY64 in "${SCALARS[@]}"; do
        BASE_PROFILE="${FAMILY}-binary$((32 + 32 * BINARY64))"
        SOURCE_FILE="${PROOF_DIR}/solve.cpp"
        PROFILE="${BASE_PROFILE}-arithmetic"
        verify verify_cholesky_arithmetic -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
        for SIZE in 1 2 3; do
            PROFILE_ARGUMENTS=(--proof-unwind 50 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_SIZE=${SIZE}")
            SOURCE_FILE="${PROOF_DIR}/solve_coefficients.cpp"
            PROFILE="${BASE_PROFILE}-factor${SIZE}-coefficients"
            verify verify_factor_equations "${PROFILE_ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_ARITHMETIC_CONTRACT=1
            SOURCE_FILE="${PROOF_DIR}/solve_flow.cpp"
            PROFILE="${BASE_PROFILE}-symmetry${SIZE}"
            verify verify_solve_symmetry "${PROFILE_ARGUMENTS[@]}" --multi-property
            for COLUMNS in 1 2 3 15; do
                if ((COLUMNS != SIZE && COLUMNS != 3 && COLUMNS != 15)); then continue; fi
                SHAPE_ARGUMENTS=("${PROFILE_ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_COLUMNS=${COLUMNS}")
                SOURCE_FILE="${PROOF_DIR}/solve_coefficients.cpp"
                # Partition the finite index domain, not numerical inputs.
                # Every column is mandatory; no representative-column shortcut.
                for ((COLUMN=0; COLUMN<COLUMNS; ++COLUMN)); do
                    PROFILE="${BASE_PROFILE}-forward${SIZE}x${COLUMNS}-column${COLUMN}"
                    verify verify_forward_equations "${SHAPE_ARGUMENTS[@]}" \
                        -D FORMAL_ESKF_PROOF_ARITHMETIC_CONTRACT=1 -D "FORMAL_ESKF_PROOF_COLUMN=${COLUMN}"
                    PROFILE="${BASE_PROFILE}-backward${SIZE}x${COLUMNS}-column${COLUMN}"
                    verify verify_backward_equations "${SHAPE_ARGUMENTS[@]}" \
                        -D FORMAL_ESKF_PROOF_ARITHMETIC_CONTRACT=1 -D "FORMAL_ESKF_PROOF_COLUMN=${COLUMN}"
                done
                SOURCE_FILE="${PROOF_DIR}/solve_flow.cpp"
                for ALIAS in 0 1; do
                    if ((ALIAS == 1 && SIZE != COLUMNS)); then continue; fi
                    PROFILE="${BASE_PROFILE}-orchestration${SIZE}x${COLUMNS}-alias${ALIAS}"
                    verify verify_solve_orchestration "${SHAPE_ARGUMENTS[@]}" \
                        -D FORMAL_ESKF_PROOF_SOLVE_BOUNDARY=1 -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}"
                done
                for ALIAS in 0 1 2 3 4; do
                    if ((ALIAS >= 2 && SIZE != COLUMNS)); then continue; fi
                    PROFILE="${BASE_PROFILE}-left${SIZE}x${COLUMNS}-alias${ALIAS}"
                    verify verify_left_solve "${SHAPE_ARGUMENTS[@]}" \
                        -D FORMAL_ESKF_PROOF_SOLVE_BOUNDARY=2 -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}"
                    PROFILE="${BASE_PROFILE}-right${SIZE}x${COLUMNS}-alias${ALIAS}"
                    verify verify_right_solve "${SHAPE_ARGUMENTS[@]}" \
                        -D FORMAL_ESKF_PROOF_SOLVE_BOUNDARY=3 -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}"
                done
            done
        done
    done
}

run_correction_suite()
{
    local FAMILY="${1:-correction}"
    local -a SCALARS=(0 1) STATE_SIZES=(3 15)
    local -a ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]}")
    if [[ "${FAMILY}" == session-correction ]]; then
        FAMILY=session-update
        SCALARS=(1)
        STATE_SIZES=(15)
        ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}"
            -D FORMAL_ESKF_PROOF_SESSION_SOLVE=1)
    fi
    # Flatten aggregates while retaining native floating-point arithmetic.
    local -a COMMON_ARGUMENTS=("${ESBMC_ARGUMENTS[@]}" --64 --tuple-node-flattener)
    ESBMC_ARGUMENTS=("${COMMON_ARGUMENTS[@]}" --z3)
    local BINARY64 SIZE MEASUREMENT SHAPE ROWS INNER COLUMNS ROW COLUMN BASE_PROFILE
    local -a SCALAR_ARGUMENTS SHAPE_ARGUMENTS
    for BINARY64 in "${SCALARS[@]}"; do
        BASE_PROFILE="${FAMILY}-binary$((32 + 32 * BINARY64))"
        SCALAR_ARGUMENTS=(--proof-unwind 226 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}")
        SOURCE_FILE="${PROOF_DIR}/correction.cpp"
        for SIZE in "${STATE_SIZES[@]}"; do
            PROFILE="${BASE_PROFILE}-unpack${SIZE}"
            verify verify_correction_unpack "${SCALAR_ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_STATE_SIZE=${SIZE}"
            for MEASUREMENT in 1 2 3; do
                SHAPE_ARGUMENTS=("${SCALAR_ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_STATE_SIZE=${SIZE}" \
                    -D "FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=${MEASUREMENT}" -D "FORMAL_ESKF_PROOF_SIZE=${MEASUREMENT}")
                PROFILE="${BASE_PROFILE}-validation${SIZE}x${MEASUREMENT}"
                verify verify_correction_validation "${SHAPE_ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_CORRECTION_CONTRACT=2
                PROFILE="${BASE_PROFILE}-caller${SIZE}x${MEASUREMENT}"
                verify verify_correction --proof-timeout 300s "${SHAPE_ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_CORRECTION_CONTRACT=1
            done
        done
        SOURCE_FILE="${PROOF_DIR}/correction_sandwich.cpp"
        for SHAPE in 3x1 3x2 3x3 15x1 15x2 15x3 15x15; do
            IFS=x read -r SIZE MEASUREMENT <<<"${SHAPE}"
            PROFILE="${BASE_PROFILE}-sandwich${SHAPE}"
            verify verify_correction_sandwich "${SCALAR_ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_STATE_SIZE=${SIZE}" \
                -D "FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=${MEASUREMENT}" -D FORMAL_ESKF_PROOF_CORRECTION_CONTRACT=1
        done
        SOURCE_FILE="${PROOF_DIR}/correction_matrix.cpp"
        PROFILE="${BASE_PROFILE}-equality"
        verify verify_correction_equality "${SCALAR_ARGUMENTS[@]}"
        PROFILE="${BASE_PROFILE}-zero-difference"
        verify verify_correction_zero_difference "${SCALAR_ARGUMENTS[@]}"
        for SIZE in 1 2 3 15; do
            PROFILE="${BASE_PROFILE}-finish${SIZE}"
            verify verify_correction_finish "${SCALAR_ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_ROWS=${SIZE}" \
                -D FORMAL_ESKF_PROOF_FINITE_CONTRACT=1
            PROFILE="${BASE_PROFILE}-symmetry${SIZE}"
            if ((SIZE == 15)); then
                ESBMC_ARGUMENTS=("${COMMON_ARGUMENTS[@]}" --bitwuzla)
            fi
            verify verify_correction_symmetry "${SCALAR_ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_ROWS=${SIZE}"
            ESBMC_ARGUMENTS=("${COMMON_ARGUMENTS[@]}" --z3)
            PROFILE="${BASE_PROFILE}-dot${SIZE}"
            verify verify_correction_dot "${SCALAR_ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_INNER=${SIZE}"
            PROFILE="${BASE_PROFILE}-add${SIZE}"
            verify verify_correction_add "${SCALAR_ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_ROWS=${SIZE}"
            if ((SIZE == 3 || SIZE == 15)); then
                PROFILE="${BASE_PROFILE}-subtract${SIZE}"
                verify verify_correction_subtract "${SCALAR_ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_ROWS=${SIZE}"
            fi
        done
        for SHAPE in 1x1 2x1 3x1 15x1 1x3 2x3 3x2 3x3 1x15 2x15 3x15 15x2 15x3 2x2 15x15; do
            IFS=x read -r ROWS COLUMNS <<<"${SHAPE}"
            PROFILE="${BASE_PROFILE}-finite${SHAPE}"
            verify verify_correction_finite "${SCALAR_ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_ROWS=${ROWS}" \
                -D "FORMAL_ESKF_PROOF_PRODUCT_COLUMNS=${COLUMNS}"
        done
        # Unique product shapes shared by innovation, delta, I-KH and both
        # Joseph terms. Prove each once, independently of sensor/config labels.
        for SHAPE in 15x15x1 15x15x15 15x15x2 15x15x3 15x1x1 15x1x15 15x2x1 15x2x15 15x2x2 15x3x1 15x3x15 15x3x3 \
            1x15x1 1x3x1 2x15x2 2x3x2 3x15x3 3x1x1 3x1x3 3x2x1 3x2x2 3x2x3 3x3x1 3x3x2 3x3x3; do
            IFS=x read -r ROWS INNER COLUMNS <<<"${SHAPE}"
            SHAPE_ARGUMENTS=("${SCALAR_ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_ROWS=${ROWS}" \
                -D "FORMAL_ESKF_PROOF_INNER=${INNER}" -D "FORMAL_ESKF_PROOF_PRODUCT_COLUMNS=${COLUMNS}")
            PROFILE="${BASE_PROFILE}-product${SHAPE}"
            verify verify_correction_product "${SHAPE_ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_PRODUCT_BOUNDARY=1
            PROFILE="${BASE_PROFILE}-entry${SHAPE}"
            # Entry proofs check indexing/forwarding; dot arithmetic is proved separately.
            ESBMC_ARGUMENTS=("${COMMON_ARGUMENTS[@]}" --bitwuzla)
            if [[ "${FAMILY}" == session-update && "${ROWS}" == 15 && "${INNER}" == 15 ]]; then
                for ((ROW=0; ROW<ROWS; ++ROW)); do
                    for ((COLUMN=0; COLUMN<COLUMNS; ++COLUMN)); do
                        PROFILE="${BASE_PROFILE}-entry${SHAPE}-row${ROW}-column${COLUMN}"
                        verify verify_correction_entry --proof-timeout 300s "${SHAPE_ARGUMENTS[@]}" \
                            -D FORMAL_ESKF_PROOF_PRODUCT_BOUNDARY=2 -D "FORMAL_ESKF_PROOF_ENTRY_ROW=${ROW}" \
                            -D "FORMAL_ESKF_PROOF_ENTRY_COLUMN=${COLUMN}"
                    done
                done
            else
                verify verify_correction_entry --proof-timeout 300s "${SHAPE_ARGUMENTS[@]}" \
                    -D FORMAL_ESKF_PROOF_PRODUCT_BOUNDARY=2
            fi
            ESBMC_ARGUMENTS=("${COMMON_ARGUMENTS[@]}" --z3)
        done
    done
}

run_linalg_suite()
{
    # Flatten aggregates while retaining native floating-point arithmetic.
    local -a COMMON_ARGUMENTS=("${ESBMC_ARGUMENTS[@]}" --64 --tuple-node-flattener)
    local -a ESBMC_ARGUMENTS=("${COMMON_ARGUMENTS[@]}" --z3)
    local BINARY64 BACKEND KIND SHAPE ROWS COLUMNS OFFSET BLOCK_ROWS BLOCK_COLUMNS START_ROW START_COLUMN OTHER_COLUMNS
    local BASE_PROFILE NAME PART TIME_LIMIT
    local -a ARGUMENTS SHAPES SOLVER_ARGUMENTS
    SOURCE_FILE="${PROOF_DIR}/linalg.cpp"
    for BINARY64 in 0 1; do
        for BACKEND in 0 1; do
            NAME=opaque
            if ((BACKEND)); then NAME=solve; fi
            BASE_PROFILE="linalg-binary$((32 + 32 * BINARY64))-${NAME}"
            ARGUMENTS=(--proof-unwind 226 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                -D "FORMAL_ESKF_PROOF_LINALG_BACKEND=${BACKEND}")
            SHAPES=(1x1 2x1 3x1 4x1 15x1 1x3 2x3 3x2 3x3 1x15 2x15 3x15 15x2 15x3 2x2 15x15)
            if ((BACKEND == 0)); then SHAPES+=(12x12); fi
            for SHAPE in "${SHAPES[@]}"; do
                IFS=x read -r ROWS COLUMNS <<<"${SHAPE}"
                for KIND in storage access; do
                    if [[ "${SHAPE}" == 12x12 && "${KIND}" == storage ]]; then
                        for PART in 1 2 3; do
                            PROFILE="${BASE_PROFILE}-storage-${SHAPE}-part${PART}"
                            verify verify_linalg_storage --proof-timeout 300s "${ARGUMENTS[@]}" \
                                -D FORMAL_ESKF_PROOF_ROWS=12 -D FORMAL_ESKF_PROOF_PRODUCT_COLUMNS=12 \
                                -D "FORMAL_ESKF_PROOF_STORAGE_PART=${PART}"
                        done
                        continue
                    fi
                    PROFILE="${BASE_PROFILE}-${KIND}-${SHAPE}"
                    if [[ "${KIND}" == access ]]; then
                        ESBMC_ARGUMENTS=("${COMMON_ARGUMENTS[@]}" --bitwuzla)
                    fi
                    verify "verify_linalg_${KIND}" --proof-timeout 300s "${ARGUMENTS[@]}" \
                        -D "FORMAL_ESKF_PROOF_ROWS=${ROWS}" -D "FORMAL_ESKF_PROOF_PRODUCT_COLUMNS=${COLUMNS}"
                    ESBMC_ARGUMENTS=("${COMMON_ARGUMENTS[@]}" --z3)
                done
            done
            # Elementwise vector/attitude operations. Large Joseph add/subtract
            # already have exact-type producers; unused large scale/divide
            # combinations are not added just to populate a Cartesian grid.
            for SHAPE in 1x1 2x1 3x1 4x1 3x3; do
                IFS=x read -r ROWS COLUMNS <<<"${SHAPE}"
                PROFILE="${BASE_PROFILE}-elementwise-${SHAPE}"
                verify verify_linalg_elementwise "${ARGUMENTS[@]}" \
                    -D "FORMAL_ESKF_PROOF_ROWS=${ROWS}" -D "FORMAL_ESKF_PROOF_PRODUCT_COLUMNS=${COLUMNS}"
            done
            for SHAPE in 1x3 2x3 3x1 3x2 3x3 1x15 2x15 3x15 15x1 15x2 15x3 15x15; do
                IFS=x read -r ROWS COLUMNS <<<"${SHAPE}"
                PROFILE="${BASE_PROFILE}-transpose-${SHAPE}"
                verify verify_linalg_transpose "${ARGUMENTS[@]}" \
                    -D "FORMAL_ESKF_PROOF_ROWS=${ROWS}" -D "FORMAL_ESKF_PROOF_PRODUCT_COLUMNS=${COLUMNS}"
            done
            for SHAPE in 1x1 2x2 3x3 15x15 3x1 4x1; do
                IFS=x read -r ROWS COLUMNS <<<"${SHAPE}"
                PROFILE="${BASE_PROFILE}-reductions-${SHAPE}"
                verify verify_linalg_reductions "${ARGUMENTS[@]}" \
                    -D "FORMAL_ESKF_PROOF_ROWS=${ROWS}" -D "FORMAL_ESKF_PROOF_PRODUCT_COLUMNS=${COLUMNS}"
                if ((ROWS == COLUMNS)); then
                    PROFILE="${BASE_PROFILE}-symmetry-${SHAPE}"
                    TIME_LIMIT=300s
                    SOLVER_ARGUMENTS=()
                    if ((BINARY64 == 1 && BACKEND == 0 && ROWS == 15)); then
                        TIME_LIMIT=600s
                        SOLVER_ARGUMENTS=(--multi-property)
                    fi
                    verify verify_linalg_symmetry --proof-timeout "${TIME_LIMIT}" "${ARGUMENTS[@]}" \
                        -D "FORMAL_ESKF_PROOF_ROWS=${ROWS}" -D "FORMAL_ESKF_PROOF_PRODUCT_COLUMNS=${COLUMNS}" \
                        "${SOLVER_ARGUMENTS[@]}"
                fi
            done
            # Compile-time rectangles used by transition, noise, reset and
            # observation assembly; every destination coordinate is checked.
            SHAPES=(15x15x0x3x3x3 15x15x3x6x3x3 15x15x3x9x3x3 15x15x6x6x3x3 \
                15x15x6x12x3x3 15x15x3x3x3x3 15x15x9x9x3x3 15x15x12x12x3x3 \
                2x15x0x0x2x2 2x15x0x3x2x2 3x1x0x0x2x1 3x3x0x0x3x3)
            for OFFSET in 0 3 6 9 12; do
                SHAPES+=("3x15x0x${OFFSET}x3x3" "15x1x${OFFSET}x0x3x1")
            done
            if ((BACKEND == 0)); then
                for OFFSET in 0 3 6 9; do SHAPES+=("12x12x${OFFSET}x${OFFSET}x3x3"); done
                SHAPES+=(15x15x6x0x3x15 15x15x0x6x15x3)
            fi
            for SHAPE in "${SHAPES[@]}"; do
                IFS=x read -r ROWS COLUMNS START_ROW START_COLUMN BLOCK_ROWS BLOCK_COLUMNS <<<"${SHAPE}"
                PROFILE="${BASE_PROFILE}-block-${SHAPE}"
                verify verify_linalg_block "${ARGUMENTS[@]}" \
                    -D "FORMAL_ESKF_PROOF_ROWS=${ROWS}" -D "FORMAL_ESKF_PROOF_PRODUCT_COLUMNS=${COLUMNS}" \
                    -D "FORMAL_ESKF_PROOF_START_ROW=${START_ROW}" -D "FORMAL_ESKF_PROOF_START_COLUMN=${START_COLUMN}" \
                    -D "FORMAL_ESKF_PROOF_BLOCK_ROWS=${BLOCK_ROWS}" -D "FORMAL_ESKF_PROOF_BLOCK_COLUMNS=${BLOCK_COLUMNS}"
            done
            PROFILE="${BASE_PROFILE}-vector3"
            verify verify_linalg_vector "${ARGUMENTS[@]}"
            if ((BACKEND == 0)); then
                for SHAPE in 3x3x1 3x1x3 3x3x3 3x3x15 15x3x3; do
                    IFS=x read -r ROWS COLUMNS OTHER_COLUMNS <<<"${SHAPE}"
                    PROFILE="${BASE_PROFILE}-product-${SHAPE}"
                    verify verify_linalg_product "${ARGUMENTS[@]}" \
                        -D "FORMAL_ESKF_PROOF_ROWS=${ROWS}" -D "FORMAL_ESKF_PROOF_PRODUCT_COLUMNS=${COLUMNS}" \
                        -D "FORMAL_ESKF_PROOF_OTHER_COLUMNS=${OTHER_COLUMNS}"
                done
            fi
        done
    done
}

run_observations_suite()
{
    # E-OBS covers unrestricted magnetic correction; default magnetic tilt
    # protection has a separate, pending obligation.
    local BINARY64 MODEL SIZE MEASUREMENT ALIAS BASE_PROFILE
    local -a ARGUMENTS
    for BINARY64 in 0 1; do
        SOURCE_FILE="${PROOF_DIR}/observation_models.cpp"
        PROFILE="observations-binary$((32 + 32 * BINARY64))-rotation-producer"
        verify verify_observation_rotation --proof-unwind 226 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
            -D FORMAL_ESKF_PROOF_OBSERVATION=4 -D ESKF_MAG_TILT=0
        for MODEL in 0 1 2 3 4 5 6 7; do
            SIZE=15
            MEASUREMENT=3
            if ((MODEL == 4 || MODEL == 6)); then SIZE=3; fi
            if ((MODEL == 0 || MODEL == 2)); then MEASUREMENT=2; fi
            if ((MODEL == 1)); then MEASUREMENT=1; fi
            BASE_PROFILE="observations-binary$((32 + 32 * BINARY64))-model${MODEL}"
            ARGUMENTS=(--proof-unwind 226 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
                -D "FORMAL_ESKF_PROOF_STATE_SIZE=${SIZE}" -D "FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=${MEASUREMENT}"
                -D "FORMAL_ESKF_PROOF_SIZE=${MEASUREMENT}" -D "FORMAL_ESKF_PROOF_OBSERVATION=${MODEL}"
                -D ESKF_MAG_TILT=0)
            if ((MODEL >= 4)); then ARGUMENTS+=(-D FORMAL_ESKF_PROOF_OBSERVATION_ROTATION=1); fi
            SOURCE_FILE="${PROOF_DIR}/observation_models.cpp"
            PROFILE="${BASE_PROFILE}-jacobian"
            verify verify_observation_jacobian "${ARGUMENTS[@]}"
            SOURCE_FILE="${PROOF_DIR}/observations.cpp"
            for ALIAS in 0 1 2 3; do
                PROFILE="${BASE_PROFILE}-caller-alias${ALIAS}"
                verify verify_observation "${ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_OBSERVATION_CONTRACT=1 \
                    -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}"
            done
        done
    done
}

run_magnetic_runtime_suite()
{
    local BINARY64 KIND CONTRACT MODE ENTRY ALIAS VALUES SIZE
    SOURCE_FILE="${PROOF_DIR}/magnetometer_filter.cpp"
    for BINARY64 in 0 1; do
        for KIND in initialization update; do
            PROFILE="magnetic-runtime-binary$((32 + 32 * BINARY64))-filter_${KIND}"
            verify "verify_magnetic_filter_${KIND}" --proof-unwind 16 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
        done
        SOURCE_FILE="${PROOF_DIR}/magnetic_reference.cpp"
        for KIND in trig initialization validation adoption_frame coefficients update; do
            CONTRACT=0
            [[ "${KIND}" != adoption_frame ]] || CONTRACT=1
            [[ "${KIND}" != update ]] || CONTRACT=2
            [[ "${KIND}" != coefficients ]] || CONTRACT=3
            PROFILE="magnetic-runtime-binary$((32 + 32 * BINARY64))-reference_${KIND}"
            verify "verify_reference_${KIND}" --proof-unwind 16 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                -D "FORMAL_ESKF_PROOF_MAG_REFERENCE_CONTRACT=${CONTRACT}" --cvc5
        done
        SOURCE_FILE="${PROOF_DIR}/magnetic_field.cpp"
        for KIND in root angle validation geometry heading_error heading_value heading_range; do
            MODE=0
            ENTRY="verify_magnetic_${KIND}"
            case "${KIND}" in
                geometry) MODE=1 ;;
                heading_error) MODE=2 ;;
                heading_value) MODE=3 ;;
                heading_range) MODE=4; ENTRY=verify_magnetic_heading_value ;;
            esac
            PROFILE="magnetic-runtime-binary$((32 + 32 * BINARY64))-field_${KIND}"
            verify "${ENTRY}" --proof-unwind 16 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                -D "FORMAL_ESKF_PROOF_MAG_GEOMETRY_MODE=${MODE}"
        done
        SOURCE_FILE="${PROOF_DIR}/magnetic_check.cpp"
        PROFILE="magnetic-runtime-binary$((32 + 32 * BINARY64))-forward_frame"
        verify verify_magnetic_forward_frame --proof-unwind 16 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
        for ALIAS in 0 1 2 3; do
            for VALUES in 0 1; do
                PROFILE="magnetic-runtime-binary$((32 + 32 * BINARY64))-check-alias${ALIAS}-values${VALUES}"
                verify verify_magnetic_check --proof-unwind 16 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                    -D FORMAL_ESKF_PROOF_MAG_CHECK_CONTRACT=1 -D "FORMAL_ESKF_PROOF_MAG_HEALTH_ALIAS=${ALIAS}" \
                    -D "FORMAL_ESKF_PROOF_MAG_CHECK_VALUES=${VALUES}" --cvc5
            done
        done
        SOURCE_FILE="${PROOF_DIR}/magnetic_heading.cpp"
        for KIND in initialization norm validation acceleration; do
            PROFILE="magnetic-runtime-binary$((32 + 32 * BINARY64))-heading_${KIND}"
            verify "verify_heading_${KIND}" --proof-unwind 16 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" --cvc5
        done
        for MODE in 0 1 2; do
            PROFILE="magnetic-runtime-binary$((32 + 32 * BINARY64))-heading_update-mode${MODE}"
            verify verify_heading_update --proof-unwind 16 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                -D FORMAL_ESKF_PROOF_HEADING_CALLER=1 -D "FORMAL_ESKF_PROOF_HEADING_MODE=${MODE}" --cvc5
        done
        SOURCE_FILE="${PROOF_DIR}/magnetometer_filter.cpp"
    done
    SOURCE_FILE="${PROOF_DIR}/magnetic_reset.cpp"
    # AHRS inline numerical query; INS uses proved rectangular-product contracts.
    SIZE=3
    for BINARY64 in 0 1; do
        for ALIAS in 0 1; do
            PROFILE="magnetic-runtime-binary$((32 + 32 * BINARY64))-reset_covariance${SIZE}-alias${ALIAS}"
            verify verify_magnetic_reset_covariance --proof-unwind 226 --cvc5 \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_MAG_RESET_SIZE=${SIZE}" \
                -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}"
        done
    done

    SOURCE_FILE="${PROOF_DIR}/magnetic_reset_flow.cpp"
    for BINARY64 in 0 1; do
        for VALUES in 0 1; do
            PROFILE="magnetic-runtime-binary$((32 + 32 * BINARY64))-reset_flow-values${VALUES}"
            verify verify_magnetic_reset_flow --proof-unwind 16 --cvc5 \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_RESET_VALUES=${VALUES}"
        done
        for ALIAS in 0 1 2 3; do
            PROFILE="magnetic-runtime-binary$((32 + 32 * BINARY64))-reset_transaction-alias${ALIAS}"
            verify verify_magnetic_reset_transaction --proof-unwind 16 --cvc5 \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D FORMAL_ESKF_PROOF_RESET_PUBLIC=1 \
                -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}"
        done
    done

    SOURCE_FILE="${PROOF_DIR}/magnetic_reset_ins.cpp"
    for BINARY64 in 0 1; do
        for ALIAS in 0 1; do
            PROFILE="magnetic-runtime-binary$((32 + 32 * BINARY64))-reset_covariance15-alias${ALIAS}"
            verify verify_magnetic_reset_ins --proof-unwind 226 --bitwuzla \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}"
        done
    done

    SOURCE_FILE="${PROOF_DIR}/magnetic_reset_flow.cpp"
    SIZE=15
    for BINARY64 in 0 1; do
        for VALUES in 0 1; do
            PROFILE="magnetic-runtime-binary$((32 + 32 * BINARY64))-reset_flow15-values${VALUES}"
            verify verify_magnetic_reset_flow --proof-unwind 226 --bitwuzla -D FORMAL_ESKF_PROOF_STATE_SIZE=15 \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_RESET_VALUES=${VALUES}"
        done
        for ALIAS in 0 1 2 3; do
            PROFILE="magnetic-runtime-binary$((32 + 32 * BINARY64))-reset_transaction15-alias${ALIAS}"
            verify verify_magnetic_reset_transaction --proof-unwind 226 --bitwuzla -D FORMAL_ESKF_PROOF_STATE_SIZE=15 \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D FORMAL_ESKF_PROOF_RESET_PUBLIC=1 \
                -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}"
        done
    done

    SOURCE_FILE="${PROOF_DIR}/magnetic_observation.cpp"
    for BINARY64 in 0 1; do
        for CONTRACT in 0 1; do
            ENTRY=verify_magnetic_inverse_frame
            if ((CONTRACT)); then ENTRY=verify_magnetic_observation; fi
            PROFILE="magnetic-runtime-binary$((32 + 32 * BINARY64))-observation-contract${CONTRACT}"
            verify "${ENTRY}" --proof-unwind 16 --cvc5 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                -D "FORMAL_ESKF_PROOF_MAG_OBSERVATION_CONTRACT=${CONTRACT}"
        done
    done

    # Close the field/observation boundary on the backend used by correction.
    for BINARY64 in 0 1; do
        SOURCE_FILE="${PROOF_DIR}/magnetic_scalar.cpp"
        for KIND in general_root root_observer_equivalence general_angle general_geometry general_heading; do
            PROFILE="magnetic-runtime-solve-binary$((32 + 32 * BINARY64))-${KIND}"
            verify "verify_${KIND}" --proof-unwind 16 --cvc5 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
        done
        SOURCE_FILE="${PROOF_DIR}/magnetic_check.cpp"
        PROFILE="magnetic-runtime-solve-binary$((32 + 32 * BINARY64))-forward_frame"
        verify verify_magnetic_forward_frame --proof-unwind 16 --cvc5 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
            -D FORMAL_ESKF_PROOF_MAG_SOLVE_BACKEND=1
        for ALIAS in 0 1 2 3; do
            for VALUES in 0 1; do
                PROFILE="magnetic-runtime-solve-binary$((32 + 32 * BINARY64))-check-alias${ALIAS}-values${VALUES}"
                verify verify_magnetic_check --proof-unwind 16 --cvc5 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                    -D FORMAL_ESKF_PROOF_MAG_SOLVE_BACKEND=1 -D FORMAL_ESKF_PROOF_MAG_CHECK_CONTRACT=1 \
                    -D "FORMAL_ESKF_PROOF_MAG_HEALTH_ALIAS=${ALIAS}" -D "FORMAL_ESKF_PROOF_MAG_CHECK_VALUES=${VALUES}"
            done
        done
        SOURCE_FILE="${PROOF_DIR}/magnetic_observation.cpp"
        for CONTRACT in 0 1; do
            ENTRY=verify_magnetic_inverse_frame
            if ((CONTRACT)); then ENTRY=verify_magnetic_observation; fi
            PROFILE="magnetic-runtime-solve-binary$((32 + 32 * BINARY64))-observation-contract${CONTRACT}"
            verify "${ENTRY}" --proof-unwind 16 --cvc5 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                -D FORMAL_ESKF_PROOF_MAG_SOLVE_BACKEND=1 -D "FORMAL_ESKF_PROOF_MAG_OBSERVATION_CONTRACT=${CONTRACT}"
        done
    done

    SOURCE_FILE="${PROOF_DIR}/magnetic_fusion.cpp"
    for BINARY64 in 0 1; do
        for SIZE in 3 15; do
            for ALIAS in 0 1 2 3; do
                PROFILE="magnetic-runtime-binary$((32 + 32 * BINARY64))-fusion${SIZE}-alias${ALIAS}"
                verify verify_magnetic_fusion --proof-unwind 226 --bitwuzla -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                    -D "FORMAL_ESKF_PROOF_STATE_SIZE=${SIZE}" -D "FORMAL_ESKF_PROOF_STEP_ALIAS=${ALIAS}" -D ESKF_MAG_TILT=1
            done
        done
    done

    SOURCE_FILE="${PROOF_DIR}/magnetic_model.cpp"
    for BINARY64 in 0 1; do
        for KIND in initialization update; do
            PROFILE="magnetic-runtime-binary$((32 + 32 * BINARY64))-model_${KIND}"
            verify "verify_model_${KIND}" --proof-unwind 16 --cvc5 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
        done
        for ALIAS in 0 1 2; do
            PROFILE="magnetic-runtime-binary$((32 + 32 * BINARY64))-model_initialize-alias${ALIAS}"
            verify verify_model_initialize --proof-unwind 16 --cvc5 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                -D "FORMAL_ESKF_PROOF_MODEL_LEVEL_ALIAS=${ALIAS}"
        done
    done

    SOURCE_FILE="${PROOF_DIR}/magnetometer_lifecycle.cpp"
    for KIND in initialization update fusion reset; do
        PROFILE="magnetic-runtime-lifecycle-${KIND}"
        if [[ "${KIND}" == fusion ]]; then
            verify "verify_mag_lifecycle_${KIND}" --proof-unwind 16 --z3 --no-slice
        else
            verify "verify_mag_lifecycle_${KIND}" --proof-unwind 16 --cvc5
        fi
    done
}

run_accelerometer_suite()
{
    local BINARY64 KIND SIZE ALIAS
    SOURCE_FILE="${PROOF_DIR}/accelerometer_runtime.cpp"
    SOURCE_FILE="${PROOF_DIR}/accelerometer_sample_timing.cpp"
    PROFILE=accelerometer-double-sample_round
    verify verify_sample_round --proof-unwind 16 --bitwuzla
    SOURCE_FILE="${PROOF_DIR}/accelerometer_runtime.cpp"
    for BINARY64 in 0 1; do
        for KIND in magnitude_initialization magnitude conditions; do
            PROFILE="accelerometer-binary$((32 + 32 * BINARY64))-${KIND}"
            verify "verify_accelerometer_${KIND}" --proof-unwind 16 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
        done
        SOURCE_FILE="${PROOF_DIR}/accelerometer_sample.cpp"
        for KIND in initialization inverse_frame integration; do
            PROFILE="accelerometer-binary$((32 + 32 * BINARY64))-sample_${KIND}"
            verify "verify_sample_${KIND}" --proof-unwind 16 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                -D "FORMAL_ESKF_PROOF_SAMPLE_CONTRACT=$([[ "${KIND}" == integration ]] && printf 1 || printf 0)"
        done
        SOURCE_FILE="${PROOF_DIR}/accelerometer_sample_timing.cpp"
        PROFILE="accelerometer-binary$((32 + 32 * BINARY64))-sample_clear"
        verify verify_sample_clear --proof-unwind 16 --bitwuzla -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
        SOURCE_FILE="${PROOF_DIR}/accelerometer_sample_owner.cpp"
        PROFILE="accelerometer-binary$((32 + 32 * BINARY64))-sample_transition"
        verify verify_sample_transition --proof-unwind 16 --bitwuzla --multi-property \
            -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
        SOURCE_FILE="${PROOF_DIR}/tilt_alignment.cpp"
        for KIND in initialization alignment; do
            PROFILE="accelerometer-binary$((32 + 32 * BINARY64))-tilt_${KIND}"
            verify "verify_tilt_${KIND}" --proof-unwind 16 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" --cvc5
        done
        SOURCE_FILE="${PROOF_DIR}/accelerometer_fusion.cpp"
        for SIZE in 3 15; do
            for ALIAS in 0 1 2 3; do
                PROFILE="accelerometer-binary$((32 + 32 * BINARY64))-fusion${SIZE}-alias${ALIAS}"
                verify verify_accelerometer_fusion --proof-unwind 230 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                    -D "FORMAL_ESKF_PROOF_STATE_SIZE=${SIZE}" -D FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=3 \
                    -D "FORMAL_ESKF_PROOF_STEP_ALIAS=${ALIAS}"
            done
        done
        SOURCE_FILE="${PROOF_DIR}/accelerometer_runtime.cpp"
    done
}

run_delayed_input_suite()
{
    local BINARY64
    SOURCE_FILE="${PROOF_DIR}/delayed_input.cpp"
    PROFILE=delayed-input-timing
    verify verify_timing_configuration --proof-unwind 16 --cvc5
    for BINARY64 in 0 1; do
        PROFILE="delayed-input-binary$((32 + 32 * BINARY64))-admission"
        verify verify_imu_input --proof-unwind 5 --cvc5 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
    done
}

run_delayed_views_suite()
{
    local BINARY64 KIND
    local -a ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}")
    SOURCE_FILE="${PROOF_DIR}/delayed_views.cpp"
    for BINARY64 in 0 1; do
        for KIND in imu output; do
            PROFILE="delayed-views-binary$((32 + 32 * BINARY64))-${KIND}"
            verify "verify_${KIND}_views" --proof-unwind 70 --proof-timeout 120s --proof-memory 4g \
                --64 --z3 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
        done
    done
}

run_delayed_seed_suite()
{
    local BINARY64 KIND
    local -a ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}")
    SOURCE_FILE="${PROOF_DIR}/imu_seed.cpp"
    for BINARY64 in 0 1; do
        for KIND in initialization seed; do
            PROFILE="delayed-seed-binary$((32 + 32 * BINARY64))-${KIND}"
            verify "verify_imu_${KIND}" --proof-unwind 70 --proof-timeout 120s --proof-memory 4g \
                --64 --z3 --array-flattener --tuple-sym-flattener -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
        done
    done
}

run_delayed_storage_suite()
{
    local BINARY64 WRITE
    local -a ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}")
    SOURCE_FILE="${PROOF_DIR}/imu_storage.cpp"
    for BINARY64 in 0 1; do
        PROFILE="delayed-storage-binary$((32 + 32 * BINARY64))-equality"
        verify verify_imu_frame_equality --proof-unwind 5 --proof-timeout 30s --proof-memory 1g \
            --64 --z3 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D FORMAL_ESKF_PROOF_WRITE=0
        # These disjoint destination partitions exhaust the actual capacity.
        for ((WRITE = 0; WRITE < 64; ++WRITE)); do
            PROFILE="delayed-storage-binary$((32 + 32 * BINARY64))-write${WRITE}"
            verify verify_imu_storage --proof-unwind 70 --proof-timeout 120s --proof-memory 4g \
                --64 --z3 --array-flattener --tuple-sym-flattener \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_WRITE=${WRITE}"
        done
    done
}

run_delayed_history_suite()
{
    local BINARY64 SLOT KIND COMPLETION
    local -a ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}")
    SOURCE_FILE="${PROOF_DIR}/imu_producers.cpp"
    PROFILE=delayed-history-timing-frame
    verify verify_imu_timing_input_frame --proof-unwind 70 --proof-timeout 120s --proof-memory 4g \
        --64 --cvc5 -D FORMAL_ESKF_PROOF_BINARY64=0
    for BINARY64 in 0 1; do
        SOURCE_FILE="${PROOF_DIR}/imu_producers.cpp"
        for KIND in mean_rates owner_equality; do
            PROFILE="delayed-history-binary$((32 + 32 * BINARY64))-${KIND}"
            verify "verify_imu_${KIND}" --proof-unwind 70 --proof-timeout 120s --proof-memory 4g \
                --64 --cvc5 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
        done
        [[ "${SUITE}" != output-prediction ]] || continue
        SOURCE_FILE="${PROOF_DIR}/imu_push.cpp"
        PROFILE="delayed-history-binary$((32 + 32 * BINARY64))-push"
        verify verify_imu_push_contract --proof-unwind 70 --proof-timeout 120s --proof-memory 4g \
            --64 --z3 --array-flattener --tuple-sym-flattener \
            -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D FORMAL_ESKF_PROOF_FRAME=0
        # Every physical slot is required; behavior is proved once per format.
        for ((SLOT = 0; SLOT < 64; ++SLOT)); do
            PROFILE="delayed-history-binary$((32 + 32 * BINARY64))-frame${SLOT}"
            verify verify_imu_push_frame --proof-unwind 70 --proof-timeout 120s --proof-memory 4g \
                --64 --z3 --array-flattener --tuple-sym-flattener \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D FORMAL_ESKF_PROOF_FRAME=1 \
                -D "FORMAL_ESKF_PROOF_SLOT=${SLOT}"
        done
    done
    [[ "${SUITE}" != output-prediction ]] || return 0
    for BINARY64 in 0 1; do
        SOURCE_FILE="${PROOF_DIR}/imu_configuration.cpp"
        PROFILE="delayed-history-binary$((32 + 32 * BINARY64))-configuration"
        verify verify_imu_configuration_contract --proof-unwind 70 --proof-timeout 120s --proof-memory 4g \
            --64 --z3 --array-flattener --tuple-sym-flattener \
            -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D FORMAL_ESKF_PROOF_FRAME=0
        for ((SLOT = 0; SLOT < 64; ++SLOT)); do
            PROFILE="delayed-history-binary$((32 + 32 * BINARY64))-configuration-frame${SLOT}"
            verify verify_imu_configuration_frame --proof-unwind 70 --proof-timeout 120s --proof-memory 4g \
                --64 --z3 --array-flattener --tuple-sym-flattener \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D FORMAL_ESKF_PROOF_FRAME=1 \
                -D "FORMAL_ESKF_PROOF_SLOT=${SLOT}"
        done
        SOURCE_FILE="${PROOF_DIR}/imu_reset.cpp"
        for KIND in storage_reset storage_reset_owner_frame; do
            PROFILE="delayed-history-binary$((32 + 32 * BINARY64))-${KIND}"
            verify "verify_imu_${KIND}" --proof-unwind 70 --proof-timeout 240s --proof-memory 4g \
                --64 --cvc5 --array-flattener --tuple-sym-flattener -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
        done
        SOURCE_FILE="${PROOF_DIR}/imu_lifecycle.cpp"
        for KIND in completion reset; do
            PROFILE="delayed-history-binary$((32 + 32 * BINARY64))-${KIND}"
            if [[ "${KIND}" == reset ]]; then
                verify verify_imu_reset --proof-unwind 70 --proof-timeout 240s --proof-memory 4g \
                    --64 --cvc5 --array-flattener --tuple-sym-flattener -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
            else
                verify verify_imu_completion --proof-unwind 70 --proof-timeout 120s --proof-memory 4g \
                    --64 --z3 --array-flattener --tuple-sym-flattener -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
            fi
        done
        SOURCE_FILE="${PROOF_DIR}/imu_borrowed.cpp"
        for ((SLOT = 0; SLOT < 64; ++SLOT)); do
            PROFILE="delayed-history-binary$((32 + 32 * BINARY64))-borrowed${SLOT}"
            verify verify_imu_borrowed_input --proof-unwind 70 --proof-timeout 120s --proof-memory 4g \
                --64 --z3 --array-flattener --tuple-sym-flattener \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_SLOT=${SLOT}"
        done
    done
    # Integer-only induction depends on every source contract above and the
    # delayed-input/seed/storage/views suites; neither replaces the other.
    SOURCE_FILE="${PROOF_DIR}/imu_timeline.cpp"
    for KIND in initialization configure seed reset empty views; do
        PROFILE="delayed-history-temporal-${KIND}"
        verify "verify_imu_temporal_${KIND}" --proof-unwind 70 --proof-timeout 120s --proof-memory 4g \
            --64 --z3 --array-flattener --tuple-sym-flattener -D FORMAL_ESKF_PROOF_COMPLETION=0
    done
    for COMPLETION in 0 1; do
        if ((COMPLETION)); then KIND=completion; else KIND=push; fi
        PROFILE="delayed-history-temporal-${KIND}"
        verify verify_imu_temporal_step --proof-unwind 70 --proof-timeout 120s --proof-memory 4g \
            --64 --z3 --array-flattener --tuple-sym-flattener -D "FORMAL_ESKF_PROOF_COMPLETION=${COMPLETION}"
    done
}

# The generated include retains the original class and public methods. Only the
# ring step profiles use its additional, data-free verification entry points.
run_delayed_observations_suite()
{
    local BINARY64 SOURCE CAPACITY SLOT KIND FRAME CHUNKS CHUNK PREDICTION
    local -a FLAGS
    local -a ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}")
    local -a ORIGINAL_ARGUMENTS=("${ESBMC_ARGUMENTS[@]}")
    SOURCE_FILE="${PROOF_DIR}/observation_control.cpp"
    PROFILE=delayed-observations-double_frame_equality
    verify verify_double_frame_equality --proof-unwind 140 \
        --64 --z3 --array-flattener --tuple-sym-flattener \
        -D FORMAL_ESKF_PROOF_BINARY64=0 -D FORMAL_ESKF_PROOF_OBSERVATION_SOURCE=0
    SOURCE_FILE="${PROOF_DIR}/observation_storage.cpp"
    for SOURCE in 0 1 2 3; do
        case "${SOURCE}" in
            0) CAPACITY=16 ;;
            1) CAPACITY=64 ;;
            2|3) CAPACITY=128 ;;
        esac
        for BINARY64 in 0 1; do
            for ((SLOT = 0; SLOT < CAPACITY; ++SLOT)); do
                PROFILE="delayed-observations-binary$((32 + 32 * BINARY64))-storage${SOURCE}-write${SLOT}"
                verify verify_observation_typed_push --proof-unwind 140 \
                    --64 --z3 --array-flattener --tuple-sym-flattener \
                    -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                    -D "FORMAL_ESKF_PROOF_OBSERVATION_SOURCE=${SOURCE}" -D "FORMAL_ESKF_PROOF_WRITE=${SLOT}"
            done
            PROFILE="delayed-observations-binary$((32 + 32 * BINARY64))-storage${SOURCE}-reset"
            verify verify_observation_typed_reset --proof-unwind 140 \
                --64 --z3 --array-flattener --tuple-sym-flattener \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                -D "FORMAL_ESKF_PROOF_OBSERVATION_SOURCE=${SOURCE}" -D FORMAL_ESKF_PROOF_WRITE=0
        done
    done
    for BINARY64 in 0 1; do
        SOURCE_FILE="${PROOF_DIR}/observation_control.cpp"
        for KIND in source_identity seed_source snapshot period_range observation_clock observation_configuration observation_views; do
            PROFILE="delayed-observations-binary$((32 + 32 * BINARY64))-${KIND}"
            verify "verify_${KIND}" --proof-unwind 140 \
                --64 --z3 --array-flattener --tuple-sym-flattener \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D FORMAL_ESKF_PROOF_OBSERVATION_SOURCE=0
        done
        for SOURCE in 0 1 2; do
            for KIND in admission selection; do
                PROFILE="delayed-observations-binary$((32 + 32 * BINARY64))-source${SOURCE}-${KIND}"
                verify "verify_observation_${KIND}" --proof-unwind 140 \
                    --64 --z3 --array-flattener --tuple-sym-flattener \
                    -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_OBSERVATION_SOURCE=${SOURCE}"
            done
        done
        SOURCE_FILE="${PROOF_DIR}/observation_frame.cpp"
        for FRAME in 0 1 2 3; do
            PROFILE="delayed-observations-binary$((32 + 32 * BINARY64))-frame${FRAME}"
            verify verify_observation_storage_frame --proof-unwind 140 \
                --64 --z3 --array-flattener --tuple-sym-flattener \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_FRAME=${FRAME}"
        done
    done
    ESBMC_ARGUMENTS=(-I "${REPO_DIR}/output/esbmc/ring-steps" "${ORIGINAL_ARGUMENTS[@]}")
    SOURCE_FILE="${PROOF_DIR}/observation_ring.cpp"
    for SOURCE in 0 1 2; do
        case "${SOURCE}" in
            0) CAPACITY=16 ;;
            1) CAPACITY=64 ;;
            2) CAPACITY=128 ;;
        esac
        for BINARY64 in 0 1; do
            for ((SLOT = 0; SLOT < CAPACITY; ++SLOT)); do
                for KIND in search retire; do
                    PROFILE="delayed-observations-binary$((32 + 32 * BINARY64))-source${SOURCE}-${KIND}${SLOT}"
                    verify "verify_observation_ring_${KIND}" --proof-unwind 140 \
                        --64 --z3 --array-flattener --tuple-sym-flattener \
                        -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                        -D "FORMAL_ESKF_PROOF_OBSERVATION_SOURCE=${SOURCE}" -D "FORMAL_ESKF_PROOF_SLOT=${SLOT}"
                done
            done
            for KIND in finish null_output; do
                PROFILE="delayed-observations-binary$((32 + 32 * BINARY64))-source${SOURCE}-${KIND}"
                verify "verify_observation_ring_${KIND}" --proof-unwind 140 \
                    --64 --z3 --array-flattener --tuple-sym-flattener \
                    -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                    -D "FORMAL_ESKF_PROOF_OBSERVATION_SOURCE=${SOURCE}" -D FORMAL_ESKF_PROOF_SLOT=0
            done
        done
    done
    ESBMC_ARGUMENTS=("${ORIGINAL_ARGUMENTS[@]}")
    for BINARY64 in 0 1; do
        SOURCE_FILE="${PROOF_DIR}/observation_owner.cpp"
        for KIND in constructor reset; do
            PROFILE="delayed-observations-binary$((32 + 32 * BINARY64))-owner-${KIND}"
            verify "verify_observation_${KIND}" --proof-unwind 140 --64 --z3 \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
        done
        SOURCE_FILE="${PROOF_DIR}/observation_context_caller.cpp"
        for PREDICTION in 0 1; do
            PROFILE="delayed-observations-binary$((32 + 32 * BINARY64))-context-caller${PREDICTION}"
            verify verify_context_caller --proof-unwind 140 --64 --z3 \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D FORMAL_ESKF_PROOF_FRAME=4 \
                -D FORMAL_ESKF_PROOF_CHUNK=0 -D "FORMAL_ESKF_PROOF_PREDICTION=${PREDICTION}"
        done
        # Each frame is split by physical storage position, not by input values.
        # Their union covers every field, including unused backing storage.
        for FRAME in 0 1 2 3; do
            case "${FRAME}" in
                0) CHUNKS=1 ;;
                1) CHUNKS=4 ;;
                2|3) CHUNKS=8 ;;
            esac
            for ((CHUNK = 0; CHUNK < CHUNKS; ++CHUNK)); do
                SOURCE_FILE="${PROOF_DIR}/observation_seed.cpp"
                PROFILE="delayed-observations-binary$((32 + 32 * BINARY64))-seed-frame${FRAME}-chunk${CHUNK}"
                verify verify_observation_seed --proof-unwind 140 --64 --z3 --fp2bv \
                    --tuple-sym-flattener --array-flattener -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                    -D "FORMAL_ESKF_PROOF_FRAME=${FRAME}" -D "FORMAL_ESKF_PROOF_CHUNK=${CHUNK}"
                SOURCE_FILE="${PROOF_DIR}/observation_record.cpp"
                PROFILE="delayed-observations-binary$((32 + 32 * BINARY64))-record-frame${FRAME}-chunk${CHUNK}"
                verify verify_context_record --proof-unwind 140 --64 --z3 --fp2bv \
                    --tuple-sym-flattener --array-flattener -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                    -D "FORMAL_ESKF_PROOF_FRAME=${FRAME}" -D "FORMAL_ESKF_PROOF_CHUNK=${CHUNK}"
                for SOURCE in 0 1 2; do
                    for KIND in enqueue pop; do
                        SOURCE_FILE="${PROOF_DIR}/observation_${KIND}.cpp"
                        PROFILE="delayed-observations-binary$((32 + 32 * BINARY64))-source${SOURCE}-${KIND}-frame${FRAME}-chunk${CHUNK}"
                        verify "verify_observation_${KIND}" --proof-unwind 140 --64 --z3 --fp2bv \
                            --tuple-sym-flattener --array-flattener \
                            -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                            -D "FORMAL_ESKF_PROOF_OBSERVATION_SOURCE=${SOURCE}" \
                            -D "FORMAL_ESKF_PROOF_FRAME=${FRAME}" -D "FORMAL_ESKF_PROOF_CHUNK=${CHUNK}"
                    done
                done
            done
        done
    done
    # Only the source-step producer includes the pinned extracted lookup body.
    ESBMC_ARGUMENTS=(-I "${REPO_DIR}/output/esbmc/ring-steps/context" -I "${PROOF_DIR}" "${ORIGINAL_ARGUMENTS[@]}")
    SOURCE_FILE="${PROOF_DIR}/observation_context_producers.cpp"
    for BINARY64 in 0 1; do
        for ((SLOT = 0; SLOT < 128; ++SLOT)); do
            PROFILE="delayed-observations-binary$((32 + 32 * BINARY64))-context-step${SLOT}"
            verify verify_context_step --proof-unwind 140 --64 --z3 \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D FORMAL_ESKF_PROOF_FRAME=4 \
                -D FORMAL_ESKF_PROOF_CHUNK=0 -D "FORMAL_ESKF_PROOF_SLOT=${SLOT}"
        done
        for KIND in views empty; do
            FLAGS=(--tuple-sym-flattener --array-flattener)
            if [[ "${KIND}" == empty ]]; then FLAGS=(--fp2bv --smt-symex-guard); fi
            PROFILE="delayed-observations-binary$((32 + 32 * BINARY64))-context-${KIND}"
            verify "verify_context_${KIND}" --proof-unwind 140 --64 --z3 "${FLAGS[@]}" \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D FORMAL_ESKF_PROOF_FRAME=4 \
                -D FORMAL_ESKF_PROOF_CHUNK=0 -D FORMAL_ESKF_PROOF_SLOT=0
        done
    done
}

# Output contracts retain the actual 64-slot storage. Behavior/frame partitions
# are complementary obligations, never substitutes for each other or producers.
run_output_rebase_suite()
{
    local ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}"
                          -I "${PROOF_DIR}" -I "${REPO_DIR}/output/esbmc/output-steps"
                          -D FORMAL_ESKF_PROOF_SESSION_OUTPUT=1)
    # Separate numerical equalities; share the arithmetic-free caller conjunction.
    local ARGUMENTS=(--proof-memory 6g --proof-unwind 70 --proof-timeout 240s --64
                     -D FORMAL_ESKF_PROOF_BINARY64=1 --z3 --tuple-node-flattener)
    local SLOT
    SOURCE_FILE="${PROOF_DIR}/output/rebase_sample.cpp"
    PROFILE=session-output-rebase-binary64-sample
    verify verify_output_rebase_sample "${ARGUMENTS[@]}" --multi-property
    SOURCE_FILE="${PROOF_DIR}/output/rebase_plan.cpp"
    PROFILE=session-output-rebase-binary64-plan
    verify verify_output_rebase_plan "${ARGUMENTS[@]}" --multi-property
    SOURCE_FILE="${PROOF_DIR}/output/rebase_transform.cpp"
    for ((SLOT = 0; SLOT < 64; ++SLOT)); do
        PROFILE="session-output-rebase-binary64-step-${SLOT}"
        verify verify_output_rebase_transform "${ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_REBASE_FINISH=0 -D "FORMAL_ESKF_PROOF_SLOT=${SLOT}"
    done
    PROFILE=session-output-rebase-binary64-finish
    verify verify_output_rebase_transform "${ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_REBASE_FINISH=1 -D FORMAL_ESKF_PROOF_SLOT=0
    SOURCE_FILE="${PROOF_DIR}/output/rebase_commit.cpp"
    PROFILE=session-output-rebase-binary64-commit
    verify verify_output_rebase_commit "${ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_REBASE_FRAME=0
    for ((SLOT = 0; SLOT < 64; ++SLOT)); do
        PROFILE="session-output-rebase-binary64-commit-frame-${SLOT}"
        verify verify_output_rebase_commit "${ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_REBASE_FRAME=1 -D "FORMAL_ESKF_PROOF_SLOT=${SLOT}"
    done
}

run_delayed_output_suite()
{
    local BINARY64 KIND FILE SLOT FIRST SEED_ONLY
    local SESSION_OUTPUT="${1:-0}" OUTPUT_SCOPE="${2:-${SUITE}}" OUTPUT_PREFIX=delayed-output
    local FORMATS=(0 1)
    local -a ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}")
    ESBMC_ARGUMENTS+=(-I "${PROOF_DIR}")
    if ((SESSION_OUTPUT)); then
        FORMATS=(1)
        OUTPUT_PREFIX=session-output
        ESBMC_ARGUMENTS+=(-D FORMAL_ESKF_PROOF_SESSION_OUTPUT=1)
    fi
    local -a OUTPUT_BASE_ARGUMENTS=("${ESBMC_ARGUMENTS[@]}")
    for BINARY64 in "${FORMATS[@]}"; do
        ESBMC_ARGUMENTS=("${OUTPUT_BASE_ARGUMENTS[@]}")
        if [[ "${OUTPUT_SCOPE}" == output-reset ]]; then
            ESBMC_ARGUMENTS+=(-I "${REPO_DIR}/output/esbmc/output-steps")
        fi
        if [[ "${OUTPUT_SCOPE}" != output-feedback && "${OUTPUT_SCOPE}" != output-reset ]]; then
            for KIND in initialization session_reset validation seed advance rate; do
                case "${KIND}" in
                    initialization|session_reset) FILE=owner ;;
                    validation) FILE=state ;;
                    rate) FILE=rate ;;
                    *) FILE="${KIND}" ;;
                esac
                SOURCE_FILE="${PROOF_DIR}/output/${FILE}.cpp"
                PROFILE="${OUTPUT_PREFIX}-binary$((32 + 32 * BINARY64))-${KIND}"
                if [[ "${KIND}" == session_reset || "${KIND}" == rate ]]; then
                    local ENTRY="verify_output_${KIND}"
                    [[ "${KIND}" != rate ]] || ENTRY=verify_output_rate_operations
                    verify "${ENTRY}" --proof-unwind 70 --64 --z3 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
                else
                    verify "verify_output_${KIND}" --proof-unwind 70 --64 --z3 --array-flattener --tuple-sym-flattener \
                        -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
                fi
            done
            SOURCE_FILE="${PROOF_DIR}/output/storage.cpp"
            for ((SLOT = 0; SLOT < 64; ++SLOT)); do
                PROFILE="${OUTPUT_PREFIX}-binary$((32 + 32 * BINARY64))-storage${SLOT}"
                verify verify_output_typed_storage --proof-unwind 70 --64 --z3 --array-flattener --tuple-sym-flattener \
                    -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_WRITE=${SLOT}"
            done
            PROFILE="${OUTPUT_PREFIX}-binary$((32 + 32 * BINARY64))-storage-reset"
            verify verify_output_typed_reset --proof-unwind 70 --64 --z3 --array-flattener --tuple-sym-flattener \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D FORMAL_ESKF_PROOF_WRITE=0
            SOURCE_FILE="${PROOF_DIR}/output/configuration.cpp"
            for FIRST in 0 16 32 48; do
                PROFILE="${OUTPUT_PREFIX}-binary$((32 + 32 * BINARY64))-configuration-frame${FIRST}"
                verify verify_output_configuration --proof-unwind 70 --64 --z3 --fp2bv --array-flattener --tuple-sym-flattener \
                    -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_FRAME_FIRST=${FIRST}" \
                    -D "FORMAL_ESKF_PROOF_FRAME_END=$((FIRST + 16))"
            done
            SOURCE_FILE="${PROOF_DIR}/output/prediction.cpp"
            PROFILE="${OUTPUT_PREFIX}-binary$((32 + 32 * BINARY64))-prediction"
            verify verify_output_prediction --proof-unwind 70 --proof-timeout 300s --64 --z3 --fp2bv --array-flattener --tuple-sym-flattener \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D FORMAL_ESKF_PROOF_FRAME_FIRST=0 -D FORMAL_ESKF_PROOF_FRAME_END=0
        fi
        for KIND in prediction feedback; do
            [[ "${OUTPUT_SCOPE}" != output-reset ]] || continue
            [[ "${OUTPUT_SCOPE}" != output-feedback || "${KIND}" == feedback ]] || continue
            if [[ "${KIND}" == feedback ]]; then
                [[ "${OUTPUT_SCOPE}" != output-prediction ]] || continue
                ESBMC_ARGUMENTS+=(-I "${REPO_DIR}/output/esbmc/output-steps")
            fi
            SOURCE_FILE="${PROOF_DIR}/output/${KIND}_frame.cpp"
            for ((SLOT = 0; SLOT < 64; ++SLOT)); do
                PROFILE="${OUTPUT_PREFIX}-binary$((32 + 32 * BINARY64))-${KIND}-frame${SLOT}"
                verify "verify_output_${KIND}_frame" --proof-unwind 70 --64 --z3 --array-flattener --tuple-sym-flattener \
                    -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_SLOT=${SLOT}"
            done
        done
        [[ "${OUTPUT_SCOPE}" != output-prediction ]] || continue
        if [[ "${OUTPUT_SCOPE}" != output-reset ]]; then
            for KIND in admission normalization numerics; do
                FILE=feedback_admission
                if [[ "${KIND}" == numerics ]]; then FILE=feedback_numerics; fi
                SOURCE_FILE="${PROOF_DIR}/output/${FILE}.cpp"
                PROFILE="${OUTPUT_PREFIX}-binary$((32 + 32 * BINARY64))-feedback-${KIND}"
                verify "verify_output_feedback_${KIND}" --proof-unwind 70 --64 --z3 --array-flattener --tuple-sym-flattener \
                    -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
            done
            SOURCE_FILE="${PROOF_DIR}/output/feedback.cpp"
            PROFILE="${OUTPUT_PREFIX}-binary$((32 + 32 * BINARY64))-feedback-publication"
            verify verify_output_feedback_finish --proof-unwind 70 --64 --z3 --array-flattener --tuple-sym-flattener \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D FORMAL_ESKF_PROOF_FRAME_FIRST=0 -D FORMAL_ESKF_PROOF_FRAME_END=0
            SOURCE_FILE="${PROOF_DIR}/output/interval.cpp"
            PROFILE="${OUTPUT_PREFIX}-binary$((32 + 32 * BINARY64))-interval"
            verify verify_output_interval_range --proof-unwind 70 --64 --z3 --array-flattener --tuple-sym-flattener \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
        fi
        if [[ "${OUTPUT_SCOPE}" != output-feedback ]]; then
            SOURCE_FILE="${PROOF_DIR}/output/reset.cpp"
            PROFILE="${OUTPUT_PREFIX}-binary$((32 + 32 * BINARY64))-reset-plan"
            verify verify_output_reset_plan --proof-unwind 70 --64 --z3 --array-flattener --tuple-sym-flattener \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
            PROFILE="${OUTPUT_PREFIX}-binary$((32 + 32 * BINARY64))-reset-finish"
            verify verify_output_reset_finish --proof-unwind 70 --64 --z3 --array-flattener --tuple-sym-flattener \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D FORMAL_ESKF_PROOF_FRAME_FIRST=0 -D FORMAL_ESKF_PROOF_FRAME_END=0
            SOURCE_FILE="${PROOF_DIR}/output/reset_frame.cpp"
            for ((SLOT = 0; SLOT < 64; ++SLOT)); do
                PROFILE="${OUTPUT_PREFIX}-binary$((32 + 32 * BINARY64))-reset-frame${SLOT}"
                verify verify_output_reset_frame --proof-unwind 70 --64 --z3 --array-flattener --tuple-sym-flattener \
                    -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_SLOT=${SLOT}"
            done
        fi
        if [[ "${OUTPUT_SCOPE}" != output-reset ]]; then
            SOURCE_FILE="${PROOF_DIR}/output/translation.cpp"
            for KIND in translation_step commit_step commit_finish; do
                for ((SLOT = 0; SLOT < 64; ++SLOT)); do
                    PROFILE="${OUTPUT_PREFIX}-binary$((32 + 32 * BINARY64))-${KIND}${SLOT}"
                    verify "verify_output_${KIND}" --proof-unwind 70 --64 --z3 --array-flattener --tuple-sym-flattener \
                        -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_SLOT=${SLOT}"
                done
            done
        fi
        [[ "${OUTPUT_SCOPE}" != output-feedback ]] || continue
        SOURCE_FILE="${PROOF_DIR}/output/transform.cpp"
        for SEED_ONLY in 0 1; do
            for ((SLOT = 0; SLOT < 64; ++SLOT)); do
                PROFILE="${OUTPUT_PREFIX}-binary$((32 + 32 * BINARY64))-transform-seed${SEED_ONLY}-slot${SLOT}"
                verify verify_output_transform_step --proof-unwind 70 --64 --z3 --array-flattener --tuple-sym-flattener \
                    -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_SLOT=${SLOT}" \
                    -D "FORMAL_ESKF_PROOF_SEED_ONLY=${SEED_ONLY}"
            done
        done
    done
}

run_module_callers_suite()
{
    local ENTRY FILE BOUND PART
    local PX4_ROOT="${PX4_DIR:-${REPO_DIR}/../PX4-Autopilot}"
    local -a ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}"
        -I "${REPO_DIR}/output/esbmc/callers" -D __EXPORT=
        -I "${PX4_ROOT}/build/px4_sitl_formal_eskf" -I "${PX4_ROOT}/platforms/common")
    local -a ARGUMENTS=(--proof-timeout 120s --proof-memory 4g --64 --z3
        --array-flattener --tuple-node-flattener --multi-property -D FORMAL_ESKF_PROOF_BINARY64=1)
    SOURCE_FILE="${PROOF_DIR}/callers/optional.cpp"
    PROFILE=module-callers-optional
    verify verify_caller_optional --proof-unwind 5 "${ARGUMENTS[@]}"
    SOURCE_FILE="${PROOF_DIR}/callers/provider.cpp"
    PROFILE=module-callers-model-optional
    verify verify_caller_model_optional --proof-unwind 5 "${ARGUMENTS[@]}"
    for ENTRY in protocol startup_current gnss_refresh provider receipt decode_imu decode_gnss decode_magnetic decode_barometer decode_context \
                 attitude navigation local global odometry publication_startup flags status bias flag_bits; do
        BOUND=5
        case "${ENTRY}" in
            startup_current|gnss_refresh) FILE=startup; BOUND=40 ;;
            decode_*) FILE=inputs; BOUND=256 ;;
            attitude|navigation|local|global|odometry|publication_startup|flags|status|bias|flag_bits) FILE=publication; BOUND=330 ;;
            *) FILE="${ENTRY}" ;;
        esac
        SOURCE_FILE="${PROOF_DIR}/callers/${FILE}.cpp"
        PROFILE="module-callers-binary64-${ENTRY}"
        verify "verify_module_${ENTRY}" --proof-unwind "${BOUND}" "${ARGUMENTS[@]}"
    done
    for ENTRY in land_step gnss_step magnetic_step tick metadata integrality gnss magnetic land initialize configuration current; do
        BOUND=5
        case "${ENTRY}" in
            *_step|tick) FILE=replay_protocol ;;
            metadata|integrality|gnss|magnetic|land) FILE=replay_inputs; BOUND=20 ;;
            initialize) FILE=replay_initialize; BOUND=24 ;;
            configuration) FILE=replay_configuration; BOUND=40 ;;
            current) FILE=replay_output; BOUND=40 ;;
        esac
        SOURCE_FILE="${PROOF_DIR}/callers/${FILE}.cpp"
        PROFILE="module-callers-binary64-replay-${ENTRY}"
        verify "verify_replay_${ENTRY}" --proof-unwind "${BOUND}" "${ARGUMENTS[@]}"
    done
    SOURCE_FILE="${PROOF_DIR}/callers/replay_inputs.cpp"
    for PART in 0 1 2 3 4; do
        PROFILE="module-callers-binary64-replay-imu-part${PART}"
        verify verify_replay_imu --proof-unwind 20 "${ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_INPUT_PART=${PART}"
    done
}

run_module_flow_suite()
{
    local ENTRY FILE
    local -a SAVED_ARGUMENTS=("${ESBMC_ARGUMENTS[@]}")
    ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}"
                     -I "${REPO_DIR}/output/esbmc/module")
    for ENTRY in startup callback initialization process prediction feedback selection startup_context gnss \
                 validity publication message_epochs reset velocity_reset vertical_reset position_reset magnetic_reset height; do
        FILE="${ENTRY}"
        case "${ENTRY}" in
            startup_context) FILE=selection ;;
            message_epochs) FILE=publication ;;
            velocity_reset|vertical_reset|position_reset) FILE=reset_paths ;;
        esac
        SOURCE_FILE="${PROOF_DIR}/module/${FILE}.cpp"
        PROFILE="module-flow-binary64-${ENTRY}"
        verify "verify_module_${ENTRY}" --proof-unwind 32 --proof-timeout 120s --proof-memory 4g \
            --64 --z3 --array-flattener --tuple-node-flattener --multi-property -D FORMAL_ESKF_PROOF_BINARY64=1
    done
    for ENTRY in prediction imu navigation magnetic; do
        FILE="${ENTRY}"
        case "${ENTRY}" in navigation|magnetic) FILE=events ;; esac
        SOURCE_FILE="${PROOF_DIR}/module/replay_${FILE}.cpp"
        PROFILE="module-flow-binary64-replay-${ENTRY}"
        verify "verify_replay_${ENTRY}" --proof-unwind 32 --proof-timeout 120s --proof-memory 4g \
            --64 --z3 --array-flattener --tuple-node-flattener --multi-property -D FORMAL_ESKF_PROOF_BINARY64=1
    done
    ESBMC_ARGUMENTS=("${SAVED_ARGUMENTS[@]}")
}

run_height_suite()
{
    local BINARY64 SOURCE KIND
    local -a ARGUMENTS
    local -a ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}" --64
        -D FORMAL_ESKF_PROOF_HEIGHT_LIBRARY=1
        -D "FORMAL_ESKF_PROOF_HEIGHT_HEADER=\"${REPO_DIR}/output/esbmc/height-producers/HeightAiding.hpp\"")
    SOURCE_FILE="${PROOF_DIR}/innovation_reporting.cpp"
    PROFILE=height-double-reporting
    verify verify_innovation_reporting --cvc5
    SOURCE_FILE="${PROOF_DIR}/height_library.cpp"
    PROFILE=height-library-unsigned-min
    verify verify_height_min_unsigned
    PROFILE=height-library-any-of
    verify verify_height_any_of
    PROFILE=height-library-timing
    verify verify_height_timing_library
    for BINARY64 in 0 1; do
        SOURCE_FILE="${PROOF_DIR}/height_library.cpp"
        PROFILE="height-library-binary$((32 + 32 * BINARY64))-min"
        verify verify_height_min -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
        SOURCE_FILE="${PROOF_DIR}/imu_inhibition.cpp"
        PROFILE="height-library-binary$((32 + 32 * BINARY64))-max"
        verify verify_imu_max_model -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
        ARGUMENTS=(--proof-unwind 230 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
            -D FORMAL_ESKF_PROOF_STATE_SIZE=15 -D FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=1)
        SOURCE_FILE="${PROOF_DIR}/height_preparation.cpp"
        for KIND in prediction observation; do
            PROFILE="height-binary$((32 + 32 * BINARY64))-${KIND}"
            verify "verify_height_${KIND}" "${ARGUMENTS[@]}" --z3 --fp2bv --array-flattener --tuple-node-flattener
        done
        SOURCE_FILE="${PROOF_DIR}/height_bias.cpp"
        for KIND in initialization prediction update; do
            PROFILE="height-bias-binary$((32 + 32 * BINARY64))-${KIND}"
            if [[ "${KIND}" == update ]]; then
                verify "verify_height_bias_${KIND}" "${ARGUMENTS[@]}" --cvc5 --multi-property
            else
                verify "verify_height_bias_${KIND}" "${ARGUMENTS[@]}"
            fi
        done
        SOURCE_FILE="${PROOF_DIR}/height_filter.cpp"
        for KIND in filter filter_range; do
            PROFILE="height-binary$((32 + 32 * BINARY64))-${KIND}"
            verify "verify_height_${KIND}" "${ARGUMENTS[@]}" --cvc5
        done
        SOURCE_FILE="${PROOF_DIR}/height_admission.cpp"
        PROFILE="height-binary$((32 + 32 * BINARY64))-configuration"
        verify verify_height_configuration "${ARGUMENTS[@]}" --cvc5 --multi-property
        PROFILE="height-binary$((32 + 32 * BINARY64))-initialization"
        verify verify_height_initialization "${ARGUMENTS[@]}" --cvc5 --multi-property
        for SOURCE in 0 1; do
            SOURCE_FILE="${PROOF_DIR}/height_session_storage.cpp"
            PROFILE="height-library-binary$((32 + 32 * BINARY64))-source${SOURCE}-storage"
            verify verify_height_session_storage "${ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_HEIGHT_SOURCE=${SOURCE}"
            SOURCE_FILE="${PROOF_DIR}/height_admission.cpp"
            for KIND in stop admission queries; do
                PROFILE="height-binary$((32 + 32 * BINARY64))-source${SOURCE}-${KIND}"
                if [[ "${KIND}" == admission ]]; then
                    verify verify_height_admission "${ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_HEIGHT_SOURCE=${SOURCE}" --cvc5
                elif [[ "${KIND}" == stop ]]; then
                    verify verify_height_stop "${ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_HEIGHT_SOURCE=${SOURCE}" --cvc5 --multi-property
                else
                    verify "verify_height_${KIND}" "${ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_HEIGHT_SOURCE=${SOURCE}"
                fi
            done
        done
    done
}

# Whole-owner contracts keep both sessions, raw diagnostic events and the full
# INS covariance. Platform reporting remains a separate producer/caller boundary.
run_height_owner_suite()
{
    local BINARY64 SOURCE KIND
    local -a SOLVER_ARGUMENTS
    local -a ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}")
    local -a HEADER=(-I "${REPO_DIR}/apps/px4/module"
        -D "FORMAL_ESKF_PROOF_HEIGHT_HEADER=\"${REPO_DIR}/output/esbmc/height/HeightAiding.hpp\"")
    local -a MODEL_HEADER=(-D FORMAL_ESKF_PROOF_HEIGHT_LIBRARY=1
        -D "FORMAL_ESKF_PROOF_HEIGHT_HEADER=\"${REPO_DIR}/output/esbmc/height-producers/HeightAiding.hpp\"")
    local -a ARGUMENTS
    for BINARY64 in 0 1; do
        ARGUMENTS=(--proof-unwind 230 --proof-timeout 300s --proof-memory 4g --64 --z3 --array-flattener
            -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D FORMAL_ESKF_PROOF_STATE_SIZE=15
            -D FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=1)
        for KIND in selection transaction; do
            [[ "$1" == all || "$1" == height ]] || continue
            SOURCE_FILE="${PROOF_DIR}/height_${KIND}.cpp"
            PROFILE="height-owner-invariants-binary$((32 + 32 * BINARY64))-${KIND}"
            verify "verify_height_${KIND}" "${ARGUMENTS[@]}" "${HEADER[@]}" --tuple-node-flattener --multi-property
        done
        for SOURCE in 0 1; do
            SOURCE_FILE="${PROOF_DIR}/height_process.cpp"
            PROFILE="height-owner-invariants-binary$((32 + 32 * BINARY64))-source${SOURCE}-process"
            verify verify_height_process "${ARGUMENTS[@]}" "${MODEL_HEADER[@]}" --tuple-node-flattener --multi-property \
                -D "FORMAL_ESKF_PROOF_HEIGHT_SOURCE=${SOURCE}"
            SOURCE_FILE="${PROOF_DIR}/height_reset.cpp"
            for KIND in reset recovery; do
                PROFILE="height-owner-invariants-binary$((32 + 32 * BINARY64))-source${SOURCE}-${KIND}"
                SOLVER_ARGUMENTS=(--tuple-sym-flattener)
                if [[ "${KIND}" == recovery ]]; then
                    SOLVER_ARGUMENTS=(--tuple-node-flattener --multi-property)
                fi
                verify "verify_height_${KIND}" "${ARGUMENTS[@]}" "${MODEL_HEADER[@]}" "${SOLVER_ARGUMENTS[@]}" \
                    -D "FORMAL_ESKF_PROOF_HEIGHT_SOURCE=${SOURCE}"
            done
        done
    done
}

# The frame-height path uses the generic one-row correction model, even with
# code generation enabled. Keep its same-type publisher and reset dependencies
# in the height selector; specialized vertical-position profiles do not bind it.
run_height_correction_suite()
{
    local BINARY64 APPROX BASE_PROFILE
    local -a ARGUMENTS
    local -a ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}" --64)
    for BINARY64 in 0 1; do
        BASE_PROFILE="height-correction-binary$((32 + 32 * BINARY64))"
        ARGUMENTS=(--proof-unwind 230 --proof-timeout 300s
            -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D FORMAL_ESKF_PROOF_STATE_SIZE=15
            -D FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=1 -D FORMAL_ESKF_PROOF_CORRECTION_MODEL=0
            --z3 --array-flattener --tuple-node-flattener --multi-property)
        SOURCE_FILE="${PROOF_DIR}/step_correction.cpp"
        PROFILE="${BASE_PROFILE}-caller-alias3"
        verify verify_correction_step "${ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_STEP_ALIAS=3 \
            -D FORMAL_ESKF_PROOF_STEP_CONTRACT=1
        SOURCE_FILE="${PROOF_DIR}/step_correction_frames.cpp"
        PROFILE="${BASE_PROFILE}-injection-frame"
        verify verify_correction_injection_frame "${ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_STEP_FRAME=1
        for APPROX in 0 1; do
            PROFILE="${BASE_PROFILE}-reset${APPROX}-frame"
            verify verify_correction_reset_frame "${ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_STEP_FRAME=2 \
                -D "ESKF_RESET_APPROX=${APPROX}"
        done
        SOURCE_FILE="${PROOF_DIR}/correction_generated.cpp"
        PROFILE="${BASE_PROFILE}-reset-kernel-frame"
        # The reset kernel is independent of the measurement model. This file
        # also instantiates generated observation checks, requiring model 1..5.
        verify verify_generated_reset_frame "${ARGUMENTS[@]/FORMAL_ESKF_PROOF_CORRECTION_MODEL=0/FORMAL_ESKF_PROOF_CORRECTION_MODEL=2}"
    done
}

run_frame_height_suite()
{
    local BINARY64
    local -a ARGUMENTS DIAGNOSTIC_SOLVER
    local -a ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}" --64)
    SOURCE_FILE="${PROOF_DIR}/navigation_recovery.cpp"
    for BINARY64 in 0 1; do
        ARGUMENTS=(--proof-unwind 230 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
            -D FORMAL_ESKF_PROOF_STATE_SIZE=15 -D FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=1 -D ESKF_MAG_TILT=0
            -D FORMAL_ESKF_PROOF_FRAME_HEIGHT=1)
        PROFILE="navigation-recovery-binary$((32 + 32 * BINARY64))-frame-height-diagnostics"
        DIAGNOSTIC_SOLVER=(--cvc5 --multi-property)
        if ((BINARY64)); then
            DIAGNOSTIC_SOLVER=(--z3 --array-flattener --tuple-node-flattener --multi-property)
        fi
        verify verify_navigation_diagnostics "${ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_RECOVERY_BOUNDARY=1 \
            "${DIAGNOSTIC_SOLVER[@]}"
        PROFILE="navigation-recovery-binary$((32 + 32 * BINARY64))-frame-height-limit"
        verify verify_navigation_limit "${ARGUMENTS[@]}" --cvc5
        PROFILE="navigation-recovery-binary$((32 + 32 * BINARY64))-frame-height-caller-alias3"
        verify verify_navigation_recovery "${ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_RECOVERY_BOUNDARY=2 \
            -D FORMAL_ESKF_PROOF_STEP_ALIAS=3 --z3 --array-flattener --tuple-node-flattener --multi-property
    done
}

run_navigation_recovery_suite()
{
    run_frame_height_suite
    local BINARY64 SIZE ALIAS KIND
    local -a ARGUMENTS
    SOURCE_FILE="${PROOF_DIR}/navigation_recovery.cpp"
    for BINARY64 in 0 1; do
        for KIND in limit_product clamp; do
            PROFILE="navigation-recovery-binary$((32 + 32 * BINARY64))-${KIND}"
            verify "verify_navigation_${KIND}" --proof-unwind 230 --cvc5 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                -D FORMAL_ESKF_PROOF_STATE_SIZE=15 -D FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=1 -D ESKF_MAG_TILT=0
        done
        [[ "${SUITE}" != height-process ]] || continue
        for SIZE in 1 3; do
            ARGUMENTS=(--proof-unwind 230 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                -D FORMAL_ESKF_PROOF_STATE_SIZE=15 -D "FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=${SIZE}" -D ESKF_MAG_TILT=0)
            PROFILE="navigation-recovery-binary$((32 + 32 * BINARY64))-size${SIZE}-diagnostics"
            verify verify_navigation_diagnostics "${ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_RECOVERY_BOUNDARY=1
            PROFILE="navigation-recovery-binary$((32 + 32 * BINARY64))-size${SIZE}-limit"
            verify verify_navigation_limit "${ARGUMENTS[@]}" --cvc5
            for ALIAS in 0 1 2 3; do
                PROFILE="navigation-recovery-binary$((32 + 32 * BINARY64))-size${SIZE}-caller-alias${ALIAS}"
                verify verify_navigation_recovery "${ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_RECOVERY_BOUNDARY=2 \
                    -D "FORMAL_ESKF_PROOF_STEP_ALIAS=${ALIAS}"
            done
        done
    done
}

run_navigation_reset_suite()
{
    local BINARY64 MODEL ALIAS
    SOURCE_FILE="${PROOF_DIR}/navigation_reset.cpp"
    for BINARY64 in 0 1; do
        PROFILE="navigation-reset-binary$((32 + 32 * BINARY64))-symmetry-pair"
        verify verify_navigation_symmetry_pair --proof-unwind 230 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
        [[ "${SUITE}" != height-process ]] || continue
        for MODEL in 0 1 3; do
            PROFILE="navigation-reset-binary$((32 + 32 * BINARY64))-validation${MODEL}"
            verify verify_navigation_validation --proof-unwind 230 --proof-timeout 420s -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                -D "FORMAL_ESKF_PROOF_NAVIGATION_RESET=${MODEL}" \
                --z3 --array-flattener --tuple-node-flattener --multi-property
        done
        for MODEL in 0 1 2 3; do
            for ALIAS in 0 1 2 3; do
                PROFILE="navigation-reset-binary$((32 + 32 * BINARY64))-model${MODEL}-alias${ALIAS}"
                verify verify_navigation_reset --proof-unwind 230 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                    -D "FORMAL_ESKF_PROOF_NAVIGATION_RESET=${MODEL}" -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}" \
                    -D FORMAL_ESKF_PROOF_NAVIGATION_CALLER=1
            done
        done
    done
    # HeightAiding uses this exact solver backend and in-place reset shape.
    for BINARY64 in 0 1; do
        PROFILE="navigation-reset-solve-binary$((32 + 32 * BINARY64))-validation"
        verify verify_navigation_validation --proof-unwind 230 --proof-timeout 300s -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
            -D FORMAL_ESKF_PROOF_NAVIGATION_RESET=1 -D FORMAL_ESKF_PROOF_NAVIGATION_SOLVE_BACKEND=1 \
            --64 --z3 --array-flattener --tuple-node-flattener --multi-property
        for MODEL in 1 2; do
            PROFILE="navigation-reset-solve-binary$((32 + 32 * BINARY64))-model${MODEL}"
            verify verify_navigation_reset --proof-unwind 230 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                -D "FORMAL_ESKF_PROOF_NAVIGATION_RESET=${MODEL}" -D FORMAL_ESKF_PROOF_ALIAS=3 \
                -D FORMAL_ESKF_PROOF_NAVIGATION_CALLER=1 -D FORMAL_ESKF_PROOF_NAVIGATION_SOLVE_BACKEND=1 \
                --64 --z3 --array-flattener --tuple-node-flattener --multi-property
        done
    done
}

run_codegen_suite()
{
    local BINARY64 KERNEL MODEL KIND
    SOURCE_FILE="${PROOF_DIR}/codegen.cpp"
    for BINARY64 in 0 1; do
        PROFILE="codegen-binary$((32 + 32 * BINARY64))-memory"
        verify verify_codegen_memory --proof-unwind 16 --proof-timeout 90s --proof-memory 3g \
            -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
    done
    local KERNELS=(ins_reset)
    for MODEL in horizontal_position vertical_position horizontal_velocity velocity body_vector; do
        for KIND in cross innovation joseph; do
            KERNELS+=("ins_${MODEL}_${KIND}")
        done
    done
    SOURCE_FILE="${PROOF_DIR}/codegen_products.cpp"
    for KERNEL in "${KERNELS[@]}"; do
        for BINARY64 in 0 1; do
            PROFILE="codegen-${KERNEL}-binary$((32 + 32 * BINARY64))-memory"
            verify verify_product_memory --proof-unwind 16 --proof-timeout 90s --proof-memory 3g \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "PROVE_${KERNEL^^}"
        done
    done
}

run_ring_buffer_suite()
{
    local WORD_BITS CAPACITY KIND TIME_LIMIT
    SOURCE_FILE="${PROOF_DIR}/ring_buffer.cpp"
    for WORD_BITS in 32 64; do
        for CAPACITY in 1 3 8; do
            for KIND in initialization allocate reset push selection access default_window; do
                PROFILE="ring-buffer-word${WORD_BITS}-capacity${CAPACITY}-${KIND}"
                TIME_LIMIT=180s
                if [[ "${KIND}" == selection && "${CAPACITY}" == 8 ]]; then
                    TIME_LIMIT=600s
                fi
                verify "verify_buffer_${KIND}" --proof-unwind "$((CAPACITY + 2))" --proof-timeout "${TIME_LIMIT}" --proof-memory 2g \
                    --boolector "--${WORD_BITS}" -D "FORMAL_ESKF_PROOF_CAPACITY=${CAPACITY}"
            done
        done
    done
}

run_gnss_lifecycle_suite()
{
    local KIND
    SOURCE_FILE="${PROOF_DIR}/gnss_lifecycle.cpp"
    for KIND in initialization update fusion reset_feedback vertical_feedback restart health; do
        PROFILE="gnss-lifecycle-${KIND}"
        verify "verify_gnss_lifecycle_${KIND}" --proof-unwind 16 --cvc5
    done
}

run_gnss_quality_suite()
{
    local BINARY64 KIND BOUNDARY
    SOURCE_FILE="${PROOF_DIR}/gnss_quality.cpp"
    for BINARY64 in 0 1; do
        for KIND in initialization validation health norm motion_frame motion transition; do
            BOUNDARY=0
            [[ "${KIND}" == motion_frame || "${KIND}" == motion ]] && BOUNDARY=1
            [[ "${KIND}" == transition ]] && BOUNDARY=2
            PROFILE="gnss-quality-binary$((32 + 32 * BINARY64))-${KIND}"
            if [[ "${KIND}" == transition ]]; then
                verify "verify_gnss_${KIND}" --proof-unwind 16 --cvc5 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_GNSS_BOUNDARY=${BOUNDARY}"
            else
                verify "verify_gnss_${KIND}" --proof-unwind 16 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_GNSS_BOUNDARY=${BOUNDARY}"
            fi
        done
    done
}

run_imu_prediction_suite()
{
    local BINARY64 KIND
    SOURCE_FILE="${PROOF_DIR}/imu_prediction.cpp"
    for BINARY64 in 0 1; do
        for KIND in admission noise bias prediction; do
            PROFILE="imu-prediction-binary$((32 + 32 * BINARY64))-${KIND}"
            case "${KIND}" in
                noise|bias) verify "verify_prediction_${KIND}" --proof-unwind 230 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" ;;
                prediction) verify verify_imu_prediction --proof-unwind 230 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D FORMAL_ESKF_PROOF_IMU_PREDICTION_CALLER=1 ;;
                admission) verify verify_imu_admission --proof-unwind 230 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" ;;
            esac
        done
    done
}

run_imu_inhibition_suite()
{
    local BINARY64 KIND PROPERTY
    SOURCE_FILE="${PROOF_DIR}/imu_inhibition.cpp"
    for BINARY64 in 0 1; do
        for KIND in max_model norm rotation peak permissions inhibition; do
            PROFILE="imu-inhibition-binary$((32 + 32 * BINARY64))-${KIND}"
            if [[ "${KIND}" == peak ]]; then
                for PROPERTY in 0 1; do
                    PROFILE="imu-inhibition-binary$((32 + 32 * BINARY64))-peak${PROPERTY}"
                    verify verify_imu_peak --proof-unwind 12 --proof-timeout 300s --z3 --multi-property -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_IMU_PEAK_PROPERTY=${PROPERTY}"
                done
            elif [[ "${KIND}" == inhibition ]]; then
                verify verify_imu_inhibition --proof-unwind 12 --cvc5 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D FORMAL_ESKF_PROOF_IMU_CALLER=1
            else
                verify "verify_imu_${KIND}" --proof-unwind 12 --z3 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
            fi
        done
    done
}

run_vertical_health_suite()
{
    local BINARY64 KIND PROPERTY
    SOURCE_FILE="${PROOF_DIR}/vertical_health.cpp"
    for BINARY64 in 0 1; do
        for KIND in initialization likelihood_frame transition; do
            PROFILE="vertical-health-binary$((32 + 32 * BINARY64))-${KIND}"
            if [[ "${KIND}" == transition ]]; then
                verify verify_vertical_transition --proof-unwind 40 --cvc5 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D FORMAL_ESKF_PROOF_HEALTH_CALLER=1
            else
                verify "verify_vertical_${KIND}" --proof-unwind 40 --cvc5 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
            fi
        done
        for PROPERTY in 0 1 2; do
            case "${PROPERTY}" in
                0) KIND=likelihood_protocol ;;
                1) KIND=likelihood_classification ;;
                2) KIND=likelihood_ratio ;;
            esac
            PROFILE="vertical-health-binary$((32 + 32 * BINARY64))-${KIND}"
            if ((PROPERTY == 2)); then
                verify verify_vertical_likelihood --proof-unwind 7 --proof-timeout 1200s --z3 --multi-property \
                    -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_HEALTH_PROPERTY=${PROPERTY}"
            elif ((PROPERTY == 1)); then
                verify verify_vertical_likelihood --proof-unwind 7 --proof-timeout 600s --bitwuzla \
                    -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_HEALTH_PROPERTY=${PROPERTY}"
            else
                verify verify_vertical_likelihood --proof-unwind 7 --bitwuzla \
                    -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_HEALTH_PROPERTY=${PROPERTY}"
            fi
        done
    done
}

run_imu_policies_suite()
{
    local BINARY64 ALIAS KIND
    local -a ARGUMENTS
    SOURCE_FILE="${PROOF_DIR}/imu_policies.cpp"
    for BINARY64 in 0 1; do
        ARGUMENTS=(--proof-unwind 226 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D FORMAL_ESKF_PROOF_STATE_SIZE=15)
        for KIND in imu_noise bias_noise; do
            [[ "${SUITE}" != height-process ]] || continue
            for ALIAS in 0 1; do
                PROFILE="imu-policies-binary$((32 + 32 * BINARY64))-${KIND}-alias${ALIAS}"
                verify "verify_${KIND}" "${ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_STEP_ALIAS=${ALIAS}"
            done
        done
        PROFILE="imu-policies-binary$((32 + 32 * BINARY64))-bias_limits"
        verify verify_bias_limits "${ARGUMENTS[@]}" --cvc5 --multi-property
    done
}

run_fusion_suite()
{
    local BINARY64 SIZE MEASUREMENT ALIAS MODEL
    local -a ARGUMENTS
    for BINARY64 in 0 1; do
        for SIZE in 3 15; do
            for MEASUREMENT in 1 2 3; do
                ARGUMENTS=(--proof-unwind 226 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
                    -D "FORMAL_ESKF_PROOF_STATE_SIZE=${SIZE}" -D "FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=${MEASUREMENT}"
                    -D "FORMAL_ESKF_PROOF_SIZE=${MEASUREMENT}")
                SOURCE_FILE="${PROOF_DIR}/correction.cpp"
                PROFILE="fusion-binary$((32 + 32 * BINARY64))-${SIZE}x${MEASUREMENT}-preparation"
                verify verify_covariance_preparation "${ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_CORRECTION_CONTRACT=1
                SOURCE_FILE="${PROOF_DIR}/measurement_fusion.cpp"
                for ALIAS in 0 1 2 3; do
                    PROFILE="fusion-binary$((32 + 32 * BINARY64))-${SIZE}x${MEASUREMENT}-alias${ALIAS}"
                    verify verify_measurement_fusion "${ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_STEP_ALIAS=${ALIAS}"
                done
            done
        done
        SOURCE_FILE="${PROOF_DIR}/navigation_fusion.cpp"
        for MODEL in 0 1 2 3; do
            case "${MODEL}" in
                0|2) MEASUREMENT=2 ;;
                1) MEASUREMENT=1 ;;
                3) MEASUREMENT=3 ;;
            esac
            for ALIAS in 0 1 2 3; do
                PROFILE="fusion-binary$((32 + 32 * BINARY64))-navigation${MODEL}-alias${ALIAS}"
                verify verify_navigation_fusion --proof-unwind 226 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                    -D FORMAL_ESKF_PROOF_STATE_SIZE=15 -D "FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=${MEASUREMENT}" \
                    -D "FORMAL_ESKF_PROOF_SIZE=${MEASUREMENT}" -D "FORMAL_ESKF_PROOF_OBSERVATION=${MODEL}" \
                    -D ESKF_MAG_TILT=0 -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}"
            done
        done
    done
}

run_magnetic_suite()
{
    local -a ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]}" --64 --tuple-node-flattener --z3)
    local BINARY64 SIZE ALIAS
    local -a ARGUMENTS
    for BINARY64 in 0 1; do
        # Reuse the existing producer in this standalone suite; all already
        # schedules it through observations, so do not duplicate its profile.
        if [[ "${SUITE}" == magnetic ]]; then
            SOURCE_FILE="${PROOF_DIR}/observation_models.cpp"
            PROFILE="observations-binary$((32 + 32 * BINARY64))-rotation-producer"
            verify verify_observation_rotation --proof-unwind 226 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                -D FORMAL_ESKF_PROOF_OBSERVATION=4 -D ESKF_MAG_TILT=0
        fi
        ARGUMENTS=(--proof-unwind 226 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
            -D FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=3 -D FORMAL_ESKF_PROOF_SIZE=3 -D ESKF_MAG_TILT=1)
        SOURCE_FILE="${PROOF_DIR}/magnetic_geometry.cpp"
        PROFILE="magnetic-binary$((32 + 32 * BINARY64))-observation"
        verify verify_magnetic_observation "${ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_STATE_SIZE=3
        PROFILE="magnetic-binary$((32 + 32 * BINARY64))-projector"
        verify verify_magnetic_projector "${ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_STATE_SIZE=3
        for SIZE in 3 15; do
            SOURCE_FILE="${PROOF_DIR}/magnetic_geometry.cpp"
            PROFILE="magnetic-binary$((32 + 32 * BINARY64))-gain${SIZE}"
            verify verify_magnetic_gain "${ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_STATE_SIZE=${SIZE}"
            SOURCE_FILE="${PROOF_DIR}/magnetic_correction.cpp"
            for ALIAS in 0 1 2 3; do
                PROFILE="magnetic-binary$((32 + 32 * BINARY64))-state${SIZE}-alias${ALIAS}"
                verify verify_magnetic_correction --proof-timeout 180s "${ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_STATE_SIZE=${SIZE}" \
                    -D "FORMAL_ESKF_PROOF_STEP_ALIAS=${ALIAS}"
            done
        done
    done
}

run_bias_suite()
{
    local BINARY64 SIZE ALIAS MODEL
    local -a ARGUMENTS
    for BINARY64 in 0 1; do
        for SIZE in 1 2 3; do
            ARGUMENTS=(--proof-unwind 226 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
                -D FORMAL_ESKF_PROOF_STATE_SIZE=15 -D "FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=${SIZE}"
                -D "FORMAL_ESKF_PROOF_SIZE=${SIZE}" -D FORMAL_ESKF_PROOF_BIAS_CONTROL=1
                --64 --tuple-node-flattener)
            if ((BINARY64 && SIZE == 3)); then
                ARGUMENTS+=(--bitwuzla)
            else
                ARGUMENTS+=(--z3 --fp2bv)
            fi
            SOURCE_FILE="${PROOF_DIR}/bias_gain.cpp"
            PROFILE="bias-binary$((32 + 32 * BINARY64))-gain15x${SIZE}"
            verify verify_bias_gain "${ARGUMENTS[@]}"
            SOURCE_FILE="${PROOF_DIR}/step_correction.cpp"
            for ALIAS in 0 1 2 3; do
                PROFILE="bias-binary$((32 + 32 * BINARY64))-step15x${SIZE}-alias${ALIAS}"
                verify verify_correction_step "${ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_STEP_ALIAS=${ALIAS}" \
                    -D FORMAL_ESKF_PROOF_STEP_CONTRACT=1
            done
        done
        SOURCE_FILE="${PROOF_DIR}/observations.cpp"
        for MODEL in 0 1 2 3 5 7; do
            SIZE=3
            if ((MODEL == 0 || MODEL == 2)); then SIZE=2; fi
            if ((MODEL == 1)); then SIZE=1; fi
            ARGUMENTS=(--proof-unwind 226 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
                -D FORMAL_ESKF_PROOF_STATE_SIZE=15 -D "FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=${SIZE}"
                -D "FORMAL_ESKF_PROOF_SIZE=${SIZE}" -D "FORMAL_ESKF_PROOF_OBSERVATION=${MODEL}"
                -D ESKF_MAG_TILT=0 -D FORMAL_ESKF_PROOF_OBSERVATION_CONTRACT=1 -D FORMAL_ESKF_PROOF_BIAS_CONTROL=1)
            ARGUMENTS+=(--64 --tuple-node-flattener)
            if ((MODEL >= 4)); then
                ARGUMENTS+=(-D FORMAL_ESKF_PROOF_OBSERVATION_ROTATION=1 --bitwuzla)
            else
                ARGUMENTS+=(--z3 --fp2bv)
            fi
            for ALIAS in 0 1 2 3; do
                PROFILE="bias-binary$((32 + 32 * BINARY64))-observation${MODEL}-alias${ALIAS}"
                verify verify_observation "${ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}"
            done
        done
    done
}

run_innovation_suite()
{
    local BINARY64 SIZE ALIAS
    SOURCE_FILE="${PROOF_DIR}/innovation.cpp"
    for BINARY64 in 0 1; do
        for SIZE in 1 2 3; do
            for ALIAS in 0 1 2 3 4; do
                PROFILE="innovation-binary$((32 + 32 * BINARY64))-size${SIZE}-alias${ALIAS}"
                verify verify_innovation --proof-unwind 6 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                    -D "FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=${SIZE}" -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}" --cvc5
            done
        done
    done
}

run_bias_reset_suite()
{
    local BINARY64
    SOURCE_FILE="${PROOF_DIR}/bias_reset.cpp"
    for BINARY64 in 0 1; do
        PROFILE="bias-reset-binary$((32 + 32 * BINARY64))-all-ieee"
        verify verify_bias_reset --proof-unwind 20 --proof-timeout 180s --64 \
            -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" --z3 --array-flattener --tuple-sym-flattener
    done
}

run_origin_rebase_suite()
{
    local BINARY64 BRANCH ALIAS ROW
    local -a ARGUMENTS=(--proof-unwind 50 --proof-timeout 600s --64 --z3)
    for BINARY64 in 0 1; do
        SOURCE_FILE="${PROOF_DIR}/origin_rotation.cpp"
        for ROW in 0 1 2; do
            PROFILE="origin-rebase-binary$((32 + 32 * BINARY64))-matrix-row${ROW}"
            verify verify_origin_rotation_matrix --proof-timeout 120s --64 --z3 --multi-property \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_AXIS=${ROW}"
        done
        SOURCE_FILE="${PROOF_DIR}/origin_rebase.cpp"
        for BRANCH in 0 1 2 3; do
            PROFILE="origin-rebase-binary$((32 + 32 * BINARY64))-rotation-branch${BRANCH}"
            verify verify_frame_rotation "${ARGUMENTS[@]}" --array-flattener --tuple-node-flattener --smt-during-symex --smt-symex-guard -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                -D "FORMAL_ESKF_PROOF_ROTATION_BRANCH=${BRANCH}" -D FORMAL_ESKF_PROOF_CONSTRUCTOR_CONTRACT=0
        done
        for ALIAS in 0 1 2 3; do
            PROFILE="origin-rebase-binary$((32 + 32 * BINARY64))-transaction-alias${ALIAS}"
            verify verify_origin_rebase "${ARGUMENTS[@]}" --multi-property --tuple-node-flattener -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}" -D FORMAL_ESKF_PROOF_REBASE_CALLER=1
        done
        SOURCE_FILE="${PROOF_DIR}/origin_precision.cpp"
        for ((ALIAS = 0; ALIAS <= BINARY64; ++ALIAS)); do
            PROFILE="origin-rebase-binary$((32 + 32 * BINARY64))-precision-alias${ALIAS}"
            verify verify_transform_precision "${ARGUMENTS[@]}" --multi-property --array-flattener --tuple-sym-flattener -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}"
        done
    done
}

run_frame_helpers_suite()
{
    local BINARY64 ALIAS COLUMNS ROWS VELOCITY
    local SESSION_GEOGRAPHY="${1:-0}" PREFIX=frame-helpers
    local FORMATS=(0 1)
    local ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]}")
    if ((SESSION_GEOGRAPHY)); then
        FORMATS=(1)
        PREFIX=session-frame-helpers
        ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}" -D FORMAL_ESKF_PROOF_SESSION_GEOGRAPHY=1)
    fi
    local -a ARGUMENTS=(--proof-unwind 50 --proof-timeout 180s --64 --z3 --array-flattener --tuple-sym-flattener)
    SOURCE_FILE="${PROOF_DIR}/frame_helpers.cpp"
    for BINARY64 in "${FORMATS[@]}"; do
        for ((ALIAS = 0; ALIAS <= BINARY64; ++ALIAS)); do
            PROFILE="${PREFIX}-binary$((32 + 32 * BINARY64))-scalar-alias${ALIAS}"
            verify verify_precision_scalar "${ARGUMENTS[@]}" \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}"
            for COLUMNS in 1 3; do
                PROFILE="${PREFIX}-binary$((32 + 32 * BINARY64))-matrix3x${COLUMNS}-alias${ALIAS}"
                verify verify_precision_matrix "${ARGUMENTS[@]}" \
                    -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}" \
                    -D "FORMAL_ESKF_PROOF_COLUMNS=${COLUMNS}"
            done
        done
        for COLUMNS in 1 3; do
            PROFILE="${PREFIX}-binary$((32 + 32 * BINARY64))-widen3x${COLUMNS}"
            verify verify_precision_widening "${ARGUMENTS[@]}" \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_COLUMNS=${COLUMNS}"
        done
        for ROWS in 1 2 3; do
            for VELOCITY in 0 1; do
                PROFILE="${PREFIX}-binary$((32 + 32 * BINARY64))-observation${ROWS}-velocity${VELOCITY}"
                verify verify_frame_observation "${ARGUMENTS[@]}" \
                    -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_ROWS=${ROWS}" \
                    -D "FORMAL_ESKF_PROOF_VELOCITY=${VELOCITY}"
            done
        done
    done
    SOURCE_FILE="${PROOF_DIR}/frame_geography.cpp"
    for ALIAS in 0 1; do
        PROFILE="${PREFIX}-binary64-transform-alias${ALIAS}"
        verify verify_ned_transform "${ARGUMENTS[@]}" --multi-property \
            -D FORMAL_ESKF_PROOF_BINARY64=1 -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}"
    done
    PROFILE="${PREFIX}-binary64-msl-caller"
    verify verify_msl_observation "${ARGUMENTS[@]}" \
        -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_MSL_CONTRACT=1
}

run_barometric_altitude_suite()
{
    local BINARY64 ALIAS KIND REGION
    local -a ARGUMENTS=(--proof-timeout 180s --64 --z3 --array-flattener --tuple-sym-flattener)
    SOURCE_FILE="${PROOF_DIR}/barometric_altitude.cpp"
    for BINARY64 in 0 1; do
        KIND=initialization
        PROFILE="barometric-binary$((32 + 32 * BINARY64))-${KIND}"
        verify verify_barometric_initialization "${ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
        KIND=configure
        for REGION in 0 1 2; do
            PROFILE="barometric-binary$((32 + 32 * BINARY64))-configure-region${REGION}"
            verify verify_barometric_configure "${ARGUMENTS[@]}" \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_CONFIG_REGION=${REGION}"
        done
        for KIND in pressure altitude; do
            for ALIAS in 0 1; do
                PROFILE="barometric-binary$((32 + 32 * BINARY64))-${KIND}-alias${ALIAS}"
                verify "verify_barometric_${KIND}" "${ARGUMENTS[@]}" \
                    -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}"
            done
        done
    done
}

run_height_datum_suite()
{
    local REVERSE ALIAS
    local SESSION_GEOGRAPHY="${1:-0}" PREFIX=height-datum
    local ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]}")
    if ((SESSION_GEOGRAPHY)); then
        PREFIX=session-height-datum
        ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}" -D FORMAL_ESKF_PROOF_SESSION_GEOGRAPHY=1)
    fi
    local -a ARGUMENTS=(--proof-timeout 180s --64 --z3 -D FORMAL_ESKF_PROOF_BINARY64=1)
    SOURCE_FILE="${PROOF_DIR}/height_datum.cpp"
    PROFILE="${PREFIX}-binary64-reset"
    verify verify_datum_reset "${ARGUMENTS[@]}"
    PROFILE="${PREFIX}-binary64-update"
    verify verify_datum_update "${ARGUMENTS[@]}"
    for REVERSE in 0 1; do
        for ALIAS in 0 1; do
            PROFILE="${PREFIX}-binary64-reverse${REVERSE}-alias${ALIAS}"
            verify verify_datum_conversion "${ARGUMENTS[@]}" \
                -D "FORMAL_ESKF_PROOF_REVERSE=${REVERSE}" -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}"
        done
    done
}

run_power_suite()
{
    local BINARY64 ALIAS
    SOURCE_FILE="${PROOF_DIR}/power.cpp"
    for BINARY64 in 0 1; do
        PROFILE="power-binary$((32 + 32 * BINARY64))-backend"
        verify verify_power_backend --64 --z3 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D FORMAL_ESKF_PROOF_SCALAR_LIBM=1
        for ALIAS in 0 1 2; do
            PROFILE="power-binary$((32 + 32 * BINARY64))-alias${ALIAS}"
            verify verify_positive_power --64 --z3 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                -D FORMAL_ESKF_PROOF_SCALAR_LIBM=1 -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}"
        done
    done
}

run_scalar_suite()
{
    local BINARY64 KIND ALIAS MAX_ALIAS BASE_PROFILE
    for BINARY64 in 0 1; do
        SOURCE_FILE="${PROOF_DIR}/scalar.cpp"
        BASE_PROFILE="scalar-binary$((32 + 32 * BINARY64))"
        PROFILE="${BASE_PROFILE}-primitives"
        verify verify_scalar_primitives -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
        PROFILE="${BASE_PROFILE}-backend"
        verify verify_scalar_backend -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D FORMAL_ESKF_PROOF_SCALAR_LIBM=1
        for KIND in sqrt sin_cos atan2; do
            case "${KIND}" in
                sqrt) MAX_ALIAS=1 ;;
                sin_cos) MAX_ALIAS=2 ;;
                atan2) MAX_ALIAS=3 ;;
            esac
            for ((ALIAS=0; ALIAS<=MAX_ALIAS; ++ALIAS)); do
                PROFILE="${BASE_PROFILE}-${KIND}-alias${ALIAS}"
                verify "verify_scalar_${KIND}" -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                    -D FORMAL_ESKF_PROOF_SCALAR_LIBM=1 -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}"
            done
        done
        # Same source, flags and identity as maps/prediction. The standalone
        # selector includes these dependencies; all must not duplicate them.
        if [[ "${SUITE}" == scalar ]]; then
            SOURCE_FILE="${PROOF_DIR}/maps.cpp"
            PROFILE="maps-binary$((32 + 32 * BINARY64))-all-ieee"
            verify verify_scalar_wrappers -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" --multi-property
            SOURCE_FILE="${PROOF_DIR}/prediction.cpp"
            PROFILE="scalar-contract-binary$((32 + 32 * BINARY64))-actual-ieee"
            for KIND in envelope squared_envelope special_values; do
                verify "verify_sqrt_${KIND}" --proof-unwind "$((17 + 16 * BINARY64))" \
                    -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" --64 --cvc5
            done
            PROFILE="scalar-contract-binary$((32 + 32 * BINARY64))-dispatch"
            verify verify_scalar_boundary_dispatch --proof-unwind "$((17 + 16 * BINARY64))" \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D FORMAL_ESKF_PROOF_SCALAR_BOUNDARY=1
        fi
    done
}

run_aggregate_prediction_suite()
{
    local BINARY64 BITS ALIAS
    for BINARY64 in 0 1; do
        BITS=$((32 + 32 * BINARY64))
        SOURCE_FILE="${PROOF_DIR}/aggregate_nominal.cpp"
        PROFILE="aggregate-prediction-binary${BITS}-nominal"
        verify verify_aggregate_nominal --proof-unwind 12 --proof-timeout 180s -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
        SOURCE_FILE="${PROOF_DIR}/aggregate_covariance.cpp"
        for ALIAS in 0 1; do
            PROFILE="aggregate-prediction-binary${BITS}-joint-covariance-alias${ALIAS}"
            verify verify_aggregate_covariance --proof-unwind 226 --proof-timeout 300s \
                --64 --fp2bv --tuple-node-flattener --bitwuzla -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}"
        done
    done
}

run_imu_accumulation_suite()
{
    local BINARY64 BITS ENTRY SOURCE
    local -a OPTIONS
    for BINARY64 in 0 1; do
        BITS=$((32 + 32 * BINARY64))
        for ENTRY in schedule accumulator_seed segment accumulation; do
            SOURCE="${ENTRY}"
            OPTIONS=()
            case "${ENTRY}" in
                schedule|accumulator_seed)
                    SOURCE=schedule
                    OPTIONS=(--64 --tuple-node-flattener --bitwuzla --multi-property) ;;
                accumulation)
                    OPTIONS=(--64 --tuple-node-flattener --bitwuzla --fp2bv --multi-property) ;;
            esac
            SOURCE_FILE="${PROOF_DIR}/imu_${SOURCE}.cpp"
            PROFILE="imu-accumulation-binary${BITS}-${ENTRY}"
            verify "verify_imu_${ENTRY}" --proof-unwind 12 --proof-timeout 180s "${OPTIONS[@]}" \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
        done
    done
}

run_sensor_input_suite()
{
    local BINARY64 ENTRY SOURCE PROJECT
    for BINARY64 in 0 1; do
        for ENTRY in input interval aggregate; do
            SOURCE_FILE="${PROOF_DIR}/sensor_input.cpp"
            if [[ "${ENTRY}" == interval ]]; then SOURCE_FILE="${PROOF_DIR}/sensor_interval.cpp"; fi
            PROFILE="sensor-input-binary$((32 + 32 * BINARY64))-${ENTRY}"
            verify "verify_sensor_${ENTRY}" --proof-unwind 12 --proof-timeout 180s -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
        done
    done
    # These public ingress paths use the live history header and stop at
    # ring handoff. They do not use the legacy ring-step extraction.
    SOURCE_FILE="${PROOF_DIR}/sensor_observation.cpp"
    for BINARY64 in 0 1; do
        for SOURCE in 0 1 2; do
            PROFILE="sensor-input-binary$((32 + 32 * BINARY64))-source${SOURCE}"
            verify verify_sensor_observation --proof-unwind 12 --proof-timeout 180s \
                --64 --z3 --array-flattener --tuple-sym-flattener \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_OBSERVATION_SOURCE=${SOURCE}"
        done
    done
    SOURCE_FILE="${PROOF_DIR}/observation_slots.cpp"
    for BINARY64 in 0 1; do
        for SOURCE in 0 1 2 3; do
            for ENTRY in alias push reset; do
                PROJECT=0
                if [[ "${ENTRY}" == push ]]; then PROJECT=1; fi
                PROFILE="sensor-input-binary$((32 + 32 * BINARY64))-source${SOURCE}-${ENTRY}"
                verify "verify_observation_${ENTRY}" --proof-unwind 129 --proof-timeout 180s \
                    -D "FORMAL_ESKF_PROOF_SLOT_PROJECTION=${PROJECT}" \
                    --64 --z3 --fp2bv --array-flattener --tuple-node-flattener \
                    -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_OBSERVATION_SOURCE=${SOURCE}"
            done
        done
    done
}

run_zero_velocity_suite()
{
    local BINARY64
    SOURCE_FILE="${PROOF_DIR}/zero_velocity.cpp"
    for BINARY64 in 0 1; do
        PROFILE="zero-velocity-binary$((32 + 32 * BINARY64))"
        # Match the three-axis INS velocity producer, with both outputs in place.
        verify verify_zero_velocity --proof-unwind 226 --proof-timeout 180s \
            -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D FORMAL_ESKF_PROOF_STATE_SIZE=15 \
            -D FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=3 -D FORMAL_ESKF_PROOF_SIZE=3 \
            -D FORMAL_ESKF_PROOF_OBSERVATION=3 -D ESKF_MAG_TILT=0
    done
}

run_geodesy_suite()
{
    local FUNCTION_NAME ALIAS REVERSE REGION MEMORY_LIMIT
    local -a REGIONS=(non-finite axis general)
    local -a INVERSE_SOLVER
    local -a ARGUMENTS=(--proof-unwind 14 --proof-timeout 300s --proof-memory 1500m
        --64 -D FORMAL_ESKF_PROOF_BINARY64=1 --z3 --array-flattener --tuple-sym-flattener --multi-property)
    SOURCE_FILE="${PROOF_DIR}/geodesy.cpp"
    PROFILE=geodesy-binary64-all-ieee
    for FUNCTION_NAME in verify_geodesy_math_model verify_geodetic_forward verify_ned_initialization \
        verify_ned_copy verify_ned_rotation; do
        verify "${FUNCTION_NAME}" "${ARGUMENTS[@]}"
    done
    PROFILE=geodesy-binary64-origin-caller
    verify verify_ned_origin "${ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_ORIGIN_CONTRACT=1
    for REGION in "${!REGIONS[@]}"; do
        PROFILE="geodesy-binary64-inverse-${REGIONS[REGION]}"
        MEMORY_LIMIT=1500m
        if ((REGION <= 1)); then
            INVERSE_SOLVER=(--tuple-node-flattener --smt-during-symex --smt-symex-guard)
        else
            MEMORY_LIMIT=4g
            INVERSE_SOLVER=(--tuple-sym-flattener --multi-property)
        fi
        verify verify_geodetic_inverse --proof-unwind 14 --proof-timeout 300s --proof-memory "${MEMORY_LIMIT}" \
            --64 -D FORMAL_ESKF_PROOF_BINARY64=1 -D "FORMAL_ESKF_PROOF_INVERSE_REGION=${REGION}" \
            --z3 --array-flattener "${INVERSE_SOLVER[@]}"
    done
    for REVERSE in 0 1; do
        for ALIAS in 0 1; do
            PROFILE="geodesy-binary64-position-reverse${REVERSE}-alias${ALIAS}"
            verify verify_ned_position "${ARGUMENTS[@]}" \
                -D "FORMAL_ESKF_PROOF_REVERSE=${REVERSE}" -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}"
        done
    done
}

run_startup_suite()
{
    local ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}")
    local ARGUMENTS=(--proof-unwind 230 --proof-timeout 180s --64 --z3 --tuple-node-flattener
                     -D FORMAL_ESKF_PROOF_BINARY64=1)
    local KIND ALIAS
    SOURCE_FILE="${PROOF_DIR}/initialization/configuration.cpp"
    for KIND in configuration reset constructor; do
        PROFILE="startup-binary64-${KIND}"
        verify "verify_startup_${KIND}" "${ARGUMENTS[@]}"
    done
    SOURCE_FILE="${PROOF_DIR}/initialization/arithmetic.cpp"
    for KIND in scale add norm product rotation; do
        PROFILE="startup-binary64-${KIND}"
        verify "verify_startup_${KIND}" "${ARGUMENTS[@]}"
    done
    SOURCE_FILE="${PROOF_DIR}/initialization/normalization.cpp"
    PROFILE=startup-binary64-normalization
    verify verify_startup_normalization "${ARGUMENTS[@]}"
    SOURCE_FILE="${PROOF_DIR}/initialization/seed.cpp"
    PROFILE=startup-binary64-imu-seed
    verify verify_startup_imu_seed "${ARGUMENTS[@]}" --fp2bv -D FORMAL_ESKF_PROOF_ALIAS=0
    for ALIAS in 0 1; do
        SOURCE_FILE="${PROOF_DIR}/initialization/seed.cpp"
        PROFILE="startup-binary64-attitude-seed-alias${ALIAS}"
        verify verify_startup_attitude_seed "${ARGUMENTS[@]}" --fp2bv -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}"
        for KIND in collection covariance; do
            SOURCE_FILE="${PROOF_DIR}/initialization/${KIND}.cpp"
            PROFILE="startup-binary64-${KIND}-alias${ALIAS}"
            verify "verify_startup_${KIND}" "${ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}"
        done
    done
}

run_session_seed_suite()
{
    local ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}")
    local ARGUMENTS=(--proof-unwind 230 --proof-timeout 240s --64 --tuple-node-flattener
                     -D FORMAL_ESKF_PROOF_BINARY64=1)
    local ENTRY FILE PRIOR FRAME GROUP
    local -a SOLVER_ARGUMENTS
    for ENTRY in array_models all_of context_record context_snapshot context_seed_push startup_context \
        continuity_seed imu_seed output_seed imu_seed_frame output_seed_frame observation_seed observation_seed_frame; do
        SOLVER_ARGUMENTS=(--z3 --fp2bv)
        case "${ENTRY}" in
            array_models|all_of) FILE=library ;;
            context_record|context_snapshot|context_seed_push|startup_context) FILE=context ;;
            continuity_seed) FILE=participants ;;
            imu_seed|output_seed) FILE=participants; SOLVER_ARGUMENTS=(--cvc5) ;;
            imu_seed_frame|output_seed_frame) FILE=participant_frames; SOLVER_ARGUMENTS+=(--multi-property) ;;
            observation_seed) FILE=observation_seed ;;
            observation_seed_frame) FILE=observation_frame; SOLVER_ARGUMENTS+=(--multi-property) ;;
        esac
        SOURCE_FILE="${PROOF_DIR}/session/${FILE}.cpp"
        PROFILE="session-seed-binary64-${ENTRY//_/-}"
        verify "verify_session_${ENTRY}" "${ARGUMENTS[@]}" "${SOLVER_ARGUMENTS[@]}"
    done
    SOURCE_FILE="${PROOF_DIR}/session/seed.cpp"
    for PRIOR in 0 1; do
        PROFILE="session-seed-binary64-transaction-prior${PRIOR}"
        verify verify_session_seed "${ARGUMENTS[@]}" --z3 --fp2bv --multi-property \
            -D "FORMAL_ESKF_PROOF_PRIOR=${PRIOR}"
        FRAME=0
        for GROUP in metadata navigation inertial aiding diagnostics imu-history output-history observation-history; do
            FRAME=$((FRAME + 1))
            PROFILE="session-seed-binary64-transaction-prior${PRIOR}-${GROUP}-frame"
            verify verify_session_seed --proof-memory 6g --proof-unwind 460 --proof-timeout 240s \
                --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --z3 --fp2bv --multi-property \
                -D "FORMAL_ESKF_PROOF_PRIOR=${PRIOR}" -D "FORMAL_ESKF_PROOF_STARTUP_FRAME=${FRAME}"
        done
    done
    SOURCE_FILE="${PROOF_DIR}/session/seed_geography.cpp"
    PROFILE=session-seed-binary64-geographic-frame
    verify verify_session_seed_geography --proof-unwind 320 --proof-timeout 240s --64 --tuple-node-flattener \
        -D FORMAL_ESKF_PROOF_BINARY64=1 --z3 --fp2bv --multi-property
}

run_session_admission_suite()
{
    local ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}")
    local ARGUMENTS=(--proof-unwind 230 --proof-timeout 180s --64 --tuple-node-flattener
                     -D FORMAL_ESKF_PROOF_BINARY64=1 --z3 --fp2bv --multi-property)
    local ENTRY FILE
    for ENTRY in vertical_reset startup_admission admission_frame; do
        FILE="${ENTRY/startup_admission/admission}"
        SOURCE_FILE="${PROOF_DIR}/session/${FILE}.cpp"
        PROFILE="session-admission-binary64-${ENTRY//_/-}"
        verify "verify_session_${ENTRY}" "${ARGUMENTS[@]}"
    done
}

run_session_startup_suite()
{
    local ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}")
    local ARGUMENTS=(--proof-unwind 230 --proof-timeout 240s --64 --tuple-node-flattener
                     -D FORMAL_ESKF_PROOF_BINARY64=1)
    local ENTRY FILE FRAME GROUP TIMEOUT
    local -a SOLVER_ARGUMENTS
    for ENTRY in admission_model admission_frame_model mean_rates startup_route prior_norm prior_attitude tilt; do
        SOLVER_ARGUMENTS=(--multi-property --z3 --fp2bv)
        case "${ENTRY}" in
            admission_model|admission_frame_model) FILE=admission_model ;;
            mean_rates) FILE=input_rates; SOLVER_ARGUMENTS=(--multi-property --cvc5) ;;
            startup_route) FILE=startup_route ;;
            prior_norm) FILE=prior_norm; SOLVER_ARGUMENTS=(--multi-property --cvc5) ;;
            prior_attitude) FILE=prior_attitude; SOLVER_ARGUMENTS=(--z3 --fp2bv) ;;
            tilt) FILE=tilt; SOLVER_ARGUMENTS=(--z3 --fp2bv) ;;
        esac
        SOURCE_FILE="${PROOF_DIR}/session/${FILE}.cpp"
        PROFILE="session-startup-binary64-${ENTRY//_/-}"
        verify "verify_session_${ENTRY}" "${ARGUMENTS[@]}" "${SOLVER_ARGUMENTS[@]}"
    done
    SOURCE_FILE="${PROOF_DIR}/session/prior_origin_frame.cpp"
    for ENTRY in prior_origin_frame geographic_model; do
        PROFILE="session-startup-binary64-${ENTRY//_/-}"
        verify "verify_session_${ENTRY}" "${ARGUMENTS[@]}" --cvc5
    done

    SOURCE_FILE="${PROOF_DIR}/session/prior_height.cpp"
    PROFILE=session-startup-binary64-prior-height
    verify verify_session_prior_height "${ARGUMENTS[@]}" --z3 --fp2bv

    SOURCE_FILE="${PROOF_DIR}/session/prior_navigation.cpp"
    PROFILE=session-startup-binary64-prior-navigation
    verify verify_session_prior_navigation --proof-unwind 320 --proof-timeout 420s --64 --tuple-node-flattener \
        -D FORMAL_ESKF_PROOF_BINARY64=1 --z3 --fp2bv --multi-property

    for ENTRY in startup_route prior_attitude prior_navigation; do
        SOURCE_FILE="${PROOF_DIR}/session/${ENTRY}.cpp"
        FRAME=0
        TIMEOUT=240s
        [[ "${ENTRY}" != prior_navigation ]] || TIMEOUT=420s
        for GROUP in metadata navigation inertial aiding diagnostics imu-history output-history observation-history; do
            FRAME=$((FRAME + 1))
            PROFILE="session-startup-binary64-${ENTRY//_/-}-${GROUP}-frame"
            verify "verify_session_${ENTRY}" --proof-memory 6g --proof-unwind 460 --proof-timeout "${TIMEOUT}" \
                --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --multi-property --z3 --fp2bv \
                -D "FORMAL_ESKF_PROOF_STARTUP_FRAME=${FRAME}"
        done
    done

    SOURCE_FILE="${PROOF_DIR}/initialization/arithmetic.cpp"
    for ENTRY in rotation product; do
        PROFILE="session-startup-binary64-tilt-${ENTRY}"
        verify "verify_startup_${ENTRY}" "${ARGUMENTS[@]}" --multi-property --cvc5
    done
}

run_bias_stability_suite()
{
    local ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}")
    local BINARY64 ENTRY NORM_CONTRACT
    local -a ENCODING
    local ARGUMENTS=(--proof-memory 6g --proof-unwind 16 --proof-timeout 240s --64
                     --array-flattener --tuple-node-flattener --z3)
    SOURCE_FILE="${PROOF_DIR}/bias_stability.cpp"
    for BINARY64 in 0 1; do
        for ENTRY in reset pause read library norm update; do
            NORM_CONTRACT=0
            [[ "${ENTRY}" != update ]] || NORM_CONTRACT=1
            PROFILE="bias-stability-binary$((32 + 32 * BINARY64))-${ENTRY}"
            ENCODING=(--fp2bv --multi-property)
            # Native IEEE terms preserve congruence before bit blasting the
            # duplicate reduction; the domain and assertions are unchanged.
            [[ "${ENTRY}" != norm ]] || ENCODING=(--multi-property)
            verify "verify_bias_stability_${ENTRY}" "${ARGUMENTS[@]}" "${ENCODING[@]}" \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_BIAS_NORM_CONTRACT=${NORM_CONTRACT}"
        done
    done

    for ENTRY in stability handoff; do
        SOURCE_FILE="${PROOF_DIR}/session/bias_${ENTRY}.cpp"
        PROFILE="bias-stability-binary64-session-${ENTRY}"
        verify "verify_session_bias_${ENTRY}" --proof-memory 6g --proof-unwind 230 --proof-timeout 240s --64 \
            --array-flattener --tuple-node-flattener --z3 --fp2bv --multi-property \
            -D FORMAL_ESKF_PROOF_BINARY64=1
    done
}

run_session_transitions_suite()
{
    local -a ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}")
    local -a COMMON=(--proof-unwind 17 --proof-timeout 180s --64 --array-flattener --tuple-node-flattener)
    local -a OPTIONS=("${COMMON[@]}" --z3 --fp2bv -D FORMAL_ESKF_PROOF_BINARY64=1)
    local -a BITWUZLA=("${OPTIONS[@]/--z3/--bitwuzla}")
    local -a NATIVE_FP=("${COMMON[@]}" --z3 -D FORMAL_ESKF_PROOF_BINARY64=1)
    SOURCE_FILE="${PROOF_DIR}/session/record_context.cpp"
    local BLOCK
    for BLOCK in {0..7}; do
        PROFILE="session-transitions-binary64-record-context-${BLOCK}"
        verify verify_session_record_context "${OPTIONS[@]}" -D "FORMAL_ESKF_PROOF_OBSERVATION_BLOCK=${BLOCK}"
    done
    SOURCE_FILE="${PROOF_DIR}/session/observation_clock.cpp"
    PROFILE=session-transitions-binary64-observation-period
    verify verify_session_observation_period "${OPTIONS[@]}" -D FORMAL_ESKF_PROOF_OBSERVATION_BLOCK=0
    for BLOCK in {0..7}; do
        PROFILE="session-transitions-binary64-observation-clock-${BLOCK}"
        verify verify_session_observation_clock "${BITWUZLA[@]}" -D "FORMAL_ESKF_PROOF_OBSERVATION_BLOCK=${BLOCK}"
    done
    SOURCE_FILE="${PROOF_DIR}/session/receivers.cpp"
    PROFILE=session-transitions-binary64-receive-gnss
    verify verify_session_receive_gnss "${OPTIONS[@]}"
    PROFILE=session-transitions-binary64-receive-magnetic
    verify verify_session_receive_magnetic "${OPTIONS[@]}"
    PROFILE=session-transitions-binary64-receive-barometer
    verify verify_session_receive_barometer "${OPTIONS[@]}"
    PROFILE=session-transitions-binary64-receive-pressure
    verify verify_session_receive_pressure "${OPTIONS[@]}"
    PROFILE=session-transitions-binary64-barometer-disabled
    verify verify_session_barometer_disabled "${OPTIONS[@]}"
    SOURCE_FILE="${PROOF_DIR}/session/fast_route.cpp"
    PROFILE=session-transitions-binary64-fast-route
    verify verify_session_fast_route "${BITWUZLA[@]}"
    SOURCE_FILE="${PROOF_DIR}/session/inertial.cpp"
    PROFILE=session-transitions-binary64-direct-bias
    verify verify_session_direct_bias "${BITWUZLA[@]}"
    PROFILE=session-transitions-binary64-integrated-bias
    verify verify_session_integrated_bias "${BITWUZLA[@]}"
    PROFILE=session-transitions-binary64-direct-vertical
    verify verify_session_direct_vertical "${BITWUZLA[@]}"
    PROFILE=session-transitions-binary64-integrated-vertical
    verify verify_session_integrated_vertical "${BITWUZLA[@]}"
    SOURCE_FILE="${PROOF_DIR}/session/lever_arm.cpp"
    PROFILE=session-transitions-binary64-position-arm
    verify verify_session_position_arm "${NATIVE_FP[@]}"
    PROFILE=session-transitions-binary64-velocity-arm
    verify verify_session_velocity_arm "${NATIVE_FP[@]}"
    SOURCE_FILE="${PROOF_DIR}/session/projection.cpp"
    PROFILE=session-transitions-binary64-spherical-origin
    verify verify_session_spherical_origin "${NATIVE_FP[@]}"
    PROFILE=session-transitions-binary64-spherical-project
    verify verify_session_spherical_project "${NATIVE_FP[@]}"
    SOURCE_FILE="${PROOF_DIR}/session/continuity_basis.cpp"
    PROFILE=session-transitions-binary64-continuity-basis
    verify verify_session_continuity_basis --proof-unwind 320 --proof-timeout 180s --64 --array-flattener \
        --tuple-node-flattener --z3 --fp2bv -D FORMAL_ESKF_PROOF_BINARY64=1
    SOURCE_FILE="${PROOF_DIR}/session/validity.cpp"
    PROFILE=session-transitions-binary64-output-validity
    verify verify_session_output_validity "${OPTIONS[@]}"
    SOURCE_FILE="${PROOF_DIR}/session/publication.cpp"
    PROFILE=session-transitions-binary64-publication
    verify verify_session_publication "${OPTIONS[@]}"
    # The accumulated history and predictor share a 32-slot physical bound.
    local -a HISTORY=(--proof-unwind 34 --proof-timeout 180s --64 --array-flattener --tuple-node-flattener)
    local -a ACCUMULATED=("${HISTORY[@]}" --z3 -D FORMAL_ESKF_PROOF_BINARY64=1)
    local -a SCAN=("${HISTORY[@]}" --bitwuzla --fp2bv -D FORMAL_ESKF_PROOF_BINARY64=1)
    SOURCE_FILE="${PROOF_DIR}/session/aggregate_storage.cpp"
    PROFILE=session-transitions-binary64-aggregate-views
    verify verify_session_aggregate_views "${OPTIONS[@]}" -D FORMAL_ESKF_PROOF_SLOT_PROJECTION=0
    PROFILE=session-transitions-binary64-aggregate-alias
    verify verify_session_aggregate_alias "${OPTIONS[@]}" -D FORMAL_ESKF_PROOF_SLOT_PROJECTION=0
    PROFILE=session-transitions-binary64-integrated-alias
    verify verify_session_integrated_alias "${OPTIONS[@]}" -D FORMAL_ESKF_PROOF_SLOT_PROJECTION=0
    PROFILE=session-transitions-binary64-aggregate-storage
    verify verify_session_aggregate_storage "${OPTIONS[@]}" -D FORMAL_ESKF_PROOF_SLOT_PROJECTION=1
    PROFILE=session-transitions-binary64-integrated-storage
    verify verify_session_integrated_storage "${OPTIONS[@]}" -D FORMAL_ESKF_PROOF_SLOT_PROJECTION=1
    SOURCE_FILE="${PROOF_DIR}/session/accumulated_setup.cpp"
    PROFILE=session-transitions-binary64-aggregate-setup
    verify verify_session_aggregate_setup "${ACCUMULATED[@]}"
    PROFILE=session-transitions-binary64-aggregate-configuration
    verify verify_session_aggregate_configuration "${ACCUMULATED[@]}"
    PROFILE=session-transitions-binary64-aggregate-seed
    verify verify_session_aggregate_seed "${ACCUMULATED[@]}"
    PROFILE=session-transitions-binary64-aggregate-reset
    verify verify_session_aggregate_reset "${ACCUMULATED[@]}"
    SOURCE_FILE="${PROOF_DIR}/session/aggregate_push.cpp"
    PROFILE=session-transitions-binary64-aggregate-push
    verify verify_session_aggregate_push "${ACCUMULATED[@]}"
    SOURCE_FILE="${PROOF_DIR}/session/integrated_advance.cpp"
    PROFILE=session-transitions-binary64-integrated-advance
    verify verify_session_integrated_advance "${ACCUMULATED[@]}"
    SOURCE_FILE="${PROOF_DIR}/session/aggregate_cursor.cpp"
    PROFILE=session-transitions-binary64-aggregate-cursor
    verify verify_session_aggregate_cursor "${SCAN[@]}"
    PROFILE=session-transitions-binary64-aggregate-delayed
    verify verify_session_aggregate_delayed "${SCAN[@]}"
    PROFILE=session-transitions-binary64-integrated-delayed
    verify verify_session_integrated_delayed "${SCAN[@]}"
    PROFILE=session-transitions-binary64-integrated-order
    verify verify_session_integrated_order "${SCAN[@]}"
    SOURCE_FILE="${PROOF_DIR}/session/integrated_predict.cpp"
    PROFILE=session-transitions-binary64-integrated-predict
    verify verify_session_integrated_predict "${SCAN[@]}" --multi-property
}

run_session_handoff_suite()
{
    local ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}")
    local OLDEST
    SOURCE_FILE="${PROOF_DIR}/session/imu_handoff.cpp"
    for ((OLDEST = 0; OLDEST < 64; ++OLDEST)); do
        PROFILE="session-handoff-binary64-oldest-${OLDEST}"
        verify verify_session_imu_handoff --proof-memory 6g --proof-unwind 70 --proof-timeout 120s --64 \
            -D FORMAL_ESKF_PROOF_BINARY64=1 --z3 --fp2bv --tuple-node-flattener --array-flattener \
            -D "FORMAL_ESKF_PROOF_OLDEST=${OLDEST}"
    done
}

run_session_origin_suite()
{
    local ESBMC_ARGUMENTS=(-I "${REPO_DIR}/output/esbmc/attachment-steps" -I "${PROOF_DIR}"
                           "${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}")
    local KIND ENTRY PART FRAME UNWIND SUFFIX GROUP TIME_LIMIT
    local -a CHECKPOINT_ARGUMENTS CHECKPOINT_IDS
    local -a PROPERTY_ARGUMENTS SOLVER_ARGUMENTS BOUND_ARGUMENTS
    for FRAME in {0..8}; do
        UNWIND=330
        # The complete navigation projection has 393 scalar fields.
        if [[ "${FRAME}" == 2 ]]; then UNWIND=400; fi
        # Diagnostics retain 452 ordinal fields, including source receipt epochs.
        if [[ "${FRAME}" == 5 ]]; then UNWIND=460; fi
        SUFFIX="-frame-${FRAME}"
        if [[ "${FRAME}" == 0 ]]; then SUFFIX=''; fi
        for KIND in selection rebase attachment-prepare attachment-publish; do
            ENTRY="${KIND%%-*}"
            SOURCE_FILE="${PROOF_DIR}/session/origin_${ENTRY}.cpp"
            PROFILE="session-origin-binary64-${KIND}${SUFFIX}"
            PROPERTY_ARGUMENTS=(--multi-property)
            SOLVER_ARGUMENTS=(--bitwuzla)
            BOUND_ARGUMENTS=()
            TIME_LIMIT=240s
            if [[ "${KIND}" == attachment-* ]]; then
                # Matrix arithmetic has its own source producer. Share the
                # remaining complete safety/publication conjunction instead of
                # repeating its encoding for each memory-safety assertion.
                PROPERTY_ARGUMENTS=()
                TIME_LIMIT=600s
                BOUND_ARGUMENTS=(--proof-zero-unwind 226)
                if [[ "${FRAME}" == 0 || "${FRAME}" == 8 ]]; then UNWIND=24; fi
                if [[ "${KIND}" == attachment-publish && "${FRAME}" != 0 ]]; then
                    BOUND_ARGUMENTS+=(--proof-event-unwind 4)
                fi
            fi
            CHECKPOINT_IDS=(-1)
            if [[ "${KIND}" == attachment-* ]]; then
                CHECKPOINT_IDS=(-2)
                PART=1
                [[ "${KIND}" != attachment-publish ]] || PART=2
                if [[ "${FRAME}" == 0 ]]; then
                    if [[ "${PART}" == 1 ]]; then CHECKPOINT_IDS=({0..11}); else CHECKPOINT_IDS=({12..19}); fi
                fi
            fi
            for GROUP in "${CHECKPOINT_IDS[@]}"; do
                CHECKPOINT_ARGUMENTS=()
                PROFILE="session-origin-binary64-${KIND}${SUFFIX}"
                if [[ "${KIND}" == attachment-* ]]; then
                    [[ "${FRAME}" != 0 ]] || PROFILE+="-checkpoint-${GROUP}"
                    CHECKPOINT_ARGUMENTS=(-D "FORMAL_ESKF_PROOF_ATTACHMENT_PART=${PART}"
                                          -D "FORMAL_ESKF_PROOF_ATTACHMENT_CHECKPOINT=${GROUP}")
                fi
                verify "verify_session_origin_${ENTRY}" --proof-memory 6g --proof-unwind "${UNWIND}" --proof-timeout "${TIME_LIMIT}" "${BOUND_ARGUMENTS[@]}" --64 \
                --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 "${SOLVER_ARGUMENTS[@]}" "${PROPERTY_ARGUMENTS[@]}" \
                -D "FORMAL_ESKF_PROOF_ORIGIN_FRAME=${FRAME}" -D FORMAL_ESKF_PROOF_COVARIANCE_WITNESS=1 "${CHECKPOINT_ARGUMENTS[@]}"
            done
        done
    done
    SOURCE_FILE="${PROOF_DIR}/session/origin_product.cpp"
    PROFILE=session-origin-binary64-matrix-product
    verify verify_origin_product --proof-memory 6g --proof-unwind 10 --proof-timeout 120s --64 \
        --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --bitwuzla --multi-property
    SOURCE_FILE="${PROOF_DIR}/session/origin_observers.cpp"
    PROFILE=session-origin-binary64-observers
    verify verify_origin_observers --proof-memory 6g --proof-unwind 330 --proof-timeout 240s --64 \
        --tuple-node-flattener --array-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --z3
    PROFILE=session-origin-binary64-observer-witness
    verify verify_origin_witness --proof-memory 6g --proof-unwind 330 --proof-timeout 240s --64 \
        --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --bitwuzla --multi-property \
        -D FORMAL_ESKF_PROOF_COVARIANCE_WITNESS=1
}

run_session_frames_suite()
{
    local ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}")
    local ARGUMENTS=(--proof-memory 6g --proof-unwind 330 --proof-timeout 240s --64
                     --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --bitwuzla --multi-property)
    SOURCE_FILE="${PROOF_DIR}/session/navigation_initialize.cpp"
    PROFILE=session-frames-binary64-navigation-initialize
    verify verify_navigation_initialize "${ARGUMENTS[@]}"
    SOURCE_FILE="${PROOF_DIR}/session/navigation_commit.cpp"
    PROFILE=session-frames-binary64-navigation-commit
    verify verify_navigation_commit "${ARGUMENTS[@]}"
    SOURCE_FILE="${PROOF_DIR}/session/navigation_prepare.cpp"
    PROFILE=session-frames-binary64-navigation-prepare
    verify verify_navigation_prepare "${ARGUMENTS[@]}"
    SOURCE_FILE="${PROOF_DIR}/session/navigation_geometry.cpp"
    PROFILE=session-frames-binary64-navigation-geographic
    verify verify_navigation_geographic "${ARGUMENTS[@]}"
    SOURCE_FILE="${PROOF_DIR}/session/navigation_geometry.cpp"
    PROFILE=session-frames-binary64-navigation-directions
    verify verify_navigation_directions "${ARGUMENTS[@]/--bitwuzla/--z3}"
    SOURCE_FILE="${PROOF_DIR}/session/navigation_attachment.cpp"
    PROFILE=session-frames-binary64-navigation-attachment
    # Native floating-point terms preserve congruence across the optional axes branch.
    verify verify_navigation_attachment "${ARGUMENTS[@]/--bitwuzla/--z3}"
    SOURCE_FILE="${PROOF_DIR}/session/geographic_construction.cpp"
    PROFILE=session-frames-binary64-geographic-construction
    verify verify_session_geographic_construction "${ARGUMENTS[@]}"
    SOURCE_FILE="${PROOF_DIR}/session/height_datum_update.cpp"
    PROFILE=session-frames-binary64-height-datum-update
    verify verify_session_height_datum_update "${ARGUMENTS[@]}"
    SOURCE_FILE="${PROOF_DIR}/session/gnss_frame.cpp"
    PROFILE=session-frames-binary64-gnss-frame
    verify verify_session_gnss_frame "${ARGUMENTS[@]}"
    SOURCE_FILE="${PROOF_DIR}/session/frame_admission.cpp"
    PROFILE=session-frames-binary64-frame-admission
    verify verify_session_frame_admission "${ARGUMENTS[@]}"
    SOURCE_FILE="${PROOF_DIR}/session/frame_angle.cpp"
    PROFILE=session-frames-binary64-frame-angle
    verify verify_session_frame_angle "${ARGUMENTS[@]}"
    SOURCE_FILE="${PROOF_DIR}/session/frame_angle.cpp"
    PROFILE=session-frames-binary64-output-frame-supported
    verify verify_session_output_frame_supported "${ARGUMENTS[@]}"
    local MODE BLOCK
    SOURCE_FILE="${PROOF_DIR}/session/navigation_variance.cpp"
    for MODE in 0 1; do
        for ((BLOCK = 0; BLOCK <= 12; ++BLOCK)); do
            PROFILE="session-frames-binary64-navigation-variance-${MODE}-block-${BLOCK}"
            verify verify_session_navigation_variance "${ARGUMENTS[@]/--bitwuzla/--z3}" -D "FORMAL_ESKF_PROOF_VARIANCE_FRAME=${MODE}" -D "FORMAL_ESKF_PROOF_VARIANCE_BLOCK=${BLOCK}"
        done
    done
    SOURCE_FILE="${PROOF_DIR}/session/frame_lookup.cpp"
    for MODE in 0 1 2; do
        PROFILE="session-frames-binary64-frame-lookup-${MODE}"
        verify verify_session_frame_lookup "${ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_FRAME_LOOKUP=${MODE}"
    done
    SOURCE_FILE="${PROOF_DIR}/session/body_geometry.cpp"
    PROFILE=session-frames-binary64-body-geometry
    verify verify_session_body_geometry "${ARGUMENTS[@]}"
    SOURCE_FILE="${PROOF_DIR}/session/geographic_output.cpp"
    PROFILE=session-frames-binary64-geographic-output
    verify verify_session_geographic_output "${ARGUMENTS[@]}"
    SOURCE_FILE="${PROOF_DIR}/session/frame_publication.cpp"
    for MODE in 0 1 2; do
        PROFILE="session-frames-binary64-frame-publication-${MODE}"
        verify verify_session_frame_publication "${ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_FRAME_PUBLICATION=${MODE}"
    done
}

run_session_geography_suite()
{
    run_frame_helpers_suite 1
    run_height_datum_suite 1
    local ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}" -D FORMAL_ESKF_PROOF_SESSION_GEOGRAPHY=1)
    local ARGUMENTS=(--proof-unwind 14 --proof-timeout 300s --proof-memory 1500m --64
                    -D FORMAL_ESKF_PROOF_BINARY64=1 --z3 --array-flattener --tuple-sym-flattener --multi-property)
    local KIND REVERSE ALIAS
    SOURCE_FILE="${PROOF_DIR}/geodesy.cpp"
    for KIND in initialization rotation; do
        PROFILE="session-geodesy-binary64-${KIND}"
        verify "verify_ned_${KIND}" "${ARGUMENTS[@]}"
    done
    for REVERSE in 0 1; do
        for ALIAS in 0 1; do
            PROFILE="session-geodesy-binary64-position-reverse${REVERSE}-alias${ALIAS}"
            verify verify_ned_position "${ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_REVERSE=${REVERSE}" -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}"
        done
    done
}

run_session_coordinate_suite()
{
    local ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}")
    local ARGUMENTS=(--proof-memory 6g --proof-unwind 330 --proof-timeout 240s --64
                     --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --bitwuzla --multi-property)
    SOURCE_FILE="${PROOF_DIR}/session/coordinate_participants.cpp"
    PROFILE=session-coordinate-binary64-tilt
    verify verify_coordinate_tilt "${ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_COORDINATE_PARTICIPANT=0
    PROFILE=session-coordinate-binary64-heading
    verify verify_coordinate_heading "${ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_COORDINATE_PARTICIPANT=1
    SOURCE_FILE="${PROOF_DIR}/session/origin_candidate.cpp"
    PROFILE=session-coordinate-binary64-origin-candidate
    verify verify_origin_candidate "${ARGUMENTS[@]}"
    SOURCE_FILE="${PROOF_DIR}/session/height_reference.cpp"
    PROFILE=session-coordinate-binary64-height-reference
    verify verify_coordinate_height_reference --proof-memory 6g --proof-unwind 16 --proof-timeout 240s --64 \
        --tuple-node-flattener --array-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --z3
}

run_session_feedback_suite()
{
    local ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}")
    local ARGUMENTS=(--proof-memory 6g --proof-unwind 230 --proof-timeout 240s --64
                     --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --bitwuzla --multi-property)
    local GROUP KIND ENTRY MODE MASK STOP CALLS RANK ALIAS
    SOURCE_FILE="${PROOF_DIR}/session/guard_apply.cpp"
    for ALIAS in 0 1; do
        PROFILE="session-feedback-binary64-guard-apply-alias${ALIAS}"
        verify verify_continuity_guard_apply "${ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_GUARD_ALIAS=${ALIAS}"
    done
    SOURCE_FILE="${PROOF_DIR}/session/guard_input.cpp"
    PROFILE=session-feedback-binary64-guard-input
    verify verify_continuity_guard_input "${ARGUMENTS[@]}"
    SOURCE_FILE="${PROOF_DIR}/session/guard_callers.cpp"
    for MODE in 0 1; do
        for ALIAS in 0 1; do
            PROFILE="session-feedback-binary64-guard-${MODE}-alias${ALIAS}"
            verify verify_continuity_guard_caller "${ARGUMENTS[@]}" \
                -D "FORMAL_ESKF_PROOF_GUARD_HEADING=${MODE}" -D "FORMAL_ESKF_PROOF_GUARD_ALIAS=${ALIAS}"
        done
    done
    SOURCE_FILE="${PROOF_DIR}/session/covariance_witness.cpp"
    PROFILE=session-feedback-binary64-covariance-witness
    verify verify_covariance_witness "${ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_COVARIANCE_WITNESS=1
    SOURCE_FILE="${PROOF_DIR}/session/reset_report.cpp"
    for GROUP in 0 1 2 3 4; do
        PROFILE="session-feedback-binary64-reset-report-${GROUP}"
        verify verify_session_reset_report "${ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_RESET_GROUP=${GROUP}"
    done
    for KIND in bias_permissions reset_output capabilities output_report limit_velocity continuity_protocol continuity_heading heading_reset continuity_translation; do
        SOURCE_FILE="${PROOF_DIR}/session/${KIND}.cpp"
        PROFILE="session-feedback-binary64-${KIND//_/-}"
        case "${KIND}" in
            reset_output) ENTRY=verify_session_output_reset ;;
            heading_reset) ENTRY=verify_session_heading_reset ;;
            continuity_protocol) ENTRY=verify_session_continuity ;;
            continuity_heading|continuity_translation) ENTRY="verify_${KIND}" ;;
            *) ENTRY="verify_session_${KIND}" ;;
        esac
        if [[ "${KIND}" == continuity_protocol ]]; then
            # Keep the ordered IEEE expressions as native FP terms for congruence.
            # Same domains, assertions and resource limits as the other owners.
            verify "${ENTRY}" "${ARGUMENTS[@]/--bitwuzla/--z3}"
        elif [[ "${KIND}" == heading_reset ]]; then
            # This caller observes only output metadata/current state. History
            # access is rejected; actual history operations have separate proofs.
            verify "${ENTRY}" "${ARGUMENTS[@]/--bitwuzla/--z3}" \
                -D FORMAL_ESKF_PROOF_COVARIANCE_WITNESS=1 -D FORMAL_ESKF_PROOF_STARTUP_ARRAY=1
        elif [[ "${KIND}" == continuity_translation ]]; then
            # Source/oracle loops visit six axes/directions or three coefficients.
            # Covariance witness reads are recursive; unwinding assertions stay enabled.
            # Only the backend zero initializer needs 225 cells plus termination.
            # One conjunction avoids repeating solver setup for each retained
            # safety assertion. No assertion or input partition is removed.
            local TRANSLATION_ARGS=(--proof-memory 6g --proof-unwind 7 --proof-timeout 240s --64
                                     --tuple-node-flattener --array-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --z3)
            PROFILE=session-feedback-binary64-translation-next-direction
            verify verify_translation_next_direction --proof-zero-unwind 226 "${TRANSLATION_ARGS[@]}" \
                -D FORMAL_ESKF_PROOF_COVARIANCE_WITNESS=1
            local BASE_ARGUMENTS=("${ESBMC_ARGUMENTS[@]}")
            ESBMC_ARGUMENTS=(-I "${REPO_DIR}/output/esbmc/continuity-steps" -I "${PROOF_DIR}" "${BASE_ARGUMENTS[@]}")
            PROFILE=session-feedback-binary64-translation-axis
            verify verify_continuity_translation_axis --proof-zero-unwind 226 "${TRANSLATION_ARGS[@]}" \
                -D FORMAL_ESKF_PROOF_COVARIANCE_WITNESS=1 -D FORMAL_ESKF_PROOF_TRANSLATION_STEP=1
            SOURCE_FILE="${PROOF_DIR}/session/continuity_loop.cpp"
            PROFILE=session-feedback-binary64-translation-loop
            verify verify_continuity_loop --proof-zero-unwind 226 "${TRANSLATION_ARGS[@]}" \
                -D FORMAL_ESKF_PROOF_COVARIANCE_WITNESS=1
            ESBMC_ARGUMENTS=("${BASE_ARGUMENTS[@]}")
        else
            verify "${ENTRY}" "${ARGUMENTS[@]}"
        fi
    done
    SOURCE_FILE="${PROOF_DIR}/session/heading_admission.cpp"
    for MODE in 0 1 2; do
        PROFILE="session-feedback-binary64-heading-admission-${MODE}"
        verify verify_session_heading_admission "${ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_HEADING_ADMISSION=${MODE}"
    done
    SOURCE_FILE="${PROOF_DIR}/session/continuity_heading.cpp"
    PROFILE=session-feedback-binary64-continuity-begin
    verify verify_continuity_begin "${ARGUMENTS[@]}"
    SOURCE_FILE="${PROOF_DIR}/session/continuity_subspace.cpp"
    # These leaf owners have at most three directions and two passes. Keep
    # unwinding assertions; 32 also covers the shared fixed-size initialization.
    local SUBSPACE_ARGUMENTS=("${ARGUMENTS[@]/230/32}")
    local LEAF_ARGUMENTS=("${ARGUMENTS[@]/230/4}")
    SOURCE_FILE="${PROOF_DIR}/session/continuity_norm.cpp"
    PROFILE=session-feedback-binary64-continuity-norm
    verify verify_continuity_norm --proof-zero-unwind 226 "${LEAF_ARGUMENTS[@]/--bitwuzla/--z3}"
    SOURCE_FILE="${PROOF_DIR}/session/continuity_subspace.cpp"
    PROFILE=session-feedback-binary64-subspace-relation
    verify verify_continuity_subspace_relation --proof-zero-unwind 226 "${LEAF_ARGUMENTS[@]/--bitwuzla/--z3}"
    for KIND in affected include; do
        PROFILE="session-feedback-binary64-subspace-${KIND}"
        if [[ "${KIND}" == include ]]; then
            for ((RANK = 0; RANK <= 3; ++RANK)); do
                PROFILE="session-feedback-binary64-subspace-include-rank${RANK}"
                verify "verify_continuity_subspace_${KIND}" --proof-zero-unwind 226 "${LEAF_ARGUMENTS[@]/--bitwuzla/--z3}" \
                    -D "FORMAL_ESKF_PROOF_SUBSPACE_RANK=${RANK}"
            done
        else
            verify "verify_continuity_subspace_${KIND}" "${SUBSPACE_ARGUMENTS[@]/--bitwuzla/--z3}"
        fi
    done
    SOURCE_FILE="${PROOF_DIR}/session/continuity_transform.cpp"
    PROFILE=session-feedback-binary64-subspace-transform
    # Rank is at most three. Larger initialization loops use the source-derived
    # override; every production/oracle loop retains its unwinding assertion.
    verify verify_continuity_subspace_transform --proof-zero-unwind 226 "${LEAF_ARGUMENTS[@]/--bitwuzla/--z3}"
    SOURCE_FILE="${PROOF_DIR}/session/continuity_recovery.cpp"
    for MODE in 0 1 2 3; do
        PROFILE="session-feedback-binary64-continuity-recovery-${MODE}"
        if [[ "${MODE}" == 3 ]]; then
            local RECOVERY_ARGS=(--proof-memory 6g --proof-unwind 8 --proof-timeout 240s --64
                                 --tuple-node-flattener --array-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --z3 --fp2bv)
            for ((MASK = 0; MASK < 8; ++MASK)); do
                CALLS=$((2 * ((MASK & 1) + ((MASK >> 1) & 1) + ((MASK >> 2) & 1))))
                for ((STOP = 0; STOP <= CALLS; ++STOP)); do
                    PROFILE="session-feedback-binary64-continuity-recovery-3-mask${MASK}-stop${STOP}"
                    verify verify_continuity_recovery --proof-zero-unwind 226 "${RECOVERY_ARGS[@]}" \
                        -D FORMAL_ESKF_PROOF_CONTINUITY_RECOVERY=3 -D "FORMAL_ESKF_PROOF_RECOVERY_MASK=${MASK}" \
                        -D "FORMAL_ESKF_PROOF_RECOVERY_STOP=${STOP}"
                done
            done
        else
            verify verify_continuity_recovery "${ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_CONTINUITY_RECOVERY=${MODE}"
        fi
    done
}

run_session_prediction_suite()
{
    local ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}")
    local BASE_ARGUMENTS=("${ESBMC_ARGUMENTS[@]}")
    ESBMC_ARGUMENTS=(-I "${REPO_DIR}/output/esbmc/prediction-steps/include" "${BASE_ARGUMENTS[@]}")
    local PHASE STOP STOPS LIMIT ROW COVARIANCE_ROWS
    SOURCE_FILE="${PROOF_DIR}/session/prediction_protocol.cpp"
    for PHASE in 0 1 2 3; do
        LIMIT=600s
        if [[ "${PHASE}" == 0 ]]; then LIMIT=240s; fi
        case "${PHASE}" in
            0) STOPS=(0) ;;
            1) STOPS=(0 1 2 3) ;;
            2) STOPS=(0 4 5 6) ;;
            3) STOPS=(0 7 8 9 10) ;;
        esac
        COVARIANCE_ROWS=(0 1 2 3 4 5 6 7 8 9 10 11 12 13 14)
        if [[ "${PHASE}" == 0 ]]; then COVARIANCE_ROWS=(15); fi
        for STOP in "${STOPS[@]}"; do
            for ROW in "${COVARIANCE_ROWS[@]}"; do
                PROFILE="session-prediction-binary64-phase-${PHASE}-stop-${STOP}-row-${ROW}"
                verify verify_session_prediction_phase --proof-memory 6g --proof-unwind 230 --proof-timeout "${LIMIT}" --64 \
                    --array-flattener --tuple-node-flattener -D FORMAL_ESKF_PROOF_PREDICTION_ARRAY=1 -D FORMAL_ESKF_PROOF_BINARY64=1 --z3 --fp2bv --multi-property \
                    -D "FORMAL_ESKF_PROOF_PREDICTION_PHASE=${PHASE}" -D "FORMAL_ESKF_PROOF_PREDICTION_STOP=${STOP}" \
                    -D "FORMAL_ESKF_PROOF_PREDICTION_ROW=${ROW}"
            done
        done
    done
    ESBMC_ARGUMENTS=("${BASE_ARGUMENTS[@]}")
    SOURCE_FILE="${PROOF_DIR}/session/input_rates.cpp"
    PROFILE=session-prediction-binary64-mean-rates
    verify verify_session_mean_rates --proof-memory 6g --proof-unwind 230 --proof-timeout 240s --64 \
        --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --multi-property --cvc5

    # Reuse the producer oracles with the exact session backend and generated
    # profile. This does not substitute a numerical E-STEP result.
    SOURCE_FILE="${PROOF_DIR}/imu_prediction.cpp"
    local KIND CALLER ENTRY
    for KIND in noise bias prediction; do
        CALLER=0
        ENTRY="verify_prediction_${KIND}"
        if [[ "${KIND}" == prediction ]]; then CALLER=1; ENTRY=verify_imu_prediction; fi
        PROFILE="session-prediction-binary64-producer-${KIND}"
        verify "${ENTRY}" --proof-memory 4g --proof-unwind 230 --proof-timeout 240s --64 \
            --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_SESSION=1 \
            -D "FORMAL_ESKF_PROOF_IMU_PREDICTION_CALLER=${CALLER}" --z3 --fp2bv --multi-property
    done
    for KIND in gnss_sample gnss_quality gnss_fusion magnetic_request magnetic_response; do
        SOURCE_FILE="${PROOF_DIR}/session/magnetic_request.cpp"
        if [[ "${KIND}" == gnss_* ]]; then SOURCE_FILE="${PROOF_DIR}/session/${KIND}.cpp"; fi
        PROFILE="session-prediction-binary64-${KIND//_/-}"
        local AIDING_SOLVER=(--z3 --fp2bv --multi-property) AIDING_UNWIND=320
        local AIDING_BOUNDS=() AIDING_TIMEOUT=240s
        if [[ "${KIND}" == gnss_fusion ]]; then
            AIDING_SOLVER=(-D FORMAL_ESKF_PROOF_COVARIANCE_WITNESS=1 --bitwuzla --multi-property)
            AIDING_UNWIND=16
            AIDING_BOUNDS=(--proof-zero-unwind 226)
            AIDING_TIMEOUT=600s
        fi
        verify "verify_session_${KIND}" --proof-memory 4g --proof-unwind "${AIDING_UNWIND}" --proof-timeout "${AIDING_TIMEOUT}" "${AIDING_BOUNDS[@]}" --64 \
            --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_STARTUP_ARRAY=1 \
            "${AIDING_SOLVER[@]}"
    done
    SOURCE_FILE="${PROOF_DIR}/step.cpp"
    local STEP_CONTRACT STEP_FRAME
    for KIND in caller nominal nominal_transaction rotation; do
        STEP_CONTRACT=0; STEP_FRAME=0
        case "${KIND}" in
            caller) ENTRY=verify_prediction_step; STEP_CONTRACT=1 ;;
            nominal) ENTRY=verify_nominal_prediction_frame; STEP_FRAME=1 ;;
            nominal_transaction) ENTRY=verify_nominal_prediction_transaction; STEP_FRAME=1 ;;
            rotation) ENTRY=verify_nominal_rotation_frame ;;
        esac
        PROFILE="session-prediction-binary64-step-${KIND//_/-}"
        verify "${ENTRY}" --proof-memory 4g --proof-unwind 230 --proof-timeout 240s --64 \
            --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_SESSION=1 \
            -D FORMAL_ESKF_PROOF_INS=1 -D FORMAL_ESKF_PROOF_STEP_ALIAS=3 \
            -D "FORMAL_ESKF_PROOF_STEP_CONTRACT=${STEP_CONTRACT}" -D "FORMAL_ESKF_PROOF_STEP_FRAME=${STEP_FRAME}" \
            --z3 --fp2bv --multi-property
    done
    # Exact 64-slot component used by the enabled 250 Hz ground-effect profile.
    # Session wiring and provider provenance retain separate caller obligations.
    SOURCE_FILE="${PROOF_DIR}/ground_effect.cpp"
    for KIND in length configuration push reset; do
        PROFILE="session-prediction-binary64-ground-${KIND}"
        local GROUND_ARRAY=(--array-flattener) GROUND_SOLVER=--z3
        # Keep symbolic indexed storage as SMT arrays for mutating operations.
        # Flattening all 64 payloads duplicates selections across every write.
        if [[ "${KIND}" == push ]]; then GROUND_ARRAY=(); fi
        if [[ "${KIND}" == push ]]; then GROUND_SOLVER=--bitwuzla; fi
        verify "verify_ground_effect_${KIND}" --proof-memory 4g --proof-unwind 70 --proof-timeout 240s --64 \
            --tuple-node-flattener "${GROUND_ARRAY[@]}" "${GROUND_SOLVER}" --multi-property
    done
    ESBMC_ARGUMENTS=(-I "${REPO_DIR}/output/esbmc/ground-steps/include" "${BASE_ARGUMENTS[@]}")
    SOURCE_FILE="${PROOF_DIR}/ground_loop.cpp"
    local GROUND_UNWIND
    for KIND in initialize count_step policy_finish ring_initialize ring_search ring_retire ring_finish ring_empty; do
        PROFILE="session-prediction-binary64-ground-${KIND//_/-}"
        GROUND_UNWIND=70
        # Empty history enters neither loop; retain the unwinding assertions.
        if [[ "${KIND}" == ring_empty ]]; then GROUND_UNWIND=1; fi
        verify "verify_ground_${KIND}" --proof-memory 4g --proof-unwind "${GROUND_UNWIND}" --proof-timeout 120s --64 \
            --tuple-node-flattener --array-flattener --bitwuzla --multi-property
    done
    ESBMC_ARGUMENTS=("${BASE_ARGUMENTS[@]}")
    SOURCE_FILE="${PROOF_DIR}/session/gnss_availability.cpp"
    local GROUP ORDER
    for GROUP in 0 1 2; do
        for ORDER in 0 1; do
            if [[ "${GROUP}" == 0 && "${ORDER}" == 1 ]]; then continue; fi
            PROFILE="session-prediction-binary64-gnss-availability-group${GROUP}-order${ORDER}"
            verify verify_session_gnss_availability --proof-memory 4g --proof-unwind 320 --proof-timeout 240s --64 \
                --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_STARTUP_ARRAY=1 \
                -D "FORMAL_ESKF_PROOF_GNSS_GROUP=${GROUP}" -D "FORMAL_ESKF_PROOF_GNSS_ORDER=${ORDER}" \
                --z3 --fp2bv --multi-property
        done
    done
    SOURCE_FILE="${PROOF_DIR}/session/magnetic_selection.cpp"
    for KIND in conditions consumption begin; do
        PROFILE="session-prediction-binary64-magnetic-${KIND}"
        verify "verify_session_magnetic_${KIND}" --proof-memory 4g --proof-unwind 320 --proof-timeout 240s --64 \
            --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_STARTUP_ARRAY=1 \
            --z3 --fp2bv --multi-property
    done
    SOURCE_FILE="${PROOF_DIR}/session/magnetic_completion.cpp"
    PROFILE=session-prediction-binary64-magnetic-completion
    verify verify_session_magnetic_completion --proof-memory 4g --proof-unwind 16 --proof-timeout 240s --proof-zero-unwind 226 --64 \
        --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_STARTUP_ARRAY=1 \
        -D FORMAL_ESKF_PROOF_COVARIANCE_WITNESS=1 --z3 --fp2bv --multi-property
    local ENABLED EVENT_COUNT
    SOURCE_FILE="${PROOF_DIR}/session/ground_effect.cpp"
    for ENABLED in 0 1; do
        PROFILE="session-prediction-binary64-ground-wiring-${ENABLED}"
        verify verify_session_ground_effect --proof-memory 4g --proof-unwind 320 --proof-timeout 240s --64 \
            --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_STARTUP_ARRAY=1 \
            -D "FORMAL_ESKF_PROOF_GROUND_ENABLED=${ENABLED}" --z3 --fp2bv --multi-property
    done
    SOURCE_FILE="${PROOF_DIR}/session/innovation_reset.cpp"
    for EVENT_COUNT in 2 3; do
        PROFILE="session-prediction-binary64-innovation-reset-${EVENT_COUNT}"
        verify verify_session_innovation_reset --proof-memory 4g --proof-unwind 8 --proof-timeout 120s --64 \
            --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_STARTUP_ARRAY=1 \
            -D "FORMAL_ESKF_PROOF_EVENT_COUNT=${EVENT_COUNT}" --z3 --fp2bv --multi-property
    done
    SOURCE_FILE="${PROOF_DIR}/session/gravity_fusion.cpp"
    PROFILE=session-prediction-binary64-gravity-fusion
    verify verify_session_gravity_fusion --proof-memory 4g --proof-unwind 320 --proof-timeout 240s --64 \
        --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_STARTUP_ARRAY=1 \
        -D FORMAL_ESKF_PROOF_GRAVITY_WEIGHT_CONTRACT=1 --z3 --fp2bv --multi-property
    PROFILE=session-prediction-binary64-gravity-weight
    verify verify_session_gravity_weight --proof-memory 4g --proof-unwind 8 --proof-timeout 120s --64 \
        --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_STARTUP_ARRAY=1 \
        --z3 --multi-property

    SOURCE_FILE="${PROOF_DIR}/session/magnetic_preparation.cpp"
    PROFILE=session-prediction-binary64-magnetic-preparation
    verify verify_session_magnetic_preparation --proof-memory 4g --proof-unwind 320 --proof-timeout 240s --64 \
        --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_STARTUP_ARRAY=1 \
        --z3 --fp2bv --multi-property

    SOURCE_FILE="${PROOF_DIR}/session/magnetic_fusion.cpp"
    PROFILE=session-prediction-binary64-magnetic-fusion
    verify verify_session_magnetic_fusion --proof-memory 4g --proof-unwind 320 --proof-timeout 240s --64 \
        --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_STARTUP_ARRAY=1 \
        --z3 --fp2bv --multi-property

    local ALIAS
    SOURCE_FILE="${PROOF_DIR}/covariance_prediction.cpp"
    for ALIAS in 0 1; do
        PROFILE="session-prediction-binary64-covariance-caller-${ALIAS}"
        verify verify_predict_covariance --proof-memory 4g --proof-unwind 226 --proof-timeout 300s --64 \
            --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_SESSION=1 \
            -D FORMAL_ESKF_PROOF_INS=1 -D FORMAL_ESKF_PROOF_PCOV_CONTRACT=1 -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}" \
            --z3 --fp2bv --multi-property
    done
    SOURCE_FILE="${PROOF_DIR}/covariance_generated.cpp"
    PROFILE=session-prediction-binary64-covariance-kernel
    # As in pcov-generated, one query shares the DAG across all mirror claims.
    verify verify_generated_covariance --proof-memory 4g --proof-unwind 226 --proof-timeout 300s --64 \
        --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_SESSION=1 \
        --z3 --fp2bv
    for ALIAS in 0 1; do
        PROFILE="session-prediction-binary64-covariance-publisher-${ALIAS}"
        verify verify_publish_covariance --proof-memory 4g --proof-unwind 226 --proof-timeout 300s --64 \
            --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_SESSION=1 \
            -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}" --z3 --fp2bv --multi-property
    done

    SOURCE_FILE="${PROOF_DIR}/session/gnss_health.cpp"
    PROFILE=session-prediction-binary64-gnss-health
    verify verify_session_gnss_health --proof-memory 4g --proof-unwind 320 --proof-timeout 240s --64 \
        --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_STARTUP_ARRAY=1 \
        --z3 --fp2bv --multi-property
    ESBMC_ARGUMENTS=(-I "${REPO_DIR}/output/esbmc/navigation-library/include" "${BASE_ARGUMENTS[@]}")
    SOURCE_FILE="${PROOF_DIR}/session/gnss_observation.cpp"
    PROFILE=session-prediction-binary64-square
    verify verify_session_square --proof-memory 4g --proof-unwind 8 --proof-timeout 120s --64 \
        --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_STARTUP_ARRAY=1 \
        --z3 --fp2bv --multi-property
    PROFILE=session-prediction-binary64-gnss-observation
    verify verify_session_gnss_observation --proof-memory 4g --proof-unwind 320 --proof-timeout 240s --64 \
        --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_STARTUP_ARRAY=1 \
        -D FORMAL_ESKF_PROOF_SQUARE_CONTRACT=1 -D FORMAL_ESKF_PROOF_OFFSET_CONTRACT=1 --bitwuzla --multi-property
    local OFFSET_ROW
    for OFFSET_ROW in 0 1 2; do
        PROFILE="session-prediction-binary64-rotated-offset-${OFFSET_ROW}"
        verify verify_session_rotated_offset --proof-memory 4g --proof-unwind 8 --proof-timeout 120s --64 \
            --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_STARTUP_ARRAY=1 \
            -D "FORMAL_ESKF_PROOF_OFFSET_ROW=${OFFSET_ROW}" --z3 --multi-property
    done
    ESBMC_ARGUMENTS=("${BASE_ARGUMENTS[@]}")
    SOURCE_FILE="${PROOF_DIR}/session/covariance_witness.cpp"
    PROFILE=session-prediction-binary64-covariance-witness
    verify verify_session_covariance_witness --proof-memory 4g --proof-unwind 16 --proof-timeout 240s --64 \
        --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_STARTUP_ARRAY=1 \
        -D FORMAL_ESKF_PROOF_COVARIANCE_WITNESS=1 --z3 --fp2bv --multi-property
    SOURCE_FILE="${PROOF_DIR}/session/gnss_fusion.cpp"
    PROFILE=session-prediction-binary64-gnss-frame-relation
    verify verify_session_gnss_frame_relation --proof-memory 4g --proof-unwind 320 --proof-timeout 240s --64 \
        --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_STARTUP_ARRAY=1 \
        --z3 --fp2bv --multi-property
    SOURCE_FILE="${PROOF_DIR}/session/gnss_feedback.cpp"
    PROFILE=session-prediction-binary64-gnss-feedback
    verify verify_session_gnss_feedback --proof-memory 4g --proof-unwind 320 --proof-timeout 240s --64 \
        --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_STARTUP_ARRAY=1 \
        --z3 --fp2bv --multi-property
    for KIND in velocity position; do
        local ARITHMETIC_FLAGS=()
        ESBMC_ARGUMENTS=("${BASE_ARGUMENTS[@]}")
        if [[ "${KIND}" == position ]]; then
            ARITHMETIC_FLAGS=(-D FORMAL_ESKF_PROOF_SQUARE_CONTRACT=1 -D FORMAL_ESKF_PROOF_OFFSET_CONTRACT=1)
            ESBMC_ARGUMENTS=(-I "${REPO_DIR}/output/esbmc/navigation-library/include" "${BASE_ARGUMENTS[@]}")
        fi
        SOURCE_FILE="${PROOF_DIR}/session/gnss_${KIND}.cpp"
        PROFILE="session-prediction-binary64-gnss-${KIND}"
        verify "verify_session_gnss_${KIND}" --proof-memory 4g --proof-unwind 16 --proof-timeout 240s --proof-zero-unwind 226 --64 \
            --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_STARTUP_ARRAY=1 \
            -D FORMAL_ESKF_PROOF_COVARIANCE_WITNESS=1 "${ARITHMETIC_FLAGS[@]}" --z3 --fp2bv --multi-property
    done
    ESBMC_ARGUMENTS=(-I "${REPO_DIR}/output/esbmc/height-transaction/include" "${BASE_ARGUMENTS[@]}")
    SOURCE_FILE="${PROOF_DIR}/session/height_fusion.cpp"
    PROFILE=session-prediction-binary64-height-fusion
    verify verify_session_height_fusion --proof-memory 4g --proof-unwind 16 --proof-timeout 240s --proof-zero-unwind 226 --64 \
        --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_STARTUP_ARRAY=1 \
        -D FORMAL_ESKF_PROOF_HEIGHT_ARRAY=1 -D FORMAL_ESKF_PROOF_COVARIANCE_WITNESS=1 \
        -D FORMAL_ESKF_PROOF_SQUARE_CONTRACT=1 -D FORMAL_ESKF_PROOF_OFFSET_CONTRACT=1 --bitwuzla --multi-property

    ESBMC_ARGUMENTS=("${BASE_ARGUMENTS[@]}")
    local BOUNDARY CONTRACT
    local PRODUCER_ARGUMENTS=(--proof-memory 4g --proof-unwind 16 --proof-timeout 240s --64
                              --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1
                              -D FORMAL_ESKF_PROOF_SESSION=1 --bitwuzla --multi-property)
    SOURCE_FILE="${PROOF_DIR}/gnss_quality.cpp"
    for KIND in initialization validation health norm motion_frame motion transition; do
        BOUNDARY=0
        [[ "${KIND}" != motion_frame && "${KIND}" != motion ]] || BOUNDARY=1
        [[ "${KIND}" != transition ]] || BOUNDARY=2
        PROFILE="session-prediction-binary64-quality-${KIND//_/-}"
        verify "verify_gnss_${KIND}" "${PRODUCER_ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_GNSS_BOUNDARY=${BOUNDARY}"
    done
    SOURCE_FILE="${PROOF_DIR}/magnetometer_filter.cpp"
    for KIND in initialization update; do
        PROFILE="session-prediction-binary64-filter-${KIND}"
        verify "verify_magnetic_filter_${KIND}" "${PRODUCER_ARGUMENTS[@]}"
    done
    SOURCE_FILE="${PROOF_DIR}/magnetic_reference.cpp"
    for KIND in trig initialization validation adoption_frame coefficients update; do
        CONTRACT=0
        case "${KIND}" in
            adoption_frame) CONTRACT=1 ;;
            update) CONTRACT=2 ;;
            coefficients) CONTRACT=3 ;;
        esac
        PROFILE="session-prediction-binary64-reference-${KIND//_/-}"
        verify "verify_reference_${KIND}" "${PRODUCER_ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_MAG_REFERENCE_CONTRACT=${CONTRACT}"
    done
    SOURCE_FILE="${PROOF_DIR}/magnetic_model.cpp"
    for KIND in initialization update; do
        PROFILE="session-prediction-binary64-model-${KIND}"
        verify "verify_model_${KIND}" "${PRODUCER_ARGUMENTS[@]}"
    done
    for ALIAS in 0 1 2; do
        PROFILE="session-prediction-binary64-model-initialize-alias${ALIAS}"
        verify verify_model_initialize "${PRODUCER_ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_MODEL_LEVEL_ALIAS=${ALIAS}"
    done
    SOURCE_FILE="${PROOF_DIR}/imu_policies.cpp"
    PROFILE=session-prediction-binary64-bias-limits
    verify verify_bias_limits "${PRODUCER_ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_STATE_SIZE=15
    SOURCE_FILE="${PROOF_DIR}/accelerometer_sample.cpp"
    for KIND in initialization inverse_frame integration division; do
        CONTRACT=0
        [[ "${KIND}" != integration ]] || CONTRACT=1
        PROFILE="session-prediction-binary64-gravity-sample-${KIND//_/-}"
        verify "verify_sample_${KIND}" "${PRODUCER_ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_SAMPLE_CONTRACT=${CONTRACT}"
    done
    SOURCE_FILE="${PROOF_DIR}/accelerometer_sample_timing.cpp"
    PROFILE=session-prediction-binary64-gravity-clear
    verify verify_sample_clear "${PRODUCER_ARGUMENTS[@]}"
    SOURCE_FILE="${PROOF_DIR}/accelerometer_sample_owner.cpp"
    PROFILE=session-prediction-binary64-gravity-owner
    verify verify_sample_transition "${PRODUCER_ARGUMENTS[@]}"
    SOURCE_FILE="${PROOF_DIR}/accelerometer_runtime.cpp"
    for KIND in magnitude_initialization magnitude conditions; do
        PROFILE="session-prediction-binary64-gravity-${KIND//_/-}"
        verify "verify_accelerometer_${KIND}" "${PRODUCER_ARGUMENTS[@]}"
    done

    local MODE VALUES ENTRY
    SOURCE_FILE="${PROOF_DIR}/magnetic_field.cpp"
    for KIND in root angle validation geometry heading_error heading_value heading_range; do
        MODE=0
        ENTRY="verify_magnetic_${KIND}"
        case "${KIND}" in
            geometry) MODE=1 ;;
            heading_error) MODE=2 ;;
            heading_value) MODE=3 ;;
            heading_range) MODE=4; ENTRY=verify_magnetic_heading_value ;;
        esac
        PROFILE="session-prediction-binary64-field-${KIND//_/-}"
        verify "${ENTRY}" "${PRODUCER_ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_MAG_GEOMETRY_MODE=${MODE}"
    done
    SOURCE_FILE="${PROOF_DIR}/magnetic_check.cpp"
    PROFILE=session-prediction-binary64-field-forward
    verify verify_magnetic_forward_frame "${PRODUCER_ARGUMENTS[@]}"
    for ALIAS in 0 1 2 3; do
        for VALUES in 0 1; do
            PROFILE="session-prediction-binary64-field-check-alias${ALIAS}-values${VALUES}"
            verify verify_magnetic_check "${PRODUCER_ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_MAG_CHECK_CONTRACT=1 \
                -D "FORMAL_ESKF_PROOF_MAG_HEALTH_ALIAS=${ALIAS}" -D "FORMAL_ESKF_PROOF_MAG_CHECK_VALUES=${VALUES}"
        done
    done
    SOURCE_FILE="${PROOF_DIR}/magnetic_heading.cpp"
    for KIND in initialization norm validation acceleration; do
        PROFILE="session-prediction-binary64-heading-${KIND}"
        verify "verify_heading_${KIND}" "${PRODUCER_ARGUMENTS[@]}"
    done
    for MODE in 0 1 2; do
        PROFILE="session-prediction-binary64-heading-update-mode${MODE}"
        verify verify_heading_update "${PRODUCER_ARGUMENTS[@]}" -D FORMAL_ESKF_PROOF_HEADING_CALLER=1 \
            -D "FORMAL_ESKF_PROOF_HEADING_MODE=${MODE}"
    done

}

run_session_selection_suite()
{
    local ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}")
    local ARGUMENTS=(--proof-memory 6g --proof-unwind 17 --proof-timeout 240s --64
                     --array-flattener --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1
                     --z3 --fp2bv)
    local BASE_ARGUMENTS=("${ESBMC_ARGUMENTS[@]}")
    local SOURCE ENTRY CURSOR SLOT CAPACITY
    local -a CALLER_ARGUMENTS CONTEXT_ARGUMENTS
    local CAPACITIES=(16 64 128)
    for SOURCE in 0 1 2; do
        SOURCE_FILE="${PROOF_DIR}/session/selection_steps.cpp"
        ESBMC_ARGUMENTS=(-I "${REPO_DIR}/output/esbmc/selection-steps" "${BASE_ARGUMENTS[@]}")
        CAPACITY="${CAPACITIES[SOURCE]}"
        for ((CURSOR=0; CURSOR<CAPACITY; ++CURSOR)); do
            PROFILE="session-selection-binary64-source${SOURCE}-search-${CURSOR}"
            verify verify_session_ring_search "${ARGUMENTS[@]}" --multi-property -D "FORMAL_ESKF_PROOF_OBSERVATION_SOURCE=${SOURCE}" \
                -D "FORMAL_ESKF_PROOF_SELECTION_CURSOR=${CURSOR}"
        done
        for ((SLOT=0; SLOT<CAPACITY; ++SLOT)); do
            PROFILE="session-selection-binary64-source${SOURCE}-retirement-${SLOT}"
            verify verify_session_ring_retirement "${ARGUMENTS[@]}" --multi-property -D "FORMAL_ESKF_PROOF_OBSERVATION_SOURCE=${SOURCE}" \
                -D "FORMAL_ESKF_PROOF_SELECTION_SLOT=${SLOT}"
        done
        for ENTRY in initialize finish null; do
            PROFILE="session-selection-binary64-source${SOURCE}-${ENTRY}"
            verify "verify_session_ring_${ENTRY}" "${ARGUMENTS[@]}" --multi-property -D "FORMAL_ESKF_PROOF_OBSERVATION_SOURCE=${SOURCE}"
        done
        # Caller profiles execute the original class without added member methods.
        ESBMC_ARGUMENTS=("${BASE_ARGUMENTS[@]}")
        SOURCE_FILE="${PROOF_DIR}/session/selection_caller.cpp"
        # The standard-array model copies every slot in the producer summary.
        CALLER_ARGUMENTS=("${ARGUMENTS[@]}")
        CALLER_ARGUMENTS[3]=$((CAPACITY + 1))
        for ((SLOT=0; SLOT<128; ++SLOT)); do
            PROFILE="session-selection-binary64-source${SOURCE}-caller-${SLOT}"
            verify verify_session_selection_caller "${CALLER_ARGUMENTS[@]}" -D "FORMAL_ESKF_PROOF_OBSERVATION_SOURCE=${SOURCE}" \
                -D "FORMAL_ESKF_PROOF_SELECTION_WATCH=${SLOT}"
        done
    done
    SOURCE_FILE="${PROOF_DIR}/session/context_slot.cpp"
    PROFILE="session-selection-binary64-context-slot"
    verify verify_session_context_slot "${ARGUMENTS[@]}"
    for ENTRY in step empty caller; do
        if [[ "${ENTRY}" == caller ]]; then
            SOURCE_FILE="${PROOF_DIR}/session/context_caller.cpp"
            CONTEXT_ARGUMENTS=()
        else
            SOURCE_FILE="${PROOF_DIR}/session/context_steps.cpp"
            CONTEXT_ARGUMENTS=(-I "${REPO_DIR}/output/esbmc/selection-steps/context" -I "${PROOF_DIR}/session")
        fi
        for ((SLOT=0; SLOT<128; ++SLOT)); do
            PROFILE="session-selection-binary64-context-${ENTRY}-${SLOT}"
            verify "verify_session_context_${ENTRY}" "${ARGUMENTS[@]}" "${CONTEXT_ARGUMENTS[@]}" \
                -D "FORMAL_ESKF_PROOF_SELECTION_WATCH=${SLOT}"
        done
    done
    SOURCE_FILE="${PROOF_DIR}/session/selection_routing.cpp"
    PROFILE="session-selection-binary64-selection-routing"
    verify verify_session_selection_routing "${ARGUMENTS[@]}"
}

run_session_reporting_suite()
{
    local ENTRY BINARY64 SIZE
    SOURCE_FILE="${PROOF_DIR}/session/diagnostic_events.cpp"
    for ENTRY in evaluate reset source; do
        PROFILE="session-reporting-binary64-${ENTRY}"
        verify "verify_diagnostic_${ENTRY}" --proof-unwind 32 --proof-timeout 120s --64 --tuple-node-flattener \
            -D FORMAL_ESKF_PROOF_BINARY64=1 --z3 --fp2bv --multi-property
    done
    for BINARY64 in 0 1; do
        for SIZE in 1 2 3; do
            for ENTRY in record check; do
                PROFILE="session-reporting-binary$((32 + 32 * BINARY64))-${ENTRY}-size${SIZE}"
                verify "verify_diagnostic_${ENTRY}" --proof-unwind 32 --proof-timeout 120s --64 --tuple-node-flattener \
                    -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=${SIZE}" \
                    --z3 --fp2bv --multi-property
            done
        done
    done
    local ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}")
    SOURCE_FILE="${PROOF_DIR}/session/diagnostic_records.cpp"
    for ENTRY in gnss_epoch magnetic_epoch barometer_epoch gravity_epoch consume innovation; do
        PROFILE="session-reporting-binary64-${ENTRY//_/-}"
        verify "verify_session_reporting_${ENTRY}" --proof-unwind 460 --proof-timeout 180s --64 \
            --array-flattener --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --z3 --fp2bv --multi-property
    done
    local SOURCE DRAIN FRAME GROUP
    for GROUP in 0 1 2 3 4 5; do
        PROFILE="session-reporting-binary64-height-group${GROUP}"
        verify verify_session_reporting_height --proof-unwind 460 --proof-timeout 180s --64 \
            --array-flattener --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --z3 --fp2bv --multi-property \
            -D "FORMAL_ESKF_PROOF_REPORT_GROUP=${GROUP}"
    done
    for SOURCE in 0 1 2; do
        for ENTRY in selection admission; do
            PROFILE="session-reporting-binary64-${ENTRY}-source${SOURCE}"
            verify "verify_session_reporting_${ENTRY}" --proof-unwind 460 --proof-timeout 180s --64 \
                --array-flattener --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --z3 --fp2bv --multi-property \
                -D "FORMAL_ESKF_PROOF_REPORT_SOURCE=${SOURCE}"
        done
    done
    SOURCE_FILE="${PROOF_DIR}/session/diagnostic_snapshot.cpp"
    PROFILE=session-reporting-binary64-snapshot
    verify verify_session_reporting_snapshot --proof-unwind 4609 --proof-timeout 180s --64 \
        --array-flattener --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --z3 --fp2bv --multi-property
    SOURCE_FILE="${PROOF_DIR}/session/diagnostic_frame.cpp"
    for DRAIN in 0 1; do
        for FRAME in 0 1 2 3 4 5 6 7; do
            PROFILE="session-reporting-binary64-drain${DRAIN}-frame${FRAME}"
            verify verify_session_reporting_frame --proof-memory 6g --proof-unwind 4609 --proof-timeout 180s --64 \
                --array-flattener --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --z3 --fp2bv --multi-property \
                -D "FORMAL_ESKF_PROOF_REPORT_DRAIN=${DRAIN}" -D "FORMAL_ESKF_PROOF_REPORT_FRAME=${FRAME}" \
                -D "FORMAL_ESKF_PROOF_SETTINGS_ARRAY=$((FRAME >= 5))"
        done
    done
}

run_session_control_suite()
{
    local ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}")
    local ARGUMENTS=(--proof-unwind 230 --proof-timeout 120s --64 --tuple-node-flattener
                     -D FORMAL_ESKF_PROOF_BINARY64=1 --multi-property)
    local ENTRY FILE FRAME
    local -a SOLVER_ARGUMENTS
    for ENTRY in status timing_status recent gravity_configuration magnetic_configuration position_configuration \
        gnss_configuration configuration_view phase_guard timing_configuration imu_preflight observation_preflight \
        output_preflight height_preflight; do
        SOLVER_ARGUMENTS=(--z3 --fp2bv)
        case "${ENTRY}" in
            status|timing_status|recent) FILE=control ;;
            gravity_configuration|magnetic_configuration|position_configuration|gnss_configuration|configuration_view)
                FILE=configuration ;;
            phase_guard) FILE=phase_guards ;;
            timing_configuration) FILE=timing_configuration ;;
            *_preflight) FILE=timing_dependencies; SOLVER_ARGUMENTS=(--cvc5) ;;
        esac
        SOURCE_FILE="${PROOF_DIR}/session/${FILE}.cpp"
        PROFILE="session-control-binary64-${ENTRY//_/-}"
        verify "verify_session_${ENTRY}" "${ARGUMENTS[@]}" "${SOLVER_ARGUMENTS[@]}"
    done
    SOURCE_FILE="${PROOF_DIR}/session/settings_history.cpp"
    for ENTRY in imu output observation; do
        PROFILE="session-control-binary64-settings-${ENTRY}-history"
        SOLVER_ARGUMENTS=(--cvc5)
        if [[ "${ENTRY}" == output ]]; then
            SOLVER_ARGUMENTS=(--z3 --fp2bv --multi-property)
        fi
        verify "verify_session_settings_${ENTRY}_history" --proof-memory 6g --proof-unwind 230 --proof-timeout 180s \
            --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_SETTINGS_ARRAY=1 \
            "${SOLVER_ARGUMENTS[@]}"
    done
    SOURCE_FILE="${PROOF_DIR}/session/settings_owners.cpp"
    for ENTRY in navigation inertial aiding diagnostics; do
        PROFILE="session-control-binary64-settings-${ENTRY}-owners"
        verify "verify_session_settings_${ENTRY}_owners" --proof-memory 6g --proof-unwind 460 --proof-timeout 180s \
            --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --z3 --fp2bv --multi-property
    done
    SOURCE_FILE="${PROOF_DIR}/session/timing_owners.cpp"
    for ENTRY in metadata navigation inertial aiding diagnostics; do
        PROFILE="session-control-binary64-timing-${ENTRY}-frame"
        verify "verify_session_timing_${ENTRY}_frame" --proof-memory 6g --proof-unwind 460 --proof-timeout 240s \
            --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --z3 --fp2bv --multi-property
    done
    SOURCE_FILE="${PROOF_DIR}/session/fusion_protocol.cpp"
    PROFILE=session-control-binary64-begin-protocol
    verify verify_session_begin_protocol --proof-memory 6g --proof-unwind 230 --proof-timeout 240s \
        --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --z3 --fp2bv --multi-property
    for FRAME in 0 1; do
        PROFILE="session-control-binary64-completion-protocol-zupt${FRAME}"
        verify verify_session_completion_protocol --proof-memory 6g --proof-unwind 230 --proof-timeout 240s \
            --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D "ESKF_ZUPT=${FRAME}" \
            --z3 --fp2bv --multi-property
    done
    SOURCE_FILE="${PROOF_DIR}/session/timing_frame.cpp"
    PROFILE=session-control-binary64-timing-cold-frame
    verify verify_session_timing_cold_frame --proof-memory 6g --proof-unwind 230 --proof-timeout 240s \
        --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --cvc5
    SOURCE_FILE="${PROOF_DIR}/session/timing_formulas.cpp"
    PROFILE=session-control-binary64-timing-formulas
    verify verify_session_timing_formulas --proof-unwind 5 --proof-timeout 120s \
        --64 --tuple-node-flattener --cvc5 --unsigned-overflow-check
    SOURCE_FILE="${PROOF_DIR}/session/height_timing.cpp"
    for ENTRY in height_warmup height_timing_frame; do
        PROFILE="session-control-binary64-${ENTRY//_/-}"
        verify "verify_session_${ENTRY}" --proof-unwind 230 --proof-timeout 120s \
            --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --cvc5 --unsigned-overflow-check
    done
    SOURCE_FILE="${PROOF_DIR}/session/observation_timing.cpp"
    PROFILE=session-control-binary64-observation-timing
    verify verify_session_observation_timing --proof-unwind 230 --proof-timeout 120s \
        --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --cvc5 --unsigned-overflow-check
    SOURCE_FILE="${PROOF_DIR}/session/imu_configuration.cpp"
    PROFILE=session-control-binary64-imu-configuration
    verify verify_session_imu_configuration --proof-unwind 230 --proof-timeout 180s \
        --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --cvc5 --unsigned-overflow-check
    SOURCE_FILE="${PROOF_DIR}/session/output_configuration.cpp"
    for ENTRY in output_parameters output_configuration; do
        PROFILE="session-control-binary64-${ENTRY//_/-}"
        verify "verify_session_${ENTRY}" --proof-unwind 230 --proof-timeout 180s \
            --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --cvc5 --unsigned-overflow-check
    done
    SOURCE_FILE="${PROOF_DIR}/session/imu_configuration_frame.cpp"
    PROFILE=session-control-binary64-imu-configuration-owner-frame
    verify verify_session_imu_configuration_frame --proof-unwind 230 --proof-timeout 180s \
        --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --cvc5 --unsigned-overflow-check
    SOURCE_FILE="${PROOF_DIR}/session/output_configuration_frame.cpp"
    PROFILE=session-control-binary64-output-configuration-owner-frame
    verify verify_session_output_configuration_frame --proof-unwind 230 --proof-timeout 180s \
        --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --z3 --unsigned-overflow-check --fp2bv --multi-property
    SOURCE_FILE="${PROOF_DIR}/session/configuration_storage.cpp"
    for ENTRY in imu_history_reset output_history_reset; do
        PROFILE="session-control-binary64-${ENTRY//_/-}"
        verify "verify_session_${ENTRY}" --proof-unwind 230 --proof-timeout 120s \
            --64 -D FORMAL_ESKF_PROOF_BINARY64=1 --z3 --unsigned-overflow-check --fp2bv
    done
    SOURCE_FILE="${PROOF_DIR}/session/configuration_history.cpp"
    for ENTRY in imu_configuration_history output_configuration_history; do
        PROFILE="session-control-binary64-${ENTRY//_/-}"
        verify "verify_session_${ENTRY}" --proof-unwind 230 --proof-timeout 120s \
            --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --cvc5 --unsigned-overflow-check
    done
    SOURCE_FILE="${PROOF_DIR}/session/observation_configuration.cpp"
    for FRAME in 0 1; do
        SOLVER_ARGUMENTS=(--cvc5 --unsigned-overflow-check)
        if ((FRAME)); then
            SOLVER_ARGUMENTS=(--z3 --fp2bv --multi-property)
        fi
        PROFILE="session-control-binary64-observation-configuration-frame${FRAME}"
        verify verify_session_observation_configuration --proof-unwind 230 --proof-timeout 180s \
            --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 "${SOLVER_ARGUMENTS[@]}" \
            -D FORMAL_ESKF_PROOF_OBSERVATION_FRAME="${FRAME}"
    done
}

run_session_construction_suite()
{
    local ESBMC_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}")
    local ARGUMENTS=(--proof-unwind 230 --proof-timeout 240s --64 --tuple-node-flattener
                     -D FORMAL_ESKF_PROOF_BINARY64=1)
    local ENTRY SHAPE ROW_COUNT COLUMN_COUNT MODEL REGION
    SOURCE_FILE="${PROOF_DIR}/session/construction.cpp"
    PROFILE=session-construction-binary64-owner
    verify verify_session_construction --proof-memory 6g "${ARGUMENTS[@]}" --cvc5

    SOURCE_FILE="${PROOF_DIR}/session/construction_profile.cpp"
    PROFILE=session-construction-binary64-profile
    verify verify_session_construction_profile --proof-memory 6g --proof-unwind 130 --proof-timeout 240s \
        --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --z3 \
        -D FORMAL_ESKF_PROOF_CONSTRUCTION_PROFILE_CALLER=1
    for REGION in 0 1 2; do
        PROFILE="session-construction-binary64-barometer-region${REGION}"
        verify verify_session_construction_barometer "${ARGUMENTS[@]}" --z3 \
            -D "FORMAL_ESKF_PROOF_CONFIG_REGION=${REGION}"
    done

    SOURCE_FILE="${PROOF_DIR}/session/construction_dependencies.cpp"
    for ENTRY in parameters power; do
        PROFILE="session-construction-binary64-${ENTRY}"
        verify "verify_session_construction_${ENTRY}" "${ARGUMENTS[@]}" --z3 --fp2bv
    done
    SOURCE_FILE="${PROOF_DIR}/session/parameter_domain.cpp"
    PROFILE=session-construction-binary64-parameter-domain
    verify verify_session_parameter_domain --proof-unwind 22 --proof-timeout 180s \
        --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 \
        -D FORMAL_ESKF_PROOF_PARAMETER_DOMAIN_CALLER=1 --z3
    PROFILE=session-construction-binary64-parameter-gnss
    verify verify_session_parameter_gnss --proof-unwind 22 --proof-timeout 120s \
        --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --z3 --fp2bv
    SOURCE_FILE="${PROOF_DIR}/session/parameter_dependencies.cpp"
    PROFILE=session-construction-binary64-parameter-algorithms
    verify verify_session_parameter_algorithms --proof-unwind 22 --proof-timeout 120s \
        --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --z3
    SOURCE_FILE="${PROOF_DIR}/session/construction_dependencies.cpp"
    for SHAPE in 1:1 3:1 3:3 15:15; do
        IFS=: read -r ROW_COUNT COLUMN_COUNT <<<"${SHAPE}"
        for MODEL in 0 1; do
            PROFILE="session-construction-binary64-zero-${ROW_COUNT}x${COLUMN_COUNT}-model${MODEL}"
            verify verify_session_construction_zero "${ARGUMENTS[@]}" --cvc5 --multi-property \
                -D "FORMAL_ESKF_PROOF_ROWS=${ROW_COUNT}" -D "FORMAL_ESKF_PROOF_COLUMNS=${COLUMN_COUNT}" \
                -D "FORMAL_ESKF_PROOF_CONSTRUCTION_SUMMARIES=${MODEL}"
        done
    done
}

main()
{
    parse_arguments "$@"
    local SCOPE="${SUITE}"
    ((LIST_ONLY && PREFLIGHT_ONLY)) && fail "--list and --preflight are mutually exclusive"
    # Share registration order and numbering. Only the full ledger includes
    # superseded or pending callers, which remain available for inspection.
    if [[ "${SCOPE}" == current ]]; then
        SUITE=all
    fi
    if ((!LIST_ONLY)); then
        if [[ "${SCOPE}" == all || "${SCOPE}" == module-flow ]]; then
            # Reject pending caller bindings before tool selection or qualification.
            python3 "${PROOF_DIR}/module_source.py" "${REPO_DIR}/output/esbmc/module" --for-proof
        fi
        if [[ "${SCOPE}" == current || "${SCOPE}" == module-callers ]]; then
            python3 "${PROOF_DIR}/module_source.py" "${REPO_DIR}/output/esbmc/callers" --current --for-proof \
                --px4 "${PX4_DIR:-${REPO_DIR}/../PX4-Autopilot}"
        fi
        if [[ "${SCOPE}" == delayed-observations ]]; then
            python3 "${PROOF_DIR}/ring_steps.py" "${REPO_DIR}/output/esbmc/ring-steps"
        fi
        if [[ "${SCOPE}" == height ]]; then
            python3 "${PROOF_DIR}/height_source.py" "${REPO_DIR}/output/esbmc/height"
        fi
        select_esbmc
        check_esbmc_version
        if [[ "${SUITE}" == session-solve || "${SUITE}" == session-correction || "${SUITE}" == session-numerical || "${SUITE}" == session-noise || "${SUITE}" == session-aiding || "${SUITE}" == session-navigation ]]; then
            check_reference_support
            check_frame_support
            check_initialization_support
            if [[ "${SUITE}" == session-aiding ]]; then
                check_array_copy_support
                check_temporary_support
            fi
        fi
        if [[ "${SUITE}" == session-numerical ]]; then
            check_array_copy_support
            check_temporary_support
        fi
        if [[ "${SCOPE}" == current ]]; then
            check_caller_optional_support
        fi
        if [[ "${SUITE}" == module-callers ]]; then
            check_reference_support
            check_frame_support
            check_array_copy_support
            check_temporary_support
            check_initialization_support
            check_caller_optional_support
            check_comparison_support
        fi
        if [[ "${SUITE}" == all || "${SUITE}" == delayed-views || "${SUITE}" == delayed-seed || "${SUITE}" == delayed-storage || "${SUITE}" == delayed-history || "${SUITE}" == delayed-observations || "${SUITE}" == delayed-output || "${SUITE}" == output-prediction || "${SUITE}" == output-feedback || "${SUITE}" == output-reset || "${SUITE}" == session-output-feedback || "${SUITE}" == session-output-reset || "${SUITE}" == session-output-prediction || "${SUITE}" == session-output-rebase ]]; then
            check_reference_support
            check_frame_support
        fi
        if [[ "${SUITE}" == output-prediction ]]; then
            check_lambda_support
            check_initialization_support
        fi
        if [[ "${SUITE}" == all || "${SUITE}" == delayed-output || "${SUITE}" == output-feedback || "${SUITE}" == output-reset || "${SUITE}" == session-output-feedback || "${SUITE}" == session-output-reset || "${SUITE}" == session-output-prediction || "${SUITE}" == session-output-rebase ]]; then
            check_lambda_support
            check_initialization_support
            python3 "${PROOF_DIR}/output_steps.py" "${REPO_DIR}/output/esbmc/output-steps"
        fi
        if [[ "${SUITE}" == all || "${SUITE}" == height || "${SUITE}" == height-process || "${SUITE}" == session-height || "${SUITE}" == session-height-process || "${SUITE}" == session-height-update ]]; then
            check_reference_support
            check_frame_support
            check_initialization_support
            check_lambda_support
            python3 "${PROOF_DIR}/height_source.py" "${REPO_DIR}/output/esbmc/height-producers" --library-only
        fi
        if [[ "${SUITE}" == session-prediction || "${SUITE}" == all ]]; then
            python3 "${PROOF_DIR}/session/prediction_steps.py" "${REPO_DIR}/output/esbmc/prediction-steps"
            python3 "${PROOF_DIR}/session/prediction_steps.py" "${REPO_DIR}/output/esbmc/navigation-library" --navigation-library
            python3 "${PROOF_DIR}/session/prediction_steps.py" "${REPO_DIR}/output/esbmc/height-transaction" --height-transaction
            python3 "${PROOF_DIR}/ground_steps.py" "${REPO_DIR}/output/esbmc/ground-steps/include"
            check_prediction_storage_support
        fi
        if [[ "${SUITE}" == session-origin || "${SUITE}" == all ]]; then
            python3 "${PROOF_DIR}/session/attachment_steps.py" "${REPO_DIR}/output/esbmc/attachment-steps"
        fi
        if [[ "${SUITE}" == session-feedback || "${SUITE}" == all ]]; then
            python3 "${PROOF_DIR}/session/continuity_steps.py" "${REPO_DIR}/output/esbmc/continuity-steps"
        fi
        if [[ "${SUITE}" == session-selection || "${SUITE}" == all ]]; then
            python3 "${PROOF_DIR}/ring_steps.py" "${REPO_DIR}/output/esbmc/selection-steps" --selection
        fi
        if [[ "${SUITE}" == session-handoff || "${SUITE}" == session-transitions || "${SUITE}" == bias-stability || "${SUITE}" == session-prediction || "${SUITE}" == session-selection || "${SUITE}" == session-feedback || "${SUITE}" == session-reporting || "${SUITE}" == startup || "${SUITE}" == session-seed || "${SUITE}" == session-admission || "${SUITE}" == session-startup || "${SUITE}" == session-control || "${SUITE}" == session-construction || "${SUITE}" == session-frames || "${SUITE}" == session-geography || "${SUITE}" == session-origin || "${SUITE}" == session-coordinate ]]; then
            check_reference_support
            check_frame_support
            check_initialization_support
            check_lambda_support
        fi
        if [[ "${SUITE}" == all || "${SUITE}" == session-handoff || "${SUITE}" == session-transitions || "${SUITE}" == bias-stability || "${SUITE}" == session-prediction || "${SUITE}" == session-selection || "${SUITE}" == session-feedback || "${SUITE}" == session-reporting || "${SUITE}" == session-frames || "${SUITE}" == session-geography || "${SUITE}" == session-origin || "${SUITE}" == session-coordinate ]]; then
            check_array_copy_support
        fi
        if [[ "${SUITE}" == all || "${SUITE}" == session-handoff || "${SUITE}" == session-transitions || "${SUITE}" == bias-stability || "${SUITE}" == session-prediction || "${SUITE}" == session-selection || "${SUITE}" == session-feedback || "${SUITE}" == session-reporting || "${SUITE}" == session-control || "${SUITE}" == session-construction || "${SUITE}" == session-frames || "${SUITE}" == session-geography || "${SUITE}" == session-origin || "${SUITE}" == session-coordinate ]]; then
            check_comparison_support
        fi
        if [[ "${SUITE}" == all || "${SUITE}" == session-construction ]]; then
            check_temporary_support
        fi
        if [[ "${SUITE}" == module-flow ]]; then
            check_reference_support
            check_frame_support
            check_initialization_support
        fi
        if [[ "${SUITE}" == aggregate-prediction || "${SUITE}" == imu-accumulation ||
              "${SUITE}" == sensor-input || "${SUITE}" == zero-velocity ]]; then
            check_reference_support
            check_frame_support
            check_array_copy_support
            check_comparison_support
            if [[ "${SUITE}" != zero-velocity ]]; then check_initialization_support; fi
            if [[ "${SUITE}" == imu-accumulation ]]; then check_lambda_support; fi
        fi
        if [[ "${SUITE}" == geodesy || "${SUITE}" == bias-reset || "${SUITE}" == power || "${SUITE}" == height-datum || "${SUITE}" == barometric-altitude || "${SUITE}" == frame-helpers || "${SUITE}" == origin-rebase ]]; then
            check_reference_support
            check_initialization_support
            check_frame_support
        fi
        if [[ "${SUITE}" == all || "${SUITE}" == bias-stability || "${SUITE}" == bias-reset || "${SUITE}" == origin-rebase ]]; then
            "${ESBMC_COMMAND}" "${REPO_DIR}/tests/esbmc/reference_checks.cpp" \
                --std c++20 --64 --assign-param-nondet --quiet --unwind 4 --timeout 15s --memlimit 1g \
                --function verify_reference_loop --z3 >/dev/null ||
                fail 'conditional class-reference tool preflight failed; see docs/spec/verification/proofs/esbmc-models.md'
        fi
        if [[ "${SCOPE}" == current ]]; then
            printf 'Current scope excludes module-flow, delayed-observations and legacy height selection/transaction.\n'
        fi
        ((PREFLIGHT_ONLY == 0)) || return 0
        printf 'SELECTION\t%s\tshard %d/%d\n' "${SCOPE}" "${SHARD_INDEX}" "${SHARD_COUNT}"
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == quaternion ]]; then
        run_quaternion_suite
        run_algebra_suite
        run_normalization_suite
        run_maps_suite
    elif [[ "${SUITE}" == output-prediction ]]; then
        run_algebra_suite
        run_normalization_suite
        run_maps_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == quaternion || "${SUITE}" == rotation ]]; then
        run_rotation_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == prediction* ]]; then
        run_prediction_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == noise ]]; then
        run_noise_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == injection ]]; then
        run_injection_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == jacobian ]]; then
        run_jacobian_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == reset ]]; then
        run_reset_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == reset-generated ]]; then
        run_reset_generated_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == pcov ]]; then
        run_pcov_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == pcov-generated ]]; then
        run_pcov_generated_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == step-generated ]]; then
        run_step_generated_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == step || "${SUITE}" == output-prediction ]]; then
        run_step_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == solve ]]; then
        run_solve_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == session-height-process ]]; then
        run_session_height_process_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == session-height-update ]]; then
        run_session_height_update_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == session-numerical ]]; then
        run_session_numerical_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == session-solve ]]; then
        run_solve_suite session-solve
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == session-height ]]; then
        run_session_height_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == session-correction ]]; then
        run_correction_suite session-correction
        run_correction_generated_suite session-correction
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == session-noise ]]; then
        run_session_noise_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == session-aiding ]]; then
        run_session_aiding_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == session-navigation ]]; then
        run_session_navigation_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == correction ]]; then
        run_correction_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == correction-generated ]]; then
        run_correction_generated_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == step || "${SUITE}" == step-correction ]]; then
        run_step_correction_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == linalg ]]; then
        run_linalg_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == origin-rebase ]]; then
        run_origin_rebase_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == frame-helpers ]]; then
        run_frame_helpers_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == barometric-altitude ]]; then
        run_barometric_altitude_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == height-datum ]]; then
        run_height_datum_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == scalar || "${SUITE}" == power ]]; then
        run_power_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == scalar ]]; then
        run_scalar_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == observations ]]; then
        run_observations_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == innovation ]]; then
        run_innovation_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == bias ]]; then
        run_bias_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == magnetic ]]; then
        run_magnetic_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == fusion ]]; then
        run_fusion_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == imu-policies || "${SUITE}" == height-process ]]; then
        run_imu_policies_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == vertical-health ]]; then
        run_vertical_health_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == imu-inhibition ]]; then
        run_imu_inhibition_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == imu-prediction ]]; then
        run_imu_prediction_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == gnss-quality ]]; then
        run_gnss_quality_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == codegen ]]; then
        run_codegen_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == ring-buffer ]]; then
        run_ring_buffer_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == gnss-lifecycle ]]; then
        run_gnss_lifecycle_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == navigation-reset || "${SUITE}" == height-process ]]; then
        run_navigation_reset_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == navigation-recovery || "${SUITE}" == height-process ]]; then
        run_navigation_recovery_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == magnetic-runtime ]]; then
        run_magnetic_runtime_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == accelerometer ]]; then
        run_accelerometer_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == height || "${SUITE}" == height-process ]]; then
        run_height_suite
        run_height_owner_suite "${SCOPE}"
        run_height_correction_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == delayed-input || "${SUITE}" == output-prediction ]]; then
        run_delayed_input_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == delayed-views ]]; then
        run_delayed_views_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == delayed-seed ]]; then
        run_delayed_seed_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == delayed-storage ]]; then
        run_delayed_storage_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == delayed-history || "${SUITE}" == output-prediction ]]; then
        run_delayed_history_suite
    fi
    if [[ "${SCOPE}" == all || "${SCOPE}" == delayed-observations ]]; then
        run_delayed_observations_suite
    fi
    local OUTPUT_SCOPE
    for OUTPUT_SCOPE in output-prediction output-feedback output-reset; do
        if [[ "${SUITE}" == all || "${SUITE}" == "session-${OUTPUT_SCOPE}" ]]; then
            run_delayed_output_suite 1 "${OUTPUT_SCOPE}"
        fi
    done
    if [[ "${SUITE}" == all || "${SUITE}" == delayed-output || "${SUITE}" == output-prediction || "${SUITE}" == output-feedback || "${SUITE}" == output-reset ]]; then
        run_delayed_output_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == startup ]]; then
        run_startup_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == session-seed ]]; then
        run_session_seed_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == session-admission || "${SUITE}" == session-startup ]]; then
        run_session_admission_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == session-startup ]]; then
        run_session_startup_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == session-control ]]; then
        run_session_control_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == session-construction ]]; then
        run_session_construction_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == session-selection ]]; then
        run_session_selection_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == session-handoff ]]; then
        run_session_handoff_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == session-transitions ]]; then
        run_session_transitions_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == session-prediction ]]; then
        run_session_prediction_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == session-reporting ]]; then
        run_session_reporting_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == session-origin ]]; then
        run_session_origin_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == session-frames ]]; then
        run_session_frames_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == session-geography ]]; then
        run_session_geography_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == session-output-rebase ]]; then
        run_output_rebase_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == session-coordinate ]]; then
        run_session_coordinate_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == session-feedback ]]; then
        run_session_feedback_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == module-callers ]]; then
        run_module_callers_suite
    fi
    if [[ "${SCOPE}" == all || "${SCOPE}" == module-flow ]]; then
        run_module_flow_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == bias-stability ]]; then
        run_bias_stability_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == bias-reset ]]; then
        run_bias_reset_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == geodesy ]]; then
        run_geodesy_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == zero-velocity ]]; then
        run_zero_velocity_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == aggregate-prediction ]]; then
        run_aggregate_prediction_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == imu-accumulation ]]; then
        run_imu_accumulation_suite
    fi
    if [[ "${SUITE}" == all || "${SUITE}" == sensor-input ]]; then
        run_sensor_input_suite
    fi
    ((PLANNED_CHECKS >= SHARD_INDEX)) || fail "no checks selected for this shard"
    if ((FAILED_CHECKS != 0)); then
        printf 'ESBMC: %d checks failed or did not complete\n' "${FAILED_CHECKS}" >&2
        return 1
    fi
}

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    main "$@"
fi
