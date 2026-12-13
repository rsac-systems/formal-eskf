#!/usr/bin/env bash

set -euo pipefail

TEST_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=scripts/verify_esbmc.sh
source "${TEST_DIR}/../../scripts/verify_esbmc.sh"
RUNNER="${REPO_DIR}/scripts/verify_esbmc.sh"

check_session_origin_arguments()
(
    local COUNT=0 EXPECTED_KIND EXPECTED_ENTRY EXPECTED_PART EXPECTED_FRAME EXPECTED_UNWIND EXPECTED_GROUP EXPECTED_TIME
    local -A VISITED=()
    local -a ORIGINAL_ARGS=("${ESBMC_ARGUMENTS[@]}") EXPECTED PROPERTIES CHECKPOINTS SOLVER_ARGS BOUND_ARGS
    local GLOBAL_ARGS="-I ${REPO_DIR}/output/esbmc/attachment-steps -I ${PROOF_DIR} ${ESBMC_ARGUMENTS[*]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}"
    verify()
    {
        if [[ "${PROFILE}" == session-origin-binary64-matrix-product ]]; then
            [[ "${SOURCE_FILE}" == "${PROOF_DIR}/session/origin_product.cpp" && "$1" == verify_origin_product ]] || fail 'origin product binding changed'
            shift
            EXPECTED=(--proof-memory 6g --proof-unwind 10 --proof-timeout 120s --64
                      --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --bitwuzla --multi-property)
            [[ "$*" == "${EXPECTED[*]}" && "${ESBMC_ARGUMENTS[*]}" == "${GLOBAL_ARGS}" ]] || fail 'origin product arguments changed'
            [[ -z "${VISITED[${PROFILE}]:-}" ]] || fail 'duplicate origin product'
            VISITED["${PROFILE}"]=1
            COUNT=$((COUNT + 1))
            return
        fi
        if [[ "${PROFILE}" == session-origin-binary64-observers ]]; then
            [[ "${SOURCE_FILE}" == "${PROOF_DIR}/session/origin_observers.cpp" && "$1" == verify_origin_observers ]] || fail 'origin observer binding changed'
            shift
            EXPECTED=(--proof-memory 6g --proof-unwind 330 --proof-timeout 240s --64
                      --tuple-node-flattener --array-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --z3)
            [[ "$*" == "${EXPECTED[*]}" && "${ESBMC_ARGUMENTS[*]}" == "${GLOBAL_ARGS}" ]] || fail 'origin observer arguments changed'
            [[ -z "${VISITED[${PROFILE}]:-}" ]] || fail 'duplicate origin observer'
            VISITED["${PROFILE}"]=1
            COUNT=$((COUNT + 1))
            return
        fi
        if [[ "${PROFILE}" == session-origin-binary64-observer-witness ]]; then
            [[ "${SOURCE_FILE}" == "${PROOF_DIR}/session/origin_observers.cpp" && "$1" == verify_origin_witness ]] || fail 'origin witness binding changed'
            shift
            EXPECTED=(--proof-memory 6g --proof-unwind 330 --proof-timeout 240s --64
                      --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --bitwuzla --multi-property
                      -D FORMAL_ESKF_PROOF_COVARIANCE_WITNESS=1)
            [[ "$*" == "${EXPECTED[*]}" && "${ESBMC_ARGUMENTS[*]}" == "${GLOBAL_ARGS}" ]] || fail 'origin witness arguments changed'
            [[ -z "${VISITED[${PROFILE}]:-}" ]] || fail 'duplicate origin witness'
            VISITED["${PROFILE}"]=1
            COUNT=$((COUNT + 1))
            return
        fi
        [[ "${PROFILE}" =~ ^session-origin-binary64-(selection|rebase|attachment-prepare|attachment-publish)(-frame-([1-8]))?(-checkpoint-([0-9]+))?$ ]] || fail 'unknown origin profile'
        EXPECTED_KIND="${BASH_REMATCH[1]}"
        EXPECTED_ENTRY="${EXPECTED_KIND%%-*}"
        EXPECTED_FRAME="${BASH_REMATCH[3]:-0}"
        EXPECTED_GROUP="${BASH_REMATCH[5]:-}"
        CHECKPOINTS=()
        if [[ "${EXPECTED_KIND}" == attachment-* ]]; then
            EXPECTED_PART=1
            [[ "${EXPECTED_KIND}" != attachment-publish ]] || EXPECTED_PART=2
            if [[ "${EXPECTED_FRAME}" == 0 ]]; then
                [[ -n "${EXPECTED_GROUP}" && "${EXPECTED_GROUP}" -ge 0 && "${EXPECTED_GROUP}" -lt 21 ]] || fail 'attachment checkpoint partition missing'
                if [[ "${EXPECTED_PART}" == 1 ]]; then
                    [[ "${EXPECTED_GROUP}" -lt 13 ]] || fail 'preparation checkpoint belongs to publication'
                else
                    [[ "${EXPECTED_GROUP}" -ge 13 ]] || fail 'publication checkpoint belongs to preparation'
                fi
            else
                [[ -z "${EXPECTED_GROUP}" ]] || fail 'retained frame repeats functional checkpoint partitions'
                EXPECTED_GROUP=-2
            fi
            CHECKPOINTS=(-D "FORMAL_ESKF_PROOF_ATTACHMENT_PART=${EXPECTED_PART}"
                         -D "FORMAL_ESKF_PROOF_ATTACHMENT_CHECKPOINT=${EXPECTED_GROUP}")
        else
            [[ -z "${EXPECTED_GROUP}" ]] || fail 'unrelated origin checkpoint partition'
        fi
        EXPECTED_UNWIND=330
        [[ "${EXPECTED_FRAME}" != 2 ]] || EXPECTED_UNWIND=400
        [[ "${EXPECTED_FRAME}" != 5 ]] || EXPECTED_UNWIND=460
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/session/origin_${EXPECTED_ENTRY}.cpp" && "$1" == "verify_session_origin_${EXPECTED_ENTRY}" ]] || fail 'origin source binding changed'
        shift
        PROPERTIES=(--multi-property)
        SOLVER_ARGS=(--bitwuzla)
        BOUND_ARGS=()
        EXPECTED_TIME=240s
        if [[ "${EXPECTED_KIND}" == attachment-* ]]; then
            PROPERTIES=()
            EXPECTED_TIME=600s
            BOUND_ARGS=(--proof-zero-unwind 226)
            if [[ "${EXPECTED_FRAME}" == 0 || "${EXPECTED_FRAME}" == 8 ]]; then EXPECTED_UNWIND=24; fi
            if [[ "${EXPECTED_KIND}" == attachment-publish && "${EXPECTED_FRAME}" != 0 ]]; then
                BOUND_ARGS+=(--proof-event-unwind 4)
            fi
        fi
        EXPECTED=(--proof-memory 6g --proof-unwind "${EXPECTED_UNWIND}" --proof-timeout "${EXPECTED_TIME}" "${BOUND_ARGS[@]}" --64 --tuple-node-flattener
                  -D FORMAL_ESKF_PROOF_BINARY64=1 "${SOLVER_ARGS[@]}" "${PROPERTIES[@]}"
                  -D "FORMAL_ESKF_PROOF_ORIGIN_FRAME=${EXPECTED_FRAME}" -D FORMAL_ESKF_PROOF_COVARIANCE_WITNESS=1 "${CHECKPOINTS[@]}")
        [[ "$*" == "${EXPECTED[*]}" && "${ESBMC_ARGUMENTS[*]}" == "${GLOBAL_ARGS}" ]] || fail 'origin proof profile changed'
        [[ -z "${VISITED[${PROFILE}]:-}" ]] || fail 'duplicate origin profile'
        VISITED["${PROFILE}"]=1
        COUNT=$((COUNT + 1))
    }
    run_session_origin_suite
    [[ "${COUNT}" == 58 && "${#VISITED[@]}" == 58 && "${ESBMC_ARGUMENTS[*]}" == "${ORIGINAL_ARGS[*]}" ]] || fail 'origin scope missing or leaked'
)

check_session_frames_arguments()
(
    local COUNT=0
    local ORIGINAL_ARGS=("${ESBMC_ARGUMENTS[@]}")
    local -A VISITED=()
    verify()
    {
        local ENTRY="$1" FILE SUFFIX EXTRA='' SOLVER=--bitwuzla
        shift
        case "${ENTRY}" in
            verify_navigation_initialize) FILE=navigation_initialize ;;
            verify_navigation_commit) FILE=navigation_commit ;;
            verify_navigation_prepare) FILE=navigation_prepare ;;
            verify_navigation_geographic) FILE=navigation_geometry ;;
            verify_navigation_directions) FILE=navigation_geometry; SOLVER=--z3 ;;
            verify_navigation_attachment) FILE=navigation_attachment; SOLVER=--z3 ;;
            verify_session_geographic_construction) FILE=geographic_construction ;;
            verify_session_height_datum_update) FILE=height_datum_update ;;
            verify_session_gnss_frame) FILE=gnss_frame ;;
            verify_session_frame_admission) FILE=frame_admission ;;
            verify_session_frame_angle) FILE=frame_angle ;;
            verify_session_output_frame_supported) FILE=frame_angle ;;
            verify_session_navigation_variance)
                FILE=navigation_variance
                EXTRA=" -D FORMAL_ESKF_PROOF_VARIANCE_FRAME=${MODE} -D FORMAL_ESKF_PROOF_VARIANCE_BLOCK=${BLOCK}"; SOLVER=--z3 ;;
            verify_session_frame_lookup)
                FILE=frame_lookup
                EXTRA=" -D FORMAL_ESKF_PROOF_FRAME_LOOKUP=${MODE}" ;;
            verify_session_body_geometry) FILE=body_geometry ;;
            verify_session_geographic_output) FILE=geographic_output ;;
            verify_session_frame_publication)
                FILE=frame_publication
                EXTRA=" -D FORMAL_ESKF_PROOF_FRAME_PUBLICATION=${MODE}" ;;
            *) fail 'unknown geographic frame entry' ;;
        esac
        SUFFIX="${ENTRY#verify_}"
        SUFFIX="${SUFFIX#session_}"
        SUFFIX="${SUFFIX//_/-}"
        if [[ -n "${EXTRA}" ]]; then SUFFIX="${SUFFIX}-${MODE}"; fi
        if [[ "${FILE}" == navigation_variance ]]; then SUFFIX+="-block-${BLOCK}"; fi
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/session/${FILE}.cpp" && "${PROFILE}" == "session-frames-binary64-${SUFFIX}" ]] || fail 'frame source/profile changed'
        [[ "$*" == '--proof-memory 6g --proof-unwind 330 --proof-timeout 240s --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 '"${SOLVER} --multi-property${EXTRA}" ]] || fail 'frame arguments changed'
        [[ "${ESBMC_ARGUMENTS[*]}" == "${ORIGINAL_ARGS[*]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}" ]] || fail 'frame layout changed'
        [[ -z "${VISITED[${PROFILE}]+x}" ]] || fail 'duplicate frame entry'
        VISITED[${PROFILE}]=1
        COUNT=$((COUNT + 1))
    }
    run_session_frames_suite
    [[ "${COUNT}" == 46 ]] || fail 'frame registration incomplete'
)

check_session_geography_arguments()
(
    local RECORD=1 COUNT=0 KEY ENTRY OPTIONS
    local -A EXPECTED_PROFILES=() SEEN=()
    local ORIGINAL_ARGS=("${ESBMC_ARGUMENTS[@]}")
    verify()
    {
        ENTRY="$1"
        shift
        OPTIONS=" $* "
        if ((RECORD)); then
            [[ "${OPTIONS}" == *' -D FORMAL_ESKF_PROOF_BINARY64=1 '* ]] || return 0
            if [[ "${SOURCE_FILE}" == "${PROOF_DIR}/geodesy.cpp" && "${ENTRY}" != verify_ned_initialization && "${ENTRY}" != verify_ned_rotation && "${ENTRY}" != verify_ned_position ]]; then return 0; fi
            KEY="${SOURCE_FILE}|${ENTRY}|$*"
            EXPECTED_PROFILES["${KEY}"]=1
        else
            KEY="${SOURCE_FILE}|${ENTRY}|$*"
            [[ -n "${EXPECTED_PROFILES[${KEY}]:-}" && -z "${SEEN[${KEY}]:-}" ]] || fail 'session geographic domain or source differs from reviewed producer'
            [[ "${ESBMC_ARGUMENTS[*]}" == "${ORIGINAL_ARGS[*]/ESKF_CODEGEN=0/ESKF_CODEGEN=1} -D FORMAL_ESKF_PROOF_SESSION_GEOGRAPHY=1" ]] || fail 'session geographic backend/profile binding changed'
            SEEN["${KEY}"]=1
            COUNT=$((COUNT + 1))
        fi
    }
    run_frame_helpers_suite
    run_height_datum_suite
    run_geodesy_suite
    RECORD=0
    run_session_geography_suite
    [[ "${COUNT}" == 29 && "${#EXPECTED_PROFILES[@]}" == 29 && "${#SEEN[@]}" == 29 && "${ESBMC_ARGUMENTS[*]}" == "${ORIGINAL_ARGS[*]}" ]] || fail 'session geographic producer coverage missing or leaked'
)

check_output_rebase_arguments()
(
    local COUNT=0
    local ORIGINAL_ARGS=("${ESBMC_ARGUMENTS[@]}")
    local -A VISITED=()
    verify()
    {
        local ENTRY="$1" SUFFIX="${PROFILE#session-output-rebase-binary64-}" FILE EXTRA=''
        shift
        case "${SUFFIX}" in
            sample) FILE=rebase_sample; EXTRA=' --multi-property' ;;
            plan) FILE=rebase_plan; EXTRA=' --multi-property' ;;
            step-*)
                [[ "${SUFFIX}" == "step-${SLOT}" && "${SLOT}" -lt 64 ]] || fail 'invalid rebase position'
                FILE=rebase_transform
                EXTRA=" -D FORMAL_ESKF_PROOF_REBASE_FINISH=0 -D FORMAL_ESKF_PROOF_SLOT=${SLOT}" ;;
            finish) FILE=rebase_transform; EXTRA=' -D FORMAL_ESKF_PROOF_REBASE_FINISH=1 -D FORMAL_ESKF_PROOF_SLOT=0' ;;
            commit) FILE=rebase_commit; EXTRA=' -D FORMAL_ESKF_PROOF_REBASE_FRAME=0' ;;
            commit-frame-*)
                [[ "${SUFFIX}" == "commit-frame-${SLOT}" && "${SLOT}" -lt 64 ]] || fail 'invalid rebase frame position'
                FILE=rebase_commit; EXTRA=" -D FORMAL_ESKF_PROOF_REBASE_FRAME=1 -D FORMAL_ESKF_PROOF_SLOT=${SLOT}" ;;
            *) fail 'unknown rebase source contract' ;;
        esac
        [[ "${ENTRY}" == "verify_output_${FILE}" && "${SOURCE_FILE}" == "${PROOF_DIR}/output/${FILE}.cpp" ]] || fail 'rebase source binding changed'
        [[ "$*" == "--proof-memory 6g --proof-unwind 70 --proof-timeout 240s --64 -D FORMAL_ESKF_PROOF_BINARY64=1 --z3 --tuple-node-flattener${EXTRA}" ]] || fail 'rebase domain or budget changed'
        [[ "${ESBMC_ARGUMENTS[*]}" == "${ORIGINAL_ARGS[*]/ESKF_CODEGEN=0/ESKF_CODEGEN=1} -I ${PROOF_DIR} -I ${REPO_DIR}/output/esbmc/output-steps -D FORMAL_ESKF_PROOF_SESSION_OUTPUT=1" ]] || fail 'rebase backend changed'
        [[ -z "${VISITED[${PROFILE}]+x}" ]] || fail 'duplicate rebase profile'
        VISITED[${PROFILE}]=1
        COUNT=$((COUNT + 1))
    }
    run_output_rebase_suite
    [[ "${COUNT}" == 132 && "${ESBMC_ARGUMENTS[*]}" == "${ORIGINAL_ARGS[*]}" ]] || fail 'rebase profile set incomplete or arguments leaked'
)

check_session_coordinate_arguments()
(
    local COUNT=0 SUFFIX EXPECTED_SOURCE ENTRY OPTIONS EXPECTED
    local -a ORIGINAL=("${ESBMC_ARGUMENTS[@]}")
    local -A SEEN=()
    verify()
    {
        ENTRY="$1"
        shift
        OPTIONS=''
        EXPECTED='--proof-memory 6g --proof-unwind 330 --proof-timeout 240s --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --bitwuzla --multi-property'
        EXPECTED_SOURCE=coordinate_participants
        case "${ENTRY}" in
            verify_coordinate_tilt) SUFFIX=tilt; OPTIONS=' -D FORMAL_ESKF_PROOF_COORDINATE_PARTICIPANT=0' ;;
            verify_coordinate_heading) SUFFIX=heading; OPTIONS=' -D FORMAL_ESKF_PROOF_COORDINATE_PARTICIPANT=1' ;;
            verify_origin_candidate) SUFFIX=origin-candidate; EXPECTED_SOURCE=origin_candidate ;;
            verify_coordinate_height_reference)
                SUFFIX=height-reference; EXPECTED_SOURCE=height_reference
                EXPECTED='--proof-memory 6g --proof-unwind 16 --proof-timeout 240s --64 --tuple-node-flattener --array-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --z3' ;;
            *) fail 'unexpected coordinate participant' ;;
        esac
        [[ "${PROFILE}" == "session-coordinate-binary64-${SUFFIX}" && "${SOURCE_FILE}" == "${PROOF_DIR}/session/${EXPECTED_SOURCE}.cpp" ]] || fail 'coordinate participant source changed'
        [[ "$*" == "${EXPECTED}${OPTIONS}" ]] || fail 'coordinate participant proof parameters changed'
        [[ "${ESBMC_ARGUMENTS[*]}" == "${ORIGINAL[*]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}" ]] || fail 'coordinate participant layout changed'
        [[ -z "${SEEN[${PROFILE}]+x}" ]] || fail 'duplicate coordinate participant'
        SEEN["${PROFILE}"]=1
        COUNT=$((COUNT + 1))
    }
    run_session_coordinate_suite
    [[ "${COUNT}" == 4 && "${#SEEN[@]}" == 4 && "${ESBMC_ARGUMENTS[*]}" == "${ORIGINAL[*]}" ]] || fail 'coordinate participant scope changed'
)

check_session_feedback_arguments()
(
    local COUNT=0
    local ORIGINAL_ARGS=("${ESBMC_ARGUMENTS[@]}")
    local -A VISITED=()
    verify()
    {
        local ENTRY="$1" FILE SUFFIX EXTRA='' SOLVER=--bitwuzla UNWIND=230 ZERO_BOUND='' MULTI=' --multi-property' ARRAY='' FP=''
        shift
        case "${ENTRY}" in
            verify_continuity_guard_apply)
                FILE=guard_apply; SUFFIX="guard-apply-alias${ALIAS}"
                EXTRA=" -D FORMAL_ESKF_PROOF_GUARD_ALIAS=${ALIAS}" ;;
            verify_continuity_guard_input) FILE=guard_input; SUFFIX=guard-input ;;
            verify_continuity_guard_caller)
                FILE=guard_callers; SUFFIX="guard-${MODE}-alias${ALIAS}"
                EXTRA=" -D FORMAL_ESKF_PROOF_GUARD_HEADING=${MODE} -D FORMAL_ESKF_PROOF_GUARD_ALIAS=${ALIAS}" ;;
            verify_covariance_witness) FILE=covariance_witness; SUFFIX=covariance-witness; EXTRA=" -D FORMAL_ESKF_PROOF_COVARIANCE_WITNESS=1" ;;
            verify_session_heading_admission)
                FILE=heading_admission; SUFFIX="heading-admission-${MODE}"
                EXTRA=" -D FORMAL_ESKF_PROOF_HEADING_ADMISSION=${MODE}" ;;
            verify_session_reset_report)
                FILE=reset_report; SUFFIX="reset-report-${GROUP}"
                EXTRA=" -D FORMAL_ESKF_PROOF_RESET_GROUP=${GROUP}" ;;
            verify_continuity_recovery)
                FILE=continuity_recovery; SUFFIX="continuity-recovery-${MODE}"
                EXTRA=" -D FORMAL_ESKF_PROOF_CONTINUITY_RECOVERY=${MODE}"
                if [[ "${MODE}" == 3 ]]; then
                    SOLVER=--z3; UNWIND=8; ZERO_BOUND='--proof-zero-unwind 226 '; MULTI=''; ARRAY=' --array-flattener'; FP=' --fp2bv'; SUFFIX+="-mask${MASK}-stop${STOP}"; EXTRA+=" -D FORMAL_ESKF_PROOF_RECOVERY_MASK=${MASK} -D FORMAL_ESKF_PROOF_RECOVERY_STOP=${STOP}"
                fi ;;
            verify_continuity_subspace_affected|verify_continuity_subspace_include)
                FILE=continuity_subspace; SUFFIX="subspace-${KIND}"; SOLVER=--z3; UNWIND=32
                if [[ "${KIND}" == include ]]; then UNWIND=4; ZERO_BOUND='--proof-zero-unwind 226 '; SUFFIX+="-rank${RANK}"; EXTRA=" -D FORMAL_ESKF_PROOF_SUBSPACE_RANK=${RANK}"; fi ;;
            verify_continuity_subspace_relation) FILE=continuity_subspace; SUFFIX=subspace-relation; SOLVER=--z3; UNWIND=4; ZERO_BOUND='--proof-zero-unwind 226 ' ;;
            verify_continuity_norm) FILE=continuity_norm; SUFFIX=continuity-norm; SOLVER=--z3; UNWIND=4; ZERO_BOUND='--proof-zero-unwind 226 ' ;;
            verify_continuity_subspace_transform) FILE=continuity_transform; SUFFIX=subspace-transform; SOLVER=--z3; UNWIND=4; ZERO_BOUND='--proof-zero-unwind 226 ' ;;
            verify_continuity_begin) FILE=continuity_heading; SUFFIX=continuity-begin ;;
            verify_continuity_heading) FILE=continuity_heading; SUFFIX=continuity-heading ;;
            verify_translation_next_direction) FILE=continuity_translation; SUFFIX=translation-next-direction; EXTRA=" -D FORMAL_ESKF_PROOF_COVARIANCE_WITNESS=1"; SOLVER=--z3; UNWIND=7; ZERO_BOUND='--proof-zero-unwind 226 '; MULTI=''; ARRAY=' --array-flattener' ;;
            verify_continuity_translation_axis|verify_continuity_loop)
                SOLVER=--z3; UNWIND=7; ZERO_BOUND='--proof-zero-unwind 226 '; MULTI=''; ARRAY=' --array-flattener'
                EXTRA=" -D FORMAL_ESKF_PROOF_COVARIANCE_WITNESS=1"
                if [[ "${ENTRY}" == verify_continuity_loop ]]; then
                    FILE=continuity_loop; SUFFIX=translation-loop
                else
                    FILE=continuity_translation; SUFFIX=translation-axis
                    EXTRA+=' -D FORMAL_ESKF_PROOF_TRANSLATION_STEP=1'
                fi ;;
            verify_session_output_reset) FILE=reset_output; SUFFIX=reset-output ;;
            verify_session_heading_reset) FILE=heading_reset; SUFFIX=heading-reset; EXTRA=" -D FORMAL_ESKF_PROOF_COVARIANCE_WITNESS=1 -D FORMAL_ESKF_PROOF_STARTUP_ARRAY=1"; SOLVER=--z3 ;;
            verify_session_continuity) FILE=continuity_protocol; SUFFIX=continuity-protocol; SOLVER=--z3 ;;
            verify_session_bias_permissions|verify_session_capabilities|verify_session_output_report|verify_session_limit_velocity)
                FILE="${ENTRY#verify_session_}"; SUFFIX="${FILE//_/-}" ;;
            *) fail 'unknown feedback entry' ;;
        esac
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/session/${FILE}.cpp" && "${PROFILE}" == "session-feedback-binary64-${SUFFIX}" ]] || fail 'feedback source/profile changed'
        [[ "$*" == "${ZERO_BOUND}--proof-memory 6g --proof-unwind ${UNWIND} --proof-timeout 240s --64 --tuple-node-flattener${ARRAY} -D FORMAL_ESKF_PROOF_BINARY64=1 ${SOLVER}${FP}${MULTI}${EXTRA}" ]] || fail 'feedback argument domain/budget changed'
        local EXPECTED_ARGS="${ORIGINAL_ARGS[*]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}"
        if [[ "${SUFFIX}" == translation-axis || "${SUFFIX}" == translation-loop ]]; then
            EXPECTED_ARGS="-I ${REPO_DIR}/output/esbmc/continuity-steps -I ${PROOF_DIR} ${EXPECTED_ARGS}"
        fi
        [[ "${ESBMC_ARGUMENTS[*]}" == "${EXPECTED_ARGS}" ]] || fail 'feedback layout changed'
        [[ -z "${VISITED[${SUFFIX}]+x}" ]] || fail 'duplicate feedback profile'
        VISITED[${SUFFIX}]=1
        COUNT=$((COUNT + 1))
    }
    run_session_feedback_suite
    for SUFFIX in guard-apply-alias{0,1} guard-input guard-{0,1}-alias{0,1} covariance-witness translation-next-direction heading-admission-{0,1,2} reset-report-{0,1,2,3,4} bias-permissions reset-output capabilities output-report limit-velocity continuity-protocol continuity-heading heading-reset translation-axis translation-loop continuity-begin continuity-norm subspace-relation subspace-affected subspace-include-rank{0,1,2,3} subspace-transform continuity-recovery-{0,1,2}; do
        [[ -n "${VISITED[${SUFFIX}]+x}" ]] || fail 'missing feedback obligation'
    done
    local MASK EXPECTED_STOP CALLS
    for ((MASK = 0; MASK < 8; ++MASK)); do
        CALLS=$((2 * ((MASK & 1) + ((MASK >> 1) & 1) + ((MASK >> 2) & 1))))
        for ((EXPECTED_STOP = 0; EXPECTED_STOP <= CALLS; ++EXPECTED_STOP)); do
            [[ -n "${VISITED[continuity-recovery-3-mask${MASK}-stop${EXPECTED_STOP}]+x}" ]] || fail 'missing recovery partition'
        done
    done
    [[ "${COUNT}" == 71 ]] || fail 'feedback registration incomplete'
)

check_session_construction_arguments()
(
    local COUNT=0
    local ORIGINAL_ARGS=("${ESBMC_ARGUMENTS[@]}")
    verify()
    {
        local ENTRY="$1" EXPECTED_SOURCE=construction_dependencies
        shift
        local PREFIX='--proof-unwind 230 --proof-timeout 240s --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1'
        case "${ENTRY}" in
            verify_session_construction)
                EXPECTED_SOURCE=construction
                [[ "$*" == "--proof-memory 6g ${PREFIX} --cvc5" ]] || fail 'constructor budget/solver changed' ;;
            verify_session_construction_profile)
                EXPECTED_SOURCE=construction_profile
                [[ "$*" == '--proof-memory 6g --proof-unwind 130 --proof-timeout 240s --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --z3 -D FORMAL_ESKF_PROOF_CONSTRUCTION_PROFILE_CALLER=1' ]] || fail 'constructor copy profile domain/solver changed' ;;
            verify_session_construction_barometer)
                EXPECTED_SOURCE=construction_profile
                [[ "$*" == "${PREFIX} --z3 -D FORMAL_ESKF_PROOF_CONFIG_REGION=${REGION}" ]] || fail 'constructor barometer producer region/solver changed' ;;
            verify_session_construction_parameters|verify_session_construction_power)
                [[ "$*" == "${PREFIX} --z3 --fp2bv" ]] || fail 'constructor dependency domain/solver changed' ;;
            verify_session_parameter_domain)
                EXPECTED_SOURCE=parameter_domain
                [[ "$*" == '--proof-unwind 22 --proof-timeout 180s --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_PARAMETER_DOMAIN_CALLER=1 --z3' ]] || fail 'parameter caller domain/solver changed' ;;
            verify_session_parameter_gnss)
                EXPECTED_SOURCE=parameter_domain
                [[ "$*" == '--proof-unwind 22 --proof-timeout 120s --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --z3 --fp2bv' ]] || fail 'parameter GNSS producer domain/solver changed' ;;
            verify_session_parameter_algorithms)
                EXPECTED_SOURCE=parameter_dependencies
                [[ "$*" == '--proof-unwind 22 --proof-timeout 120s --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --z3' ]] || fail 'parameter algorithm producer domain/solver changed' ;;
            verify_session_construction_zero)
                [[ "$*" == "${PREFIX} --cvc5 --multi-property -D FORMAL_ESKF_PROOF_ROWS=${ROW_COUNT} -D FORMAL_ESKF_PROOF_COLUMNS=${COLUMN_COUNT} -D FORMAL_ESKF_PROOF_CONSTRUCTION_SUMMARIES=${MODEL}" ]] || fail 'zero effect shape/model domain changed' ;;
            *) fail 'unknown constructor entry' ;;
        esac
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/session/${EXPECTED_SOURCE}.cpp" ]] || fail 'constructor source changed'
        [[ "${ESBMC_ARGUMENTS[*]}" == "${ORIGINAL_ARGS[*]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}" ]] || fail 'constructor layout configuration changed'
        COUNT=$((COUNT + 1))
    }
    run_session_construction_suite
    [[ "${COUNT}" == 18 ]] || fail 'constructor/producer coverage incomplete'
)

check_matrix_initialization_unwind()
(
    local ESBMC_COMMAND=mock_loop_inventory CASE=valid RESULT BOUND=226
    # Invoked indirectly through ESBMC_COMMAND by profile_loop_unwind.
    # shellcheck disable=SC2317
    mock_loop_inventory()
    {
        [[ "$*" == 'sentinel --show-loops' ]] || return 2
        [[ "${CASE}" != tool_failure ]] || return 1
        [[ "${CASE}" != missing ]] || return 6
        printf 'goto-loop Loop 8 (N@formal_eskf@S@FixedArrayLinalg@set_zero<:0):\n file %s line 178 column 9 function set_zero\n' "${PROOF_DIR}/support.hpp"
        if [[ "${CASE}" == duplicate ]]; then
            printf 'goto-loop Loop 8 (N@formal_eskf@S@FixedArrayLinalg@set_zero<:0):\n file %s line 178 column 9 function set_zero\n' "${PROOF_DIR}/support.hpp"
        elif [[ "${CASE}" == source ]]; then
            printf 'goto-loop Loop 9 (N@formal_eskf@S@FixedArrayLinalg@set_zero<:0):\n file /unknown/support.hpp line 178 column 9 function set_zero\n'
        else
            printf 'goto-loop Loop 42 (N@formal_eskf@S@FixedArrayLinalg@set_zero<:0):\n file %s line 178 column 9 function set_zero\n' "${PROOF_DIR}/support.hpp"
            printf 'goto-loop Loop 9 (unrelated:0):\n file /unrelated.cpp line 5 column 2 function other\n'
        fi
        return 6
    }
    RESULT="$(profile_loop_unwind 226 0 --quiet sentinel 2>/dev/null)" || fail 'matrix loop binding failed'
    [[ "${RESULT}" == 8:226,42:226 ]] || fail 'matrix loop inventory selected the wrong IDs'
    for CASE in missing duplicate source tool_failure bound; do
        [[ "${CASE}" != bound ]] || BOUND=0
        if profile_loop_unwind "${BOUND}" 0 sentinel >/dev/null 2>&1; then
            fail "matrix loop inventory accepted ${CASE}"
        fi
    done
)

check_innovation_loop_unwind()
(
    local ESBMC_COMMAND=mock_loop_inventory CASE=valid RESULT EVENT_BOUND=4
    # Invoked indirectly through ESBMC_COMMAND by profile_loop_unwind.
    # shellcheck disable=SC2317
    mock_loop_inventory()
    {
        [[ "$*" == 'sentinel --show-loops' ]] || return 2
        printf 'goto-loop Loop 8 (N@formal_eskf@S@FixedArrayLinalg@set_zero<:0):\n file %s line 178 column 9 function set_zero\n' "${PROOF_DIR}/support.hpp"
        [[ "${CASE}" != missing ]] || return 6
        local ID=51 LOOP_SOURCE="${REPO_DIR}/include/formal_eskf/runtime/session/ins_session.hpp"
        [[ "${CASE}" != duplicate ]] || ID=50
        [[ "${CASE}" != source ]] || LOOP_SOURCE=/unknown/ins_session.hpp
        printf 'goto-loop Loop 50 (N@formal_eskf@S@InsSession>#Layout@clear_innovations<:0):\n file %s line 675 column 9 function clear_innovations\n' "${LOOP_SOURCE}"
        [[ "${CASE}" != partial ]] || return 6
        printf 'goto-loop Loop %s (N@formal_eskf@S@InsSession>#Layout@clear_innovations<:0):\n file %s line 675 column 9 function clear_innovations\n' "${ID}" "${LOOP_SOURCE}"
        return 6
    }
    RESULT="$(profile_loop_unwind 226 4 --quiet sentinel 2>/dev/null)" || fail 'combined loop binding failed'
    [[ "${RESULT}" == 8:226,50:4,51:4 ]] || fail 'combined loop inventory selected wrong IDs'
    RESULT="$(profile_loop_unwind 0 4 sentinel 2>/dev/null)" || fail 'event loop binding failed'
    [[ "${RESULT}" == 50:4,51:4 ]] || fail 'event-only loop inventory selected unrelated loops'
    for CASE in missing partial duplicate source bound; do
        [[ "${CASE}" != bound ]] || EVENT_BOUND=3
        if profile_loop_unwind 226 "${EVENT_BOUND}" sentinel >/dev/null 2>&1; then
            fail "event loop inventory accepted ${CASE}"
        fi
    done
)

check_session_resource_arguments()
(
    local COUNT=0 PLANNED_CHECKS=0 LIST_ONLY=0 SHARD_INDEX=1 SHARD_COUNT=1
    run_verifier()
    {
        local ARGUMENT PREVIOUS='' MEMORY=''
        for ARGUMENT in "$@"; do
            [[ "${ARGUMENT}" != --proof-* ]] || fail 'runner-only option leaked to ESBMC'
            if [[ "${PREVIOUS}" == --memlimit ]]; then
                MEMORY="${ARGUMENT}"
            fi
            PREVIOUS="${ARGUMENT}"
        done
        case "${PROFILE}" in
            session-construction-binary64-owner|session-construction-binary64-profile|session-control-binary64-timing-cold-frame|\
            session-control-binary64-settings-imu-history|session-control-binary64-settings-output-history|\
            session-control-binary64-settings-observation-history|session-control-binary64-settings-*-owners|session-control-binary64-timing-*-frame|session-control-binary64-begin-protocol|session-control-binary64-completion-protocol-*|session-startup-binary64-startup-route-*-frame|session-startup-binary64-prior-attitude-*-frame|session-startup-binary64-prior-navigation-*-frame)
                [[ "${MEMORY}" == 6g ]] || fail 'session memory override was not consumed' ;;
            *) [[ "${MEMORY}" == 4g ]] || fail 'session dependency memory default changed' ;;
        esac
        COUNT=$((COUNT + 1))
    }
    run_session_construction_suite >/dev/null
    run_session_control_suite >/dev/null
    run_session_startup_suite >/dev/null
    [[ "${COUNT}" == 100 ]] || fail 'session resource routing incomplete'
)

check_bias_stability_arguments()
(
    local COUNT=0
    local ORIGINAL_ARGS=("${ESBMC_ARGUMENTS[@]}")
    verify()
    {
        local ENTRY="$1" FILE='' EXPECTED_PROFILE='' UNWIND=16 SUFFIX="" EXPECTED_ENCODING=" --fp2bv" SCALAR="${BINARY64}"
        shift
        case "${ENTRY}" in
            verify_bias_stability_reset|verify_bias_stability_pause|verify_bias_stability_read|verify_bias_stability_library|verify_bias_stability_norm|verify_bias_stability_update)
                FILE=bias_stability
                SUFFIX=" -D FORMAL_ESKF_PROOF_BIAS_NORM_CONTRACT=0"
                [[ "${ENTRY}" != verify_bias_stability_update ]] || SUFFIX=" -D FORMAL_ESKF_PROOF_BIAS_NORM_CONTRACT=1"
                EXPECTED_PROFILE="bias-stability-binary$((32 + 32 * BINARY64))-${ENTRY#verify_bias_stability_}" ;;
            verify_session_bias_stability|verify_session_bias_handoff)
                FILE="session/bias_${ENTRY#verify_session_bias_}"
                EXPECTED_PROFILE="bias-stability-binary64-session-${ENTRY#verify_session_bias_}"
                UNWIND=230; SCALAR=1 ;;
            *) fail 'unknown bias stability entry' ;;
        esac
        [[ "${ENTRY}" != verify_bias_stability_norm ]] || EXPECTED_ENCODING=""
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/${FILE}.cpp" && "${PROFILE}" == "${EXPECTED_PROFILE}" ]] || fail 'bias stability source/profile changed'
        [[ "$*" == "--proof-memory 6g --proof-unwind ${UNWIND} --proof-timeout 240s --64 --array-flattener --tuple-node-flattener --z3${EXPECTED_ENCODING} --multi-property -D FORMAL_ESKF_PROOF_BINARY64=${SCALAR}${SUFFIX}" ]] || fail 'bias stability domain/budget changed'
        [[ "${ESBMC_ARGUMENTS[*]}" == "${ORIGINAL_ARGS[*]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}" ]] || fail 'bias stability layout changed'
        COUNT=$((COUNT + 1))
    }
    run_bias_stability_suite
    [[ "${COUNT}" == 14 ]] || fail 'bias monitor/session registration incomplete'
)

check_session_handoff_arguments()
(
    local COUNT=0
    local ORIGINAL_ARGS=("${ESBMC_ARGUMENTS[@]}")
    verify()
    {
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/session/imu_handoff.cpp" && "${PROFILE}" == "session-handoff-binary64-oldest-${COUNT}" &&
           "$1" == verify_session_imu_handoff ]] || fail 'handoff binding changed'
        shift
        [[ "$*" == "--proof-memory 6g --proof-unwind 70 --proof-timeout 120s --64 -D FORMAL_ESKF_PROOF_BINARY64=1 --z3 --fp2bv --tuple-node-flattener --array-flattener -D FORMAL_ESKF_PROOF_OLDEST=${COUNT}" ]] || fail 'handoff domain/budget changed'
        [[ "${ESBMC_ARGUMENTS[*]}" == "${ORIGINAL_ARGS[*]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}" ]] || fail 'handoff profile changed'
        COUNT=$((COUNT + 1))
    }
    run_session_handoff_suite
    [[ "${COUNT}" == 64 ]] || fail 'handoff registration incomplete'
)

check_session_prediction_arguments()
(
    local COUNT=0
    local ORIGINAL_ARGS=("${ESBMC_ARGUMENTS[@]}")
    local -A VISITED=() PRODUCERS=()
    verify()
    {
        local ENTRY="$1" FILE PROFILE_SUFFIX EXTRA PREFIX='' EXPECTED_LIMIT=240s MEMORY=6g DIRECTORY=session/ UNWIND=230
        shift
        local ZERO_BOUND=''
        case "${ENTRY}" in
            verify_session_prediction_phase)
                if [[ "${PHASE}" != 0 ]]; then EXPECTED_LIMIT=600s; fi
                FILE=prediction_protocol; PROFILE_SUFFIX="phase-${PHASE}-stop-${STOP}-row-${ROW}"
                PREFIX="-I ${REPO_DIR}/output/esbmc/prediction-steps/include "
                EXTRA="--array-flattener --tuple-node-flattener -D FORMAL_ESKF_PROOF_PREDICTION_ARRAY=1 -D FORMAL_ESKF_PROOF_BINARY64=1 --z3 --fp2bv --multi-property -D FORMAL_ESKF_PROOF_PREDICTION_PHASE=${PHASE} -D FORMAL_ESKF_PROOF_PREDICTION_STOP=${STOP} -D FORMAL_ESKF_PROOF_PREDICTION_ROW=${ROW}"
                [[ -z "${VISITED[${PHASE}-${STOP}-${ROW}]+x}" ]] || fail 'duplicate prediction phase'
                VISITED[${PHASE}-${STOP}-${ROW}]=1 ;;
            verify_session_mean_rates)
                FILE=input_rates; PROFILE_SUFFIX=mean-rates
                EXTRA='--tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --multi-property --cvc5' ;;
            verify_prediction_noise|verify_prediction_bias|verify_imu_prediction)
                FILE=imu_prediction; DIRECTORY=''; MEMORY=4g; PROFILE_SUFFIX="producer-${KIND}"
                [[ "${ENTRY}" == "verify_prediction_${KIND}" || ( "${KIND}" == prediction && "${ENTRY}" == verify_imu_prediction ) ]] || fail 'prediction producer binding changed'
                [[ "${CALLER}" == 0 || "${KIND}" == prediction ]] || fail 'wrong prediction producer summary'
                [[ "${KIND}" != prediction || "${CALLER}" == 1 ]] || fail 'missing prediction caller summary'
                [[ -z "${PRODUCERS[${KIND}]+x}" ]] || fail 'duplicate prediction producer'
                PRODUCERS[${KIND}]=1
                EXTRA="--tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_SESSION=1 -D FORMAL_ESKF_PROOF_IMU_PREDICTION_CALLER=${CALLER} --z3 --fp2bv --multi-property" ;;
            verify_session_gnss_sample|verify_session_gnss_quality|verify_session_gnss_fusion|verify_session_magnetic_request|verify_session_magnetic_response)
                MEMORY=4g; UNWIND=320; FILE=magnetic_request; PROFILE_SUFFIX="${KIND//_/-}"
                if [[ "${KIND}" == gnss_* ]]; then FILE="${KIND}"; fi
                [[ "${ENTRY}" == "verify_session_${KIND}" && -z "${PRODUCERS[${KIND}]+x}" ]] || fail 'aiding producer binding changed'
                PRODUCERS[${KIND}]=1
                EXTRA='--tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_STARTUP_ARRAY=1 --z3 --fp2bv'
                if [[ "${KIND}" == gnss_fusion ]]; then
                    EXPECTED_LIMIT=600s; UNWIND=16; ZERO_BOUND=' --proof-zero-unwind 226'
                    EXTRA="${EXTRA/ --z3 --fp2bv/ -D FORMAL_ESKF_PROOF_COVARIANCE_WITNESS=1 --bitwuzla}"
                fi
                EXTRA+=' --multi-property' ;;
            verify_session_gnss_availability)
                MEMORY=4g; UNWIND=320; FILE=gnss_availability; PROFILE_SUFFIX="gnss-availability-group${GROUP}-order${ORDER}"
                [[ "${GROUP}" =~ ^[012]$ && "${ORDER}" =~ ^[01]$ && ! ( "${GROUP}" == 0 && "${ORDER}" == 1 ) && -z "${PRODUCERS[gnss-${GROUP}-${ORDER}]+x}" ]] || fail 'GNSS partition changed'
                PRODUCERS[gnss-${GROUP}-${ORDER}]=1
                EXTRA="--tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_STARTUP_ARRAY=1 -D FORMAL_ESKF_PROOF_GNSS_GROUP=${GROUP} -D FORMAL_ESKF_PROOF_GNSS_ORDER=${ORDER} --z3 --fp2bv --multi-property" ;;
            verify_session_ground_effect)
                MEMORY=4g; UNWIND=320; FILE=ground_effect; PROFILE_SUFFIX="ground-wiring-${ENABLED}"
                [[ "${ENABLED}" =~ ^[01]$ && -z "${PRODUCERS[ground-wiring-${ENABLED}]+x}" ]] || fail 'ground wiring profile changed'
                PRODUCERS[ground-wiring-${ENABLED}]=1
                EXTRA="--tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_STARTUP_ARRAY=1 -D FORMAL_ESKF_PROOF_GROUND_ENABLED=${ENABLED} --z3 --fp2bv --multi-property" ;;
            verify_session_innovation_reset)
                MEMORY=4g; UNWIND=8; EXPECTED_LIMIT=120s; FILE=innovation_reset; PROFILE_SUFFIX="innovation-reset-${EVENT_COUNT}"
                [[ "${EVENT_COUNT}" =~ ^[23]$ && -z "${PRODUCERS[innovation-reset-${EVENT_COUNT}]+x}" ]] || fail 'innovation extent changed'
                PRODUCERS[innovation-reset-${EVENT_COUNT}]=1
                EXTRA="--tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_STARTUP_ARRAY=1 -D FORMAL_ESKF_PROOF_EVENT_COUNT=${EVENT_COUNT} --z3 --fp2bv --multi-property" ;;
            verify_session_covariance_witness)
                MEMORY=4g; UNWIND=16; FILE=covariance_witness; PROFILE_SUFFIX=covariance-witness
                [[ -z "${PRODUCERS[covariance-witness]+x}" ]] || fail 'duplicate covariance witness'
                PRODUCERS[covariance-witness]=1
                EXTRA='--tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_STARTUP_ARRAY=1 -D FORMAL_ESKF_PROOF_COVARIANCE_WITNESS=1 --z3 --fp2bv --multi-property' ;;
            verify_session_gnss_frame_relation)
                MEMORY=4g; UNWIND=320; FILE=gnss_fusion; PROFILE_SUFFIX=gnss-frame-relation
                [[ -z "${PRODUCERS[gnss-frame-relation]+x}" ]] || fail 'duplicate frame relation'
                PRODUCERS[gnss-frame-relation]=1
                EXTRA='--tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_STARTUP_ARRAY=1 --z3 --fp2bv --multi-property' ;;
            verify_session_square|verify_session_rotated_offset|verify_session_gravity_weight)
                MEMORY=4g; UNWIND=8; EXPECTED_LIMIT=120s; FILE=gnss_observation
                PROFILE_SUFFIX="${ENTRY#verify_session_}"; PROFILE_SUFFIX="${PROFILE_SUFFIX//_/-}"
                EXTRA='--tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_STARTUP_ARRAY=1'
                if [[ "${ENTRY}" == verify_session_rotated_offset ]]; then
                    [[ "${OFFSET_ROW}" =~ ^[012]$ ]] || fail 'offset row partition changed'
                    PROFILE_SUFFIX+="-${OFFSET_ROW}"
                    EXTRA+=" -D FORMAL_ESKF_PROOF_OFFSET_ROW=${OFFSET_ROW}"
                fi
                [[ -z "${PRODUCERS[${PROFILE_SUFFIX}]+x}" ]] || fail 'duplicate arithmetic producer'
                PRODUCERS[${PROFILE_SUFFIX}]=1
                if [[ "${ENTRY}" == verify_session_gravity_weight ]]; then FILE=gravity_fusion; else PREFIX="-I ${REPO_DIR}/output/esbmc/navigation-library/include "; fi
                EXTRA+=' --z3'
                if [[ "${ENTRY}" == verify_session_square ]]; then EXTRA+=' --fp2bv'; fi
                EXTRA+=' --multi-property' ;;
            verify_session_gnss_health|verify_session_gnss_observation|verify_session_gnss_feedback|verify_session_gnss_velocity|verify_session_gnss_position|verify_session_height_fusion)
                MEMORY=4g; UNWIND=320; FILE="${ENTRY#verify_session_}"; PROFILE_SUFFIX="${FILE//_/-}"
                [[ -z "${PRODUCERS[${PROFILE_SUFFIX}]+x}" ]] || fail 'duplicate GNSS health boundary'
                PRODUCERS[${PROFILE_SUFFIX}]=1
                EXTRA='--tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_STARTUP_ARRAY=1 --z3 --fp2bv --multi-property'
                if [[ "${FILE}" == gnss_observation || "${FILE}" == gnss_position ]]; then PREFIX="-I ${REPO_DIR}/output/esbmc/navigation-library/include "; fi
                if [[ "${FILE}" == gnss_observation ]]; then EXTRA="${EXTRA/ --z3/ -D FORMAL_ESKF_PROOF_SQUARE_CONTRACT=1 -D FORMAL_ESKF_PROOF_OFFSET_CONTRACT=1 --z3}"; fi
                if [[ "${FILE}" == height_fusion ]]; then
                    PREFIX="-I ${REPO_DIR}/output/esbmc/height-transaction/include "
                    EXTRA="${EXTRA/ --z3/ -D FORMAL_ESKF_PROOF_HEIGHT_ARRAY=1 --z3}"
                fi
                if [[ "${FILE}" == gnss_observation ]]; then EXTRA="${EXTRA/ --z3 --fp2bv/ --bitwuzla}"; fi
                if [[ "${FILE}" == gnss_velocity || "${FILE}" == gnss_position || "${FILE}" == height_fusion ]]; then
                    UNWIND=16; ZERO_BOUND=' --proof-zero-unwind 226'
                    EXTRA="${EXTRA/ --z3/ -D FORMAL_ESKF_PROOF_COVARIANCE_WITNESS=1 --z3}"
                fi
                if [[ "${FILE}" == gnss_position || "${FILE}" == height_fusion ]]; then
                    EXTRA="${EXTRA/ --z3/ -D FORMAL_ESKF_PROOF_SQUARE_CONTRACT=1 -D FORMAL_ESKF_PROOF_OFFSET_CONTRACT=1 --z3}"
                fi
                if [[ "${FILE}" == height_fusion ]]; then EXTRA="${EXTRA/ --z3 --fp2bv/ --bitwuzla}"; fi ;;
            verify_session_gravity_fusion)
                MEMORY=4g; UNWIND=320; FILE=gravity_fusion; PROFILE_SUFFIX=gravity-fusion
                [[ -z "${PRODUCERS[gravity-fusion]+x}" ]] || fail 'duplicate gravity fusion'
                PRODUCERS[gravity-fusion]=1
                EXTRA='--tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_STARTUP_ARRAY=1 -D FORMAL_ESKF_PROOF_GRAVITY_WEIGHT_CONTRACT=1 --z3 --fp2bv --multi-property' ;;
            verify_session_magnetic_completion|verify_session_magnetic_preparation|verify_session_magnetic_fusion)
                MEMORY=4g; UNWIND=320; FILE="${ENTRY#verify_session_}"; PROFILE_SUFFIX="${FILE//_/-}"
                [[ -z "${PRODUCERS[${PROFILE_SUFFIX}]+x}" ]] || fail 'duplicate magnetic observation boundary'
                PRODUCERS[${PROFILE_SUFFIX}]=1
                EXTRA='--tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_STARTUP_ARRAY=1 --z3 --fp2bv --multi-property'
                if [[ "${FILE}" == magnetic_completion ]]; then
                    UNWIND=16; ZERO_BOUND=' --proof-zero-unwind 226'
                    EXTRA="${EXTRA/ --z3/ -D FORMAL_ESKF_PROOF_COVARIANCE_WITNESS=1 --z3}"
                fi ;;
            verify_session_magnetic_conditions|verify_session_magnetic_consumption|verify_session_magnetic_begin)
                MEMORY=4g; UNWIND=320; FILE=magnetic_selection; PROFILE_SUFFIX="magnetic-${KIND}"
                [[ "${ENTRY}" == "verify_session_magnetic_${KIND}" && -z "${PRODUCERS[magnetic-${KIND}]+x}" ]] || fail 'magnetic selection binding changed'
                PRODUCERS[magnetic-${KIND}]=1
                EXTRA='--tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_STARTUP_ARRAY=1 --z3 --fp2bv --multi-property' ;;
            verify_predict_covariance|verify_generated_covariance|verify_publish_covariance)
                MEMORY=4g; UNWIND=226; EXPECTED_LIMIT=300s; DIRECTORY=''
                EXTRA='--tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_SESSION=1'
                case "${ENTRY}" in
                    verify_predict_covariance)
                        FILE=covariance_prediction; PROFILE_SUFFIX="covariance-caller-${ALIAS}"
                        EXTRA+=" -D FORMAL_ESKF_PROOF_INS=1 -D FORMAL_ESKF_PROOF_PCOV_CONTRACT=1 -D FORMAL_ESKF_PROOF_ALIAS=${ALIAS}" ;;
                    verify_generated_covariance) FILE=covariance_generated; PROFILE_SUFFIX=covariance-kernel ;;
                    verify_publish_covariance)
                        FILE=covariance_generated; PROFILE_SUFFIX="covariance-publisher-${ALIAS}"
                        EXTRA+=" -D FORMAL_ESKF_PROOF_ALIAS=${ALIAS}" ;;
                esac
                [[ -z "${PRODUCERS[${PROFILE_SUFFIX}]+x}" ]] || fail 'duplicate covariance session producer'
                PRODUCERS[${PROFILE_SUFFIX}]=1
                EXTRA+=' --z3 --fp2bv'
                if [[ "${ENTRY}" != verify_generated_covariance ]]; then EXTRA+=' --multi-property'; fi ;;
            verify_prediction_step|verify_nominal_prediction_frame|verify_nominal_prediction_transaction|verify_nominal_rotation_frame)
                FILE=step; DIRECTORY=''; MEMORY=4g; PROFILE_SUFFIX="step-${KIND//_/-}"
                [[ -z "${PRODUCERS[step-${KIND}]+x}" ]] || fail 'duplicate same-type step producer'
                PRODUCERS[step-${KIND}]=1
                case "${KIND}" in
                    caller) [[ "${ENTRY}" == verify_prediction_step && "${STEP_CONTRACT}-${STEP_FRAME}" == 1-0 ]] || fail 'step caller binding changed' ;;
                    nominal) [[ "${ENTRY}" == verify_nominal_prediction_frame && "${STEP_CONTRACT}-${STEP_FRAME}" == 0-1 ]] || fail 'nominal frame binding changed' ;;
                    nominal_transaction) [[ "${ENTRY}" == verify_nominal_prediction_transaction && "${STEP_CONTRACT}-${STEP_FRAME}" == 0-1 ]] || fail 'nominal transaction binding changed' ;;
                    rotation) [[ "${ENTRY}" == verify_nominal_rotation_frame && "${STEP_CONTRACT}-${STEP_FRAME}" == 0-0 ]] || fail 'rotation frame binding changed' ;;
                    *) fail 'unknown same-type step producer' ;;
                esac
                EXTRA="--tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_SESSION=1 -D FORMAL_ESKF_PROOF_INS=1 -D FORMAL_ESKF_PROOF_STEP_ALIAS=3 -D FORMAL_ESKF_PROOF_STEP_CONTRACT=${STEP_CONTRACT} -D FORMAL_ESKF_PROOF_STEP_FRAME=${STEP_FRAME} --z3 --fp2bv --multi-property" ;;
            verify_ground_effect_length|verify_ground_effect_configuration|verify_ground_effect_push|verify_ground_effect_reset)
                FILE=ground_effect; DIRECTORY=''; MEMORY=4g; UNWIND=70; PROFILE_SUFFIX="ground-${KIND}"
                [[ "${ENTRY}" == "verify_ground_effect_${KIND}" && -z "${PRODUCERS[ground-${KIND}]+x}" ]] || fail 'ground-effect producer binding changed'
                PRODUCERS[ground-${KIND}]=1
                EXTRA='--tuple-node-flattener'
                if [[ "${KIND}" != push ]]; then EXTRA+=' --array-flattener'; fi
                if [[ "${KIND}" == push ]]; then EXTRA+=' --bitwuzla'; else EXTRA+=' --z3'; fi
                EXTRA+=' --multi-property' ;;
            verify_ground_initialize|verify_ground_count_step|verify_ground_policy_finish|verify_ground_ring_initialize|verify_ground_ring_search|verify_ground_ring_retire|verify_ground_ring_finish|verify_ground_ring_empty)
                FILE=ground_loop; DIRECTORY=''; MEMORY=4g; UNWIND=70; EXPECTED_LIMIT=120s
                if [[ "${KIND}" == ring_empty ]]; then UNWIND=1; fi
                PROFILE_SUFFIX="ground-${KIND//_/-}"
                [[ "${ENTRY}" == "verify_ground_${KIND}" && -z "${PRODUCERS[${PROFILE_SUFFIX}]+x}" ]] || fail 'ground-effect source-step binding changed'
                PRODUCERS[${PROFILE_SUFFIX}]=1
                PREFIX="-I ${REPO_DIR}/output/esbmc/ground-steps/include "
                EXTRA='--tuple-node-flattener --array-flattener --bitwuzla --multi-property' ;;
            verify_gnss_initialization|verify_gnss_validation|verify_gnss_health|verify_gnss_norm|verify_gnss_motion_frame|verify_gnss_motion|verify_gnss_transition|verify_magnetic_filter_initialization|verify_magnetic_filter_update|verify_reference_trig|verify_reference_initialization|verify_reference_validation|verify_reference_adoption_frame|verify_reference_coefficients|verify_reference_update|verify_model_initialization|verify_model_update|verify_model_initialize)
                MEMORY=4g; UNWIND=16; DIRECTORY=''
                EXTRA='--tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_SESSION=1 --bitwuzla --multi-property'
                case "${ENTRY}" in
                    verify_gnss_*)
                        FILE=gnss_quality; PROFILE_SUFFIX="quality-${KIND//_/-}"
                        [[ "${ENTRY}" == "verify_gnss_${KIND}" ]] || fail 'quality producer entry changed'
                        local EXPECTED_BOUNDARY=0
                        [[ "${KIND}" != motion_frame && "${KIND}" != motion ]] || EXPECTED_BOUNDARY=1
                        [[ "${KIND}" != transition ]] || EXPECTED_BOUNDARY=2
                        [[ "${BOUNDARY}" == "${EXPECTED_BOUNDARY}" ]] || fail 'quality producer boundary changed'
                        EXTRA+=" -D FORMAL_ESKF_PROOF_GNSS_BOUNDARY=${BOUNDARY}" ;;
                    verify_magnetic_filter_*)
                        FILE=magnetometer_filter; PROFILE_SUFFIX="filter-${KIND}"
                        [[ "${ENTRY}" == "verify_magnetic_filter_${KIND}" ]] || fail 'filter producer entry changed' ;;
                    verify_reference_*)
                        FILE=magnetic_reference; PROFILE_SUFFIX="reference-${KIND//_/-}"
                        [[ "${ENTRY}" == "verify_reference_${KIND}" ]] || fail 'reference producer entry changed'
                        local EXPECTED_CONTRACT=0
                        case "${KIND}" in adoption_frame) EXPECTED_CONTRACT=1 ;; update) EXPECTED_CONTRACT=2 ;; coefficients) EXPECTED_CONTRACT=3 ;; esac
                        [[ "${CONTRACT}" == "${EXPECTED_CONTRACT}" ]] || fail 'reference producer boundary changed'
                        EXTRA+=" -D FORMAL_ESKF_PROOF_MAG_REFERENCE_CONTRACT=${CONTRACT}" ;;
                    verify_model_initialize)
                        FILE=magnetic_model; PROFILE_SUFFIX="model-initialize-alias${ALIAS}"
                        [[ "${ALIAS}" =~ ^[012]$ ]] || fail 'model alias boundary changed'
                        EXTRA+=" -D FORMAL_ESKF_PROOF_MODEL_LEVEL_ALIAS=${ALIAS}" ;;
                    verify_model_*)
                        FILE=magnetic_model; PROFILE_SUFFIX="model-${KIND}"
                        [[ "${ENTRY}" == "verify_model_${KIND}" ]] || fail 'model producer entry changed' ;;
                esac
                [[ -z "${PRODUCERS[${PROFILE_SUFFIX}]+x}" ]] || fail 'duplicate same-type aiding producer'
                PRODUCERS[${PROFILE_SUFFIX}]=1 ;;
            verify_bias_limits)
                FILE=imu_policies; DIRECTORY=''; MEMORY=4g; UNWIND=16; PROFILE_SUFFIX=bias-limits
                [[ -z "${PRODUCERS[bias-limits]+x}" ]] || fail 'duplicate session bias-limits producer'
                PRODUCERS[bias-limits]=1
                EXTRA='--tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_SESSION=1 --bitwuzla --multi-property -D FORMAL_ESKF_PROOF_STATE_SIZE=15' ;;
            verify_sample_initialization|verify_sample_inverse_frame|verify_sample_integration|verify_sample_division|verify_sample_clear|verify_sample_transition|verify_accelerometer_magnitude_initialization|verify_accelerometer_magnitude|verify_accelerometer_conditions)
                MEMORY=4g; UNWIND=16; DIRECTORY=''
                EXTRA='--tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_SESSION=1 --bitwuzla --multi-property'
                case "${ENTRY}" in
                    verify_sample_clear) FILE=accelerometer_sample_timing; PROFILE_SUFFIX=gravity-clear ;;
                    verify_sample_transition) FILE=accelerometer_sample_owner; PROFILE_SUFFIX=gravity-owner ;;
                    verify_accelerometer_*) FILE=accelerometer_runtime; PROFILE_SUFFIX="gravity-${KIND//_/-}"
                        [[ "${ENTRY}" == "verify_accelerometer_${KIND}" ]] || fail 'gravity magnitude entry changed' ;;
                    verify_sample_*)
                        FILE=accelerometer_sample; PROFILE_SUFFIX="gravity-sample-${KIND//_/-}"
                        [[ "${ENTRY}" == "verify_sample_${KIND}" ]] || fail 'gravity sample entry changed'
                        local EXPECTED_CONTRACT=0
                        [[ "${KIND}" != integration ]] || EXPECTED_CONTRACT=1
                        [[ "${CONTRACT}" == "${EXPECTED_CONTRACT}" ]] || fail 'gravity integration boundary changed'
                        EXTRA+=" -D FORMAL_ESKF_PROOF_SAMPLE_CONTRACT=${CONTRACT}" ;;
                esac
                [[ -z "${PRODUCERS[${PROFILE_SUFFIX}]+x}" ]] || fail 'duplicate gravity producer'
                PRODUCERS[${PROFILE_SUFFIX}]=1 ;;
            verify_magnetic_root|verify_magnetic_angle|verify_magnetic_validation|verify_magnetic_geometry|verify_magnetic_heading_error|verify_magnetic_heading_value)
                FILE=magnetic_field; DIRECTORY=''; MEMORY=4g; UNWIND=16; PROFILE_SUFFIX="field-${KIND//_/-}"
                [[ -z "${PRODUCERS[${PROFILE_SUFFIX}]+x}" ]] || fail 'duplicate magnetic producer'
                PRODUCERS[${PROFILE_SUFFIX}]=1
                EXTRA="--tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_SESSION=1 --bitwuzla --multi-property -D FORMAL_ESKF_PROOF_MAG_GEOMETRY_MODE=${MODE}" ;;
            verify_magnetic_forward_frame)
                FILE=magnetic_check; DIRECTORY=''; MEMORY=4g; UNWIND=16; PROFILE_SUFFIX="field-forward"
                [[ -z "${PRODUCERS[${PROFILE_SUFFIX}]+x}" ]] || fail 'duplicate magnetic producer'
                PRODUCERS[${PROFILE_SUFFIX}]=1
                EXTRA="--tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_SESSION=1 --bitwuzla --multi-property" ;;
            verify_magnetic_check)
                FILE=magnetic_check; DIRECTORY=''; MEMORY=4g; UNWIND=16; PROFILE_SUFFIX="field-check-alias${ALIAS}-values${VALUES}"
                [[ -z "${PRODUCERS[${PROFILE_SUFFIX}]+x}" ]] || fail 'duplicate magnetic producer'
                PRODUCERS[${PROFILE_SUFFIX}]=1
                EXTRA="--tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_SESSION=1 --bitwuzla --multi-property -D FORMAL_ESKF_PROOF_MAG_CHECK_CONTRACT=1 -D FORMAL_ESKF_PROOF_MAG_HEALTH_ALIAS=${ALIAS} -D FORMAL_ESKF_PROOF_MAG_CHECK_VALUES=${VALUES}" ;;
            verify_heading_initialization|verify_heading_norm|verify_heading_validation|verify_heading_acceleration)
                FILE=magnetic_heading; DIRECTORY=''; MEMORY=4g; UNWIND=16; PROFILE_SUFFIX="heading-${KIND}"
                [[ -z "${PRODUCERS[${PROFILE_SUFFIX}]+x}" ]] || fail 'duplicate magnetic producer'
                PRODUCERS[${PROFILE_SUFFIX}]=1
                EXTRA="--tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_SESSION=1 --bitwuzla --multi-property" ;;
            verify_heading_update)
                FILE=magnetic_heading; DIRECTORY=''; MEMORY=4g; UNWIND=16; PROFILE_SUFFIX="heading-update-mode${MODE}"
                [[ -z "${PRODUCERS[${PROFILE_SUFFIX}]+x}" ]] || fail 'duplicate magnetic producer'
                PRODUCERS[${PROFILE_SUFFIX}]=1
                EXTRA="--tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_SESSION=1 --bitwuzla --multi-property -D FORMAL_ESKF_PROOF_HEADING_CALLER=1 -D FORMAL_ESKF_PROOF_HEADING_MODE=${MODE}" ;;
            *) fail 'prediction entry changed' ;;
        esac
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/${DIRECTORY}${FILE}.cpp" &&
           "${PROFILE}" == "session-prediction-binary64-${PROFILE_SUFFIX}" ]] || fail 'prediction source/profile changed'
        [[ "$*" == "--proof-memory ${MEMORY} --proof-unwind ${UNWIND} --proof-timeout ${EXPECTED_LIMIT}${ZERO_BOUND} --64 ${EXTRA}" ]] || fail 'prediction arguments changed'
        [[ "${ESBMC_ARGUMENTS[*]}" == "${PREFIX}${ORIGINAL_ARGS[*]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}" ]] || fail 'prediction layout changed'
        COUNT=$((COUNT + 1))
    }
    run_session_prediction_suite
    local KEY ROW
    [[ -n "${VISITED[0-0-15]+x}" ]] || fail 'missing complete prediction prelude'
    for KEY in 1-0 1-1 1-2 1-3 2-0 2-4 2-5 2-6 3-0 3-7 3-8 3-9 3-10; do
        for ROW in {0..14}; do
            [[ -n "${VISITED[${KEY}-${ROW}]+x}" ]] || fail 'missing prediction phase/failure/row'
        done
    done
    for KEY in noise bias prediction gnss-0-0 gnss-1-0 gnss-1-1 gnss-2-0 gnss-2-1 gnss_sample gnss_quality gnss_fusion magnetic_request magnetic_response step-caller step-nominal step-nominal_transaction step-rotation ground-length ground-configuration ground-push ground-initialize ground-count-step ground-policy-finish ground-ring-initialize ground-ring-search ground-ring-retire ground-ring-finish ground-ring-empty ground-reset magnetic-conditions magnetic-consumption magnetic-begin magnetic-completion ground-wiring-0 ground-wiring-1 innovation-reset-2 innovation-reset-3 gravity-fusion gravity-weight magnetic-preparation magnetic-fusion covariance-caller-0 covariance-caller-1 covariance-kernel covariance-publisher-0 covariance-publisher-1 gnss-health square rotated-offset-0 rotated-offset-1 rotated-offset-2 gnss-observation gnss-frame-relation covariance-witness gnss-feedback gnss-velocity gnss-position height-fusion quality-initialization quality-validation quality-health quality-norm quality-motion-frame quality-motion quality-transition filter-initialization filter-update reference-trig reference-initialization reference-validation reference-adoption-frame reference-coefficients reference-update model-initialization model-update model-initialize-alias0 model-initialize-alias1 model-initialize-alias2 bias-limits gravity-sample-initialization gravity-sample-inverse-frame gravity-sample-integration gravity-sample-division gravity-clear gravity-owner gravity-magnitude-initialization gravity-magnitude gravity-conditions field-root field-angle field-validation field-geometry field-heading-error field-heading-value field-heading-range field-forward field-check-alias0-values0 field-check-alias0-values1 field-check-alias1-values0 field-check-alias1-values1 field-check-alias2-values0 field-check-alias2-values1 field-check-alias3-values0 field-check-alias3-values1 heading-initialization heading-norm heading-validation heading-acceleration heading-update-mode0 heading-update-mode1 heading-update-mode2; do
        [[ -n "${PRODUCERS[${KEY}]+x}" ]] || fail 'missing prediction producer'
    done
    [[ "${COUNT}" == 308 && "${#VISITED[@]}" == 196 ]] || fail 'prediction registration incomplete'
)

check_session_selection_arguments()
(
    local COUNT=0
    local ORIGINAL_ARGS=("${ESBMC_ARGUMENTS[@]}")
    local -A VISITED=() FRAME_SLOTS=() CALLER_SLOTS=() CONTEXT_SLOTS=()
    verify()
    {
        local ENTRY="$1" FILE EXTRA='' PREFIX='' SOLVER='' UNWIND=17
        case "${ENTRY}" in
            verify_session_ring_*)
                FILE=selection_steps; SOLVER=' --multi-property'
                PREFIX="-I ${REPO_DIR}/output/esbmc/selection-steps "
                EXTRA=" -D FORMAL_ESKF_PROOF_OBSERVATION_SOURCE=${SOURCE}" ;;
            verify_session_selection_caller)
                FILE=selection_caller; UNWIND=$((CAPACITY + 1))
                EXTRA=" -D FORMAL_ESKF_PROOF_OBSERVATION_SOURCE=${SOURCE} -D FORMAL_ESKF_PROOF_SELECTION_WATCH=${SLOT}"
                [[ -z "${CALLER_SLOTS[${SOURCE}-${SLOT}]+x}" ]] || fail 'duplicate selection caller slot'
                CALLER_SLOTS[${SOURCE}-${SLOT}]=1 ;;
            verify_session_context_step|verify_session_context_empty)
                FILE=context_steps
                EXTRA=" -I ${REPO_DIR}/output/esbmc/selection-steps/context -I ${PROOF_DIR}/session" ;;
            verify_session_context_caller) FILE=context_caller ;;
            verify_session_context_slot) FILE=context_slot ;;
            verify_session_selection_routing) FILE=selection_routing ;;
            *) fail 'unexpected session selection entry' ;;
        esac
        if [[ "${ENTRY}" == verify_session_context_step || "${ENTRY}" == verify_session_context_empty ||
              "${ENTRY}" == verify_session_context_caller ]]; then
            EXTRA+=" -D FORMAL_ESKF_PROOF_SELECTION_WATCH=${SLOT}"
            [[ -z "${CONTEXT_SLOTS[${ENTRY}-${SLOT}]+x}" ]] || fail 'duplicate context frame slot'
            CONTEXT_SLOTS[${ENTRY}-${SLOT}]=1
        fi
        if [[ "${ENTRY}" == verify_session_ring_search ]]; then
            EXTRA+=" -D FORMAL_ESKF_PROOF_SELECTION_CURSOR=${CURSOR}"
            [[ -z "${VISITED[${SOURCE}-${CURSOR}]+x}" ]] || fail 'duplicate selection cursor partition'
            VISITED[${SOURCE}-${CURSOR}]=1
        fi
        if [[ "${ENTRY}" == verify_session_ring_retirement ]]; then
            EXTRA+=" -D FORMAL_ESKF_PROOF_SELECTION_SLOT=${SLOT}"
            [[ -z "${FRAME_SLOTS[${SOURCE}-${SLOT}]+x}" ]] || fail 'duplicate retirement slot partition'
            FRAME_SLOTS[${SOURCE}-${SLOT}]=1
        fi
        shift
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/session/${FILE}.cpp" ]] || fail 'session selection source changed'
        [[ "${ESBMC_ARGUMENTS[*]}" == "${PREFIX}${ORIGINAL_ARGS[*]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}" ]] || fail 'session selection configuration/overlay changed'
        [[ "$*" == "--proof-memory 6g --proof-unwind ${UNWIND} --proof-timeout 240s --64 --array-flattener --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --z3 --fp2bv${SOLVER}${EXTRA}" ]] || fail 'session selection domain/solver changed'
        COUNT=$((COUNT + 1))
    }
    run_session_selection_suite
    [[ "${COUNT}" == 1195 && "${#CONTEXT_SLOTS[@]}" == 384 && "${#CALLER_SLOTS[@]}" == 384 && "${#VISITED[@]}" == 208 && "${#FRAME_SLOTS[@]}" == 208 ]] || fail 'session selection coverage incomplete'
    local CHECK_SOURCE CHECK_CURSOR CHECK_CAPACITY CHECK_CONTEXT
    for CHECK_CONTEXT in step empty caller; do
        for ((CHECK_CURSOR=0; CHECK_CURSOR<128; ++CHECK_CURSOR)); do
            [[ -n "${CONTEXT_SLOTS[verify_session_context_${CHECK_CONTEXT}-${CHECK_CURSOR}]+x}" ]] || fail 'missing context frame slot'
        done
    done
    for CHECK_SOURCE in 0 1 2; do
        case "${CHECK_SOURCE}" in 0) CHECK_CAPACITY=16 ;; 1) CHECK_CAPACITY=64 ;; 2) CHECK_CAPACITY=128 ;; esac
        for ((CHECK_CURSOR=0; CHECK_CURSOR<128; ++CHECK_CURSOR)); do
            [[ -n "${CALLER_SLOTS[${CHECK_SOURCE}-${CHECK_CURSOR}]+x}" ]] || fail 'missing selection caller slot'
        done
        for ((CHECK_CURSOR=0; CHECK_CURSOR<CHECK_CAPACITY; ++CHECK_CURSOR)); do
            [[ -n "${VISITED[${CHECK_SOURCE}-${CHECK_CURSOR}]+x}" ]] || fail 'missing selection cursor partition'
            [[ -n "${FRAME_SLOTS[${CHECK_SOURCE}-${CHECK_CURSOR}]+x}" ]] || fail 'missing retirement slot partition'
        done
    done
)

check_session_reporting_arguments()
(
    local COUNT=0
    local ORIGINAL_ARGS=("${ESBMC_ARGUMENTS[@]}")
    verify()
    {
        local ENTRY="${1#verify_diagnostic_}" FORMAT=1 EXTRA=''
        if [[ "$1" == verify_session_reporting_* ]]; then
            local FILE=diagnostic_records MEMORY='' UNWIND=460
            case "$1" in
                verify_session_reporting_snapshot) FILE=diagnostic_snapshot; UNWIND=4609 ;;
                verify_session_reporting_frame)
                    FILE=diagnostic_frame; MEMORY='--proof-memory 6g '; UNWIND=4609
                    EXTRA=" -D FORMAL_ESKF_PROOF_REPORT_DRAIN=${DRAIN} -D FORMAL_ESKF_PROOF_REPORT_FRAME=${FRAME} -D FORMAL_ESKF_PROOF_SETTINGS_ARRAY=$((FRAME >= 5))" ;;
                verify_session_reporting_height) EXTRA=" -D FORMAL_ESKF_PROOF_REPORT_GROUP=${GROUP}" ;;
                verify_session_reporting_selection|verify_session_reporting_admission)
                    EXTRA=" -D FORMAL_ESKF_PROOF_REPORT_SOURCE=${SOURCE}" ;;
            esac
            [[ "${SOURCE_FILE}" == "${PROOF_DIR}/session/${FILE}.cpp" ]] || fail 'session reporting source changed'
            [[ "${ESBMC_ARGUMENTS[*]}" == "${ORIGINAL_ARGS[*]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}" ]] || fail 'session reporting configuration changed'
            shift
            [[ "$*" == "${MEMORY}--proof-unwind ${UNWIND} --proof-timeout 180s --64 --array-flattener --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --z3 --fp2bv --multi-property${EXTRA}" ]] || fail 'session reporting domain/solver changed'
            COUNT=$((COUNT + 1))
            return
        fi
        shift
        case "${ENTRY}" in
            evaluate|reset|source) ;;
            record|check) FORMAT="${BINARY64}"; EXTRA=" -D FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=${SIZE}" ;;
            *) fail 'unknown diagnostic reporting entry' ;;
        esac
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/session/diagnostic_events.cpp" ]] || fail 'reporting source changed'
        [[ "$*" == "--proof-unwind 32 --proof-timeout 120s --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=${FORMAT}${EXTRA} --z3 --fp2bv --multi-property" ]] || fail 'reporting domain/solver changed'
        [[ "${ESBMC_ARGUMENTS[*]}" == "${ORIGINAL_ARGS[*]}" ]] || fail 'reporting flags changed'
        COUNT=$((COUNT + 1))
    }
    run_session_reporting_suite
    [[ "${COUNT}" == 50 ]] || fail 'diagnostic reporting coverage incomplete'
)

check_session_control_arguments()
(
    local COUNT=0
    local ORIGINAL_ARGS=("${ESBMC_ARGUMENTS[@]}")
    verify()
    {
        local ENTRY="${1#verify_session_}" EXPECTED_SOURCE EXTRA='--z3 --fp2bv'
        local PREFIX='--proof-unwind 230 --proof-timeout 120s --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --multi-property'
        shift
        case "${ENTRY}" in
            status|timing_status|recent) EXPECTED_SOURCE=control ;;
            gravity_configuration|magnetic_configuration|position_configuration|gnss_configuration|configuration_view)
                EXPECTED_SOURCE=configuration ;;
            settings_imu_history|settings_output_history|settings_observation_history)
                EXPECTED_SOURCE=settings_history; EXTRA='--cvc5'
                if [[ "${ENTRY}" == settings_output_history ]]; then
                    EXTRA='--z3 --fp2bv --multi-property'
                fi
                PREFIX='--proof-memory 6g --proof-unwind 230 --proof-timeout 180s --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_SETTINGS_ARRAY=1' ;;
            settings_navigation_owners|settings_inertial_owners|settings_aiding_owners|settings_diagnostics_owners)
                EXPECTED_SOURCE=settings_owners; EXTRA='--z3 --fp2bv --multi-property'
                PREFIX='--proof-memory 6g --proof-unwind 460 --proof-timeout 180s --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1' ;;
            begin_protocol|completion_protocol)
                EXPECTED_SOURCE=fusion_protocol; EXTRA='--z3 --fp2bv --multi-property'
                PREFIX='--proof-memory 6g --proof-unwind 230 --proof-timeout 240s --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1'
                [[ "${ENTRY}" != completion_protocol ]] || PREFIX+=" -D ESKF_ZUPT=${FRAME}" ;;
            timing_metadata_frame|timing_navigation_frame|timing_inertial_frame|timing_aiding_frame|timing_diagnostics_frame)
                EXPECTED_SOURCE=timing_owners; EXTRA='--z3 --fp2bv --multi-property'
                PREFIX='--proof-memory 6g --proof-unwind 460 --proof-timeout 240s --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1' ;;
            phase_guard) EXPECTED_SOURCE=phase_guards ;;
            timing_configuration) EXPECTED_SOURCE=timing_configuration ;;
            height_warmup|height_timing_frame)
                EXPECTED_SOURCE=height_timing; EXTRA='--cvc5 --unsigned-overflow-check'
                PREFIX='--proof-unwind 230 --proof-timeout 120s --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1' ;;
            imu_configuration)
                EXPECTED_SOURCE=imu_configuration; EXTRA='--cvc5 --unsigned-overflow-check'
                PREFIX='--proof-unwind 230 --proof-timeout 180s --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1' ;;
            output_parameters|output_configuration)
                EXPECTED_SOURCE=output_configuration; EXTRA='--cvc5 --unsigned-overflow-check'
                PREFIX='--proof-unwind 230 --proof-timeout 180s --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1' ;;
            imu_configuration_frame)
                EXPECTED_SOURCE=imu_configuration_frame; EXTRA='--cvc5 --unsigned-overflow-check'
                PREFIX='--proof-unwind 230 --proof-timeout 180s --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1' ;;
            output_configuration_frame)
                EXPECTED_SOURCE=output_configuration_frame; EXTRA='--z3 --unsigned-overflow-check --fp2bv --multi-property'
                PREFIX='--proof-unwind 230 --proof-timeout 180s --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1' ;;
            imu_history_reset|output_history_reset)
                EXPECTED_SOURCE=configuration_storage; EXTRA='--z3 --unsigned-overflow-check --fp2bv'
                PREFIX='--proof-unwind 230 --proof-timeout 120s --64 -D FORMAL_ESKF_PROOF_BINARY64=1' ;;
            imu_configuration_history|output_configuration_history)
                EXPECTED_SOURCE=configuration_history; EXTRA='--cvc5 --unsigned-overflow-check'
                PREFIX='--proof-unwind 230 --proof-timeout 120s --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1' ;;
            observation_configuration)
                EXPECTED_SOURCE=observation_configuration
                EXTRA="--cvc5 --unsigned-overflow-check -D FORMAL_ESKF_PROOF_OBSERVATION_FRAME=${FRAME}"
                if ((FRAME)); then
                    EXTRA="--z3 --fp2bv --multi-property -D FORMAL_ESKF_PROOF_OBSERVATION_FRAME=${FRAME}"
                fi
                PREFIX='--proof-unwind 230 --proof-timeout 180s --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1' ;;
            observation_timing)
                EXPECTED_SOURCE=observation_timing; EXTRA='--cvc5 --unsigned-overflow-check'
                PREFIX='--proof-unwind 230 --proof-timeout 120s --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1' ;;
            timing_formulas)
                EXPECTED_SOURCE=timing_formulas; EXTRA='--cvc5 --unsigned-overflow-check'
                PREFIX='--proof-unwind 5 --proof-timeout 120s --64 --tuple-node-flattener' ;;
            timing_cold_frame)
                EXPECTED_SOURCE=timing_frame; EXTRA='--cvc5'
                PREFIX='--proof-memory 6g --proof-unwind 230 --proof-timeout 240s --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1' ;;
            imu_preflight|observation_preflight|output_preflight|height_preflight)
                EXPECTED_SOURCE=timing_dependencies; EXTRA='--cvc5' ;;
            *) fail 'unknown session control entry' ;;
        esac
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/session/${EXPECTED_SOURCE}.cpp" ]] || fail 'session control source changed'
        [[ "$*" == "${PREFIX} ${EXTRA}" ]] || fail 'session control solver/domain changed'
        [[ "${ESBMC_ARGUMENTS[*]}" == "${ORIGINAL_ARGS[*]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}" ]] || fail 'session control configuration changed'
        COUNT=$((COUNT + 1))
    }
    run_session_control_suite
    [[ "${COUNT}" == 45 ]] || fail 'session control coordinator/producer coverage incomplete'
)

check_session_startup_arguments()
(
    local COUNT=0
    local ORIGINAL_ARGS=("${ESBMC_ARGUMENTS[@]}")
    verify()
    {
        local ENTRY="${1#verify_session_}" EXPECTED_SOURCE EXTRA='--multi-property --z3 --fp2bv' UNWIND=230 TIMEOUT=240s
        shift
        case "${ENTRY}" in
            admission_model|admission_frame_model) EXPECTED_SOURCE=admission_model ;;
            mean_rates) EXPECTED_SOURCE=input_rates; EXTRA='--multi-property --cvc5' ;;
            startup_route) EXPECTED_SOURCE=startup_route ;;
            prior_norm) EXPECTED_SOURCE=prior_norm; EXTRA='--multi-property --cvc5' ;;
            prior_navigation) EXPECTED_SOURCE=prior_navigation; UNWIND=320; TIMEOUT=420s;
                EXTRA='--z3 --fp2bv --multi-property' ;;
            prior_origin_frame|geographic_model) EXPECTED_SOURCE=prior_origin_frame; EXTRA='--cvc5' ;;
            prior_height) EXPECTED_SOURCE=prior_height; EXTRA='--z3 --fp2bv' ;;
            prior_attitude) EXPECTED_SOURCE=prior_attitude; EXTRA='--z3 --fp2bv' ;;
            tilt) EXPECTED_SOURCE=tilt; EXTRA='--z3 --fp2bv' ;;
            verify_startup_rotation|verify_startup_product)
                EXPECTED_SOURCE=arithmetic; EXTRA='--multi-property --cvc5' ;;
            *) fail 'unknown session startup entry' ;;
        esac
        if [[ "${EXPECTED_SOURCE}" == arithmetic ]]; then
            [[ "${SOURCE_FILE}" == "${PROOF_DIR}/initialization/arithmetic.cpp" ]] || fail 'session tilt producer changed'
        else
            [[ "${SOURCE_FILE}" == "${PROOF_DIR}/session/${EXPECTED_SOURCE}.cpp" ]] || fail 'session startup source changed'
        fi
        if [[ "${PROFILE}" == *-frame && "${ENTRY}" != prior_origin_frame ]]; then
            [[ "$*" == "--proof-memory 6g --proof-unwind 460 --proof-timeout ${TIMEOUT} --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --multi-property --z3 --fp2bv -D FORMAL_ESKF_PROOF_STARTUP_FRAME=${FRAME}" ]] || fail 'startup frame arguments changed'
        else
            [[ "$*" == "--proof-unwind ${UNWIND} --proof-timeout ${TIMEOUT} --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 ${EXTRA}" ]] || fail 'session startup solver/domain changed'
        fi
        [[ "${ESBMC_ARGUMENTS[*]}" == "${ORIGINAL_ARGS[*]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}" ]] || fail 'session startup configuration changed'
        COUNT=$((COUNT + 1))
    }
    run_session_startup_suite
    [[ "${COUNT}" == 37 ]] || fail 'session startup producer/model/caller coverage incomplete'
)

check_session_admission_arguments()
(
    local COUNT=0
    local ORIGINAL_ARGS=("${ESBMC_ARGUMENTS[@]}")
    verify()
    {
        local ENTRY="${1#verify_session_}" EXPECTED_SOURCE
        shift
        case "${ENTRY}" in
            vertical_reset|admission_frame) EXPECTED_SOURCE="${ENTRY}" ;;
            startup_admission) EXPECTED_SOURCE=admission ;;
            *) fail 'unknown session admission entry' ;;
        esac
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/session/${EXPECTED_SOURCE}.cpp" ]] || fail 'session admission source changed'
        [[ "$*" == '--proof-unwind 230 --proof-timeout 180s --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --z3 --fp2bv --multi-property' ]] || fail 'session admission solver/domain changed'
        [[ "${ESBMC_ARGUMENTS[*]}" == "${ORIGINAL_ARGS[*]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}" ]] || fail 'session admission configuration changed'
        COUNT=$((COUNT + 1))
    }
    run_session_admission_suite
    [[ "${COUNT}" == 3 ]] || fail 'session admission producer/frame coverage incomplete'
)

check_session_seed_arguments()
(
    local COUNT=0
    local ORIGINAL_ARGS=("${ESBMC_ARGUMENTS[@]}")
    verify()
    {
        local FUNCTION="$1" EXPECTED_SOURCE UNWIND=230 EXTRA=' --z3 --fp2bv'
        shift
        case "${FUNCTION}" in
            verify_session_array_models|verify_session_all_of) EXPECTED_SOURCE=library ;;
            verify_session_context_record|verify_session_context_snapshot|verify_session_context_seed_push|verify_session_startup_context) EXPECTED_SOURCE=context ;;
            verify_session_continuity_seed) EXPECTED_SOURCE=participants ;;
            verify_session_imu_seed|verify_session_output_seed) EXPECTED_SOURCE=participants; EXTRA=' --cvc5' ;;
            verify_session_imu_seed_frame|verify_session_output_seed_frame) EXPECTED_SOURCE=participant_frames; EXTRA+=' --multi-property' ;;
            verify_session_observation_seed) EXPECTED_SOURCE=observation_seed ;;
            verify_session_observation_seed_frame) EXPECTED_SOURCE=observation_frame; EXTRA+=' --multi-property' ;;
            verify_session_seed) EXPECTED_SOURCE=seed; EXTRA+=" --multi-property -D FORMAL_ESKF_PROOF_PRIOR=${PRIOR}" ;;
            verify_session_seed_geography) EXPECTED_SOURCE=seed_geography; UNWIND=320; EXTRA+=' --multi-property' ;;
            *) fail 'unknown session seed entry' ;;
        esac
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/session/${EXPECTED_SOURCE}.cpp" ]] || fail 'session seed source changed'
        if [[ "${PROFILE}" == *-frame && "${FUNCTION}" == verify_session_seed ]]; then
            [[ "$*" == "--proof-memory 6g --proof-unwind 460 --proof-timeout 240s --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 --z3 --fp2bv --multi-property -D FORMAL_ESKF_PROOF_PRIOR=${PRIOR} -D FORMAL_ESKF_PROOF_STARTUP_FRAME=${FRAME}" ]] || fail 'seed frame arguments changed'
        else
            [[ "$*" == "--proof-unwind ${UNWIND} --proof-timeout 240s --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1${EXTRA}" ]] || fail 'session seed solver/domain changed'
        fi
        [[ "${ESBMC_ARGUMENTS[*]}" == "${ORIGINAL_ARGS[*]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}" ]] || fail 'session seed configuration changed'
        COUNT=$((COUNT + 1))
    }
    run_session_seed_suite
    [[ "${COUNT}" == 32 ]] || fail 'session seed producer/transaction coverage incomplete'
)

check_startup_arguments()
(
    local COUNT=0
    local ORIGINAL_ARGS=("${ESBMC_ARGUMENTS[@]}")
    verify()
    {
        local ENTRY="$1" EXPECTED_SOURCE EXTRA=''
        shift
        case "${ENTRY}" in
            verify_startup_configuration|verify_startup_reset|verify_startup_constructor) EXPECTED_SOURCE=configuration ;;
            verify_startup_scale|verify_startup_add|verify_startup_norm|verify_startup_product|verify_startup_rotation) EXPECTED_SOURCE=arithmetic ;;
            verify_startup_normalization) EXPECTED_SOURCE=normalization ;;
            verify_startup_imu_seed) EXPECTED_SOURCE=seed; EXTRA=' --fp2bv -D FORMAL_ESKF_PROOF_ALIAS=0' ;;
            verify_startup_attitude_seed) EXPECTED_SOURCE=seed; EXTRA=" --fp2bv -D FORMAL_ESKF_PROOF_ALIAS=${ALIAS}" ;;
            verify_startup_collection) EXPECTED_SOURCE=collection; EXTRA=" -D FORMAL_ESKF_PROOF_ALIAS=${ALIAS}" ;;
            verify_startup_covariance) EXPECTED_SOURCE=covariance; EXTRA=" -D FORMAL_ESKF_PROOF_ALIAS=${ALIAS}" ;;
            *) fail 'unknown startup entry' ;;
        esac
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/initialization/${EXPECTED_SOURCE}.cpp" ]] || fail 'startup source changed'
        [[ "$*" == "--proof-unwind 230 --proof-timeout 180s --64 --z3 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1${EXTRA}" ]] || fail 'startup solver/domain changed'
        [[ "${ESBMC_ARGUMENTS[*]}" == "${ORIGINAL_ARGS[*]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}" ]] || fail 'startup configuration changed'
        COUNT=$((COUNT + 1))
    }
    run_startup_suite
    [[ "${COUNT}" == 16 ]] || fail 'startup producer/alias coverage incomplete'
)

check_count()
{
    local EXPECTED="$1" PATTERN="$2" ACTUAL
    ACTUAL="$(printf '%s\n' "${PLAN}" | awk -v PATTERN="${PATTERN}" '$0 ~ PATTERN { COUNT++ } END { print COUNT+0 }')"
    [[ "${ACTUAL}" == "${EXPECTED}" ]] || fail "expected ${EXPECTED} profiles matching ${PATTERN}, got ${ACTUAL}"
}

check_property_results()
{
    local REPORT EXIT_CODE=0 ESBMC_COMMAND=property_probe
    # Invoked through run_verifier, including the misleading zero-exit case.
    # shellcheck disable=SC2317
    property_probe()
    {
        printf '%b\n' "${REPORT}"
        return "${EXIT_CODE}"
    }
    REPORT='Properties: 1470 verified ✓ 1470 passed\nVERIFICATION SUCCESSFUL'
    run_verifier --multi-property >/dev/null
    REPORT='Properties: 2 verified \e[32m✓ 2 passed\e[0m\nVERIFICATION SUCCESSFUL'
    run_verifier --multi-property >/dev/null
    REPORT='Generated 3 VCC(s), 0 remaining after simplification (0 assignments)\nVERIFICATION SUCCESSFUL'
    run_verifier --multi-property >/dev/null
    REPORT='Generated 0 VCC(s), 0 remaining after simplification (0 assignments)\nVERIFICATION SUCCESSFUL'
    run_verifier --multi-property >/dev/null
    for REPORT in \
        'Properties: 1470 verified ✓ 1436 passed\nVERIFICATION SUCCESSFUL' \
        'Properties: 2 verified ✓ 1 passed, ? 1 unknown\nVERIFICATION SUCCESSFUL' \
        'Properties: 2 verified ✓ 1 passed, ✓ 1 skipped\nVERIFICATION SUCCESSFUL' \
        'Properties: 2 verified ✓ 1 passed, ✗ 1 failed\nVERIFICATION SUCCESSFUL' \
        'Properties: 2 verified ✓ 2 passed, ? 1 unknown\nVERIFICATION SUCCESSFUL' \
        'Properties: 0 verified\nVERIFICATION SUCCESSFUL' \
        'Properties: many verified ✓ many passed\nVERIFICATION SUCCESSFUL' \
        'Generated 3 VCC(s), 1 remaining after simplification (4 assignments)\nVERIFICATION SUCCESSFUL' \
        'Generated 3 VCC(s), 0 remaining after simplification (0 assignments)' \
        'VERIFICATION SUCCESSFUL'; do
        if run_verifier --multi-property >/dev/null 2>&1; then
            fail 'incomplete multi-property report accepted'
        fi
    done
    REPORT='Properties: 2 verified ✓ 2 passed\nVERIFICATION SUCCESSFUL'
    EXIT_CODE=124
    if run_verifier --multi-property >/dev/null 2>&1; then
        fail 'failed verifier process accepted'
    fi
    EXIT_CODE=0
    REPORT='VERIFICATION SUCCESSFUL'
    run_verifier --z3 >/dev/null
    unset -f property_probe
}

check_plan()
{
    local PLAN SHARD SHARDED='' BINARY64 APPROX COEFFICIENT ALIAS TAYLOR BASE_PROFILE CONFIGURATION SIZE COLUMNS COLUMN SHAPE REGION ROW
    PLAN="$("${RUNNER}" all --list)"
    check_count 64 'session-handoff-binary64-'
    check_count 10075 '^PLAN'
    check_count 10 '[[:space:]]session-height-binary64-(dispatch|geometry|geographic-reset[01]-stage[0-3])[[:space:]]'
    check_count 4 '[[:space:]]session-height-process-binary64-geo[01]-source[01][[:space:]]'
    check_count 23 '[[:space:]]session-height-process-binary64-'
    check_count 182 '[[:space:]]session-cholesky-binary64'
    check_count 410 '[[:space:]]session-update-binary64'
    check_count 25 '[[:space:]]session-navigation-binary64'
    check_count 47 '[[:space:]]session-generated-update-binary64'
    check_count 47 '[[:space:]]session-numerical-binary64'
    check_count 3 '[[:space:]]session-height-update-binary64-mode[012][[:space:]]'
    check_count 2 '[[:space:]]session-noise-binary64-(storage|coefficients)[[:space:]]'
    check_count 15 '[[:space:]]session-aiding-binary64'
    check_count 2 'bias-reset-binary'
    check_count 8 'power-binary'
    check_count 6 '[[:space:]]height-datum-binary64'
    check_count 16 'barometric-binary'
    check_count 28 '[[:space:]]frame-helpers-binary'
    check_count 25 'origin-rebase-binary'
    check_count 13 '[[:space:]]geodesy-binary64-'
    for REGION in non-finite axis general; do
        check_count 1 "geodesy-binary64-inverse-${REGION}[[:space:]]"
    done
    check_count 14 'pcov-generated-binary(32|64)-'
    check_count 10 'reset-generated-binary(32|64)-'
    check_count 94 'correction-generated-binary(32|64)-'
    check_count 104 'step-generated-binary(32|64)-'
    check_count 2 'codegen-binary(32|64)-memory'
    check_count 32 'codegen-ins_.*-binary(32|64)-memory'
    check_count 160 'magnetic-runtime-'
    check_count 74 '[[:space:]]height-'
    check_count 6 'navigation-recovery-binary(32|64)-frame-height-'
    check_count 22 'module-flow-binary64-'
    check_count 39 'module-callers-'
    check_count 3 'delayed-input-'
    check_count 4 'delayed-views-'
    check_count 4 'delayed-seed-'
    check_count 130 'delayed-storage-'
    check_count 409 'delayed-history-'
    check_count 2163 'delayed-observations-'
    check_count 1190 'delayed-output-'
    check_count 595 'session-output-binary64-'
    check_count 4 'step-binary(32|64)-ins-quat[01]-nominal-transaction'
    check_count 36 'accelerometer-binary'
    check_count 1 'accelerometer-double-sample_round'
    check_count 34 'navigation-recovery-'
    check_count 46 'navigation-reset-'
    check_count 42 'ring-buffer-'
    check_count 7 'gnss-lifecycle-'
    check_count 14 'gnss-quality-binary'
    check_count 8 'imu-prediction-binary'
    check_count 14 'imu-inhibition-binary'
    check_count 12 'vertical-health-binary'
    check_count 2 'vertical-health-.*-likelihood_protocol'
    check_count 2 'vertical-health-.*-likelihood_classification'
    check_count 2 'vertical-health-.*-likelihood_ratio'
    check_count 2 'vertical-health-.*-likelihood_frame'
    check_count 2 'vertical-health-.*-initialization'
    check_count 2 'vertical-health-.*-transition'
    check_count 10 'imu-policies-binary'
    check_count 4 'imu-policies-.*-imu_noise-alias'
    check_count 4 'imu-policies-.*-bias_noise-alias'
    check_count 2 'imu-policies-.*-bias_limits'
    check_count 92 'fusion-binary'
    check_count 12 'fusion-.*-preparation'
    check_count 32 'fusion-.*-navigation'
    check_count 48 'fusion-.*-[0-9]+x[0-9]+-alias'
    check_count 24 'magnetic-binary'
    check_count 6 'bias-binary.*-gain15x'
    check_count 24 'bias-binary.*-step15x'
    check_count 48 'bias-binary.*-observation'
    check_count 30 '[[:space:]]innovation-binary'
    check_count 2 'observations-.*-rotation-producer'
    check_count 16 'observations-.*-jacobian'
    check_count 64 'observations-.*-caller-alias'
    check_count 11 'scalar-binary32-'
    check_count 11 'scalar-binary64-'
    check_count 179 'linalg-binary32'
    check_count 179 'linalg-binary64'
    check_count 194 'linalg-binary(32|64)-opaque'
    check_count 164 'linalg-binary(32|64)-solve'
    check_count 70 'linalg-.*-storage-'
    check_count 66 'linalg-.*-access-'
    check_count 20 'linalg-.*-elementwise-'
    check_count 48 'linalg-.*-transpose-'
    check_count 24 'linalg-.*-reductions-'
    check_count 16 'linalg-.*-symmetry-'
    check_count 100 'linalg-.*-block-'
    check_count 4 'linalg-.*-vector3'
    check_count 10 'linalg-.*-product-'
    check_count 14 'quaternion-binary32-witness'
    check_count 8 'algebra-binary32'
    check_count 8 'algebra-binary64'
    check_count 12 'normalization-binary32'
    check_count 12 'normalization-binary64'
    check_count 5 'maps-binary32'
    check_count 5 'maps-binary64'
    check_count 5 'rotation-binary32'
    check_count 5 'rotation-binary64'
    check_count 3 '[[:space:]]noise-binary32'
    check_count 3 '[[:space:]]noise-binary64'
    check_count 4 'injection-binary32'
    check_count 4 'injection-binary64'
    check_count 5 'jacobian-binary32'
    check_count 5 'jacobian-binary64'
    check_count 38 '[[:space:]]reset-binary32'
    check_count 38 '[[:space:]]reset-binary64'
    check_count 15 'pcov-binary32'
    check_count 15 'pcov-binary64'
    check_count 55 'step-binary32'
    check_count 55 'step-binary64'
    check_count 182 '[[:space:]]solve-binary32'
    check_count 182 '[[:space:]]solve-binary64'
    check_count 106 '[[:space:]]correction-binary32'
    check_count 106 '[[:space:]]correction-binary64'
    check_count 42 'step-correction-binary32'
    check_count 42 'step-correction-binary64'
    check_count 82 '[[:space:]](prediction-binary32|state-binary32|scalar-contract-binary32)'
    check_count 82 '[[:space:]](prediction-binary64|state-binary64|scalar-contract-binary64)'
    check_count 0 'shared'
    check_count 24 'attitude-summary-translation'
    check_count 8 'attitude-summary-ahrs'
    check_count 32 'approx[01].*attitude-summary'
    check_count 16 'approx1.*actual-helper-coefficient'
    check_count 16 'approx0.*exp-summary-helper-coefficient'
    check_count 16 'approx0.*actual-exp-coefficient'
    check_count 66 'approx[01]-standard'
    for BINARY64 in 0 1; do
        for SIZE in 1 2 3; do
            for ALIAS in 0 1 2 3 4; do
                check_count 1 "innovation-binary$((32 + 32 * BINARY64))-size${SIZE}-alias${ALIAS}[[:space:]]"
            done
        done
        for SIZE in 3 15; do
            for COLUMNS in 1 2 3; do
                BASE_PROFILE="step-correction-binary$((32 + 32 * BINARY64))-${SIZE}x${COLUMNS}"
                for ALIAS in 0 1 2 3; do
                    check_count 1 "${BASE_PROFILE}-caller-alias${ALIAS}[[:space:]]"
                done
                check_count 1 "${BASE_PROFILE}-injection-frame[[:space:]]"
                for APPROX in 0 1; do
                    check_count 1 "${BASE_PROFILE}-reset${APPROX}-frame[[:space:]]"
                done
            done
        done
        BASE_PROFILE="correction-binary$((32 + 32 * BINARY64))"
        for SIZE in 3 15; do
            for COLUMNS in 1 2 3; do
                # Independent derivation from P, r, H, V, PHt, delta and I-KH.
                for SHAPE in "${SIZE}x${SIZE}" "${COLUMNS}x1" "${COLUMNS}x${SIZE}" \
                    "${COLUMNS}x${COLUMNS}" "${SIZE}x${COLUMNS}" "${SIZE}x1"; do
                    check_count 1 "${BASE_PROFILE}-finite${SHAPE}[[:space:]]"
                done
            done
        done
        BASE_PROFILE="solve-binary$((32 + 32 * BINARY64))"
        check_count 1 "${BASE_PROFILE}-arithmetic"
        for SIZE in 1 2 3; do
            check_count 1 "${BASE_PROFILE}-factor${SIZE}-coefficients"
            check_count 1 "${BASE_PROFILE}-symmetry${SIZE}"
            for COLUMNS in 1 2 3 15; do
                if ((COLUMNS != SIZE && COLUMNS != 3 && COLUMNS != 15)); then continue; fi
                for ((COLUMN=0; COLUMN<COLUMNS; ++COLUMN)); do
                    check_count 1 "${BASE_PROFILE}-forward${SIZE}x${COLUMNS}-column${COLUMN}[[:space:]]"
                    check_count 1 "${BASE_PROFILE}-backward${SIZE}x${COLUMNS}-column${COLUMN}[[:space:]]"
                done
                check_count 1 "${BASE_PROFILE}-orchestration${SIZE}x${COLUMNS}-alias0"
                if ((SIZE == COLUMNS)); then
                    check_count 1 "${BASE_PROFILE}-orchestration${SIZE}x${COLUMNS}-alias1"
                fi
                for ALIAS in 0 1 2 3 4; do
                    if ((ALIAS >= 2 && SIZE != COLUMNS)); then continue; fi
                    check_count 1 "${BASE_PROFILE}-left${SIZE}x${COLUMNS}-alias${ALIAS}"
                    check_count 1 "${BASE_PROFILE}-right${SIZE}x${COLUMNS}-alias${ALIAS}"
                done
            done
        done
        for CONFIGURATION in ahrs ins; do
            for APPROX in 0 1; do
                BASE_PROFILE="step-binary$((32 + 32 * BINARY64))-${CONFIGURATION}"
                check_count 1 "${BASE_PROFILE}-quat${APPROX}-nominal-frame"
                for ALIAS in 0 1 2 3; do
                    check_count 1 "${BASE_PROFILE}-quat${APPROX}-prediction-alias${ALIAS}"
                done
                for ALIAS in 0 1 2 3 4 5 6 7; do
                    check_count 1 "${BASE_PROFILE}-reset${APPROX}-injection-alias${ALIAS}"
                done
            done
        done
        BASE_PROFILE="pcov-binary$((32 + 32 * BINARY64))"
        check_count 1 "${BASE_PROFILE}-actual-rotation"
        check_count 1 "${BASE_PROFILE}-actual-quaternion-validation"
        check_count 1 "${BASE_PROFILE}-ahrs-actual-noise[[:space:]]"
        check_count 1 "${BASE_PROFILE}-ins-actual-noise[[:space:]]"
        check_count 1 "${BASE_PROFILE}-ins-actual-noise-storage"
        for APPROX in 0 1; do
            check_count 1 "${BASE_PROFILE}-approx${APPROX}-actual-transition"
            for CONFIGURATION in ahrs ins; do
                for ALIAS in 0 1; do
                    check_count 1 "${BASE_PROFILE}-${CONFIGURATION}-approx${APPROX}-all-ieee-alias${ALIAS}"
                done
            done
        done
        for CONFIGURATION in ahrs ins; do
            BASE_PROFILE="reset-binary$((32 + 32 * BINARY64))-${CONFIGURATION}"
            check_count 1 "${BASE_PROFILE}-actual-product"
            check_count 1 "${BASE_PROFILE}-product-contract-sandwich"
            check_count 1 "${BASE_PROFILE}-actual-finite"
            for ALIAS in 0 1; do
                check_count 1 "${BASE_PROFILE}-actual-finalizer-alias${ALIAS}"
                for APPROX in 0 1; do
                    check_count 1 "${BASE_PROFILE}-approx${APPROX}-all-ieee-alias${ALIAS}"
                done
            done
        done
        check_count 1 "reset-binary$((32 + 32 * BINARY64))-ins-actual-storage"
        for ROW in {0..14}; do
            check_count 1 "reset-binary$((32 + 32 * BINARY64))-ins-actual-access-row${ROW}[[:space:]]"
        done
        check_count 1 "reset-binary$((32 + 32 * BINARY64))-ins-actual-entry"
        check_count 1 "reset-binary$((32 + 32 * BINARY64))-ins-actual-vector-storage"
        check_count 1 "reset-binary$((32 + 32 * BINARY64))-mean-all-ieee"
        check_count 1 "reset-binary$((32 + 32 * BINARY64))-actual-dot"
        BASE_PROFILE="jacobian-binary$((32 + 32 * BINARY64))"
        check_count 1 "${BASE_PROFILE}-actual-finite-producer"
        check_count 1 "${BASE_PROFILE}-actual-boundary-witnesses"
        check_count 1 "${BASE_PROFILE}-all-ieee-flow"
        check_count 1 "${BASE_PROFILE}-entries-branch0"
        check_count 1 "${BASE_PROFILE}-entries-branch1"
        check_count 1 "noise-binary$((32 + 32 * BINARY64))-ahrs-all-ieee"
        check_count 1 "noise-binary$((32 + 32 * BINARY64))-ins-all-ieee"
        check_count 1 "noise-binary$((32 + 32 * BINARY64))-ins-actual-storage"
        BASE_PROFILE="normalization-binary$((32 + 32 * BINARY64))-all-ieee"
        check_count 2 "${BASE_PROFILE}-actual-producer"
        check_count 1 "${BASE_PROFILE}-actual-constructor"
        for ALIAS in 0 1; do
            check_count 1 "injection-binary$((32 + 32 * BINARY64))-ahrs-all-ieee-alias${ALIAS}"
            check_count 1 "injection-binary$((32 + 32 * BINARY64))-ins-all-ieee-alias${ALIAS}"
            check_count 1 "${BASE_PROFILE}-checked-vector-alias${ALIAS}"
            check_count 1 "${BASE_PROFILE}-quaternion-wrapper-alias${ALIAS}"
        done
        for ALIAS in 0 1 2 3 4; do
            check_count 1 "${BASE_PROFILE}-composition-alias${ALIAS}"
        done
        BASE_PROFILE="rotation-binary$((32 + 32 * BINARY64))"
        for COEFFICIENT in 0 1 2; do
            check_count 1 "${BASE_PROFILE}-actual-matrix-row${COEFFICIENT}"
        done
        check_count 1 "${BASE_PROFILE}-matrix-contract-action"
        check_count 1 "${BASE_PROFILE}-actual-matvec-basis"
        BASE_PROFILE="prediction-binary$((32 + 32 * BINARY64))"
        for APPROX in 0 1; do
            for ALIAS in 0 1; do
                check_count 1 "${BASE_PROFILE}-approx${APPROX}.*attitude-summary-ahrs-alias${ALIAS}"
                for COEFFICIENT in 0 1 2; do
                    check_count 1 "${BASE_PROFILE}-approx${APPROX}.*attitude-summary-translation${COEFFICIENT}-alias${ALIAS}"
                done
            done
        done
        for COEFFICIENT in 0 1 2 3; do
            for ALIAS in 0 1; do
                check_count 1 "${BASE_PROFILE}-approx1.*actual-helper-coefficient${COEFFICIENT}-alias${ALIAS}"
                check_count 1 "${BASE_PROFILE}-approx0.*exp-summary-helper-coefficient${COEFFICIENT}-alias${ALIAS}"
            done
            for TAYLOR in 0 1; do
                check_count 1 "${BASE_PROFILE}-approx0.*actual-exp-coefficient${COEFFICIENT}-taylor${TAYLOR}"
            done
        done
    done
    [[ "$(printf '%s\n' "${PLAN}" | cut -f 2,4 | sort -u | wc -l)" == 678 ]] || fail 'entry-point inventory changed'
    [[ "$(printf '%s\n' "${PLAN}" | sort -u | wc -l)" == 10075 ]] || fail 'duplicate planned profile'
    # Every ledger entry has exactly one disposition. Guard the current scope
    # independently of the registration branches in the runner.
    diff -u <(awk -F '\t' '$3 !~ /^(module-flow-|delayed-observations-|height-owner-invariants-binary(32|64)-(selection|transaction)$)/' <<<"${PLAN}") \
        <("${RUNNER}" current --list)
    diff -u <("${RUNNER}" current --list) <("${RUNNER}" --list)
    if "${RUNNER}" quaternion --list --shard 75/75 >/dev/null 2>&1; then
        fail 'an empty shard passed'
    fi
    for SHARD in 1 2 3 4; do
        SHARDED+="$("${RUNNER}" all --list --shard "${SHARD}/4")"$'\n'
    done
    diff -u <(printf '%s\n' "${PLAN}" | sort) <(printf '%s' "${SHARDED}" | sort)
    [[ "$("${RUNNER}" quaternion --list | wc -l)" == 74 ]] || fail 'quaternion selection changed'
    [[ "$("${RUNNER}" rotation --list | wc -l)" == 10 ]] || fail 'rotation dependencies are missing'
    [[ "$("${RUNNER}" prediction --list | wc -l)" == 164 ]] || fail 'prediction selection changed'
    [[ "$("${RUNNER}" prediction32 --list | wc -l)" == 82 ]] || fail 'binary32 selection changed'
    [[ "$("${RUNNER}" prediction64 --list | wc -l)" == 82 ]] || fail 'binary64 selection changed'
    [[ "$("${RUNNER}" startup --list | wc -l)" == 16 ]] || fail 'startup owner/producer inventory changed'
    diff -u <(printf '%s\n' "${PLAN}" | awk '$3 ~ /^startup-binary64-/') <("${RUNNER}" startup --list)
    [[ "$("${RUNNER}" session-seed --list | wc -l)" == 32 ]] || fail 'session seed inventory changed'
    diff -u <(printf '%s\n' "${PLAN}" | awk '$3 ~ /^session-seed-binary64-/') <("${RUNNER}" session-seed --list)
    [[ "$("${RUNNER}" session-admission --list | wc -l)" == 3 ]] || fail 'session admission inventory changed'
    diff -u <(printf '%s\n' "${PLAN}" | awk '$3 ~ /^session-admission-binary64-/') <("${RUNNER}" session-admission --list)
    [[ "$("${RUNNER}" session-control --list | wc -l)" == 45 ]] || fail 'session control dependency inventory changed'
    diff -u <(printf '%s\n' "${PLAN}" | awk '$3 ~ /^session-control-binary64-/') <("${RUNNER}" session-control --list)
    [[ "$("${RUNNER}" bias-stability --list | wc -l)" == 14 ]] || fail 'bias stability inventory changed'
    diff -u <(printf '%s\n' "${PLAN}" | awk '$3 ~ /^bias-stability-/') <("${RUNNER}" bias-stability --list)
    [[ "$("${RUNNER}" session-handoff --list | wc -l)" == 64 ]] || fail 'handoff selection changed'
    diff -u <(printf '%s\n' "${PLAN}" | awk '$3 ~ /^session-handoff-/') <("${RUNNER}" session-handoff --list)
    [[ "$("${RUNNER}" session-origin --list | wc -l)" == 58 ]] || fail 'origin inventory changed'
    diff -u <(printf '%s\n' "${PLAN}" | awk '$3 ~ /^session-origin-/') <("${RUNNER}" session-origin --list)
    [[ "$("${RUNNER}" session-frames --list | wc -l)" == 46 ]] || fail 'frame inventory changed'
    diff -u <(printf '%s\n' "${PLAN}" | awk '$3 ~ /^session-frames-/') <("${RUNNER}" session-frames --list)
    [[ "$("${RUNNER}" session-geography --list | wc -l)" == 29 ]] || fail 'session geographic producer inventory changed'
    diff -u <(printf '%s\n' "${PLAN}" | awk '$3 ~ /^session-(frame-helpers|height-datum|geodesy)-/') <("${RUNNER}" session-geography --list)
    [[ "$("${RUNNER}" session-output-rebase --list | wc -l)" == 132 ]] || fail 'output rebase inventory changed'
    diff -u <(printf '%s\n' "${PLAN}" | awk '$3 ~ /^session-output-rebase-/') <("${RUNNER}" session-output-rebase --list)
    [[ "$("${RUNNER}" session-coordinate --list | wc -l)" == 4 ]] || fail 'coordinate inventory changed'
    diff -u <(printf '%s\n' "${PLAN}" | awk '$3 ~ /^session-coordinate-/') <("${RUNNER}" session-coordinate --list)
    [[ "$("${RUNNER}" session-feedback --list | wc -l)" == 71 ]] || fail 'feedback inventory changed'
    diff -u <(printf '%s\n' "${PLAN}" | awk '$3 ~ /^session-feedback-/') <("${RUNNER}" session-feedback --list)
    [[ "$("${RUNNER}" session-prediction --list | wc -l)" == 308 ]] || fail 'prediction inventory changed'
    diff -u <(printf '%s\n' "${PLAN}" | awk '$3 ~ /^session-prediction-/') <("${RUNNER}" session-prediction --list)
    [[ "$("${RUNNER}" session-selection --list | wc -l)" == 1195 ]] || fail 'session selection inventory changed'
    diff -u <(printf '%s\n' "${PLAN}" | awk '$3 ~ /^session-selection-/') <("${RUNNER}" session-selection --list)
    [[ "$("${RUNNER}" session-reporting --list | wc -l)" == 50 ]] || fail 'diagnostic reporting inventory changed'
    diff -u <(printf '%s\n' "${PLAN}" | awk '$3 ~ /^session-reporting-/') <("${RUNNER}" session-reporting --list)
    [[ "$("${RUNNER}" session-construction --list | wc -l)" == 18 ]] || fail 'constructor dependency inventory changed'
    diff -u <(printf '%s\n' "${PLAN}" | awk '$3 ~ /^session-construction-binary64-/') <("${RUNNER}" session-construction --list)
    for SIZE in 1x1 3x1 3x3 15x15; do
        check_count 1 "session-construction-binary64-zero-${SIZE}-model0"
        check_count 1 "session-construction-binary64-zero-${SIZE}-model1"
    done
    [[ "$("${RUNNER}" session-startup --list | wc -l)" == 40 ]] || fail 'session startup dependency inventory changed'
    diff -u <(printf '%s\n' "${PLAN}" | awk '$3 ~ /^session-(admission|startup)-binary64-/') <("${RUNNER}" session-startup --list)
    [[ "$("${RUNNER}" output-feedback --list | wc -l)" == 522 ]] || fail 'output feedback partitions changed'
    diff -u <(printf '%s\n' "${PLAN}" | awk '$3 ~ /^delayed-output-binary(32|64)-(feedback-|interval$|translation_step|commit_step|commit_finish)/') <("${RUNNER}" output-feedback --list)
    [[ "$("${RUNNER}" output-reset --list | wc -l)" == 388 ]] || fail 'output reset partitions changed'
    diff -u <(printf '%s\n' "${PLAN}" | awk '$3 ~ /^delayed-output-binary(32|64)-(reset-|transform-)/') <("${RUNNER}" output-reset --list)
    local OUTPUT_KIND EXPECTED_OUTPUT
    for OUTPUT_KIND in prediction feedback reset; do
        case "${OUTPUT_KIND}" in prediction) EXPECTED_OUTPUT=140 ;; feedback) EXPECTED_OUTPUT=261 ;; reset) EXPECTED_OUTPUT=194 ;; esac
        [[ "$("${RUNNER}" "session-output-${OUTPUT_KIND}" --list | wc -l)" == "${EXPECTED_OUTPUT}" ]] || fail 'session output partitions changed'
        diff -u <("${RUNNER}" "output-${OUTPUT_KIND}" --list | awk '$3 ~ /^delayed-output-binary64-/ {sub("delayed-output", "session-output", $3); print $1 "\t" $2 "\t" $3 "\t" $4}') <("${RUNNER}" "session-output-${OUTPUT_KIND}" --list)
    done
    local OUTPUT_PLAN
    OUTPUT_PLAN="$("${RUNNER}" output-prediction --list)"
    [[ "$(printf '%s\n' "${OUTPUT_PLAN}" | wc -l)" == 312 ]] || fail 'output prediction dependency/partition coverage changed'
    diff -u <(printf '%s\n' "${PLAN}" | awk '($2 ~ /\/algebra\.cpp$/ && $4 == "verify_product") || ($2 ~ /\/normalization\.cpp$/ && $3 ~ /-(actual-producer|actual-constructor|checked-vector-alias0|composition-alias0)$/) || ($2 ~ /\/maps\.cpp$/ && $4 ~ /^verify_(scalar_wrappers|squared_norm_producer|exp_behavior)$/) || ($3 ~ /^delayed-output-/ && $2 ~ /\/output\/(owner|state|seed|advance|rate|storage|configuration|prediction|prediction_frame)\.cpp$/) || $2 ~ /\/imu_producers\.cpp$/ || $3 ~ /^delayed-input-/ || $3 ~ /^step-binary(32|64)-ins-quat0-nominal-(frame|transaction)$/ || $3 ~ /^step-binary(32|64)-ins-rotation-frame$/') \
        <(printf '%s\n' "${OUTPUT_PLAN}")
    [[ "$("${RUNNER}" noise --list | wc -l)" == 6 ]] || fail 'noise configuration/dependency coverage changed'
    [[ "$("${RUNNER}" injection --list | wc -l)" == 8 ]] || fail 'injection configuration/alias coverage changed'
    [[ "$("${RUNNER}" jacobian --list | wc -l)" == 10 ]] || fail 'Jacobian flow/entries/dependency coverage changed'
    [[ "$("${RUNNER}" reset --list | wc -l)" == 76 ]] || fail 'reset configuration/mode/alias/dependency coverage changed'
    [[ "$("${RUNNER}" pcov --list | wc -l)" == 30 ]] || fail 'covariance prediction configuration/mode/alias/dependency coverage changed'
    [[ "$("${RUNNER}" pcov-generated --list | wc -l)" == 14 ]] || fail 'generated covariance composition coverage changed'
    [[ "$("${RUNNER}" codegen --list | wc -l)" == 34 ]] || fail 'generated kernel scalar coverage changed'
    [[ "$("${RUNNER}" step --list | wc -l)" == 194 ]] || fail 'step configuration/mode/frame coverage changed'
    [[ "$("${RUNNER}" step-correction --list | wc -l)" == 84 ]] || fail 'correction transaction/frame coverage changed'
    [[ "$("${RUNNER}" solve --list | wc -l)" == 364 ]] || fail 'solve scalar/column/alias coverage changed'
    [[ "$("${RUNNER}" correction --list | wc -l)" == 212 ]] || fail 'correction caller/producer coverage changed'
    [[ "$("${RUNNER}" linalg --list | wc -l)" == 358 ]] || fail 'linalg operation/backend/shape coverage changed'
    [[ "$("${RUNNER}" scalar --list | wc -l)" == 40 ]] || fail 'scalar format/alias/dependency coverage changed'
    [[ "$("${RUNNER}" observations --list | wc -l)" == 82 ]] || fail 'observation model/format/alias coverage changed'
    [[ "$("${RUNNER}" innovation --list | wc -l)" == 30 ]] || fail 'innovation format/size/alias coverage changed'
    [[ "$("${RUNNER}" bias --list | wc -l)" == 78 ]] || fail 'bias gain/transaction/wrapper coverage changed'
    [[ "$("${RUNNER}" magnetic --list | wc -l)" == 26 ]] || fail 'magnetic producer/caller coverage changed'
    [[ -z "$(comm -23 <("${RUNNER}" magnetic --list | sort) <(printf '%s\n' "${PLAN}" | sort))" ]] || fail 'magnetic dependency missing from all'
    [[ "$("${RUNNER}" fusion --list | wc -l)" == 92 ]] || fail 'fusion selection changed'
    [[ "$("${RUNNER}" imu-policies --list | wc -l)" == 10 ]] || fail 'IMU policies selection changed'
    [[ "$("${RUNNER}" ring-buffer --list | wc -l)" == 42 ]] || fail 'ring buffer selection changed'
    [[ "$("${RUNNER}" delayed-views --list | wc -l)" == 4 ]] || fail 'delayed view selection changed'
    # The standalone scalar selection reuses, rather than duplicates, old proofs.
    [[ -z "$(comm -23 <("${RUNNER}" scalar --list | sort) <(printf '%s\n' "${PLAN}" | sort))" ]] ||
        fail 'scalar dependency profile is not in the full inventory'
}

check_bias_reset_arguments()
(
    local COUNT=0
    verify()
    {
        local OPTIONS=" $* "
        [[ "$1" == verify_bias_reset && "${SOURCE_FILE}" == "${PROOF_DIR}/bias_reset.cpp" &&
           "${PROFILE}" == "bias-reset-binary$((32 + 32 * COUNT))-all-ieee" &&
           "${OPTIONS}" == *" -D FORMAL_ESKF_PROOF_BINARY64=${COUNT} "* &&
           "${OPTIONS}" == *' --proof-unwind 20 '* && "${OPTIONS}" == *' --64 '* ]] ||
            fail 'bias reset source, profile or complete format coverage changed'
        shift
        check_solver_arguments "$@"
        COUNT=$((COUNT + 1))
    }
    run_bias_reset_suite
    [[ "${COUNT}" == 2 ]] || fail 'missing bias reset format'
)

check_geodesy_arguments()
(
    local COUNT=0
    local -A SEEN=()
    verify()
    {
        local ENTRY="$1" OPTIONS=" $* "
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/geodesy.cpp" ]] || fail 'wrong geodesy source'
        [[ "${OPTIONS}" == *' -D FORMAL_ESKF_PROOF_BINARY64=1 '* ]] || fail 'geodesy must use binary64'
        if [[ "${ENTRY}" == verify_geodetic_inverse ]]; then
            [[ "${PROFILE}" == "geodesy-binary64-inverse-${REGIONS[REGION]}" ]] || fail 'wrong inverse region label'
            [[ "${OPTIONS}" == *" -D FORMAL_ESKF_PROOF_INVERSE_REGION=${REGION} "* ]] || fail 'wrong inverse region definition'
            SEEN["inverse:${REGION}"]=1
        elif [[ "${ENTRY}" == verify_ned_origin ]]; then
            [[ "${OPTIONS}" == *' -D FORMAL_ESKF_PROOF_ORIGIN_CONTRACT=1 '* ]] || fail 'origin caller lost its producer boundary'
            SEEN["${ENTRY}"]=1
        elif [[ "${ENTRY}" == verify_ned_position ]]; then
            [[ "${OPTIONS}" == *" -D FORMAL_ESKF_PROOF_REVERSE=${REVERSE} "* &&
               "${OPTIONS}" == *" -D FORMAL_ESKF_PROOF_ALIAS=${ALIAS} "* ]] || fail 'wrong NED direction/alias definition'
            SEEN["position:${REVERSE}:${ALIAS}"]=1
        else
            SEEN["${ENTRY}"]=1
        fi
        shift
        check_solver_arguments "$@"
        COUNT=$((COUNT + 1))
    }
    run_geodesy_suite
    [[ "${COUNT}" == 13 && "${#SEEN[@]}" == 13 ]] || fail 'missing or duplicated geodesy profiles'
)

check_codegen_arguments()
(
    local COUNT=0
    verify()
    {
        local ENTRY="$1" EXPECTED
        shift
        EXPECTED="--proof-unwind 16 --proof-timeout 90s --proof-memory 3g -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
        if [[ "${SOURCE_FILE}" == "${PROOF_DIR}/codegen.cpp" ]]; then
            [[ "${ENTRY}" == verify_codegen_memory && "${PROFILE}" == "codegen-binary$((32 + 32 * BINARY64))-memory" ]] || fail 'wrong covariance profile'
        else
            [[ "${SOURCE_FILE}" == "${PROOF_DIR}/codegen_products.cpp" && "${ENTRY}" == verify_product_memory ]] || fail 'wrong product source/entry'
            [[ "${PROFILE}" == "codegen-${KERNEL}-binary$((32 + 32 * BINARY64))-memory" ]] || fail 'wrong product profile'
            EXPECTED+=" -D PROVE_${KERNEL^^}"
        fi
        [[ "$*" == "${EXPECTED}" ]] || fail 'wrong codegen arguments'
        COUNT=$((COUNT + 1))
    }
    run_codegen_suite
    [[ "${COUNT}" == 34 ]] || fail 'incomplete codegen profiles'
)

check_ring_buffer_arguments()
(
    local COUNT=0
    verify()
    {
        local ENTRY="$1"
        shift
        local EXPECTED_TIMEOUT=180s
        if [[ "${KIND}" == selection && "${CAPACITY}" == 8 ]]; then
            EXPECTED_TIMEOUT=600s
        fi
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/ring_buffer.cpp" &&
            "${PROFILE}" == "ring-buffer-word${WORD_BITS}-capacity${CAPACITY}-${KIND}" &&
            "${ENTRY}" == "verify_buffer_${KIND}" &&
            "$*" == "--proof-unwind $((CAPACITY + 2)) --proof-timeout ${EXPECTED_TIMEOUT} --proof-memory 2g --boolector --${WORD_BITS} -D FORMAL_ESKF_PROOF_CAPACITY=${CAPACITY}" ]] ||
            fail 'wrong ring buffer proof arguments'
        COUNT=$((COUNT + 1))
    }
    run_ring_buffer_suite
    [[ "${COUNT}" == 42 ]] || fail 'ring buffer proof configuration missing'
)

check_magnetic_runtime_arguments()
(
    local COUNT=0
    verify()
    {
        local ENTRY="$1"
        shift
        if [[ "${SOURCE_FILE}" == "${PROOF_DIR}/magnetic_fusion.cpp" ]]; then
            [[ "${ENTRY}" == verify_magnetic_fusion && "$*" == "--proof-unwind 226 --bitwuzla -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} -D FORMAL_ESKF_PROOF_STATE_SIZE=${SIZE} -D FORMAL_ESKF_PROOF_STEP_ALIAS=${ALIAS} -D ESKF_MAG_TILT=1" ]] || fail 'wrong magnetic fusion arguments'
            COUNT=$((COUNT + 1))
            return
        fi
        if [[ "${PROFILE}" == magnetic-runtime-solve-* ]]; then
            local BASE="--proof-unwind 16 --cvc5 -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
            case "${SOURCE_FILE}" in
                "${PROOF_DIR}/magnetic_scalar.cpp")
                    [[ "${ENTRY}" == "verify_${KIND}" && "$*" == "${BASE}" ]] || fail 'wrong general scalar bridge arguments' ;;
                "${PROOF_DIR}/magnetic_check.cpp")
                    if [[ "${ENTRY}" == verify_magnetic_forward_frame ]]; then
                        [[ "$*" == "${BASE} -D FORMAL_ESKF_PROOF_MAG_SOLVE_BACKEND=1" ]] || fail 'wrong solve-backend rotation arguments'
                    else
                        [[ "${ENTRY}" == verify_magnetic_check && "$*" == "${BASE} -D FORMAL_ESKF_PROOF_MAG_SOLVE_BACKEND=1 -D FORMAL_ESKF_PROOF_MAG_CHECK_CONTRACT=1 -D FORMAL_ESKF_PROOF_MAG_HEALTH_ALIAS=${ALIAS} -D FORMAL_ESKF_PROOF_MAG_CHECK_VALUES=${VALUES}" ]] || fail 'wrong solve-backend field arguments'
                    fi ;;
                "${PROOF_DIR}/magnetic_observation.cpp")
                    [[ "${ENTRY}" == "$([[ "${CONTRACT}" == 0 ]] && printf verify_magnetic_inverse_frame || printf verify_magnetic_observation)" && "$*" == "${BASE} -D FORMAL_ESKF_PROOF_MAG_SOLVE_BACKEND=1 -D FORMAL_ESKF_PROOF_MAG_OBSERVATION_CONTRACT=${CONTRACT}" ]] || fail 'wrong solve-backend observation arguments' ;;
                *) fail 'unknown solve-backend magnetic source' ;;
            esac
            COUNT=$((COUNT + 1))
            return
        fi
        if [[ "${SOURCE_FILE}" == "${PROOF_DIR}/magnetic_observation.cpp" ]]; then
            [[ "${ENTRY}" == verify_magnetic_inverse_frame && "${CONTRACT}" == 0 || "${ENTRY}" == verify_magnetic_observation && "${CONTRACT}" == 1 ]] || fail 'wrong magnetic observation producer/caller'
            [[ "$*" == "--proof-unwind 16 --cvc5 -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} -D FORMAL_ESKF_PROOF_MAG_OBSERVATION_CONTRACT=${CONTRACT}" ]] || fail 'wrong magnetic observation arguments'
            COUNT=$((COUNT + 1))
            return
        fi
        if [[ "${SOURCE_FILE}" == "${PROOF_DIR}/magnetic_model.cpp" ]]; then
            if [[ "${ENTRY}" == verify_model_initialize ]]; then
                [[ "$*" == "--proof-unwind 16 --cvc5 -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} -D FORMAL_ESKF_PROOF_MODEL_LEVEL_ALIAS=${ALIAS}" ]] || fail 'wrong magnetic model initialization arguments'
            else
                [[ "${ENTRY}" == "verify_model_${KIND}" && "$*" == "--proof-unwind 16 --cvc5 -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" ]] || fail 'wrong magnetic model arguments'
            fi
            COUNT=$((COUNT + 1))
            return
        fi
        if [[ "${SOURCE_FILE}" == "${PROOF_DIR}/magnetic_reset_ins.cpp" ]]; then
            [[ "${ENTRY}" == verify_magnetic_reset_ins && "$*" == "--proof-unwind 226 --bitwuzla -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} -D FORMAL_ESKF_PROOF_ALIAS=${ALIAS}" ]] || fail 'wrong INS reset covariance arguments'
            COUNT=$((COUNT + 1))
            return
        fi
        if [[ "${PROFILE}" == *-reset_flow15-* || "${PROFILE}" == *-reset_transaction15-* ]]; then
            [[ "${SOURCE_FILE}" == "${PROOF_DIR}/magnetic_reset_flow.cpp" ]] || fail 'wrong INS reset source'
            if [[ "${ENTRY}" == verify_magnetic_reset_flow ]]; then
                [[ "$*" == "--proof-unwind 226 --bitwuzla -D FORMAL_ESKF_PROOF_STATE_SIZE=15 -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} -D FORMAL_ESKF_PROOF_RESET_VALUES=${VALUES}" ]] || fail 'wrong INS reset helper arguments'
            else
                [[ "${ENTRY}" == verify_magnetic_reset_transaction && "$*" == "--proof-unwind 226 --bitwuzla -D FORMAL_ESKF_PROOF_STATE_SIZE=15 -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} -D FORMAL_ESKF_PROOF_RESET_PUBLIC=1 -D FORMAL_ESKF_PROOF_ALIAS=${ALIAS}" ]] || fail 'wrong INS reset transaction arguments'
            fi
            COUNT=$((COUNT + 1))
            return
        fi
        if [[ "${SOURCE_FILE}" == "${PROOF_DIR}/magnetic_reset_flow.cpp" ]]; then
            if [[ "${ENTRY}" == verify_magnetic_reset_flow ]]; then
                [[ "$*" == "--proof-unwind 16 --cvc5 -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} -D FORMAL_ESKF_PROOF_RESET_VALUES=${VALUES}" ]] || fail 'wrong magnetic reset flow arguments'
            else
                [[ "${ENTRY}" == verify_magnetic_reset_transaction && "$*" == "--proof-unwind 16 --cvc5 -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} -D FORMAL_ESKF_PROOF_RESET_PUBLIC=1 -D FORMAL_ESKF_PROOF_ALIAS=${ALIAS}" ]] || fail 'wrong magnetic reset transaction arguments'
            fi
            COUNT=$((COUNT + 1))
            return
        fi
        if [[ "${SOURCE_FILE}" == "${PROOF_DIR}/magnetic_reset.cpp" ]]; then
            [[ "${ENTRY}" == verify_magnetic_reset_covariance && "$*" == "--proof-unwind 226 --cvc5 -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} -D FORMAL_ESKF_PROOF_MAG_RESET_SIZE=${SIZE} -D FORMAL_ESKF_PROOF_ALIAS=${ALIAS}" ]] || fail 'wrong magnetic covariance reset arguments'
            COUNT=$((COUNT + 1))
            return
        fi
        if [[ "${SOURCE_FILE}" == "${PROOF_DIR}/magnetometer_lifecycle.cpp" ]]; then
            [[ "${ENTRY}" == "verify_mag_lifecycle_${KIND}" ]] || fail 'wrong magnetic lifecycle entry'
            if [[ "${KIND}" == fusion ]]; then
                [[ "$*" == "--proof-unwind 16 --z3 --no-slice" ]] || fail 'wrong magnetic feedback arguments'
            else
                [[ "$*" == "--proof-unwind 16 --cvc5" ]] || fail 'wrong magnetic lifecycle arguments'
            fi
            COUNT=$((COUNT + 1))
            return
        fi
        if [[ "${SOURCE_FILE}" == "${PROOF_DIR}/magnetic_heading.cpp" ]]; then
            if [[ "${ENTRY}" == verify_heading_update ]]; then
                [[ "$*" == "--proof-unwind 16 -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} -D FORMAL_ESKF_PROOF_HEADING_CALLER=1 -D FORMAL_ESKF_PROOF_HEADING_MODE=${MODE} --cvc5" ]] || fail 'wrong heading history arguments'
            else
                [[ "${ENTRY}" == "verify_heading_${KIND}" && "$*" == "--proof-unwind 16 -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} --cvc5" ]] || fail 'wrong heading producer arguments'
            fi
            COUNT=$((COUNT + 1))
            return
        fi
        if [[ "${SOURCE_FILE}" == "${PROOF_DIR}/magnetic_check.cpp" ]]; then
            if [[ "${ENTRY}" == verify_magnetic_forward_frame ]]; then
                [[ "$*" == "--proof-unwind 16 -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" ]] || fail 'wrong magnetic forward arguments'
            else
                [[ "${ENTRY}" == verify_magnetic_check && "$*" == "--proof-unwind 16 -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} -D FORMAL_ESKF_PROOF_MAG_CHECK_CONTRACT=1 -D FORMAL_ESKF_PROOF_MAG_HEALTH_ALIAS=${ALIAS} -D FORMAL_ESKF_PROOF_MAG_CHECK_VALUES=${VALUES} --cvc5" ]] || fail 'wrong magnetic check arguments'
            fi
            COUNT=$((COUNT + 1))
            return
        fi
        if [[ "${SOURCE_FILE}" == "${PROOF_DIR}/magnetic_field.cpp" ]]; then
            [[ "${ENTRY}" == "verify_magnetic_${KIND/heading_range/heading_value}" && "$*" == "--proof-unwind 16 -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} -D FORMAL_ESKF_PROOF_MAG_GEOMETRY_MODE=${MODE}" ]] || fail 'wrong magnetic geometry arguments'
            COUNT=$((COUNT + 1))
            return
        fi
        if [[ "${SOURCE_FILE}" == "${PROOF_DIR}/magnetic_reference.cpp" ]]; then
            [[ "${ENTRY}" == "verify_reference_${KIND}" && "$*" == "--proof-unwind 16 -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} -D FORMAL_ESKF_PROOF_MAG_REFERENCE_CONTRACT=${CONTRACT} --cvc5" ]] || fail 'wrong magnetic reference arguments'
            COUNT=$((COUNT + 1))
            return
        fi
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/magnetometer_filter.cpp" && "${ENTRY}" == "verify_magnetic_filter_${KIND}" ]] || fail 'wrong magnetic runtime source/entry'
        [[ "$*" == "--proof-unwind 16 -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" ]] || fail 'wrong magnetic runtime arguments'
        COUNT=$((COUNT + 1))
    }
    run_magnetic_runtime_suite
    [[ "${COUNT}" == 160 ]] || fail 'magnetic runtime matrix incomplete'
)

check_accelerometer_arguments()
(
    local COUNT=0
    verify()
    {
        local ENTRY="$1"
        shift
        if [[ "${SOURCE_FILE}" == "${PROOF_DIR}/accelerometer_sample_timing.cpp" ]]; then
            if [[ "${ENTRY}" == verify_sample_round ]]; then
                [[ "${PROFILE}" == accelerometer-double-sample_round && "$*" == '--proof-unwind 16 --bitwuzla' ]] || fail 'wrong round producer arguments'
            else
                [[ "${ENTRY}" == verify_sample_clear && "$*" == "--proof-unwind 16 --bitwuzla -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" ]] || fail 'wrong interval clear arguments'
            fi
            COUNT=$((COUNT + 1))
            return
        fi
        if [[ "${SOURCE_FILE}" == "${PROOF_DIR}/accelerometer_sample_owner.cpp" ]]; then
            [[ "${ENTRY}" == verify_sample_transition && "$*" == "--proof-unwind 16 --bitwuzla --multi-property -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" ]] || fail 'wrong sample owner arguments'
            COUNT=$((COUNT + 1))
            return
        fi
        if [[ "${SOURCE_FILE}" == "${PROOF_DIR}/accelerometer_sample.cpp" ]]; then
            [[ "${ENTRY}" == "verify_sample_${KIND}" && "$*" == "--proof-unwind 16 -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} -D FORMAL_ESKF_PROOF_SAMPLE_CONTRACT=$([[ "${KIND}" == integration ]] && printf 1 || printf 0)" ]] || fail 'wrong accelerometer sample arguments'
            COUNT=$((COUNT + 1))
            return
        fi
        if [[ "${SOURCE_FILE}" == "${PROOF_DIR}/tilt_alignment.cpp" ]]; then
            [[ "${ENTRY}" == "verify_tilt_${KIND}" && "$*" == "--proof-unwind 16 -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} --cvc5" ]] || fail 'wrong tilt alignment arguments'
            COUNT=$((COUNT + 1))
            return
        fi
        if [[ "${SOURCE_FILE}" == "${PROOF_DIR}/accelerometer_fusion.cpp" ]]; then
            [[ "${ENTRY}" == verify_accelerometer_fusion && "$*" == "--proof-unwind 230 -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} -D FORMAL_ESKF_PROOF_STATE_SIZE=${SIZE} -D FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=3 -D FORMAL_ESKF_PROOF_STEP_ALIAS=${ALIAS}" ]] || fail 'wrong accelerometer fusion arguments'
            COUNT=$((COUNT + 1))
            return
        fi
        case "${KIND}" in
            magnitude_initialization|magnitude|conditions) ;;
            *) fail 'unknown accelerometer proof' ;;
        esac
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/accelerometer_runtime.cpp" && "${ENTRY}" == "verify_accelerometer_${KIND}" ]] || fail 'wrong accelerometer source/entry'
        [[ "$*" == "--proof-unwind 16 -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" ]] || fail 'wrong accelerometer arguments'
        COUNT=$((COUNT + 1))
    }
    run_accelerometer_suite
    [[ "${COUNT}" == 37 ]] || fail 'accelerometer matrix incomplete'
)

check_delayed_input_arguments()
(
    local COUNT=0
    verify()
    {
        local ENTRY="$1"
        shift
        case "${PROFILE}" in
            delayed-input-timing)
                [[ "${SOURCE_FILE}" == "${PROOF_DIR}/delayed_input.cpp" && "${ENTRY}" == verify_timing_configuration && "$*" == '--proof-unwind 16 --cvc5' ]] || fail 'wrong timing producer' ;;
            delayed-input-binary*-admission)
                [[ "${SOURCE_FILE}" == "${PROOF_DIR}/delayed_input.cpp" && "${ENTRY}" == verify_imu_input && "$*" == "--proof-unwind 5 --cvc5 -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" ]] || fail 'wrong delayed input producer' ;;
            *) fail 'unknown delayed input profile' ;;
        esac
        COUNT=$((COUNT + 1))
    }
    run_delayed_input_suite
    [[ "${COUNT}" == 3 ]] || fail 'delayed input matrix incomplete'
)

check_delayed_views_arguments()
(
    local COUNT=0
    verify()
    {
        local ENTRY="$1"
        shift
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/delayed_views.cpp" && "${ENTRY}" == "verify_${KIND}_views" &&
           "${PROFILE}" == "delayed-views-binary$((32 + 32 * BINARY64))-${KIND}" ]] || fail 'wrong delayed view source/profile'
        [[ "$*" == "--proof-unwind 70 --proof-timeout 120s --proof-memory 4g --64 --z3 -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" ]] || fail 'wrong delayed view arguments'
        [[ " ${ESBMC_ARGUMENTS[*]} " == *' ESKF_CODEGEN=1 '* ]] || fail 'delayed views must retain deployment codegen selection'
        COUNT=$((COUNT + 1))
    }
    run_delayed_views_suite
    [[ "${COUNT}" == 4 ]] || fail 'delayed view matrix incomplete'
)

check_delayed_seed_arguments()
(
    local COUNT=0
    verify()
    {
        local ENTRY="$1"
        shift
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/imu_seed.cpp" && "${ENTRY}" == "verify_imu_${KIND}" &&
           "${PROFILE}" == "delayed-seed-binary$((32 + 32 * BINARY64))-${KIND}" ]] || fail 'wrong IMU seed source/profile'
        [[ "$*" == "--proof-unwind 70 --proof-timeout 120s --proof-memory 4g --64 --z3 --array-flattener --tuple-sym-flattener -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" ]] || fail 'wrong IMU seed arguments'
        [[ " ${ESBMC_ARGUMENTS[*]} " == *' ESKF_CODEGEN=1 '* ]] || fail 'IMU seed must retain deployment codegen selection'
        COUNT=$((COUNT + 1))
    }
    run_delayed_seed_suite
    [[ "${COUNT}" == 4 ]] || fail 'IMU seed matrix incomplete'
)

check_delayed_storage_arguments()
(
    local COUNT=0 FORMAT SLOT
    local -A VISITED=()
    verify()
    {
        local ENTRY="$1" EXPECTED
        shift
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/imu_storage.cpp" ]] || fail 'wrong IMU storage source'
        [[ " ${ESBMC_ARGUMENTS[*]} " == *' ESKF_CODEGEN=1 '* ]] || fail 'IMU storage codegen selection changed'
        if [[ "${ENTRY}" == verify_imu_frame_equality ]]; then
            EXPECTED="--proof-unwind 5 --proof-timeout 30s --proof-memory 1g --64 --z3 -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} -D FORMAL_ESKF_PROOF_WRITE=0"
            [[ "${PROFILE}" == "delayed-storage-binary$((32 + 32 * BINARY64))-equality" ]] || fail 'wrong frame equality profile'
        else
            [[ "${ENTRY}" == verify_imu_storage && "${PROFILE}" == "delayed-storage-binary$((32 + 32 * BINARY64))-write${WRITE}" ]] || fail 'wrong IMU storage entry/profile'
            EXPECTED="--proof-unwind 70 --proof-timeout 120s --proof-memory 4g --64 --z3 --array-flattener --tuple-sym-flattener -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} -D FORMAL_ESKF_PROOF_WRITE=${WRITE}"
            VISITED["${BINARY64}:${WRITE}"]=1
        fi
        [[ "$*" == "${EXPECTED}" ]] || fail 'wrong IMU storage arguments'
        COUNT=$((COUNT + 1))
    }
    run_delayed_storage_suite
    [[ "${COUNT}" == 130 && "${#VISITED[@]}" == 128 ]] || fail 'IMU storage partition matrix incomplete'
    for FORMAT in 0 1; do
        for ((SLOT = 0; SLOT < 64; ++SLOT)); do
            [[ "${VISITED[${FORMAT}:${SLOT}]:-}" == 1 ]] || fail 'missing IMU storage destination partition'
        done
    done
)

check_delayed_history_arguments()
(
    local COUNT=0 FORMAT INDEX FAMILY SLOT=0
    local -A VISITED=()
    verify()
    {
        local ENTRY="$1" EXPECTED
        shift
        [[ " ${ESBMC_ARGUMENTS[*]} " == *' ESKF_CODEGEN=1 '* ]] || fail 'IMU history codegen selection changed'
        if [[ "${SOURCE_FILE}" == "${PROOF_DIR}/imu_timeline.cpp" ]]; then
            [[ "${PROFILE}" == "delayed-history-temporal-${KIND}" ]] || fail 'wrong temporal profile'
            if [[ "${KIND}" == push || "${KIND}" == completion ]]; then
                [[ "${ENTRY}" == verify_imu_temporal_step ]] || fail 'wrong temporal transition entry'
                EXPECTED="--proof-unwind 70 --proof-timeout 120s --proof-memory 4g --64 --z3 --array-flattener --tuple-sym-flattener -D FORMAL_ESKF_PROOF_COMPLETION=${COMPLETION}"
            else
                [[ "${ENTRY}" == "verify_imu_temporal_${KIND}" ]] || fail 'wrong temporal lemma entry'
                [[ "${KIND}" == initialization || "${KIND}" == configure || "${KIND}" == seed || "${KIND}" == reset || "${KIND}" == empty || "${KIND}" == views ]] || fail 'unknown temporal lemma'
                EXPECTED='--proof-unwind 70 --proof-timeout 120s --proof-memory 4g --64 --z3 --array-flattener --tuple-sym-flattener -D FORMAL_ESKF_PROOF_COMPLETION=0'
            fi
        elif [[ "${ENTRY}" == verify_imu_timing_input_frame ]]; then
            [[ "${SOURCE_FILE}" == "${PROOF_DIR}/imu_producers.cpp" && "${PROFILE}" == delayed-history-timing-frame ]] || fail 'wrong timing frame source/profile'
            EXPECTED='--proof-unwind 70 --proof-timeout 120s --proof-memory 4g --64 --cvc5 -D FORMAL_ESKF_PROOF_BINARY64=0'
        elif [[ "${SOURCE_FILE}" == "${PROOF_DIR}/imu_producers.cpp" ]]; then
            [[ "${ENTRY}" == "verify_imu_${KIND}" && "${PROFILE}" == "delayed-history-binary$((32 + 32 * BINARY64))-${KIND}" ]] || fail 'wrong history producer profile'
            [[ "${KIND}" == mean_rates || "${KIND}" == owner_equality ]] || fail 'unknown history producer'
            EXPECTED="--proof-unwind 70 --proof-timeout 120s --proof-memory 4g --64 --cvc5 -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
        elif [[ "${SOURCE_FILE}" == "${PROOF_DIR}/imu_configuration.cpp" ]]; then
            EXPECTED="--proof-unwind 70 --proof-timeout 120s --proof-memory 4g --64 --z3 --array-flattener --tuple-sym-flattener -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
            if [[ "${ENTRY}" == verify_imu_configuration_contract ]]; then
                [[ "${PROFILE}" == "delayed-history-binary$((32 + 32 * BINARY64))-configuration" ]] || fail 'wrong configuration behavior profile'
                EXPECTED+=' -D FORMAL_ESKF_PROOF_FRAME=0'
            else
                [[ "${ENTRY}" == verify_imu_configuration_frame && "${PROFILE}" == "delayed-history-binary$((32 + 32 * BINARY64))-configuration-frame${SLOT}" ]] || fail 'wrong configuration frame profile'
                EXPECTED+=" -D FORMAL_ESKF_PROOF_FRAME=1 -D FORMAL_ESKF_PROOF_SLOT=${SLOT}"
                VISITED["configuration:${BINARY64}:${SLOT}"]=1
            fi
        elif [[ "${SOURCE_FILE}" == "${PROOF_DIR}/imu_reset.cpp" || "${SOURCE_FILE}" == "${PROOF_DIR}/imu_lifecycle.cpp" ]]; then
            [[ "${ENTRY}" == "verify_imu_${KIND}" && "${PROFILE}" == "delayed-history-binary$((32 + 32 * BINARY64))-${KIND}" ]] || fail 'wrong IMU lifecycle profile'
            if [[ "${SOURCE_FILE}" == "${PROOF_DIR}/imu_reset.cpp" ]]; then
                [[ "${KIND}" == storage_reset || "${KIND}" == storage_reset_owner_frame ]] || fail 'unknown typed-reset obligation'
            else
                [[ "${KIND}" == completion || "${KIND}" == reset ]] || fail 'unknown owner lifecycle obligation'
            fi
            if [[ "${KIND}" == completion ]]; then
                EXPECTED="--proof-unwind 70 --proof-timeout 120s --proof-memory 4g --64 --z3 --array-flattener --tuple-sym-flattener -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
            else
                EXPECTED="--proof-unwind 70 --proof-timeout 240s --proof-memory 4g --64 --cvc5 --array-flattener --tuple-sym-flattener -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
            fi
        elif [[ "${SOURCE_FILE}" == "${PROOF_DIR}/imu_borrowed.cpp" ]]; then
            [[ "${ENTRY}" == verify_imu_borrowed_input && "${PROFILE}" == "delayed-history-binary$((32 + 32 * BINARY64))-borrowed${SLOT}" ]] || fail 'wrong borrowed-input profile'
            EXPECTED="--proof-unwind 70 --proof-timeout 120s --proof-memory 4g --64 --z3 --array-flattener --tuple-sym-flattener -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} -D FORMAL_ESKF_PROOF_SLOT=${SLOT}"
            VISITED["borrowed:${BINARY64}:${SLOT}"]=1
        else
            [[ "${SOURCE_FILE}" == "${PROOF_DIR}/imu_push.cpp" ]] || fail 'wrong IMU push source'
            EXPECTED="--proof-unwind 70 --proof-timeout 120s --proof-memory 4g --64 --z3 --array-flattener --tuple-sym-flattener -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
            if [[ "${ENTRY}" == verify_imu_push_contract ]]; then
                [[ "${PROFILE}" == "delayed-history-binary$((32 + 32 * BINARY64))-push" ]] || fail 'wrong IMU push behavior profile'
                EXPECTED+=' -D FORMAL_ESKF_PROOF_FRAME=0'
            else
                [[ "${ENTRY}" == verify_imu_push_frame && "${PROFILE}" == "delayed-history-binary$((32 + 32 * BINARY64))-frame${SLOT}" ]] || fail 'wrong IMU push frame profile'
                EXPECTED+=" -D FORMAL_ESKF_PROOF_FRAME=1 -D FORMAL_ESKF_PROOF_SLOT=${SLOT}"
                VISITED["push:${BINARY64}:${SLOT}"]=1
            fi
        fi
        [[ "$*" == "${EXPECTED}" ]] || fail 'wrong IMU history arguments'
        COUNT=$((COUNT + 1))
    }
    run_delayed_history_suite
    [[ "${COUNT}" == 409 && "${#VISITED[@]}" == 384 ]] || fail 'IMU history proof matrix incomplete'
    for FORMAT in 0 1; do
        for ((INDEX = 0; INDEX < 64; ++INDEX)); do
            for FAMILY in push configuration borrowed; do
                [[ "${VISITED[${FAMILY}:${FORMAT}:${INDEX}]:-}" == 1 ]] || fail 'missing IMU history position partition'
            done
        done
    done
)

check_delayed_observations_arguments()
(
    local COUNT=0
    local -A VISITED=() COUNTS=() INVOCATIONS=()
    verify()
    {
        local ENTRY="$1" BITS=0 OBS_SOURCE OBS_SLOT OBS_KIND FRAME CHUNK LIMIT KEY PREFIX
        local -a EXPECTED FLAGS=()
        shift
        [[ "${PROFILE}" == delayed-observations-double_frame_equality ||
           "${PROFILE}" =~ ^delayed-observations-binary(32|64)- ]] || fail 'wrong observation format profile'
        [[ "${PROFILE}" == delayed-observations-binary64-* ]] && BITS=1
        [[ -z "${VISITED[${PROFILE}]:-}" ]] || fail 'duplicate observation history profile'
        VISITED["${PROFILE}"]=1
        [[ " ${ESBMC_ARGUMENTS[*]} " == *' ESKF_CODEGEN=1 '* &&
           " ${ESBMC_ARGUMENTS[*]} " != *' ESKF_CODEGEN=0 '* ]] || fail 'observation history uses generated profile'
        EXPECTED=(--proof-unwind 140 --64 --z3 --array-flattener --tuple-sym-flattener
                  -D "FORMAL_ESKF_PROOF_BINARY64=${BITS}")
        PREFIX="${PROOF_DIR}/observation_"
        KEY="${SOURCE_FILE#"${PREFIX}"}"
        case "${KEY}" in
            storage.cpp)
                [[ "${PROFILE}" =~ -storage([0123])-(write([0-9]+)|reset)$ ]] || fail 'wrong typed storage profile'
                OBS_SOURCE="${BASH_REMATCH[1]}" OBS_KIND="${BASH_REMATCH[2]}" OBS_SLOT="${BASH_REMATCH[3]:-0}"
                case "${OBS_SOURCE}" in 0) LIMIT=16 ;; 1) LIMIT=64 ;; 2|3) LIMIT=128 ;; esac
                ((OBS_SLOT < LIMIT)) || fail 'typed storage partition outside capacity'
                if [[ "${OBS_KIND}" == reset ]]; then OBS_KIND=reset; else OBS_KIND=push; fi
                [[ "${ENTRY}" == "verify_observation_typed_${OBS_KIND}" ]] || fail 'wrong typed storage entry'
                EXPECTED+=(-D "FORMAL_ESKF_PROOF_OBSERVATION_SOURCE=${OBS_SOURCE}" -D "FORMAL_ESKF_PROOF_WRITE=${OBS_SLOT}")
                ;;
            control.cpp)
                OBS_SOURCE=0
                if [[ "${PROFILE}" =~ -source([012])-(admission|selection)$ ]]; then
                    OBS_SOURCE="${BASH_REMATCH[1]}" OBS_KIND="observation_${BASH_REMATCH[2]}"
                else
                    OBS_KIND="${PROFILE##*-}"
                    case "${OBS_KIND}" in
                        double_frame_equality) [[ "${PROFILE}" == delayed-observations-double_frame_equality ]] || fail 'duplicate double frame profile' ;;
                        source_identity|seed_source|snapshot|period_range|observation_clock|observation_configuration|observation_views) ;;
                        *) fail 'wrong observation control profile' ;;
                    esac
                fi
                [[ "${ENTRY}" == "verify_${OBS_KIND}" ]] || fail 'wrong observation control entry'
                EXPECTED+=(-D "FORMAL_ESKF_PROOF_OBSERVATION_SOURCE=${OBS_SOURCE}")
                ;;
            frame.cpp)
                [[ "${PROFILE}" =~ -frame([0123])$ && "${ENTRY}" == verify_observation_storage_frame ]] || fail 'wrong observation frame'
                EXPECTED+=(-D "FORMAL_ESKF_PROOF_FRAME=${BASH_REMATCH[1]}")
                ;;
            ring.cpp)
                [[ "${PROFILE}" =~ -source([012])-(search|retire|finish|null_output)([0-9]*)$ ]] || fail 'wrong ring step profile'
                OBS_SOURCE="${BASH_REMATCH[1]}" OBS_KIND="${BASH_REMATCH[2]}" OBS_SLOT="${BASH_REMATCH[3]:-0}"
                case "${OBS_SOURCE}" in 0) LIMIT=16 ;; 1) LIMIT=64 ;; 2) LIMIT=128 ;; esac
                ((OBS_SLOT < LIMIT)) || fail 'ring step partition outside capacity'
                if [[ "${OBS_KIND}" == finish || "${OBS_KIND}" == null_output ]]; then
                    [[ "${PROFILE}" == *-"${OBS_KIND}" ]] || fail 'unexpected ring finish slot suffix'
                else
                    [[ "${PROFILE}" =~ [0-9]+$ ]] || fail 'missing ring step slot'
                fi
                [[ "${ENTRY}" == "verify_observation_ring_${OBS_KIND}" ]] || fail 'wrong ring step entry'
                EXPECTED+=(-D "FORMAL_ESKF_PROOF_OBSERVATION_SOURCE=${OBS_SOURCE}" -D "FORMAL_ESKF_PROOF_SLOT=${OBS_SLOT}")
                ;;
            owner.cpp)
                [[ "${PROFILE}" =~ -owner-(constructor|reset)$ ]] || fail 'wrong owner profile'
                [[ "${ENTRY}" == "verify_observation_${BASH_REMATCH[1]}" ]] || fail 'wrong owner entry'
                EXPECTED=(--proof-unwind 140 --64 --z3 -D "FORMAL_ESKF_PROOF_BINARY64=${BITS}")
                ;;
            context_caller.cpp)
                [[ "${PROFILE}" =~ -context-caller([01])$ && "${ENTRY}" == verify_context_caller ]] || fail 'wrong context caller'
                EXPECTED=(--proof-unwind 140 --64 --z3 -D "FORMAL_ESKF_PROOF_BINARY64=${BITS}"
                          -D FORMAL_ESKF_PROOF_FRAME=4 -D FORMAL_ESKF_PROOF_CHUNK=0
                          -D "FORMAL_ESKF_PROOF_PREDICTION=${BASH_REMATCH[1]}")
                ;;
            seed.cpp|record.cpp|enqueue.cpp|pop.cpp)
                if [[ "${KEY}" == seed.cpp || "${KEY}" == record.cpp ]]; then
                    [[ "${PROFILE}" =~ -(seed|record)-frame([0123])-chunk([0-9]+)$ ]] || fail 'wrong seed/record partition'
                    OBS_KIND="${BASH_REMATCH[1]}" FRAME="${BASH_REMATCH[2]}" CHUNK="${BASH_REMATCH[3]}"
                    [[ "${KEY}" == "${OBS_KIND}.cpp" ]] || fail 'wrong seed/record source'
                    if [[ "${KEY}" == seed.cpp ]]; then
                        [[ "${ENTRY}" == verify_observation_seed ]] || fail 'wrong seed entry'
                    else
                        [[ "${ENTRY}" == verify_context_record ]] || fail 'wrong record entry'
                    fi
                else
                    [[ "${PROFILE}" =~ -source([012])-(enqueue|pop)-frame([0123])-chunk([0-9]+)$ ]] || fail 'wrong queue partition'
                    OBS_SOURCE="${BASH_REMATCH[1]}" OBS_KIND="${BASH_REMATCH[2]}"
                    FRAME="${BASH_REMATCH[3]}" CHUNK="${BASH_REMATCH[4]}"
                    [[ "${KEY}" == "${OBS_KIND}.cpp" && "${ENTRY}" == "verify_observation_${OBS_KIND}" ]] || fail 'wrong queue source/entry'
                fi
                case "${FRAME}" in 0) LIMIT=1 ;; 1) LIMIT=4 ;; 2|3) LIMIT=8 ;; esac
                ((CHUNK < LIMIT)) || fail 'caller frame partition outside capacity'
                FLAGS=(--tuple-sym-flattener --array-flattener)
                EXPECTED=(--proof-unwind 140 --64 --z3 --fp2bv "${FLAGS[@]}" -D "FORMAL_ESKF_PROOF_BINARY64=${BITS}")
                if [[ "${KEY}" == enqueue.cpp || "${KEY}" == pop.cpp ]]; then EXPECTED+=(-D "FORMAL_ESKF_PROOF_OBSERVATION_SOURCE=${OBS_SOURCE}"); fi
                EXPECTED+=(-D "FORMAL_ESKF_PROOF_FRAME=${FRAME}" -D "FORMAL_ESKF_PROOF_CHUNK=${CHUNK}")
                ;;
            context_producers.cpp)
                [[ "${PROFILE}" =~ -context-(step([0-9]+)|views|empty)$ ]] || fail 'wrong context producer'
                OBS_KIND="${BASH_REMATCH[1]}" OBS_SLOT="${BASH_REMATCH[2]:-0}"
                ((OBS_SLOT < 128)) || fail 'context position outside capacity'
                case "${OBS_KIND}" in
                    step*) OBS_KIND=step ;;
                    views) FLAGS=(--tuple-sym-flattener --array-flattener) ;;
                    empty) FLAGS=(--fp2bv --smt-symex-guard) ;;
                esac
                [[ "${ENTRY}" == "verify_context_${OBS_KIND}" ]] || fail 'wrong context producer entry'
                EXPECTED=(--proof-unwind 140 --64 --z3 "${FLAGS[@]}" -D "FORMAL_ESKF_PROOF_BINARY64=${BITS}"
                          -D FORMAL_ESKF_PROOF_FRAME=4 -D FORMAL_ESKF_PROOF_CHUNK=0 -D "FORMAL_ESKF_PROOF_SLOT=${OBS_SLOT}")
                ;;
            *) fail 'unrecognized observation proof source' ;;
        esac
        case "${KEY}" in
            ring.cpp) [[ "${ESBMC_ARGUMENTS[0]}" == -I && "${ESBMC_ARGUMENTS[1]}" == "${REPO_DIR}/output/esbmc/ring-steps" ]] || fail 'missing ring overlay' ;;
            context_producers.cpp)
                [[ "${ESBMC_ARGUMENTS[0]}" == -I &&
                   "${ESBMC_ARGUMENTS[1]}" == "${REPO_DIR}/output/esbmc/ring-steps/context" &&
                   "${ESBMC_ARGUMENTS[2]}" == -I && "${ESBMC_ARGUMENTS[3]}" == "${PROOF_DIR}" ]] ||
                    fail 'missing context source step or its proof include directory'
                ;;
            *) [[ " ${ESBMC_ARGUMENTS[*]} " != *'/output/esbmc/ring-steps'* ]] || fail 'step overlay leaked into original source' ;;
        esac
        [[ "$*" == "${EXPECTED[*]}" ]] || fail "wrong observation arguments: ${PROFILE}"
        [[ -z "${INVOCATIONS[${SOURCE_FILE}|${ENTRY}|$*]:-}" ]] || fail 'duplicate observation proof invocation'
        INVOCATIONS["${SOURCE_FILE}|${ENTRY}|$*"]=1
        COUNTS["${KEY}"]=$((${COUNTS[${KEY}]:-0} + 1))
        COUNT=$((COUNT + 1))
    }
    run_delayed_observations_suite
    [[ "${COUNT}" == 2163 && "${#VISITED[@]}" == 2163 && "${#COUNTS[@]}" == 11 ]] || fail 'observation history matrix incomplete'
    for KEY in storage:680 control:27 frame:8 ring:844 seed:42 owner:4 context_caller:4 record:42 enqueue:126 pop:126 context_producers:260; do
        [[ "${COUNTS[${KEY%:*}.cpp]:-0}" == "${KEY#*:}" ]] || fail "missing observation partitions: ${KEY}"
    done
)

check_delayed_output_arguments()
(
    local SESSION_OUTPUT="${1:-0}" PREFIX=delayed-output DIVISOR=1 TOTAL=1190
    if ((SESSION_OUTPUT)); then PREFIX=session-output; DIVISOR=2; TOTAL=595; fi
    local COUNT=0 KEY REST BITS ENTRY EXPECTED_ENTRY FILE SLOT FIRST SEED INCLUDE_PATHS
    local -a EXPECTED ORIGINAL_ARGS=("${ESBMC_ARGUMENTS[@]}")
    local -A VISITED=() COUNTS=()
    verify()
    {
        ENTRY="$1"
        shift
        [[ "${PROFILE}" =~ ^${PREFIX}-binary(32|64)- ]] || fail 'invalid output scalar profile'
        BITS=0
        [[ "${BASH_REMATCH[1]}" == 32 ]] || BITS=1
        REST="${PROFILE#"${PREFIX}"-binary*-}"
        if ((SESSION_OUTPUT)); then [[ "${BITS}" == 1 ]] || fail 'session output scalar changed'; fi
        EXPECTED=(--proof-unwind 70 --64 --z3 --array-flattener --tuple-sym-flattener
                  -D "FORMAL_ESKF_PROOF_BINARY64=${BITS}")
        EXPECTED_ENTRY="verify_output_${REST}"
        KEY="${REST}" FILE="${REST}"
        case "${REST}" in
            initialization) FILE=owner ;;
            session_reset|rate)
                FILE=owner
                if [[ "${REST}" == rate ]]; then FILE=rate; EXPECTED_ENTRY=verify_output_rate_operations; fi
                EXPECTED=(--proof-unwind 70 --64 --z3 -D "FORMAL_ESKF_PROOF_BINARY64=${BITS}") ;;
            validation) FILE=state ;;
            seed|advance) ;;
            storage[0-9]*)
                SLOT="${REST#storage}"
                if [[ ! "${SLOT}" =~ ^[0-9]+$ ]] || ((SLOT >= 64)); then
                    fail 'invalid output storage position'
                fi
                FILE=storage KEY=storage EXPECTED_ENTRY=verify_output_typed_storage
                EXPECTED+=(-D "FORMAL_ESKF_PROOF_WRITE=${SLOT}") ;;
            storage-reset)
                FILE=storage EXPECTED_ENTRY=verify_output_typed_reset
                EXPECTED+=(-D FORMAL_ESKF_PROOF_WRITE=0) ;;
            configuration-frame*)
                FIRST="${REST#configuration-frame}"
                case "${FIRST}" in 0|16|32|48) ;; *) fail 'invalid output configuration frame' ;; esac
                FILE=configuration KEY=configuration EXPECTED_ENTRY=verify_output_configuration
                EXPECTED=(--proof-unwind 70 --64 --z3 --fp2bv --array-flattener --tuple-sym-flattener
                          -D "FORMAL_ESKF_PROOF_BINARY64=${BITS}" -D "FORMAL_ESKF_PROOF_FRAME_FIRST=${FIRST}"
                          -D "FORMAL_ESKF_PROOF_FRAME_END=$((FIRST + 16))") ;;
            prediction)
                EXPECTED=(--proof-unwind 70 --proof-timeout 300s --64 --z3 --fp2bv --array-flattener --tuple-sym-flattener
                          -D "FORMAL_ESKF_PROOF_BINARY64=${BITS}" -D FORMAL_ESKF_PROOF_FRAME_FIRST=0
                          -D FORMAL_ESKF_PROOF_FRAME_END=0) ;;
            prediction-frame*|feedback-frame*|reset-frame*)
                SLOT="${REST##*frame}"
                if [[ ! "${SLOT}" =~ ^[0-9]+$ ]] || ((SLOT >= 64)); then
                    fail 'invalid output caller frame position'
                fi
                KEY="${REST%-frame*}-frame" FILE="${REST%-frame*}_frame" EXPECTED_ENTRY="verify_output_${FILE}"
                EXPECTED+=(-D "FORMAL_ESKF_PROOF_SLOT=${SLOT}") ;;
            feedback-admission|feedback-normalization|feedback-numerics)
                FILE=feedback_admission
                [[ "${REST}" != feedback-numerics ]] || FILE=feedback_numerics
                EXPECTED_ENTRY="verify_output_feedback_${REST#feedback-}" ;;
            feedback-publication)
                FILE=feedback EXPECTED_ENTRY=verify_output_feedback_finish
                EXPECTED+=(-D FORMAL_ESKF_PROOF_FRAME_FIRST=0 -D FORMAL_ESKF_PROOF_FRAME_END=0) ;;
            interval) EXPECTED_ENTRY=verify_output_interval_range ;;
            reset-plan) FILE=reset EXPECTED_ENTRY=verify_output_reset_plan ;;
            reset-finish)
                FILE=reset EXPECTED_ENTRY=verify_output_reset_finish
                EXPECTED+=(-D FORMAL_ESKF_PROOF_FRAME_FIRST=0 -D FORMAL_ESKF_PROOF_FRAME_END=0) ;;
            translation_step*|commit_step*|commit_finish*)
                [[ "${REST}" =~ ^(translation_step|commit_step|commit_finish)([0-9]+)$ ]] || fail 'invalid output loop step'
                KEY="${BASH_REMATCH[1]}" SLOT="${BASH_REMATCH[2]}" FILE=translation
                ((SLOT < 64)) || fail 'output loop position outside capacity'
                EXPECTED_ENTRY="verify_output_${KEY}"
                EXPECTED+=(-D "FORMAL_ESKF_PROOF_SLOT=${SLOT}") ;;
            transform-seed*-slot*)
                [[ "${REST}" =~ ^transform-seed([01])-slot([0-9]+)$ ]] || fail 'invalid output reset case'
                SEED="${BASH_REMATCH[1]}" SLOT="${BASH_REMATCH[2]}" FILE=transform KEY="transform-seed${SEED}"
                ((SLOT < 64)) || fail 'output reset position outside capacity'
                EXPECTED_ENTRY=verify_output_transform_step
                EXPECTED+=(-D "FORMAL_ESKF_PROOF_SLOT=${SLOT}" -D "FORMAL_ESKF_PROOF_SEED_ONLY=${SEED}") ;;
            *) fail "unknown output proof: ${PROFILE}" ;;
        esac
        [[ "${ENTRY}" == "${EXPECTED_ENTRY}" && "${SOURCE_FILE}" == "${PROOF_DIR}/output/${FILE}.cpp" &&
           "$*" == "${EXPECTED[*]}" ]] || fail "output source/domain/flags mismatch: ${PROFILE}"
        INCLUDE_PATHS="-I ${PROOF_DIR}"
        if ((SESSION_OUTPUT)); then INCLUDE_PATHS+=" -D FORMAL_ESKF_PROOF_SESSION_OUTPUT=1"; fi
        case "${FILE}" in
            feedback*|interval|reset*|translation|transform) INCLUDE_PATHS+=" -I ${REPO_DIR}/output/esbmc/output-steps" ;;
        esac
        [[ "${ESBMC_ARGUMENTS[*]}" == "${ORIGINAL_ARGS[*]/ESKF_CODEGEN=0/ESKF_CODEGEN=1} ${INCLUDE_PATHS}" ]] ||
            fail 'output source include/model boundary changed'
        [[ -z "${VISITED[${PROFILE}]:-}" ]] || fail 'duplicate output profile'
        VISITED["${PROFILE}"]=1
        COUNTS["${KEY}"]=$((${COUNTS[${KEY}]:-0} + 1))
        COUNT=$((COUNT + 1))
    }
    run_delayed_output_suite "${SESSION_OUTPUT}" all
    [[ "${COUNT}" == "${TOTAL}" && "${#VISITED[@]}" == "${TOTAL}" && "${ESBMC_ARGUMENTS[*]}" == "${ORIGINAL_ARGS[*]}" ]] ||
        fail 'output inventory incomplete or model selection leaked'
    for KEY in initialization:2 session_reset:2 validation:2 seed:2 advance:2 storage:128 storage-reset:2 \
        configuration:8 prediction:2 rate:2 prediction-frame:128 feedback-frame:128 feedback-admission:2 \
        feedback-normalization:2 feedback-numerics:2 feedback-publication:2 interval:2 reset-plan:2 reset-finish:2 reset-frame:128 \
        translation_step:128 commit_step:128 commit_finish:128 transform-seed0:128 transform-seed1:128; do
        [[ "${COUNTS[${KEY%:*}]:-0}" == "$(( ${KEY#*:} / DIVISOR ))" ]] || fail "missing output partitions: ${KEY}"
    done
)

check_output_step_extraction()
{
    python3 - "${REPO_DIR}" <<'PYTHON'
import hashlib
import importlib.util
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

sys.dont_write_bytecode = True
ROOT = Path(sys.argv[1])
RELATIVE = Path('formal/cpp/esbmc/output_steps.py')
SPEC = importlib.util.spec_from_file_location('output_steps', ROOT / RELATIVE)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)
BODY = 'void step() { if (ready) { update(); } }'
assert MODULE.body(BODY, 'void step()') == ' if (ready) { update(); } '
for TEXT in ('', BODY + BODY):
    try:
        MODULE.body(TEXT, 'void step()')
    except ValueError:
        pass
    else:
        raise AssertionError('missing or ambiguous method accepted')
sys.path.insert(0, str(ROOT / 'tests/tools'))
from source_binding import check_source_binding
if not check_source_binding(ROOT, RELATIVE, MODULE, 'requires review'):
    sys.exit(0)
with tempfile.TemporaryDirectory(prefix='formal-eskf-output-steps-') as TEMP:
    FIXTURE = Path(TEMP) / 'repo'
    for NAME in [*MODULE.PINS, str(RELATIVE), "scripts/output_paths.py"]:
        DESTINATION = FIXTURE / NAME
        DESTINATION.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(ROOT / NAME, DESTINATION)
    COMMAND = [sys.executable, str(FIXTURE / RELATIVE)]
    OUTPUT = FIXTURE / 'output/esbmc'
    subprocess.run([*COMMAND, str(OUTPUT)], check=True, capture_output=True)
    MANIFEST = json.loads((OUTPUT / 'output-steps.json').read_text())
    assert MANIFEST['source_sha256'] == MODULE.PINS
    assert MANIFEST['generator_sha256'] == hashlib.sha256((FIXTURE / RELATIVE).read_bytes()).hexdigest()
    for NAME, HASH in MANIFEST['generated_sha256'].items():
        assert hashlib.sha256((OUTPUT / NAME).read_bytes()).hexdigest() == HASH
    SOURCE = (FIXTURE / 'include/formal_eskf/runtime/session/output_predictor.hpp').read_text()
    assert MANIFEST['feedback_fragments']['correct'] == MODULE.sha256(
        MODULE.body(SOURCE, 'bool OutputPredictor<Linalg, Capacity, Integrated>::correct(').encode())
    RESET = MODULE.body(SOURCE, 'bool OutputPredictor<Linalg, Capacity, Integrated>::apply_reset(')
    assert MANIFEST['history_fragments']['reset'] == MODULE.sha256(RESET.encode())
    for NAME in MODULE.PINS:
        SOURCE_FILE = FIXTURE / NAME
        ORIGINAL = SOURCE_FILE.read_bytes()
        SOURCE_FILE.write_bytes(ORIGINAL + b'\n// changed source\n')
        RESULT = subprocess.run([*COMMAND, str(OUTPUT)], capture_output=True, text=True)
        assert RESULT.returncode == 1 and 'requires review' in RESULT.stderr and NAME in RESULT.stderr
        SOURCE_FILE.write_bytes(ORIGINAL)
    for NAME in ['include', 'apps', 'integrations', 'formal', 'tests', 'scripts', 'configs']:
        RESULT = subprocess.run([*COMMAND, str(FIXTURE / NAME)], capture_output=True, text=True)
        assert RESULT.returncode == 1 and 'must not replace' in RESULT.stderr
    ORIGINAL_OUTPUT = {P.name: P.read_bytes() for P in OUTPUT.iterdir()}
    for NAME in ('source_steps.hpp', 'feedback_steps.hpp', 'interval_step.hpp', 'output-steps.json'):
        TARGET = OUTPUT / NAME
        for HARDLINK in (False, True):
            TARGET.unlink()
            INPUT = FIXTURE / 'include/formal_eskf/runtime/session/output_predictor.hpp'
            if HARDLINK:
                TARGET.hardlink_to(INPUT)
            else:
                TARGET.symlink_to(INPUT)
            RESULT = subprocess.run([*COMMAND, str(OUTPUT)], capture_output=True, text=True)
            assert RESULT.returncode == 1 and 'must not use symlinks or hardlinks' in RESULT.stderr
            assert INPUT.read_text() == SOURCE
            for OTHER, CONTENT in ORIGINAL_OUTPUT.items():
                if OTHER != NAME:
                    assert (OUTPUT / OTHER).read_bytes() == CONTENT
            TARGET.unlink()
            TARGET.write_bytes(ORIGINAL_OUTPUT[NAME])
    assert (FIXTURE / 'include/formal_eskf/runtime/session/output_predictor.hpp').read_text() == SOURCE
PYTHON
}

check_selection_step_extraction()
{
    python3 - "${REPO_DIR}" <<'PYTHON'
import hashlib
import importlib.util
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(sys.argv[1])
RELATIVE = Path('formal/cpp/esbmc/ring_steps.py')
SPEC = importlib.util.spec_from_file_location('selection_steps', ROOT / RELATIVE)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)
MODULE.check_sources(MODULE.SELECTION_PINS)
with tempfile.TemporaryDirectory(prefix='formal-eskf-selection-binding-') as TEMP:
    FIXTURE = Path(TEMP)
    for NAME in [*MODULE.SELECTION_PINS, str(RELATIVE), "scripts/output_paths.py"]:
        TARGET = FIXTURE / NAME
        TARGET.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(ROOT / NAME, TARGET)
    OUTPUT = FIXTURE / 'output/esbmc'
    COMMAND = [sys.executable, str(FIXTURE / RELATIVE), str(OUTPUT), '--selection']
    subprocess.run(COMMAND, check=True, capture_output=True)
    MANIFEST = json.loads((OUTPUT / 'ring-steps.json').read_text())
    CONTEXT = json.loads((OUTPUT / 'context-steps.json').read_text())
    assert MANIFEST['source_sha256'] == MODULE.SELECTION_PINS
    assert CONTEXT['source_sha256'] == MODULE.SELECTION_PINS
    assert MANIFEST['generator_sha256'] == hashlib.sha256((FIXTURE / RELATIVE).read_bytes()).hexdigest()
    TEXT = (OUTPUT / 'context/context_step.hpp').read_text()
    assert 'session_proof::Observations' in TEXT and 'observation_proof::' not in TEXT
    assert CONTEXT['extracted_sha256'] == hashlib.sha256(TEXT.encode()).hexdigest()
    SAVED = {P.relative_to(OUTPUT): P.read_bytes() for P in OUTPUT.rglob('*') if P.is_file()}
    for NAME in MODULE.SELECTION_PINS:
        SOURCE = FIXTURE / NAME
        ORIGINAL = SOURCE.read_bytes()
        SOURCE.write_bytes(ORIGINAL + b'\n// changed binding\n')
        RESULT = subprocess.run(COMMAND, text=True, capture_output=True)
        assert RESULT.returncode == 1 and 'requires review' in RESULT.stderr and NAME in RESULT.stderr
        assert SAVED == {P.relative_to(OUTPUT): P.read_bytes() for P in OUTPUT.rglob('*') if P.is_file()}
        SOURCE.write_bytes(ORIGINAL)
    PRODUCTION = FIXTURE / 'include/formal_eskf/runtime/history/ring_buffer.hpp'
    BEFORE = PRODUCTION.read_bytes()
    RESULT = subprocess.run([sys.executable, str(FIXTURE / RELATIVE), str(FIXTURE / 'include'), '--selection'],
                            capture_output=True, text=True)
    assert RESULT.returncode == 1 and 'must not replace production' in RESULT.stderr
    # A blocked context destination must prevent publishing the ring first.
    BLOCKED = FIXTURE / "output/esbmc/bad"
    BLOCKED.mkdir()
    NOTE = BLOCKED / "context-steps.json"
    NOTE.write_text("keep")
    RESULT = subprocess.run([sys.executable, str(FIXTURE / RELATIVE), str(BLOCKED), '--selection'],
                            capture_output=True, text=True)
    assert RESULT.returncode == 1 and list(BLOCKED.iterdir()) == [NOTE] and NOTE.read_text() == "keep"

    assert PRODUCTION.read_bytes() == BEFORE
print('Current selection extraction: pass; legacy bindings retain independent rejection')
PYTHON
}

check_ring_step_extraction()
{
    python3 - "${REPO_DIR}" <<'PYTHON'
import hashlib
import importlib.util
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

sys.dont_write_bytecode = True
ROOT = Path(sys.argv[1])
RELATIVE = Path('formal/cpp/esbmc/ring_steps.py')
SPEC = importlib.util.spec_from_file_location('ring_steps', ROOT / RELATIVE)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)
BODY = 'void step() { if (ready) { update(); } }'
assert MODULE.extract_body(BODY, 'void step()') == ' if (ready) { update(); } '
for TEXT in ('', BODY + BODY):
    try:
        MODULE.extract_body(TEXT, 'void step()')
    except ValueError:
        pass
    else:
        raise AssertionError('missing or ambiguous method accepted')
sys.path.insert(0, str(ROOT / 'tests/tools'))
from source_binding import check_source_binding
if not check_source_binding(ROOT, RELATIVE, MODULE, 'requires review'):
    sys.exit(0)
with tempfile.TemporaryDirectory(prefix='formal-eskf-ring-steps-') as TEMP:
    FIXTURE = Path(TEMP) / 'repo'
    for NAME in [*MODULE.PINS, str(RELATIVE), "scripts/output_paths.py"]:
        DESTINATION = FIXTURE / NAME
        DESTINATION.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(ROOT / NAME, DESTINATION)
    COMMAND = [sys.executable, str(FIXTURE / RELATIVE)]
    OUTPUT = FIXTURE / 'output/esbmc'
    subprocess.run([*COMMAND, str(OUTPUT)], check=True, capture_output=True)
    MANIFEST = json.loads((OUTPUT / 'ring-steps.json').read_text())
    OVERLAY = OUTPUT / 'formal_eskf/runtime/history/ring_buffer.hpp'
    assert MANIFEST['source_sha256'] == MODULE.PINS
    assert MANIFEST['overlay_sha256'] == hashlib.sha256(OVERLAY.read_bytes()).hexdigest()
    assert 'proof_search_step' in OVERLAY.read_text()
    CONTEXT = OUTPUT / 'context/context_step.hpp'
    CONTEXT_MANIFEST = json.loads((OUTPUT / 'context-steps.json').read_text())
    assert CONTEXT_MANIFEST['source_sha256'] == MODULE.PINS
    assert CONTEXT_MANIFEST['generator_sha256'] == hashlib.sha256((FIXTURE / RELATIVE).read_bytes()).hexdigest()
    assert CONTEXT_MANIFEST['extracted_sha256'] == hashlib.sha256(CONTEXT.read_bytes()).hexdigest()
    assert 'auto const & m_context = owner.m_context;' in CONTEXT.read_text()
    assert 'auto const & m_timing = owner.m_timing;' in CONTEXT.read_text()
    assert 'return false;' in CONTEXT.read_text()
    assert 'output = result;' in CONTEXT.read_text()
    assert not (OUTPUT / 'context/formal_eskf/runtime/history/ring_buffer.hpp').exists()
    for NAME in MODULE.PINS:
        SOURCE = FIXTURE / NAME
        ORIGINAL = SOURCE.read_bytes()
        SOURCE.write_bytes(ORIGINAL + b'\n// changed source\n')
        RESULT = subprocess.run([*COMMAND, str(OUTPUT)], capture_output=True, text=True)
        assert RESULT.returncode == 1 and 'requires review' in RESULT.stderr and NAME in RESULT.stderr
        SOURCE.write_bytes(ORIGINAL)
    ORIGINAL = (FIXTURE / 'include/formal_eskf/runtime/history/ring_buffer.hpp').read_bytes()
    RESULT = subprocess.run([*COMMAND, str(FIXTURE / 'include')], capture_output=True, text=True)
    assert RESULT.returncode == 1 and 'must not replace production' in RESULT.stderr
    assert (FIXTURE / 'include/formal_eskf/runtime/history/ring_buffer.hpp').read_bytes() == ORIGINAL
PYTHON
}

check_height_arguments()
(
    local COUNT=0
    verify()
    {
        local ENTRY="$1"
        shift
        case "${PROFILE}" in
            height-double-reporting)
                [[ "${SOURCE_FILE}" == "${PROOF_DIR}/innovation_reporting.cpp" && "${ENTRY}" == verify_innovation_reporting && "$*" == '--cvc5' ]] || fail 'wrong innovation reporting arguments' ;;
            height-library-*-storage)
                [[ "${SOURCE_FILE}" == "${PROOF_DIR}/height_session_storage.cpp" && "${ENTRY}" == verify_height_session_storage && "$*" == "--proof-unwind 230 -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} -D FORMAL_ESKF_PROOF_STATE_SIZE=15 -D FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=1 -D FORMAL_ESKF_PROOF_HEIGHT_SOURCE=${SOURCE}" ]] || fail 'wrong session storage control' ;;
            height-library-binary*-max)
                [[ "${SOURCE_FILE}" == "${PROOF_DIR}/imu_inhibition.cpp" && "${ENTRY}" == verify_imu_max_model && "$*" == "-D FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" ]] || fail 'wrong height max library arguments' ;;
            height-library-*)
                [[ "${SOURCE_FILE}" == "${PROOF_DIR}/height_library.cpp" ]] || fail 'wrong height library source'
                case "${PROFILE}" in
                    *-unsigned-min) [[ "${ENTRY}" == verify_height_min_unsigned && $# == 0 ]] || fail 'wrong unsigned minimum control' ;;
                    *-timing) [[ "${ENTRY}" == verify_height_timing_library && $# == 0 ]] || fail 'wrong height timing library control' ;;
                    *-any-of) [[ "${ENTRY}" == verify_height_any_of && $# == 0 ]] || fail 'wrong any_of control' ;;
                    *) [[ "${ENTRY}" == verify_height_min && "$*" == "-D FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" ]] || fail 'wrong scalar minimum control' ;;
                esac ;;
            *)
                local BASE="--proof-unwind 230 -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} -D FORMAL_ESKF_PROOF_STATE_SIZE=15 -D FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=1"
                case "${PROFILE}" in
                    height-binary*-prediction|height-binary*-observation) [[ "${SOURCE_FILE}" == "${PROOF_DIR}/height_preparation.cpp" && "${ENTRY}" == "verify_height_${KIND}" && "$*" == "${BASE} --z3 --fp2bv --array-flattener --tuple-node-flattener" ]] || fail 'wrong height preparation producer arguments' ;;
                    height-bias-*-update) [[ "${SOURCE_FILE}" == "${PROOF_DIR}/height_bias.cpp" && "${ENTRY}" == verify_height_bias_update && "$*" == "${BASE} --cvc5 --multi-property" ]] || fail 'wrong bias update solver arguments' ;;
                    height-bias-*) [[ "${SOURCE_FILE}" == "${PROOF_DIR}/height_bias.cpp" && "${ENTRY}" == "verify_height_bias_${KIND}" && "$*" == "${BASE}" ]] || fail 'wrong bias producer arguments' ;;
                    *-filter|*-filter_range) [[ "${SOURCE_FILE}" == "${PROOF_DIR}/height_filter.cpp" && "${ENTRY}" == "verify_height_${KIND}" && "$*" == "${BASE} --cvc5" ]] || fail 'wrong height filter arguments' ;;
                    *-configuration) [[ "${SOURCE_FILE}" == "${PROOF_DIR}/height_admission.cpp" && "${ENTRY}" == verify_height_configuration && "$*" == "${BASE} --cvc5 --multi-property" ]] || fail 'wrong height configuration arguments' ;;
                    *-initialization) [[ "${SOURCE_FILE}" == "${PROOF_DIR}/height_admission.cpp" && "${ENTRY}" == verify_height_initialization && "$*" == "${BASE} --cvc5 --multi-property" ]] || fail 'wrong height initialization arguments' ;;
                    *-stop) [[ "${SOURCE_FILE}" == "${PROOF_DIR}/height_admission.cpp" && "${ENTRY}" == verify_height_stop && "$*" == "${BASE} -D FORMAL_ESKF_PROOF_HEIGHT_SOURCE=${SOURCE} --cvc5 --multi-property" ]] || fail 'wrong height stop solver arguments' ;;
                    *-admission) [[ "${SOURCE_FILE}" == "${PROOF_DIR}/height_admission.cpp" && "${ENTRY}" == verify_height_admission && "$*" == "${BASE} -D FORMAL_ESKF_PROOF_HEIGHT_SOURCE=${SOURCE} --cvc5" ]] || fail 'wrong height admission arguments' ;;
                    *) [[ "${SOURCE_FILE}" == "${PROOF_DIR}/height_admission.cpp" && "${ENTRY}" == "verify_height_${KIND}" && "$*" == "${BASE} -D FORMAL_ESKF_PROOF_HEIGHT_SOURCE=${SOURCE}" ]] || fail 'wrong height source partition arguments' ;;
                esac ;;
        esac
        COUNT=$((COUNT + 1))
    }
    run_height_suite
    [[ "${COUNT}" == 42 ]] || fail 'height producer matrix incomplete'
)

check_height_owner_arguments()
(
    local COUNT=0
    verify()
    {
        local ENTRY="$1"
        shift
        local BASE="--proof-unwind 230 --proof-timeout 300s --proof-memory 4g --64 --z3 --array-flattener -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} -D FORMAL_ESKF_PROOF_STATE_SIZE=15 -D FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=1"
        local ADAPTER="-I ${REPO_DIR}/apps/px4/module -D FORMAL_ESKF_PROOF_HEIGHT_HEADER=\"${REPO_DIR}/output/esbmc/height/HeightAiding.hpp\""
        local MODEL_FLAGS_STRING="-D FORMAL_ESKF_PROOF_HEIGHT_LIBRARY=1 -D FORMAL_ESKF_PROOF_HEIGHT_HEADER=\"${REPO_DIR}/output/esbmc/height-producers/HeightAiding.hpp\""
        [[ " ${ESBMC_ARGUMENTS[*]} " == *' -D ESKF_CODEGEN=1 '* ]] || fail 'height owner must bind the deployment codegen selection'
        case "${PROFILE}" in
            *-selection|*-transaction)
                [[ "${SOURCE_FILE}" == "${PROOF_DIR}/height_${KIND}.cpp" && "${ENTRY}" == "verify_height_${KIND}" && "$*" == "${BASE} ${ADAPTER} --tuple-node-flattener --multi-property" ]] || fail 'wrong height transaction/selection arguments' ;;
            *-process)
                [[ "${SOURCE_FILE}" == "${PROOF_DIR}/height_process.cpp" && "${ENTRY}" == verify_height_process && "$*" == "${BASE} ${MODEL_FLAGS_STRING} --tuple-node-flattener --multi-property -D FORMAL_ESKF_PROOF_HEIGHT_SOURCE=${SOURCE}" ]] || fail 'wrong height process arguments' ;;
            *-reset|*-recovery)
                local SOLVER=--tuple-sym-flattener
                if [[ "${KIND}" == recovery ]]; then SOLVER='--tuple-node-flattener --multi-property'; fi
                [[ "${SOURCE_FILE}" == "${PROOF_DIR}/height_reset.cpp" && "${ENTRY}" == "verify_height_${KIND}" && "$*" == "${BASE} ${MODEL_FLAGS_STRING} ${SOLVER} -D FORMAL_ESKF_PROOF_HEIGHT_SOURCE=${SOURCE}" ]] || fail 'wrong height reset/recovery arguments' ;;
            *) fail 'unknown height-owner profile' ;;
        esac
        COUNT=$((COUNT + 1))
    }
    run_height_owner_suite height
    [[ "${COUNT}" == 16 ]] || fail 'height owner matrix incomplete'
)

check_height_correction_arguments()
(
    local COUNT=0
    verify()
    {
        local ENTRY="$1"
        shift
        local BASE="--proof-unwind 230 --proof-timeout 300s -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} -D FORMAL_ESKF_PROOF_STATE_SIZE=15 -D FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=1 -D FORMAL_ESKF_PROOF_CORRECTION_MODEL=0 --z3 --array-flattener --tuple-node-flattener --multi-property"
        [[ " ${ESBMC_ARGUMENTS[*]} " == *' -D ESKF_CODEGEN=1 '* && " ${ESBMC_ARGUMENTS[*]} " == *' --64 '* ]] || fail 'height correction configuration mismatch'
        case "${PROFILE}" in
            *-caller-alias3)
                [[ "${ENTRY}" == verify_correction_step && "${SOURCE_FILE}" == "${PROOF_DIR}/step_correction.cpp" && "$*" == "${BASE} -D FORMAL_ESKF_PROOF_STEP_ALIAS=3 -D FORMAL_ESKF_PROOF_STEP_CONTRACT=1" ]] || fail 'height correction caller mismatch' ;;
            *-injection-frame)
                [[ "${ENTRY}" == verify_correction_injection_frame && "${SOURCE_FILE}" == "${PROOF_DIR}/step_correction_frames.cpp" && "$*" == "${BASE} -D FORMAL_ESKF_PROOF_STEP_FRAME=1" ]] || fail 'height injection frame mismatch' ;;
            *-reset[01]-frame)
                [[ "${ENTRY}" == verify_correction_reset_frame && "${SOURCE_FILE}" == "${PROOF_DIR}/step_correction_frames.cpp" && "$*" == "${BASE} -D FORMAL_ESKF_PROOF_STEP_FRAME=2 -D ESKF_RESET_APPROX=${APPROX}" ]] || fail 'height reset frame mismatch' ;;
            *-reset-kernel-frame)
                [[ "${ENTRY}" == verify_generated_reset_frame && "${SOURCE_FILE}" == "${PROOF_DIR}/correction_generated.cpp" && "$*" == "${BASE/FORMAL_ESKF_PROOF_CORRECTION_MODEL=0/FORMAL_ESKF_PROOF_CORRECTION_MODEL=2}" ]] || fail 'height reset kernel frame mismatch' ;;
            *) fail 'unknown height correction dependency' ;;
        esac
        COUNT=$((COUNT + 1))
    }
    run_height_correction_suite
    [[ "${COUNT}" == 10 ]] || fail 'height correction dependencies incomplete'

    local PLAN
    PLAN="$("${RUNNER}" height-process --list)"
    check_count 84 '^PLAN'
    check_count 42 '[[:space:]]height-(double|library|bias|binary)'
    check_count 12 'height-owner-'
    check_count 10 'height-correction-'
    check_count 6 'navigation-recovery-.*-frame-height-'
    check_count 8 'navigation-reset-'
    check_count 2 'imu-policies-'
    check_count 4 'navigation-recovery-.*-(limit_product|clamp)'
)

check_module_callers_arguments()
(
    local COUNT=0
    local CALLER_ARGUMENTS_STRING="${ESBMC_ARGUMENTS[*]}" PX4_DIR=/proof-fixture/px4
    local -A SEEN=()
    verify()
    {
        local ENTRY="$1" FILE BOUND=5 EXPECTED_PROFILE PART
        shift
        case "${ENTRY}" in
            verify_caller_optional) FILE=optional; EXPECTED_PROFILE=module-callers-optional ;;
            verify_caller_model_optional) FILE=provider; EXPECTED_PROFILE=module-callers-model-optional ;;
            verify_module_*)
                EXPECTED_PROFILE="module-callers-binary64-${ENTRY#verify_module_}"
                case "${ENTRY#verify_module_}" in
                    protocol|provider|receipt) FILE="${ENTRY#verify_module_}" ;;
                    startup_current|gnss_refresh) FILE=startup; BOUND=40 ;;
                    decode_imu|decode_gnss|decode_magnetic|decode_barometer|decode_context) FILE=inputs; BOUND=256 ;;
                    attitude|navigation|local|global|odometry|publication_startup|flags|status|bias|flag_bits) FILE=publication; BOUND=330 ;;
                    *) fail 'unknown current PX4 caller' ;;
                esac ;;
            verify_replay_*)
                EXPECTED_PROFILE="module-callers-binary64-replay-${ENTRY#verify_replay_}"
                case "${ENTRY#verify_replay_}" in
                    land_step|gnss_step|magnetic_step|tick) FILE=replay_protocol ;;
                    metadata|integrality|imu|gnss|magnetic|land) FILE=replay_inputs; BOUND=20 ;;
                    initialize) FILE=replay_initialize; BOUND=24 ;;
                    configuration) FILE=replay_configuration; BOUND=40 ;;
                    current) FILE=replay_output; BOUND=40 ;;
                    *) fail 'unknown current replay caller' ;;
                esac ;;
            *) fail 'unknown current caller' ;;
        esac
        local -a EXPECTED=(--proof-unwind "${BOUND}" --proof-timeout 120s --proof-memory 4g --64 --z3
            --array-flattener --tuple-node-flattener --multi-property -D FORMAL_ESKF_PROOF_BINARY64=1)
        if [[ "${ENTRY}" == verify_replay_imu ]]; then
            PART="${PROFILE##*part}"
            [[ "${PART}" =~ ^[0-4]$ ]] || fail 'IMU caller partition domain changed'
            EXPECTED_PROFILE+="-part${PART}"
            EXPECTED+=(-D "FORMAL_ESKF_PROOF_INPUT_PART=${PART}")
        fi
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/callers/${FILE}.cpp" && "${PROFILE}" == "${EXPECTED_PROFILE}" &&
           "$*" == "${EXPECTED[*]}" && -z "${SEEN[${PROFILE}]:-}" ]] || fail 'current caller routing/arguments changed'
        [[ "${ESBMC_ARGUMENTS[*]}" == "${CALLER_ARGUMENTS_STRING/ESKF_CODEGEN=0/ESKF_CODEGEN=1} -I ${REPO_DIR}/output/esbmc/callers -D __EXPORT= -I ${PX4_DIR}/build/px4_sitl_formal_eskf -I ${PX4_DIR}/platforms/common" ]] || fail 'current caller external include boundary changed'
        SEEN["${PROFILE}"]=1
        COUNT=$((COUNT + 1))
    }
    run_module_callers_suite
    [[ "${COUNT}" == 39 && "${ESBMC_ARGUMENTS[*]}" == "${CALLER_ARGUMENTS_STRING}" ]] || fail 'current caller inventory or scope changed'
)

check_module_flow_arguments()
(
    local COUNT=0
    local -a ORIGINAL_ARGS=("${ESBMC_ARGUMENTS[@]}")
    local -A VISITED=()
    verify()
    {
        local ENTRY="$1" EXPECTED_KIND FILE
        shift
        case "${ENTRY}" in
            verify_module_*)
                EXPECTED_KIND="${ENTRY#verify_module_}" FILE="${ENTRY#verify_module_}"
                case "${EXPECTED_KIND}" in
                    startup|callback|initialization|process|prediction|feedback|selection|gnss|validity|publication|reset|magnetic_reset|height) ;;
                    startup_context) FILE=selection ;;
                    message_epochs) FILE=publication ;;
                    velocity_reset|vertical_reset|position_reset) FILE=reset_paths ;;
                    *) fail 'unknown module caller' ;;
                esac
                [[ "${PROFILE}" == "module-flow-binary64-${EXPECTED_KIND}" ]] || fail 'module caller profile mismatch'
                ;;
            verify_replay_*)
                EXPECTED_KIND="${ENTRY#verify_replay_}" FILE="replay_${ENTRY#verify_replay_}"
                case "${EXPECTED_KIND}" in prediction|imu) ;; navigation|magnetic) FILE=replay_events ;; *) fail 'unknown replay caller' ;; esac
                [[ "${PROFILE}" == "module-flow-binary64-replay-${EXPECTED_KIND}" ]] || fail 'replay caller profile mismatch'
                ;;
            *) fail 'unknown module-flow entry' ;;
        esac
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/module/${FILE}.cpp" &&
           "$*" == '--proof-unwind 32 --proof-timeout 120s --proof-memory 4g --64 --z3 --array-flattener --tuple-node-flattener --multi-property -D FORMAL_ESKF_PROOF_BINARY64=1' ]] || fail 'module caller source or domain changed'
        [[ "${ESBMC_ARGUMENTS[*]}" == "${ORIGINAL_ARGS[*]/ESKF_CODEGEN=0/ESKF_CODEGEN=1} -I ${REPO_DIR}/output/esbmc/module" ]] || fail 'module caller include/model selection changed'
        [[ -z "${VISITED[${ENTRY}]:-}" ]] || fail 'duplicate module caller'
        VISITED["${ENTRY}"]=1
        COUNT=$((COUNT + 1))
    }
    run_module_flow_suite
    [[ "${COUNT}" == 22 && "${#VISITED[@]}" == 22 && "${ESBMC_ARGUMENTS[*]}" == "${ORIGINAL_ARGS[*]}" ]] || fail 'module caller inventory incomplete or argument state leaked'
)

check_module_source_boundary()
{
    python3 - "${REPO_DIR}" <<'PYTHON'
import hashlib
import importlib.util
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

sys.dont_write_bytecode = True
ROOT = Path(sys.argv[1])
RELATIVE = Path('formal/cpp/esbmc/module_source.py')
SPEC = importlib.util.spec_from_file_location('module_source', ROOT / RELATIVE)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)
# Check extraction primitives independently of a live proof binding.
BODY = 'void Example::step()\n{\n    if (ready) { update(); }\n} '
assert MODULE.method(BODY, 'void Example::step()') == BODY.rstrip()
QUOTED = 'void Example::step()\n{\n    log("} escaped \\" { "); /* } */\n    // }\n    done();\n}'
assert MODULE.method(QUOTED, 'void Example::step()') == QUOTED
for BAD in ('void Example::step() {', 'void Example::step() { auto x = R"(})"; }'):
    try:
        MODULE.method(BAD, 'void Example::step()')
    except ValueError:
        pass
    else:
        raise AssertionError('unsupported/unterminated source accepted')
for TEXT in ('', BODY + BODY):
    try:
        MODULE.method(TEXT, 'void Example::step()')
    except ValueError:
        pass
    else:
        raise AssertionError('missing or ambiguous method accepted')
sys.path.insert(0, str(ROOT / 'tests/tools'))
from source_binding import check_source_binding
if not check_source_binding(ROOT, RELATIVE, MODULE, 'requires review'):
    sys.exit(0)
with tempfile.TemporaryDirectory(prefix='formal-eskf-module-source-') as TEMP:
    FIXTURE = Path(TEMP) / 'repo'
    ORIGINALS = {}
    for NAME in [*MODULE.PINS, str(RELATIVE), "scripts/output_paths.py"]:
        TARGET = FIXTURE / NAME
        TARGET.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(ROOT / NAME, TARGET)
        ORIGINALS[NAME] = TARGET.read_text()
    COMMAND = [sys.executable, str(FIXTURE / RELATIVE)]
    OUTPUT = FIXTURE / 'output/esbmc'
    subprocess.run([*COMMAND, str(OUTPUT)], check=True, capture_output=True)
    MANIFEST = json.loads((OUTPUT / 'manifest.json').read_text())
    assert MANIFEST['source_sha256'] == MODULE.PINS
    assert MANIFEST['generator_sha256'] == hashlib.sha256((FIXTURE / RELATIVE).read_bytes()).hexdigest()
    assert MANIFEST['scope'] == 'review-only; caller proof bindings pending'
    PLAN = subprocess.run([str(ROOT / 'scripts/verify_esbmc.sh'), 'module-flow', '--list'],
                          check=True, capture_output=True, text=True).stdout
    ENTRIES = {LINE.split('\t')[3] for LINE in PLAN.splitlines() if LINE.startswith('PLAN\t')}
    assert len(ENTRIES) == 22 and ENTRIES == set(MANIFEST['bindings']) == set(MODULE.BINDINGS)
    for BINDING in MANIFEST['bindings'].values():
        assert BINDING['status'] == 'pending' and BINDING['work_items']
        assert all(f'{GROUP}.inc' in MANIFEST['generated_sha256'] for GROUP in BINDING['groups'])
    for NAME, HASH in MANIFEST['generated_sha256'].items():
        assert hashlib.sha256((OUTPUT / NAME).read_bytes()).hexdigest() == HASH
    for GROUP, (FILE, SIGNATURES) in MODULE.GROUPS.items():
        SOURCE = ORIGINALS[FILE]
        TEXT = (OUTPUT / f'{GROUP}.inc').read_text()
        assert 'Flow::' not in TEXT
        assert len(MANIFEST['groups'][GROUP]['methods']) == len(SIGNATURES)
        assert MANIFEST['groups'][GROUP]['file'] == FILE
        # Check copied spans against original line locations, without using the
        # extractor to construct the expected result.
        COPIES = []
        for METHOD in MANIFEST['groups'][GROUP]['methods']:
            COPY = '\n'.join(SOURCE.splitlines()[METHOD['line'] - 1:METHOD['end_line']])
            assert hashlib.sha256(COPY.encode()).hexdigest() == METHOD['sha256']
            assert METHOD['signature'] in COPY and COPY.endswith('}')
            if GROUP.startswith('session_'):
                assert COPY.startswith('template <typename Linalg, typename Layout>')
            COPIES.append(COPY)
        assert TEXT == '// Review-only source extraction; do not edit.\n' + '\n\n'.join(COPIES) + '\n'
    assert len(MANIFEST['groups']['px4_messages']['methods']) == 7
    # Whole methods retain later serialization and reset/failure behavior;
    # the old first-three-lines/message-prefix projection is not reused.
    assert 'm_attitude_pub.publish(attitude)' in (OUTPUT / 'px4_messages.inc').read_text()
    assert 'NavigationReset::vertical_velocity' in (OUTPUT / 'session_velocity.inc').read_text()
    REPLAY = (OUTPUT / 'replay_session.inc').read_text()
    assert 'while (gps_index < gnss.size()' in REPLAY
    assert 'while (magnetic_index < magnetic.size()' in REPLAY
    assert 'session->complete_fusion(model)' in REPLAY
    assert 'write_current(states, *session' in REPLAY
    assert 'throw std::runtime_error' in REPLAY and 'ReplayFailure' not in REPLAY
    assert 'Final availability:' in REPLAY
    assert 'session->process_imu(sample, now, context)' in REPLAY
    SNAPSHOT = {P.name: P.read_bytes() for P in OUTPUT.iterdir()}
    for NAME in MODULE.PINS:
        TARGET = FIXTURE / NAME
        TARGET.write_text(ORIGINALS[NAME] + '\n// stale correspondence\n')
        RESULT = subprocess.run([*COMMAND, str(OUTPUT)], capture_output=True, text=True)
        assert RESULT.returncode == 1 and 'requires review' in RESULT.stderr and NAME in RESULT.stderr
        assert SNAPSHOT == {P.name: P.read_bytes() for P in OUTPUT.iterdir()}
        TARGET.write_text(ORIGINALS[NAME])
        TARGET.unlink()
        RESULT = subprocess.run([*COMMAND, str(OUTPUT)], capture_output=True, text=True)
        assert RESULT.returncode == 1 and NAME in RESULT.stderr
        assert SNAPSHOT == {P.name: P.read_bytes() for P in OUTPUT.iterdir()}
        TARGET.write_text(ORIGINALS[NAME])
    for NAME in ('.', 'include', 'apps', 'integrations', 'formal', 'tests', 'scripts', 'configs', 'docs', 'codegen', 'examples', '.agents', '.github', '.git'):
        RESULT = subprocess.run([*COMMAND, str(FIXTURE / NAME)], capture_output=True, text=True)
        assert RESULT.returncode == 1 and 'must not replace' in RESULT.stderr
    RESULT = subprocess.run([*COMMAND, str(OUTPUT), '--for-proof'], capture_output=True, text=True)
    assert RESULT.returncode == 1 and 'bindings are pending' in RESULT.stderr
    assert SNAPSHOT == {P.name: P.read_bytes() for P in OUTPUT.iterdir()}
    # Obsolete files must not be mixed with a new manifest or removed silently.
    OLD = OUTPUT / 'module_startup.inc'
    OLD.write_text('legacy artifact')
    RESULT = subprocess.run([*COMMAND, str(OUTPUT)], capture_output=True, text=True)
    assert RESULT.returncode == 1 and 'obsolete artifacts' in RESULT.stderr
    assert OLD.read_text() == 'legacy artifact'
    OLD.unlink()
    assert SNAPSHOT == {P.name: P.read_bytes() for P in OUTPUT.iterdir()}

    LINK = OUTPUT / 'px4_messages.inc'
    for KIND in ('symlink', 'hardlink'):
        LINK.unlink()
        TARGET = FIXTURE / 'apps/px4/module/FormalEskfOutput.cpp'
        if KIND == 'symlink':
            LINK.symlink_to(TARGET)
        else:
            LINK.hardlink_to(TARGET)
        RESULT = subprocess.run([*COMMAND, str(OUTPUT)], capture_output=True, text=True)
        assert RESULT.returncode == 1 and KIND in RESULT.stderr
        LINK.unlink()
        LINK.write_bytes(SNAPSHOT[LINK.name])
    assert SNAPSHOT == {P.name: P.read_bytes() for P in OUTPUT.iterdir()}

    # Allocation errors cannot publish a partial replacement.
    MODULE.REPO_DIR = FIXTURE
    SAVED = MODULE.BINDINGS.copy()
    MODULE.BINDINGS['verify_module_callback'] = (('unknown_owner',), ('P11',))
    try:
        MODULE.generate(OUTPUT)
    except ValueError as ERROR:
        assert 'allocation' in str(ERROR)
    else:
        raise AssertionError('unknown caller owner accepted')
    MODULE.BINDINGS = SAVED
    assert SNAPSHOT == {P.name: P.read_bytes() for P in OUTPUT.iterdir()}
    assert all((FIXTURE / NAME).read_text() == TEXT for NAME, TEXT in ORIGINALS.items())
PYTHON

    # Test the actual runner path; no verifier selection/qualification is allowed
    # before the pending-binding rejection, including an all-suite request.
    local SUITE RESULT MESSAGE
    for SUITE in module-flow all; do
        RESULT=0
        MESSAGE="$(FORMAL_ESKF_ESBMC=/nonexistent-binding-test-verifier "${RUNNER}" "${SUITE}" 2>&1)" || RESULT=$?
        [[ "${RESULT}" == 1 && "${MESSAGE}" == *'bindings are pending'* ]] || fail 'pending module bindings reached tool selection'
    done
}

check_height_source_boundary()
{
    python3 - "${REPO_DIR}" <<'PYTHON'
import hashlib
import importlib.util
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

sys.dont_write_bytecode = True
ROOT = Path(sys.argv[1])
RELATIVE = Path('formal/cpp/esbmc/height_source.py')
SPEC = importlib.util.spec_from_file_location('height_source', ROOT / RELATIVE)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)
# Check extraction primitives independently of a live proof binding.
assert MODULE.replace_once('before target after', 'target', 'replacement') == 'before replacement after'
for TEXT in ('absent', 'target target'):
    try:
        MODULE.replace_once(TEXT, 'target', 'replacement')
    except ValueError:
        pass
    else:
        raise AssertionError('missing or ambiguous replacement accepted')
# The current producer mode is independent of the stale historical caller pin.
with tempfile.TemporaryDirectory(prefix='formal-eskf-height-model-') as TEMP:
    FIXTURE = Path(TEMP) / 'repo'
    for NAME in [*MODULE.MODEL_PINS, str(RELATIVE), "scripts/output_paths.py"]:
        TARGET = FIXTURE / NAME
        TARGET.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(ROOT / NAME, TARGET)
    COMMAND = [sys.executable, str(FIXTURE / RELATIVE), '--library-only']
    OUTPUT = FIXTURE / 'output/esbmc'
    SOURCE = FIXTURE / next(iter(MODULE.MODEL_PINS))
    ORIGINAL = SOURCE.read_text()
    subprocess.run([*COMMAND, str(OUTPUT)], check=True, capture_output=True)
    MANIFEST = json.loads((OUTPUT / 'manifest.json').read_text())
    assert MANIFEST['source_sha256'] == MODULE.MODEL_PINS
    assert MANIFEST['generator_sha256'] == hashlib.sha256((FIXTURE / RELATIVE).read_bytes()).hexdigest()
    GENERATED = (OUTPUT / 'HeightAiding.hpp').read_text()
    assert hashlib.sha256(GENERATED.encode()).hexdigest() == MANIFEST['generated_sha256']['HeightAiding.hpp']
    RESTORED = GENERATED
    for NAME in ('min', 'max', 'any_of'):
        RESTORED = RESTORED.replace('std::formal_eskf_proof_' + NAME, 'std::' + NAME)
    assert RESTORED == ORIGINAL
    assert 'std::numeric_limits<unsigned>::max()' in GENERATED
    SNAPSHOT = {P.name: P.read_bytes() for P in OUTPUT.iterdir()}
    SOURCE.write_text(ORIGINAL + '\n// changed source\n')
    RESULT = subprocess.run([*COMMAND, str(OUTPUT)], capture_output=True, text=True)
    assert RESULT.returncode == 1 and 'source changed' in RESULT.stderr
    assert SNAPSHOT == {P.name: P.read_bytes() for P in OUTPUT.iterdir()}
    SOURCE.write_text(ORIGINAL)
    for NAME in ('include', 'apps', 'integrations', 'formal', 'tests', 'scripts', 'configs'):
        RESULT = subprocess.run([*COMMAND, str(FIXTURE / NAME)], capture_output=True, text=True)
        assert RESULT.returncode == 1 and 'must not replace' in RESULT.stderr
    for NAME in ('HeightAiding.hpp', 'manifest.json'):
        TARGET = OUTPUT / NAME
        TARGET.unlink()
        TARGET.symlink_to(SOURCE)
        RESULT = subprocess.run([*COMMAND, str(OUTPUT)], capture_output=True, text=True)
        assert RESULT.returncode == 1 and 'symlinks' in RESULT.stderr
        assert SOURCE.read_text() == ORIGINAL
        TARGET.unlink()
        TARGET.write_bytes(SNAPSHOT[NAME])
    for CHANGED in (ORIGINAL.replace('std::min', 'std::other', 1),
                    ORIGINAL + '\nstd::max(0, 1);', ORIGINAL + '\nstd::formal_eskf_proof_any_of'):
        try:
            MODULE.library_models(CHANGED)
        except ValueError:
            pass
        else:
            raise AssertionError('changed library substitution accepted')
sys.path.insert(0, str(ROOT / 'tests/tools'))
from source_binding import check_source_binding
if not check_source_binding(ROOT, RELATIVE, MODULE, 'source changed'):
    sys.exit(0)
with tempfile.TemporaryDirectory(prefix='formal-eskf-height-source-') as TEMP:
    FIXTURE = Path(TEMP) / 'repo'
    ORIGINALS = {}
    for NAME in [*MODULE.PINS, str(RELATIVE), "scripts/output_paths.py"]:
        TARGET = FIXTURE / NAME
        TARGET.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(ROOT / NAME, TARGET)
        ORIGINALS[NAME] = TARGET.read_text()
    COMMAND = [sys.executable, str(FIXTURE / RELATIVE)]
    OUTPUT = FIXTURE / 'output/esbmc'
    subprocess.run([*COMMAND, str(OUTPUT)], check=True, capture_output=True)
    MANIFEST = json.loads((OUTPUT / 'manifest.json').read_text())
    assert MANIFEST['source_sha256'] == MODULE.PINS
    assert MANIFEST['generator_sha256'] == hashlib.sha256((FIXTURE / RELATIVE).read_bytes()).hexdigest()
    for NAME, HASH in MANIFEST['generated_sha256'].items():
        assert hashlib.sha256((OUTPUT / NAME).read_bytes()).hexdigest() == HASH
    HEIGHT = (OUTPUT / 'HeightAiding.hpp').read_text()
    START = HEIGHT.index('    static Sample const & selected_sample(')
    END = HEIGHT.index('    static constexpr std::size_t index(', START)
    RESTORED = (HEIGHT[:START] + HEIGHT[END:]).replace(
        'selected_sample(source, barometer, gnss)', 'source == Source::barometer ? barometer : gnss')
    assert RESTORED == ORIGINALS['include/formal_eskf/runtime/sensors/height/height_aiding.hpp']
    for NAME in MODULE.PINS:
        TARGET = FIXTURE / NAME
        TARGET.write_text(ORIGINALS[NAME] + '\n// changed source\n')
        RESULT = subprocess.run([*COMMAND, str(OUTPUT)], capture_output=True, text=True)
        assert RESULT.returncode == 1 and 'source changed' in RESULT.stderr and NAME in RESULT.stderr
        TARGET.write_text(ORIGINALS[NAME])
    for NAME in ('include', 'apps', 'integrations', 'formal', 'tests', 'scripts', 'configs'):
        RESULT = subprocess.run([*COMMAND, str(FIXTURE / NAME)], capture_output=True, text=True)
        assert RESULT.returncode == 1 and 'must not replace' in RESULT.stderr
    assert all((FIXTURE / NAME).read_text() == TEXT for NAME, TEXT in ORIGINALS.items())
PYTHON
}

check_navigation_recovery_arguments()
(
    local COUNT=0
    verify()
    {
        local ENTRY="$1" BASE="--proof-unwind 230 -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} -D FORMAL_ESKF_PROOF_STATE_SIZE=15 -D FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=${SIZE:-1} -D ESKF_MAG_TILT=0"
        shift
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/navigation_recovery.cpp" ]] || fail 'wrong navigation recovery source'
        if [[ "${PROFILE}" == *-frame-height-* ]]; then
            [[ " ${ESBMC_ARGUMENTS[*]} " == *' -D ESKF_CODEGEN=1 '* && " ${ESBMC_ARGUMENTS[*]} " == *' --64 '* ]] || fail 'frame height must use the owner deployment profile'
            BASE="--proof-unwind 230 -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} -D FORMAL_ESKF_PROOF_STATE_SIZE=15 -D FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=1 -D ESKF_MAG_TILT=0 -D FORMAL_ESKF_PROOF_FRAME_HEIGHT=1"
        fi
        case "${PROFILE}" in
            *-frame-height-diagnostics)
                local EXPECTED_DIAGNOSTIC_SOLVER='--cvc5 --multi-property'
                if ((BINARY64)); then EXPECTED_DIAGNOSTIC_SOLVER='--z3 --array-flattener --tuple-node-flattener --multi-property'; fi
                [[ "${ENTRY}" == verify_navigation_diagnostics && "$*" == "${BASE} -D FORMAL_ESKF_PROOF_RECOVERY_BOUNDARY=1 ${EXPECTED_DIAGNOSTIC_SOLVER}" ]] || fail 'wrong frame height gate arguments' ;;
            *-frame-height-caller-alias3) [[ "${ENTRY}" == verify_navigation_recovery && "$*" == "${BASE} -D FORMAL_ESKF_PROOF_RECOVERY_BOUNDARY=2 -D FORMAL_ESKF_PROOF_STEP_ALIAS=3 --z3 --array-flattener --tuple-node-flattener --multi-property" ]] || fail 'wrong frame height recovery caller arguments' ;;
            *-limit_product|*-clamp) [[ "${ENTRY}" == "verify_navigation_${KIND}" && "$*" == "--proof-unwind 230 --cvc5 -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} -D FORMAL_ESKF_PROOF_STATE_SIZE=15 -D FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=1 -D ESKF_MAG_TILT=0" ]] || fail 'wrong recovery scalar arguments' ;;
            *-diagnostics) [[ "${ENTRY}" == verify_navigation_diagnostics && "$*" == "${BASE} -D FORMAL_ESKF_PROOF_RECOVERY_BOUNDARY=1" ]] || fail 'wrong recovery gate producer arguments' ;;
            *-limit) [[ "${ENTRY}" == verify_navigation_limit && "$*" == "${BASE} --cvc5" ]] || fail 'wrong recovery limit arguments' ;;
            *-caller-alias*) [[ "${ENTRY}" == verify_navigation_recovery && "$*" == "${BASE} -D FORMAL_ESKF_PROOF_RECOVERY_BOUNDARY=2 -D FORMAL_ESKF_PROOF_STEP_ALIAS=${ALIAS}" ]] || fail 'wrong recovery caller arguments' ;;
            *) fail 'unknown recovery profile' ;;
        esac
        COUNT=$((COUNT + 1))
    }
    run_navigation_recovery_suite
    [[ "${COUNT}" == 34 ]] || fail 'recovery matrix incomplete'
)

check_navigation_reset_arguments()
(
    local COUNT=0
    local EXPECTED_SOLVER_ARGUMENTS="--z3 --array-flattener --tuple-node-flattener --multi-property"
    verify()
    {
        local ENTRY="$1"
        shift
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/navigation_reset.cpp" ]] || fail 'wrong navigation reset source'
        case "${PROFILE}" in
            navigation-reset-solve-*-validation)
                [[ "${ENTRY}" == verify_navigation_validation && "$*" == "--proof-unwind 230 --proof-timeout 300s -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} -D FORMAL_ESKF_PROOF_NAVIGATION_RESET=1 -D FORMAL_ESKF_PROOF_NAVIGATION_SOLVE_BACKEND=1 --64 ${EXPECTED_SOLVER_ARGUMENTS}" ]] || fail 'wrong height reset validation arguments' ;;
            navigation-reset-solve-*-model*)
                [[ "${ENTRY}" == verify_navigation_reset && "$*" == "--proof-unwind 230 -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} -D FORMAL_ESKF_PROOF_NAVIGATION_RESET=${MODEL} -D FORMAL_ESKF_PROOF_ALIAS=3 -D FORMAL_ESKF_PROOF_NAVIGATION_CALLER=1 -D FORMAL_ESKF_PROOF_NAVIGATION_SOLVE_BACKEND=1 --64 ${EXPECTED_SOLVER_ARGUMENTS}" ]] || fail 'wrong height reset caller arguments' ;;
            *-symmetry-pair)
                [[ "${ENTRY}" == verify_navigation_symmetry_pair && "$*" == "--proof-unwind 230 -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" ]] || fail 'wrong symmetry pair arguments' ;;
            *-validation*)
                [[ "${ENTRY}" == verify_navigation_validation && "$*" == "--proof-unwind 230 --proof-timeout 420s -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} -D FORMAL_ESKF_PROOF_NAVIGATION_RESET=${MODEL} ${EXPECTED_SOLVER_ARGUMENTS}" ]] || fail 'wrong navigation validation arguments' ;;
            *-model*-alias*)
                [[ "${ENTRY}" == verify_navigation_reset && "$*" == "--proof-unwind 230 -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} -D FORMAL_ESKF_PROOF_NAVIGATION_RESET=${MODEL} -D FORMAL_ESKF_PROOF_ALIAS=${ALIAS} -D FORMAL_ESKF_PROOF_NAVIGATION_CALLER=1" ]] || fail 'wrong navigation reset caller arguments' ;;
            *) fail 'unknown navigation reset profile' ;;
        esac
        COUNT=$((COUNT + 1))
    }
    run_navigation_reset_suite
    [[ "${COUNT}" == 46 ]] || fail 'navigation reset matrix incomplete'
)

check_gnss_lifecycle_arguments()
(
    local COUNT=0
    verify()
    {
        local ENTRY="$1" KIND="${PROFILE#gnss-lifecycle-}"
        shift
        case "${KIND}" in
            initialization|update|fusion|reset_feedback|vertical_feedback|restart|health) ;;
            *) fail 'unknown GNSS lifecycle profile' ;;
        esac
        [[ "${ENTRY}" == "verify_gnss_lifecycle_${KIND}" && "${SOURCE_FILE}" == "${PROOF_DIR}/gnss_lifecycle.cpp" ]] || fail 'wrong GNSS lifecycle entry/source'
        [[ "$*" == '--proof-unwind 16 --cvc5' ]] || fail 'wrong GNSS lifecycle arguments'
        COUNT=$((COUNT + 1))
    }
    run_gnss_lifecycle_suite
    [[ "${COUNT}" == 7 ]] || fail 'GNSS lifecycle matrix incomplete'
)

check_gnss_quality_arguments()
(
    local COUNT=0
    verify()
    {
        local ENTRY="$1" BITS=0 KIND BOUNDARY=0 SOLVER=""
        shift
        [[ "${PROFILE}" == gnss-quality-binary64-* ]] && BITS=1
        KIND="${PROFILE#gnss-quality-binary*-}"
        case "${KIND}" in
            initialization|validation|health|norm) ;;
            motion_frame|motion) BOUNDARY=1 ;;
            transition) BOUNDARY=2; SOLVER=" --cvc5" ;;
            *) fail 'unknown GNSS quality profile' ;;
        esac
        [[ "${ENTRY}" == "verify_gnss_${KIND}" && "${SOURCE_FILE}" == "${PROOF_DIR}/gnss_quality.cpp" ]] || fail 'wrong GNSS quality entry/source'
        [[ "$*" == "--proof-unwind 16${SOLVER} -D FORMAL_ESKF_PROOF_BINARY64=${BITS} -D FORMAL_ESKF_PROOF_GNSS_BOUNDARY=${BOUNDARY}" ]] || fail 'wrong GNSS quality arguments'
        COUNT=$((COUNT + 1))
    }
    run_gnss_quality_suite
    [[ "${COUNT}" == 14 ]] || fail 'GNSS quality matrix incomplete'
)

check_imu_prediction_arguments()
(
    local COUNT=0
    verify()
    {
        local ENTRY="$1" BITS=0 KIND EXPECTED_ENTRY EXTRA=""
        shift
        [[ "${PROFILE}" == imu-prediction-binary64-* ]] && BITS=1
        KIND="${PROFILE#imu-prediction-binary*-}"
        case "${KIND}" in
            noise|bias) EXPECTED_ENTRY="verify_prediction_${KIND}" ;;
            prediction) EXPECTED_ENTRY=verify_imu_prediction; EXTRA=" -D FORMAL_ESKF_PROOF_IMU_PREDICTION_CALLER=1" ;;
            admission) EXPECTED_ENTRY=verify_imu_admission ;;
            *) fail 'unknown IMU prediction profile' ;;
        esac
        [[ "${ENTRY}" == "${EXPECTED_ENTRY}" && "${SOURCE_FILE}" == "${PROOF_DIR}/imu_prediction.cpp" ]] || fail 'wrong IMU prediction entry/source'
        [[ "$*" == "--proof-unwind 230 -D FORMAL_ESKF_PROOF_BINARY64=${BITS}${EXTRA}" ]] || fail 'wrong IMU prediction arguments'
        COUNT=$((COUNT + 1))
    }
    run_imu_prediction_suite
    [[ "${COUNT}" == 8 ]] || fail 'IMU prediction matrix incomplete'
)

check_imu_inhibition_arguments()
(
    local COUNT=0
    verify()
    {
        local ENTRY="$1" BITS=0 KIND
        local -a EXPECTED
        shift
        [[ "${PROFILE}" == imu-inhibition-binary64-* ]] && BITS=1
        KIND="${PROFILE#imu-inhibition-binary*-}"
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/imu_inhibition.cpp" ]] || fail 'wrong IMU inhibition source'
        case "${KIND}" in
            peak0|peak1)
                [[ "${ENTRY}" == verify_imu_peak ]] || fail 'wrong peak entry'
                EXPECTED=(--proof-unwind 12 --proof-timeout 300s --z3 -D "FORMAL_ESKF_PROOF_BINARY64=${BITS}" -D "FORMAL_ESKF_PROOF_IMU_PEAK_PROPERTY=${KIND#peak}") ;;
            inhibition)
                [[ "${ENTRY}" == verify_imu_inhibition ]] || fail 'wrong inhibition entry'
                EXPECTED=(--proof-unwind 12 --cvc5 -D "FORMAL_ESKF_PROOF_BINARY64=${BITS}" -D FORMAL_ESKF_PROOF_IMU_CALLER=1) ;;
            max_model|norm|rotation|permissions)
                [[ "${ENTRY}" == "verify_imu_${KIND}" ]] || fail 'wrong IMU producer entry'
                EXPECTED=(--proof-unwind 12 --z3 -D "FORMAL_ESKF_PROOF_BINARY64=${BITS}") ;;
            *) fail 'unknown IMU inhibition profile' ;;
        esac
        [[ "$*" == "${EXPECTED[*]}" ]] || fail 'wrong IMU inhibition arguments'
        COUNT=$((COUNT + 1))
    }
    run_imu_inhibition_suite
    [[ "${COUNT}" == 14 ]] || fail 'IMU inhibition matrix incomplete'
)

check_vertical_health_arguments()
(
    local COUNT=0
    verify()
    {
        local ENTRY="$1" BITS=0 KIND EXTRA=""
        shift
        [[ "${PROFILE}" == vertical-health-binary64-* ]] && BITS=1
        KIND="${PROFILE#vertical-health-binary*-}"
        if [[ "${KIND}" == likelihood_protocol || "${KIND}" == likelihood_classification || "${KIND}" == likelihood_ratio ]]; then
            [[ "${ENTRY}" == verify_vertical_likelihood && "${SOURCE_FILE}" == "${PROOF_DIR}/vertical_health.cpp" ]] || fail 'wrong likelihood producer entry/source'
            if [[ "${KIND}" == likelihood_ratio ]]; then
                [[ "${PROPERTY}" == 2 && "$*" == "--proof-unwind 7 --proof-timeout 1200s --z3 --multi-property -D FORMAL_ESKF_PROOF_BINARY64=${BITS} -D FORMAL_ESKF_PROOF_HEALTH_PROPERTY=2" ]] || fail 'wrong ratio arguments'
            else
                [[ "${KIND}" == likelihood_protocol && "${PROPERTY}" == 0 || "${KIND}" == likelihood_classification && "${PROPERTY}" == 1 ]] || fail 'wrong likelihood property'
                [[ "${PROPERTY}" == 1 ]] && EXTRA=" --proof-timeout 600s"
                [[ "$*" == "--proof-unwind 7${EXTRA} --bitwuzla -D FORMAL_ESKF_PROOF_BINARY64=${BITS} -D FORMAL_ESKF_PROOF_HEALTH_PROPERTY=${PROPERTY}" ]] || fail 'wrong likelihood arguments'
            fi
            COUNT=$((COUNT + 1))
            return
        fi
        [[ "${KIND}" == initialization || "${KIND}" == likelihood_frame || "${KIND}" == transition ]] || fail 'unknown vertical health profile'
        [[ "${ENTRY}" == "verify_vertical_${KIND}" && "${SOURCE_FILE}" == "${PROOF_DIR}/vertical_health.cpp" ]] || fail 'wrong vertical health entry/source'
        [[ "${KIND}" == transition ]] && EXTRA=" -D FORMAL_ESKF_PROOF_HEALTH_CALLER=1"
        [[ "$*" == "--proof-unwind 40 --cvc5 -D FORMAL_ESKF_PROOF_BINARY64=${BITS}${EXTRA}" ]] || fail 'wrong vertical health arguments'
        COUNT=$((COUNT + 1))
    }
    run_vertical_health_suite
    [[ "${COUNT}" == 12 ]] || fail 'vertical health matrix incomplete'
)

check_imu_policies_arguments()
(
    local COUNT=0
    verify()
    {
        local ENTRY="$1" BITS=0 REST KIND
        local -a EXPECTED
        shift
        [[ "${PROFILE}" == imu-policies-binary64-* ]] && BITS=1
        REST="${PROFILE#imu-policies-binary*-}"; KIND="${REST%-alias*}"
        [[ "${KIND}" == imu_noise || "${KIND}" == bias_noise || "${KIND}" == bias_limits ]] || fail 'unknown IMU policy'
        [[ "${ENTRY}" == "verify_${KIND}" && "${SOURCE_FILE}" == "${PROOF_DIR}/imu_policies.cpp" ]] || fail 'wrong IMU policy entry/source'
        EXPECTED=(--proof-unwind 226 -D "FORMAL_ESKF_PROOF_BINARY64=${BITS}" -D FORMAL_ESKF_PROOF_STATE_SIZE=15)
        if [[ "${KIND}" == bias_limits ]]; then
            EXPECTED+=(--cvc5 --multi-property)
        else
            EXPECTED+=(-D "FORMAL_ESKF_PROOF_STEP_ALIAS=${REST##*alias}")
        fi
        [[ "$*" == "${EXPECTED[*]}" ]] || fail "wrong IMU policy arguments: ${PROFILE}"
        COUNT=$((COUNT + 1))
    }
    run_imu_policies_suite
    [[ "${COUNT}" == 10 ]] || fail 'IMU policy matrix incomplete'
)

check_fusion_arguments()
(
    local COUNT=0
    verify()
    {
        local ENTRY="$1" BITS=0 REST SIZE MEASUREMENT MODEL
        local -a EXPECTED
        shift
        [[ "${PROFILE}" == fusion-binary64-* ]] && BITS=1
        REST="${PROFILE#fusion-binary*-}"
        if [[ "${REST}" == navigation* ]]; then
            MODEL="${REST#navigation}"; MODEL="${MODEL%%-*}"
            case "${MODEL}" in 0|2) MEASUREMENT=2 ;; 1) MEASUREMENT=1 ;; 3) MEASUREMENT=3 ;; *) fail 'unknown navigation model' ;; esac
            SIZE=15
        else
            SIZE="${REST%%x*}"; MEASUREMENT="${REST#*x}"; MEASUREMENT="${MEASUREMENT%%-*}"
        fi
        EXPECTED=(--proof-unwind 226 -D "FORMAL_ESKF_PROOF_BINARY64=${BITS}"
            -D "FORMAL_ESKF_PROOF_STATE_SIZE=${SIZE}" -D "FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=${MEASUREMENT}"
            -D "FORMAL_ESKF_PROOF_SIZE=${MEASUREMENT}")
        case "${REST}" in
            navigation*)
                [[ "${ENTRY}" == verify_navigation_fusion && "${SOURCE_FILE}" == "${PROOF_DIR}/navigation_fusion.cpp" ]] || fail 'wrong navigation entry/source'
                EXPECTED+=(-D "FORMAL_ESKF_PROOF_OBSERVATION=${MODEL}" -D ESKF_MAG_TILT=0 -D "FORMAL_ESKF_PROOF_ALIAS=${REST##*alias}") ;;
            *-preparation)
                [[ "${ENTRY}" == verify_covariance_preparation && "${SOURCE_FILE}" == "${PROOF_DIR}/correction.cpp" ]] || fail 'wrong preparation entry/source'
                EXPECTED+=(-D FORMAL_ESKF_PROOF_CORRECTION_CONTRACT=1) ;;
            *-alias*)
                [[ "${ENTRY}" == verify_measurement_fusion && "${SOURCE_FILE}" == "${PROOF_DIR}/measurement_fusion.cpp" ]] || fail 'wrong fusion entry/source'
                EXPECTED+=(-D "FORMAL_ESKF_PROOF_STEP_ALIAS=${REST##*alias}") ;;
            *) fail 'unknown fusion profile' ;;
        esac
        [[ "$*" == "${EXPECTED[*]}" ]] || fail "wrong fusion arguments: ${PROFILE}"
        COUNT=$((COUNT + 1))
    }
    run_fusion_suite
    [[ "${COUNT}" == 92 ]] || fail 'fusion matrix incomplete'
)

check_magnetic_arguments()
(
    local COUNT=0 SUITE=all
    verify()
    {
        local FUNCTION_NAME="$1" BINARY64=0 REST SIZE=3
        local -a EXPECTED
        shift
        [[ "${PROFILE}" == magnetic-binary64-* ]] && BINARY64=1
        REST="${PROFILE#magnetic-binary*-}"
        if [[ "${REST}" == gain* ]]; then SIZE="${REST#gain}"; fi
        if [[ "${REST}" == state* ]]; then SIZE="${REST#state}"; SIZE="${SIZE%%-*}"; fi
        EXPECTED=(--proof-unwind 226 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
            -D FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=3 -D FORMAL_ESKF_PROOF_SIZE=3 -D ESKF_MAG_TILT=1
            -D "FORMAL_ESKF_PROOF_STATE_SIZE=${SIZE}")
        case "${REST}" in
            observation) [[ "${FUNCTION_NAME}" == verify_magnetic_observation ]] || fail 'wrong magnetic observation entry' ;;
            projector) [[ "${FUNCTION_NAME}" == verify_magnetic_projector ]] || fail 'wrong projector entry' ;;
            gain*) [[ "${FUNCTION_NAME}" == verify_magnetic_gain ]] || fail 'wrong magnetic gain entry' ;;
            state*)
                [[ "${FUNCTION_NAME}" == verify_magnetic_correction ]] || fail 'wrong magnetic correction entry'
                EXPECTED=(--proof-timeout 180s "${EXPECTED[@]}")
                EXPECTED+=(-D "FORMAL_ESKF_PROOF_STEP_ALIAS=${REST##*alias}") ;;
            *) fail 'unknown magnetic profile' ;;
        esac
        if [[ "${REST}" == state* ]]; then
            [[ "${SOURCE_FILE}" == "${PROOF_DIR}/magnetic_correction.cpp" ]] || fail 'wrong magnetic caller source'
        else
            [[ "${SOURCE_FILE}" == "${PROOF_DIR}/magnetic_geometry.cpp" ]] || fail 'wrong magnetic producer source'
        fi
        [[ "$*" == "${EXPECTED[*]}" ]] || fail "wrong magnetic arguments: ${PROFILE}"
        COUNT=$((COUNT + 1))
    }
    run_magnetic_suite
    [[ "${COUNT}" == 24 ]] || fail 'magnetic profile matrix incomplete'
)

check_bias_arguments()
(
    local COUNT=0
    verify()
    {
        local FUNCTION_NAME="$1" BINARY64 REST SIZE MODEL ALIAS
        local -a EXPECTED
        shift
        BINARY64=0
        [[ "${PROFILE}" == bias-binary64-* ]] && BINARY64=1
        REST="${PROFILE#bias-binary*-}"
        if [[ "${REST}" == observation* ]]; then
            MODEL="${REST#observation}"; MODEL="${MODEL%%-*}"
            ALIAS="${REST##*alias}"
            SIZE=3
            if ((MODEL == 0 || MODEL == 2)); then SIZE=2; fi
            if ((MODEL == 1)); then SIZE=1; fi
            EXPECTED=(--proof-unwind 226 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
                -D FORMAL_ESKF_PROOF_STATE_SIZE=15 -D "FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=${SIZE}"
                -D "FORMAL_ESKF_PROOF_SIZE=${SIZE}" -D "FORMAL_ESKF_PROOF_OBSERVATION=${MODEL}"
                -D ESKF_MAG_TILT=0 -D FORMAL_ESKF_PROOF_OBSERVATION_CONTRACT=1 -D FORMAL_ESKF_PROOF_BIAS_CONTROL=1)
            EXPECTED+=(--64 --tuple-node-flattener)
            if ((MODEL >= 4)); then
                EXPECTED+=(-D FORMAL_ESKF_PROOF_OBSERVATION_ROTATION=1 --bitwuzla)
            else
                EXPECTED+=(--z3 --fp2bv)
            fi
            EXPECTED+=(-D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}")
            [[ "${FUNCTION_NAME}" == verify_observation && "${SOURCE_FILE}" == "${PROOF_DIR}/observations.cpp" ]] ||
                fail 'wrong controlled observation source or entry'
        else
            SIZE="${REST#*15x}"; SIZE="${SIZE%%-*}"
            EXPECTED=(--proof-unwind 226 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
                -D FORMAL_ESKF_PROOF_STATE_SIZE=15 -D "FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=${SIZE}"
                -D "FORMAL_ESKF_PROOF_SIZE=${SIZE}" -D FORMAL_ESKF_PROOF_BIAS_CONTROL=1
                --64 --tuple-node-flattener)
            if ((BINARY64 && SIZE == 3)); then
                EXPECTED+=(--bitwuzla)
            else
                EXPECTED+=(--z3 --fp2bv)
            fi
            if [[ "${REST}" == step* ]]; then
                EXPECTED+=(-D "FORMAL_ESKF_PROOF_STEP_ALIAS=${REST##*alias}" -D FORMAL_ESKF_PROOF_STEP_CONTRACT=1)
                [[ "${FUNCTION_NAME}" == verify_correction_step && "${SOURCE_FILE}" == "${PROOF_DIR}/step_correction.cpp" ]] ||
                    fail 'wrong controlled correction source or entry'
            else
                [[ "${FUNCTION_NAME}" == verify_bias_gain && "${SOURCE_FILE}" == "${PROOF_DIR}/bias_gain.cpp" ]] ||
                    fail 'wrong actual bias producer source or entry'
            fi
        fi
        [[ "$*" == "${EXPECTED[*]}" ]] || fail "wrong bias arguments: ${PROFILE}"
        COUNT=$((COUNT + 1))
    }
    run_bias_suite
    [[ "${COUNT}" == 78 ]] || fail 'bias profile matrix incomplete'
)

check_innovation_arguments()
(
    local COUNT=0
    verify()
    {
        local BINARY64 SIZE ALIAS
        local -a EXPECTED
        BINARY64=$((COUNT / 15))
        SIZE=$((COUNT / 5 % 3 + 1))
        ALIAS=$((COUNT % 5))
        EXPECTED=(--proof-unwind 6 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
            -D "FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=${SIZE}" -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}" --cvc5)
        [[ "$1" == verify_innovation && "${SOURCE_FILE}" == "${PROOF_DIR}/innovation.cpp" ]] ||
            fail 'innovation source or entry point changed'
        shift
        [[ "$*" == "${EXPECTED[*]}" ]] || fail "wrong innovation scalar, shape, alias or solver: ${PROFILE}"
        COUNT=$((COUNT + 1))
    }
    run_innovation_suite
    [[ "${COUNT}" == 30 ]] || fail 'innovation matrix incomplete'
)

check_prediction_rejection_arguments()
(
    local PRODUCERS=0 CALLERS=0
    verify()
    {
        local FUNCTION_NAME="$1"
        shift
        case "${FUNCTION_NAME}" in
            verify_attitude_non_finite)
                [[ " $* " != *" FORMAL_ESKF_PROOF_ATTITUDE_CONTRACT="* ]] ||
                    fail 'private rejection producer must execute the actual helper'
                ((PRODUCERS += 1)) ;;
            verify_prediction_attitude_non_finite)
                [[ " $* " == *" -D FORMAL_ESKF_PROOF_ATTITUDE_CONTRACT=1 "* ]] ||
                    fail 'public rejection caller requires its matched private producer summary'
                ((CALLERS += 1)) ;;
        esac
    }
    run_prediction_suite
    [[ "${PRODUCERS}" == 4 && "${CALLERS}" == 4 ]] || fail 'prediction rejection pairing changed'
)

check_observations_arguments()
(
    verify()
    {
        local FUNCTION_NAME="$1" BINARY64 MODEL KIND SIZE MEASUREMENT SOURCE
        local -a EXPECTED
        shift
        if [[ "${PROFILE}" =~ ^observations-binary(32|64)-rotation-producer$ ]]; then
            BINARY64=$(( (BASH_REMATCH[1] - 32) / 32 ))
            EXPECTED=(--proof-unwind 226 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
                -D FORMAL_ESKF_PROOF_OBSERVATION=4 -D ESKF_MAG_TILT=0)
            [[ "${SOURCE_FILE}" == "${PROOF_DIR}/observation_models.cpp" && "${FUNCTION_NAME}" == verify_observation_rotation &&
                "$*" == "${EXPECTED[*]}" ]] || fail 'wrong observation actual producer'
            return
        fi
        [[ "${PROFILE}" =~ ^observations-binary(32|64)-model([0-7])-(jacobian|caller-alias[0-3])$ ]] ||
            fail "unexpected observation profile: ${PROFILE}"
        BINARY64=$(( (BASH_REMATCH[1] - 32) / 32 ))
        MODEL="${BASH_REMATCH[2]}"; KIND="${BASH_REMATCH[3]}"
        case "${MODEL}" in
            0|2) SIZE=15; MEASUREMENT=2 ;;
            1) SIZE=15; MEASUREMENT=1 ;;
            3|5|7) SIZE=15; MEASUREMENT=3 ;;
            4|6) SIZE=3; MEASUREMENT=3 ;;
        esac
        EXPECTED=(--proof-unwind 226 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"
            -D "FORMAL_ESKF_PROOF_STATE_SIZE=${SIZE}" -D "FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=${MEASUREMENT}"
            -D "FORMAL_ESKF_PROOF_SIZE=${MEASUREMENT}" -D "FORMAL_ESKF_PROOF_OBSERVATION=${MODEL}"
            -D ESKF_MAG_TILT=0)
        if ((MODEL >= 4)); then EXPECTED+=(-D FORMAL_ESKF_PROOF_OBSERVATION_ROTATION=1); fi
        SOURCE=observation_models.cpp
        if [[ "${KIND}" == jacobian ]]; then
            [[ "${FUNCTION_NAME}" == verify_observation_jacobian ]] || fail 'wrong Jacobian entry point'
        else
            SOURCE=observations.cpp
            [[ "${FUNCTION_NAME}" == verify_observation ]] || fail 'wrong observation caller entry point'
            EXPECTED+=(-D FORMAL_ESKF_PROOF_OBSERVATION_CONTRACT=1 -D "FORMAL_ESKF_PROOF_ALIAS=${KIND##*alias}")
        fi
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/${SOURCE}" && "$*" == "${EXPECTED[*]}" ]] ||
            fail "wrong observation source, model, dimensions, format, boundary or alias: ${PROFILE}"
    }
    run_observations_suite
)

check_origin_rebase_arguments()
(
    local COUNT=0 BINARY64=0 ALIAS=0 BRANCH=0 ROW=0
    local -A SEEN=()
    verify()
    {
        local OPTIONS=" $* " ENTRY="$1"
        [[ "${OPTIONS}" == *' --64 '* &&
           "${OPTIONS}" == *" -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} "* ]] || fail 'origin proof profile changed'
        if [[ "${ENTRY}" == verify_origin_rotation_matrix ]]; then
            [[ "${OPTIONS}" == *' --proof-timeout 120s '* ]] || fail 'origin producer budget changed'
        else
            [[ "${OPTIONS}" == *' --proof-timeout 600s '* ]] || fail 'origin caller budget changed'
        fi
        case "${ENTRY}" in
            verify_origin_rotation_matrix)
                [[ "${SOURCE_FILE}" == "${PROOF_DIR}/origin_rotation.cpp" &&
                   "${OPTIONS}" == *' --multi-property '* &&
                   "${OPTIONS}" == *" -D FORMAL_ESKF_PROOF_AXIS=${ROW} "* ]] || fail 'same-type rotation producer missing' ;;
            verify_frame_rotation)
                [[ "${SOURCE_FILE}" == "${PROOF_DIR}/origin_rebase.cpp" &&
                   "${OPTIONS}" == *' --array-flattener --tuple-node-flattener --smt-during-symex --smt-symex-guard '* &&
                   "${OPTIONS}" != *' --multi-property '* &&
                   "${OPTIONS}" == *" -D FORMAL_ESKF_PROOF_ROTATION_BRANCH=${BRANCH} "* &&
                   "${OPTIONS}" == *' -D FORMAL_ESKF_PROOF_CONSTRUCTOR_CONTRACT=0 '* ]] || fail 'rotation branch/boundary missing' ;;
            verify_origin_rebase)
                [[ "${SOURCE_FILE}" == "${PROOF_DIR}/origin_rebase.cpp" &&
                   "${OPTIONS}" == *" -D FORMAL_ESKF_PROOF_ALIAS=${ALIAS} "* &&
                   "${OPTIONS}" == *' --multi-property --tuple-node-flattener '* &&
                   "${OPTIONS}" == *' -D FORMAL_ESKF_PROOF_REBASE_CALLER=1 '* ]] || fail 'rebase alias/boundary missing' ;;
            verify_transform_precision)
                [[ "${SOURCE_FILE}" == "${PROOF_DIR}/origin_precision.cpp" &&
                   "${OPTIONS}" == *' --multi-property --array-flattener --tuple-sym-flattener '* &&
                   "${OPTIONS}" == *" -D FORMAL_ESKF_PROOF_ALIAS=${ALIAS} "* ]] || fail 'transform precision alias missing' ;;
            *) fail 'unexpected origin proof entry' ;;
        esac
        SEEN["${PROFILE}"]=1
        COUNT=$((COUNT + 1))
        shift
        check_solver_arguments "$@"
    }
    run_origin_rebase_suite
    [[ "${COUNT}" == 25 && "${#SEEN[@]}" == 25 ]] || fail 'incomplete origin proof inventory'
)

check_frame_helpers_arguments()
(
    local COUNT=0 BINARY64=0 ALIAS=0 COLUMNS=0 ROWS=0 VELOCITY=0
    local -A SEEN=()
    verify()
    {
        local OPTIONS=" $* " ENTRY="$1"
        [[ "${OPTIONS}" == *' --64 '* && "${OPTIONS}" == *' --array-flattener '* &&
           "${OPTIONS}" == *' --tuple-sym-flattener '* ]] || fail 'frame helper solver profile changed'
        if [[ "${SOURCE_FILE}" == "${PROOF_DIR}/frame_helpers.cpp" ]]; then
            [[ "${OPTIONS}" == *" -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} "* ]] || fail 'frame helper scalar missing'
            case "${ENTRY}" in
                verify_precision_scalar|verify_precision_matrix)
                    [[ "${OPTIONS}" == *" -D FORMAL_ESKF_PROOF_ALIAS=${ALIAS} "* ]] || fail 'precision alias missing' ;;
                verify_precision_widening) ;;
                verify_frame_observation)
                    [[ "${OPTIONS}" == *" -D FORMAL_ESKF_PROOF_ROWS=${ROWS} "* &&
                       "${OPTIONS}" == *" -D FORMAL_ESKF_PROOF_VELOCITY=${VELOCITY} "* ]] || fail 'observation axes missing' ;;
                *) fail 'unexpected frame helper entry' ;;
            esac
            if [[ "${ENTRY}" == verify_precision_matrix || "${ENTRY}" == verify_precision_widening ]]; then
                [[ "${OPTIONS}" == *" -D FORMAL_ESKF_PROOF_COLUMNS=${COLUMNS} "* ]] || fail 'precision shape missing'
            fi
        else
            [[ "${SOURCE_FILE}" == "${PROOF_DIR}/frame_geography.cpp" &&
               "${OPTIONS}" == *' -D FORMAL_ESKF_PROOF_BINARY64=1 '* ]] || fail 'geographic helper source/profile changed'
            case "${ENTRY}" in
                verify_ned_transform)
                    [[ "${OPTIONS}" == *' --multi-property '* ]] || fail 'transform property partition missing'
                    [[ "${OPTIONS}" == *" -D FORMAL_ESKF_PROOF_ALIAS=${ALIAS} "* ]] || fail 'transform alias missing' ;;
                verify_msl_observation)
                    [[ "${OPTIONS}" == *' -D FORMAL_ESKF_PROOF_MSL_CONTRACT=1 '* ]] || fail 'MSL boundary missing' ;;
                *) fail 'unexpected geography helper entry' ;;
            esac
        fi
        SEEN["${PROFILE}"]=1
        COUNT=$((COUNT + 1))
        shift
        check_solver_arguments "$@"
    }
    run_frame_helpers_suite
    [[ "${COUNT}" == 28 && "${#SEEN[@]}" == 28 ]] || fail 'incomplete frame helper inventory'
)

check_barometric_arguments()
(
    local COUNT=0 BINARY64=0 ALIAS=0 KIND=0 REGION=0
    local -A SEEN=()
    verify()
    {
        local OPTIONS=" $* "
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/barometric_altitude.cpp" &&
           "$1" == "verify_barometric_${KIND}" && "${OPTIONS}" == *' --64 '* &&
           "${OPTIONS}" == *" -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} "* ]] || fail 'barometric source/format/entry changed'
        [[ "${OPTIONS}" == *' --array-flattener '* && "${OPTIONS}" == *' --tuple-sym-flattener '* ]] || fail 'barometric solver representation changed'
        if [[ "${KIND}" == configure ]]; then
            [[ "${OPTIONS}" == *" -D FORMAL_ESKF_PROOF_CONFIG_REGION=${REGION} "* ]] || fail 'barometric configuration region missing'
        fi
        if [[ "${KIND}" == pressure || "${KIND}" == altitude ]]; then
            [[ "${OPTIONS}" == *" -D FORMAL_ESKF_PROOF_ALIAS=${ALIAS} "* ]] || fail 'barometric alias missing'
        fi
        SEEN["${PROFILE}"]=1
        COUNT=$((COUNT + 1))
        shift
        check_solver_arguments "$@"
    }
    run_barometric_altitude_suite
    [[ "${COUNT}" == 16 && "${#SEEN[@]}" == 16 ]] || fail 'incomplete barometric inventory'
)

check_height_datum_arguments()
(
    local COUNT=0 ALIAS=0 REVERSE=0
    local -A SEEN=()
    verify()
    {
        local OPTIONS=" $* "
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/height_datum.cpp" &&
           "${OPTIONS}" == *' -D FORMAL_ESKF_PROOF_BINARY64=1 '* && "${OPTIONS}" == *' --64 '* ]] ||
            fail 'height datum source or binary64 profile changed'
        case "$1" in
            verify_datum_reset|verify_datum_update) ;;
            verify_datum_conversion)
                [[ "${OPTIONS}" == *" -D FORMAL_ESKF_PROOF_REVERSE=${REVERSE} "* &&
                   "${OPTIONS}" == *" -D FORMAL_ESKF_PROOF_ALIAS=${ALIAS} "* ]] || fail 'datum direction/alias missing' ;;
            *) fail 'unexpected datum entry' ;;
        esac
        SEEN["${PROFILE}"]=1
        COUNT=$((COUNT + 1))
        shift
        check_solver_arguments "$@"
    }
    run_height_datum_suite
    [[ "${COUNT}" == 6 && "${#SEEN[@]}" == 6 ]] || fail 'incomplete height datum inventory'
)

check_power_arguments()
(
    local COUNT=0 BINARY64=0 ALIAS=0
    local -A SEEN=()
    verify()
    {
        local OPTIONS=" $* "
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/power.cpp" &&
           "${OPTIONS}" == *" -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} "* &&
           "${OPTIONS}" == *' -D FORMAL_ESKF_PROOF_SCALAR_LIBM=1 '* && "${OPTIONS}" == *' --64 '* ]] ||
            fail 'power boundary, format or source changed'
        if [[ "$1" == verify_positive_power ]]; then
            [[ "${OPTIONS}" == *" -D FORMAL_ESKF_PROOF_ALIAS=${ALIAS} "* ]] || fail 'power alias missing'
        else
            [[ "$1" == verify_power_backend ]] || fail 'unexpected power entry'
        fi
        SEEN["${PROFILE}"]=1
        COUNT=$((COUNT + 1))
        shift
        check_solver_arguments "$@"
    }
    run_power_suite
    [[ "${COUNT}" == 8 && "${#SEEN[@]}" == 8 ]] || fail 'incomplete power inventory'
)

check_scalar_arguments()
(
    verify()
    {
        local FUNCTION_NAME="$1" BINARY64 KIND ALIAS
        local -a EXPECTED
        shift
        [[ "${PROFILE}" =~ ^scalar-binary(32|64)-(primitives|backend|sqrt-alias[01]|sin_cos-alias[012]|atan2-alias[0123])$ ]] ||
            fail "unexpected scalar profile: ${PROFILE}"
        BINARY64=$(( (BASH_REMATCH[1] - 32) / 32 )); KIND="${BASH_REMATCH[2]}"
        EXPECTED=(-D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}")
        if [[ "${KIND}" != primitives ]]; then EXPECTED+=(-D FORMAL_ESKF_PROOF_SCALAR_LIBM=1); fi
        if [[ "${KIND}" == *-alias* ]]; then
            ALIAS="${KIND##*-alias}"; KIND="${KIND%-alias*}"
            EXPECTED+=(-D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}")
        fi
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/scalar.cpp" && "${FUNCTION_NAME}" == "verify_scalar_${KIND}" && "$*" == "${EXPECTED[*]}" ]] ||
            fail "wrong scalar source, primitive, boundary, format or alias: ${PROFILE}"
    }
    SUITE=all
    run_scalar_suite
)

check_linalg_arguments()
(
    verify()
    {
        local FUNCTION_NAME="$1" BINARY64 BACKEND KIND SHAPE ROWS COLUMNS START_ROW START_COLUMN BLOCK_ROWS BLOCK_COLUMNS OTHER_COLUMNS PART
        local -a EXPECTED
        shift
        [[ "${PROFILE}" =~ ^linalg-binary(32|64)-(opaque|solve)-([a-z]+)(.*)$ ]] || fail "unexpected linalg profile: ${PROFILE}"
        BINARY64=$(( (BASH_REMATCH[1] - 32) / 32 ))
        BACKEND=0
        if [[ "${BASH_REMATCH[2]}" == solve ]]; then BACKEND=1; fi
        KIND="${BASH_REMATCH[3]}"; SHAPE="${BASH_REMATCH[4]#-}"
        PART=""
        if [[ "${SHAPE}" =~ ^12x12-part([123])$ ]]; then
            PART="${BASH_REMATCH[1]}"; SHAPE=12x12
        fi
        EXPECTED=()
        if [[ "${KIND}" == storage || "${KIND}" == access || "${KIND}" == symmetry ]]; then
            if [[ "${PROFILE}" == linalg-binary64-opaque-symmetry-15x15 ]]; then
                EXPECTED+=(--proof-timeout 600s)
            else
                EXPECTED+=(--proof-timeout 300s)
            fi
        fi
        EXPECTED+=(--proof-unwind 226 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_LINALG_BACKEND=${BACKEND}")
        if [[ "${KIND}" == vector ]]; then
            [[ "${SHAPE}" == 3 ]] || fail 'only three-dimensional vector products are scheduled'
        else
            IFS=x read -r ROWS COLUMNS START_ROW START_COLUMN BLOCK_ROWS BLOCK_COLUMNS <<<"${SHAPE}"
            EXPECTED+=(-D "FORMAL_ESKF_PROOF_ROWS=${ROWS}" -D "FORMAL_ESKF_PROOF_PRODUCT_COLUMNS=${COLUMNS}")
            case "${KIND}" in
                block)
                    EXPECTED+=(-D "FORMAL_ESKF_PROOF_START_ROW=${START_ROW}" -D "FORMAL_ESKF_PROOF_START_COLUMN=${START_COLUMN}" \
                        -D "FORMAL_ESKF_PROOF_BLOCK_ROWS=${BLOCK_ROWS}" -D "FORMAL_ESKF_PROOF_BLOCK_COLUMNS=${BLOCK_COLUMNS}") ;;
                product)
                    OTHER_COLUMNS="${START_ROW}"
                    EXPECTED+=(-D "FORMAL_ESKF_PROOF_OTHER_COLUMNS=${OTHER_COLUMNS}") ;;
                storage|access|elementwise|transpose|reductions|symmetry) ;;
                *) fail "unexpected linalg operation: ${KIND}" ;;
            esac
        fi
        if [[ "${PROFILE}" == linalg-binary64-opaque-symmetry-15x15 ]]; then
            EXPECTED+=(--64 --z3 --tuple-node-flattener --multi-property)
        fi
        if [[ -n "${PART}" ]]; then EXPECTED+=(-D "FORMAL_ESKF_PROOF_STORAGE_PART=${PART}"); fi
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/linalg.cpp" && "${FUNCTION_NAME}" == "verify_linalg_${KIND}" && "$*" == "${EXPECTED[*]}" ]] ||
            fail "wrong linalg source, operation, scalar, backend, shape or bounds: ${PROFILE}"
    }
    run_linalg_suite
)

check_step_correction_arguments()
(
    verify()
    {
        local FUNCTION_NAME="$1" BINARY64 SIZE MEASUREMENT KIND EXPECTED_FUNCTION EXPECTED_SOURCE
        local -a EXPECTED
        shift
        [[ "${PROFILE}" =~ ^step-correction-binary(32|64)-(3|15)x([123])-(.+)$ ]] ||
            fail "unexpected correction step profile: ${PROFILE}"
        BINARY64=$(( (BASH_REMATCH[1] - 32) / 32 ))
        SIZE="${BASH_REMATCH[2]}"; MEASUREMENT="${BASH_REMATCH[3]}"; KIND="${BASH_REMATCH[4]}"
        EXPECTED=(--proof-unwind 226 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
            -D "FORMAL_ESKF_PROOF_STATE_SIZE=${SIZE}" -D "FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=${MEASUREMENT}" \
            -D "FORMAL_ESKF_PROOF_SIZE=${MEASUREMENT}")
        EXPECTED_SOURCE=step_correction_frames.cpp
        if [[ "${KIND}" =~ ^caller-alias([0123])$ ]]; then
            EXPECTED_SOURCE=step_correction.cpp; EXPECTED_FUNCTION=verify_correction_step
            EXPECTED+=(-D "FORMAL_ESKF_PROOF_STEP_ALIAS=${BASH_REMATCH[1]}" -D FORMAL_ESKF_PROOF_STEP_CONTRACT=1)
        elif [[ "${KIND}" == injection-frame ]]; then
            EXPECTED_FUNCTION=verify_correction_injection_frame
            EXPECTED+=(-D FORMAL_ESKF_PROOF_STEP_FRAME=1)
        elif [[ "${KIND}" =~ ^reset([01])-frame$ ]]; then
            EXPECTED_FUNCTION=verify_correction_reset_frame
            EXPECTED+=(-D "ESKF_RESET_APPROX=${BASH_REMATCH[1]}" -D FORMAL_ESKF_PROOF_STEP_FRAME=2)
        else fail "invalid correction step profile: ${KIND}"; fi
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/${EXPECTED_SOURCE}" && "${FUNCTION_NAME}" == "${EXPECTED_FUNCTION}" && "$*" == "${EXPECTED[*]}" ]] ||
            fail "wrong correction step source, scalar, dimensions, alias or boundaries: ${PROFILE}"
    }
    run_step_correction_suite
)

check_correction_arguments()
(
    verify()
    {
        local FUNCTION_NAME="$1" BINARY64 KIND SIZE MEASUREMENT ROWS INNER COLUMNS EXPECTED_FUNCTION EXPECTED_SOURCE
        local -a EXPECTED
        shift
        [[ "${PROFILE}" =~ ^correction-binary(32|64)-(.+)$ ]] || fail "unexpected correction profile: ${PROFILE}"
        BINARY64=$(( (BASH_REMATCH[1] - 32) / 32 ))
        KIND="${BASH_REMATCH[2]}"
        EXPECTED=(--proof-unwind 226 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}")
        EXPECTED_SOURCE=correction_matrix.cpp
        if [[ "${KIND}" =~ ^(caller|validation)(3|15)x([123])$ ]]; then
            SIZE="${BASH_REMATCH[2]}"; MEASUREMENT="${BASH_REMATCH[3]}"
            EXPECTED_SOURCE=correction.cpp
            EXPECTED+=(-D "FORMAL_ESKF_PROOF_STATE_SIZE=${SIZE}" -D "FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=${MEASUREMENT}" -D "FORMAL_ESKF_PROOF_SIZE=${MEASUREMENT}")
            if [[ "${BASH_REMATCH[1]}" == caller ]]; then
                EXPECTED_FUNCTION=verify_correction; EXPECTED=(--proof-timeout 300s "${EXPECTED[@]}" -D FORMAL_ESKF_PROOF_CORRECTION_CONTRACT=1)
            else
                EXPECTED_FUNCTION=verify_correction_validation; EXPECTED+=(-D FORMAL_ESKF_PROOF_CORRECTION_CONTRACT=2)
            fi
        elif [[ "${KIND}" =~ ^unpack(3|15)$ ]]; then
            EXPECTED_SOURCE=correction.cpp; EXPECTED_FUNCTION=verify_correction_unpack
            EXPECTED+=(-D "FORMAL_ESKF_PROOF_STATE_SIZE=${BASH_REMATCH[1]}")
        elif [[ "${KIND}" =~ ^sandwich(3|15)x(1|2|3|15)$ ]]; then
            EXPECTED_SOURCE=correction_sandwich.cpp; EXPECTED_FUNCTION=verify_correction_sandwich
            EXPECTED+=(-D "FORMAL_ESKF_PROOF_STATE_SIZE=${BASH_REMATCH[1]}" -D "FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=${BASH_REMATCH[2]}" -D FORMAL_ESKF_PROOF_CORRECTION_CONTRACT=1)
        elif [[ "${KIND}" =~ ^(finish|symmetry|dot|add|subtract)(1|2|3|15)$ ]]; then
            EXPECTED_FUNCTION="verify_correction_${BASH_REMATCH[1]}"; SIZE="${BASH_REMATCH[2]}"
            if [[ "${BASH_REMATCH[1]}" == dot ]]; then EXPECTED+=(-D "FORMAL_ESKF_PROOF_INNER=${SIZE}")
            else EXPECTED+=(-D "FORMAL_ESKF_PROOF_ROWS=${SIZE}"); fi
            if [[ "${KIND}" == finish* ]]; then EXPECTED+=(-D FORMAL_ESKF_PROOF_FINITE_CONTRACT=1); fi
        elif [[ "${KIND}" =~ ^finite(1|2|3|15)x(1|2|3|15)$ ]]; then
            EXPECTED_FUNCTION=verify_correction_finite
            EXPECTED+=(-D "FORMAL_ESKF_PROOF_ROWS=${BASH_REMATCH[1]}" -D "FORMAL_ESKF_PROOF_PRODUCT_COLUMNS=${BASH_REMATCH[2]}")
        elif [[ "${KIND}" =~ ^(product|entry)(1|2|3|15)x(1|2|3|15)x(1|2|3|15)$ ]]; then
            EXPECTED_FUNCTION="verify_correction_${BASH_REMATCH[1]}"
            ROWS="${BASH_REMATCH[2]}"; INNER="${BASH_REMATCH[3]}"; COLUMNS="${BASH_REMATCH[4]}"
            if [[ "${KIND}" == entry* ]]; then EXPECTED=(--proof-timeout 300s "${EXPECTED[@]}"); fi
            EXPECTED+=(-D "FORMAL_ESKF_PROOF_ROWS=${ROWS}" -D "FORMAL_ESKF_PROOF_INNER=${INNER}" -D "FORMAL_ESKF_PROOF_PRODUCT_COLUMNS=${COLUMNS}")
            if [[ "${KIND}" == entry* ]]; then EXPECTED+=(-D FORMAL_ESKF_PROOF_PRODUCT_BOUNDARY=2)
            else EXPECTED+=(-D FORMAL_ESKF_PROOF_PRODUCT_BOUNDARY=1); fi
        elif [[ "${KIND}" == equality ]]; then EXPECTED_FUNCTION=verify_correction_equality
        elif [[ "${KIND}" == zero-difference ]]; then EXPECTED_FUNCTION=verify_correction_zero_difference
        else fail "invalid correction profile: ${KIND}"; fi
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/${EXPECTED_SOURCE}" && "${FUNCTION_NAME}" == "${EXPECTED_FUNCTION}" && "$*" == "${EXPECTED[*]}" ]] ||
            fail "wrong correction source, scalar, dimensions or contract boundaries: ${PROFILE}"
    }
    run_correction_suite
)

check_solve_arguments()
(
    verify()
    {
        local FUNCTION_NAME="$1" BITS SIZE KIND EXPECTED_FUNCTION EXPECTED_SOURCE
        local -a EXPECTED
        shift
        [[ "${PROFILE}" =~ ^solve-binary(32|64)-(.+)$ ]] || fail "unexpected solve profile: ${PROFILE}"
        BITS="$((BASH_REMATCH[1] / 32 - 1))"
        KIND="${BASH_REMATCH[2]}"
        EXPECTED=(-D "FORMAL_ESKF_PROOF_BINARY64=${BITS}")
        EXPECTED_SOURCE=solve_flow.cpp
        if [[ "${KIND}" == arithmetic ]]; then
            EXPECTED_SOURCE=solve.cpp
            EXPECTED_FUNCTION=verify_cholesky_arithmetic
        else
            [[ "${KIND}" =~ ^(factor|symmetry|forward|backward|orchestration|left|right)([123])(.*)$ ]] || fail "invalid solve kind: ${KIND}"
            SIZE="${BASH_REMATCH[2]}"
            EXPECTED=(--proof-unwind 50 "${EXPECTED[@]}" -D "FORMAL_ESKF_PROOF_SIZE=${SIZE}")
            if [[ "${KIND}" == factor* ]]; then
                EXPECTED_SOURCE=solve_coefficients.cpp
                EXPECTED_FUNCTION=verify_factor_equations
                EXPECTED+=(-D FORMAL_ESKF_PROOF_ARITHMETIC_CONTRACT=1)
            elif [[ "${KIND}" == symmetry* ]]; then
                EXPECTED_FUNCTION=verify_solve_symmetry
                EXPECTED+=(--multi-property)
            elif [[ "${KIND}" =~ ^(forward|backward)[123]x([0-9]+)-column([0-9]+)$ ]]; then
                EXPECTED_SOURCE=solve_coefficients.cpp
                EXPECTED_FUNCTION="verify_${BASH_REMATCH[1]}_equations"
                EXPECTED+=(-D "FORMAL_ESKF_PROOF_COLUMNS=${BASH_REMATCH[2]}" -D FORMAL_ESKF_PROOF_ARITHMETIC_CONTRACT=1 -D "FORMAL_ESKF_PROOF_COLUMN=${BASH_REMATCH[3]}")
            elif [[ "${KIND}" =~ ^(orchestration|left|right)[123]x([0-9]+)-alias([0-4])$ ]]; then
                EXPECTED+=(-D "FORMAL_ESKF_PROOF_COLUMNS=${BASH_REMATCH[2]}")
                case "${BASH_REMATCH[1]}" in
                    orchestration) EXPECTED_FUNCTION=verify_solve_orchestration; EXPECTED+=(-D FORMAL_ESKF_PROOF_SOLVE_BOUNDARY=1) ;;
                    left) EXPECTED_FUNCTION=verify_left_solve; EXPECTED+=(-D FORMAL_ESKF_PROOF_SOLVE_BOUNDARY=2) ;;
                    right) EXPECTED_FUNCTION=verify_right_solve; EXPECTED+=(-D FORMAL_ESKF_PROOF_SOLVE_BOUNDARY=3) ;;
                esac
                EXPECTED+=(-D "FORMAL_ESKF_PROOF_ALIAS=${BASH_REMATCH[3]}")
            else
                fail "invalid solve shape/partition: ${KIND}"
            fi
        fi
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/${EXPECTED_SOURCE}" && "${FUNCTION_NAME}" == "${EXPECTED_FUNCTION}" && "$*" == "${EXPECTED[*]}" ]] ||
            fail "wrong solve source, scalar, dimensions or solver flags: ${PROFILE}"
    }
    run_solve_suite
)

check_session_noise_arguments()
(
    local COUNT=0
    verify()
    {
        local ENTRY="$1"; shift
        [[ " ${ESBMC_ARGUMENTS[*]} " == *' -D ESKF_CODEGEN=1 '* &&
           " ${ESBMC_ARGUMENTS[*]} " == *' --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_SESSION=1 '* ]] ||
            fail 'session noise backend/scalar configuration changed'
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/process_noise.cpp" ]] || fail 'session noise source changed'
        local -a EXPECTED=(--proof-memory 4g --proof-unwind 145 --proof-timeout 300s)
        case "${PROFILE}" in
            session-noise-binary64-storage)
                [[ "${ENTRY}" == verify_ins_storage && "${COUNT}" == 0 ]] || fail 'session noise storage binding changed'
                EXPECTED+=(--z3 --fp2bv) ;;
            session-noise-binary64-coefficients)
                [[ "${ENTRY}" == verify_ins_process_noise && "${COUNT}" == 1 ]] || fail 'session noise coefficient binding changed'
                EXPECTED+=(-D FORMAL_ESKF_PROOF_STORAGE_CONTRACT=1 --cvc5 --multi-property) ;;
            *) fail 'unexpected session noise profile' ;;
        esac
        [[ "$*" == "${EXPECTED[*]}" ]] || fail 'session noise arguments changed'
        COUNT=$((COUNT + 1))
    }
    run_session_noise_suite
    [[ "${COUNT}" == 2 ]] || fail 'session noise producers are incomplete'
)

check_session_height_process_arguments()
(
    local COUNT=0
    verify()
    {
        local ENTRY="$1" KIND="${PROFILE#session-height-process-binary64-}"
        shift
        [[ " ${ESBMC_ARGUMENTS[*]} " == *' -D ESKF_CODEGEN=1 '* &&
           " ${ESBMC_ARGUMENTS[*]} " == *' --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_SESSION_SOLVE=1 -D FORMAL_ESKF_PROOF_STATE_SIZE=15 -D FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=1 -D FORMAL_ESKF_PROOF_HEIGHT_LIBRARY=1 '* &&
           " ${ESBMC_ARGUMENTS[*]} " == *" -D FORMAL_ESKF_PROOF_HEIGHT_HEADER=\"${REPO_DIR}/output/esbmc/height-producers/HeightAiding.hpp\" "* ]] ||
            fail 'session height process type or source binding changed'
        local FILE EXPECTED_ENTRY
        local -a EXPECTED=(--proof-memory 4g --proof-unwind 230 --proof-timeout 300s --multi-property --z3)
        if [[ "${KIND}" =~ ^geo([01])-source([01])$ ]]; then
            FILE=height_process; EXPECTED_ENTRY=verify_height_process
            EXPECTED+=(-D "FORMAL_ESKF_PROOF_HEIGHT_SOURCE=${BASH_REMATCH[2]}" -D "FORMAL_ESKF_PROOF_HEIGHT_GEOGRAPHIC=${BASH_REMATCH[1]}")
        else
            case "${KIND}" in
                stop[01]|admission[01]|queries[01]|reset[01]|recovery[01])
                    FILE=height_admission
                    [[ "${KIND}" != reset* && "${KIND}" != recovery* ]] || FILE=height_reset
                    EXPECTED_ENTRY="verify_height_${KIND%?}"
                    EXPECTED+=(-D "FORMAL_ESKF_PROOF_HEIGHT_SOURCE=${KIND: -1}") ;;
                initialization|configuration) FILE=height_admission; EXPECTED_ENTRY="verify_height_${KIND}" ;;
                filter) FILE=height_filter; EXPECTED_ENTRY=verify_height_filter ;;
                prediction|observation) FILE=height_preparation; EXPECTED_ENTRY="verify_height_${KIND}" ;;
                product1|product15)
                    FILE=linalg; EXPECTED_ENTRY=verify_linalg_product
                    EXPECTED+=(-D FORMAL_ESKF_PROOF_LINALG_BACKEND=1 -D FORMAL_ESKF_PROOF_ROWS=1
                        -D FORMAL_ESKF_PROOF_PRODUCT_COLUMNS=15 -D "FORMAL_ESKF_PROOF_OTHER_COLUMNS=${KIND#product}") ;;
                geographic-recovery[01])
                    FILE=session/height_recovery; EXPECTED_ENTRY=verify_session_geographic_height_recovery
                    EXPECTED=(--proof-memory 4g --proof-unwind 230 --proof-timeout 300s --bitwuzla --fp2bv
                        -D "FORMAL_ESKF_PROOF_HEIGHT_SOURCE=${KIND: -1}") ;;
                *) fail 'unknown session height producer profile' ;;
            esac
        fi
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/${FILE}.cpp" && "${ENTRY}" == "${EXPECTED_ENTRY}" && "$*" == "${EXPECTED[*]}" ]] || fail 'session height process producer or arguments changed'
        COUNT=$((COUNT + 1))
    }
    run_session_height_process_suite
    [[ "${COUNT}" == 23 ]] || fail 'session height process omitted a source or geometry profile'
)

check_session_height_update_arguments()
(
    local COUNT=0
    verify()
    {
        local ENTRY="$1" MODE="${PROFILE##*mode}"
        shift
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/session/height_update.cpp" && "${ENTRY}" == verify_session_height_update &&
           "${MODE}" =~ ^[012]$ && " ${ESBMC_ARGUMENTS[*]} " == *' -D ESKF_CODEGEN=1 '* &&
           " ${ESBMC_ARGUMENTS[*]} " == *' --64 --tuple-node-flattener --bitwuzla --fp2bv -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_SESSION_SOLVE=1 -D FORMAL_ESKF_PROOF_STATE_SIZE=15 -D FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=1 -D FORMAL_ESKF_PROOF_HEIGHT_LIBRARY=1 '* &&
           " ${ESBMC_ARGUMENTS[*]} " == *" -D FORMAL_ESKF_PROOF_HEIGHT_HEADER=\"${REPO_DIR}/output/esbmc/height-producers/HeightAiding.hpp\" "* ]] ||
            fail 'height transaction source/type/library binding changed'
        local -a EXPECTED=(--proof-memory 4g --proof-unwind 230 --proof-timeout 300s
            -D "FORMAL_ESKF_PROOF_HEIGHT_GNSS_MODE=${MODE}")
        [[ "$*" == "${EXPECTED[*]}" ]] || fail 'height transaction query configuration changed'
        COUNT=$((COUNT + 1))
    }
    run_session_height_update_suite
    [[ "${COUNT}" == 3 ]] || fail 'height transaction omitted a GNSS authority'
)

check_session_numerical_arguments()
(
    local COUNT=0
    verify()
    {
        local ENTRY="$1" SOLVER=--z3
        case "${PROFILE#session-numerical-binary64-}" in
            exp-frame|log-frame|jacobian-frame|transition-frame|noise-frame) SOLVER=--bitwuzla ;;
        esac
        shift
        local -a EXPECTED=(--proof-memory 4g --proof-unwind 230 --proof-timeout 240s --multi-property)
        [[ " ${ESBMC_ARGUMENTS[*]} " == *' -D ESKF_CODEGEN=1 '* &&
           " ${ESBMC_ARGUMENTS[*]} " == *" --64 --fp2bv --tuple-node-flattener ${SOLVER} -D FORMAL_ESKF_PROOF_BINARY64=1 "* ]] ||
            fail 'session numerical profile changed scalar, kernel or encoding'
        local KIND ALIAS MODEL SIZE EXPECTED_ENTRY EXPECTED_SOURCE
        case "${PROFILE}" in
            session-numerical-binary64-*-frame)
                KIND="${PROFILE#session-numerical-binary64-}"; KIND="${KIND%-frame}"; KIND="${KIND//-/_}"
                EXPECTED_ENTRY="verify_session_${KIND}_frame"
                EXPECTED_SOURCE=session/numerical_frames.cpp
                ;;
            session-numerical-binary64-reset-kernel)
                EXPECTED_ENTRY=verify_generated_reset; EXPECTED_SOURCE=covariance_generated.cpp
                EXPECTED+=(-D FORMAL_ESKF_PROOF_SESSION=1)
                ;;
            session-numerical-binary64-reset-alias[01])
                ALIAS="${PROFILE##*alias}"; EXPECTED_ENTRY=verify_reset; EXPECTED_SOURCE=reset.cpp
                EXPECTED+=(-D FORMAL_ESKF_PROOF_SESSION=1 -D FORMAL_ESKF_PROOF_INS=1
                    -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}" -D FORMAL_ESKF_PROOF_RESET_CONTRACT=1
                    -D FORMAL_ESKF_PROOF_FINITE_CONTRACT=1)
                ;;
            session-numerical-binary64-injection-alias[01])
                ALIAS="${PROFILE##*alias}"; EXPECTED_ENTRY=verify_nominal_injection_frame; EXPECTED_SOURCE=step.cpp
                EXPECTED+=(-D FORMAL_ESKF_PROOF_SESSION=1 -D FORMAL_ESKF_PROOF_INS=1
                    -D FORMAL_ESKF_PROOF_STEP_FRAME=1 -D "FORMAL_ESKF_PROOF_STEP_ALIAS=${ALIAS}")
                ;;
            session-numerical-binary64-correction-model[0-5]-size[1-3]-alias[0-3])
                MODEL="${PROFILE#*-model}"; MODEL="${MODEL%%-*}"; ALIAS="${PROFILE##*alias}"
                SIZE="${PROFILE#*-size}"; SIZE="${SIZE%%-*}"
                case "${MODEL}:${SIZE}" in 0:1|0:2|0:3|1:2|2:1|3:2|4:3|5:3) ;; *) fail 'invalid correction model dimension' ;; esac
                EXPECTED_ENTRY=verify_correction_step; EXPECTED_SOURCE=step_correction.cpp
                EXPECTED+=(-D FORMAL_ESKF_PROOF_SESSION_SOLVE=1 -D FORMAL_ESKF_PROOF_STATE_SIZE=15
                    -D "FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=${SIZE}" -D "FORMAL_ESKF_PROOF_CORRECTION_MODEL=${MODEL}"
                    -D FORMAL_ESKF_PROOF_BIAS_CONTROL=1 -D "FORMAL_ESKF_PROOF_STEP_ALIAS=${ALIAS}"
                    -D FORMAL_ESKF_PROOF_STEP_CONTRACT=1)
                ;;
            *) fail "unrecognized session numerical profile: ${PROFILE}" ;;
        esac
        [[ "${ENTRY}" == "${EXPECTED_ENTRY}" && "${SOURCE_FILE}" == "${PROOF_DIR}/${EXPECTED_SOURCE}" &&
           "$*" == "${EXPECTED[*]}" ]] || fail "session numerical source/arguments changed: ${PROFILE}"
        COUNT=$((COUNT + 1))
    }
    run_session_numerical_suite
    [[ "${COUNT}" == 47 ]] || fail 'session numerical family is incomplete'
)

check_session_navigation_arguments()
(
    local COUNT=0
    local -A VISITED=()
    verify()
    {
        local ENTRY="$1" KIND="${PROFILE#session-navigation-binary64-}" FILE EXPECTED_ENTRY SIZE MODEL INDEX
        shift
        [[ " ${ESBMC_ARGUMENTS[*]} " == *' -D ESKF_CODEGEN=1 '* &&
           " ${ESBMC_ARGUMENTS[*]} " == *' --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 '* ]] ||
            fail 'navigation producer scalar/backend configuration changed'
        local -a EXPECTED=(--proof-memory 4g --proof-unwind 230 --proof-timeout 300s --multi-property)
        case "${KIND}" in
            diagnostics[13]|limit[13]|fusion[13])
                SIZE="${KIND: -1}"; FILE=navigation_recovery.cpp
                if [[ "${KIND}" == fusion* ]]; then EXPECTED+=(--bitwuzla --fp2bv)
                else EXPECTED+=(--cvc5); fi
                EXPECTED+=(-D FORMAL_ESKF_PROOF_SESSION_SOLVE=1 -D FORMAL_ESKF_PROOF_STATE_SIZE=15
                    -D "FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=${SIZE}")
                if ((SIZE == 1)); then EXPECTED+=(-D FORMAL_ESKF_PROOF_FRAME_HEIGHT=1)
                else EXPECTED+=(-D FORMAL_ESKF_PROOF_FRAME_VELOCITY=1); fi
                case "${KIND}" in
                    diagnostics*) EXPECTED_ENTRY=verify_navigation_diagnostics; EXPECTED+=(-D FORMAL_ESKF_PROOF_RECOVERY_BOUNDARY=1) ;;
                    limit*) EXPECTED_ENTRY=verify_navigation_limit ;;
                    fusion*) EXPECTED_ENTRY=verify_navigation_recovery; EXPECTED+=(-D FORMAL_ESKF_PROOF_RECOVERY_BOUNDARY=2 -D FORMAL_ESKF_PROOF_STEP_ALIAS=3) ;;
                esac
                ;;
            validation[013]|reset[0-3])
                MODEL="${KIND: -1}"; FILE=navigation_reset.cpp
                if [[ "${KIND}" == validation* ]]; then EXPECTED+=(--z3); EXPECTED_ENTRY=verify_navigation_validation
                else EXPECTED+=(--bitwuzla --fp2bv); EXPECTED_ENTRY=verify_navigation_reset; fi
                EXPECTED+=(-D FORMAL_ESKF_PROOF_SESSION_SOLVE=1 -D FORMAL_ESKF_PROOF_NAVIGATION_SOLVE_BACKEND=1
                    -D "FORMAL_ESKF_PROOF_NAVIGATION_RESET=${MODEL}")
                if [[ "${KIND}" == reset* ]]; then EXPECTED+=(-D FORMAL_ESKF_PROOF_NAVIGATION_CALLER=1 -D FORMAL_ESKF_PROOF_ALIAS=3); fi
                ;;
            frame-reset) FILE=session/frame_reset.cpp; EXPECTED_ENTRY=verify_frame_navigation_reset; EXPECTED+=(--bitwuzla --fp2bv) ;;
            rebase) FILE=origin_rebase.cpp; EXPECTED_ENTRY=verify_origin_rebase
                EXPECTED=(--proof-memory 4g --proof-unwind 230 --proof-timeout 360s --multi-property --z3
                    -D FORMAL_ESKF_PROOF_SESSION=1 -D FORMAL_ESKF_PROOF_REBASE_CALLER=1 -D FORMAL_ESKF_PROOF_ALIAS=0) ;;
            rotation[0-3])
                INDEX="${KIND: -1}"; FILE=origin_rebase.cpp; EXPECTED_ENTRY=verify_frame_rotation
                EXPECTED=(--proof-memory 4g --proof-unwind 50 --proof-timeout 300s --z3 --smt-during-symex --smt-symex-guard
                    -D FORMAL_ESKF_PROOF_SESSION=1 -D "FORMAL_ESKF_PROOF_ROTATION_BRANCH=${INDEX}") ;;
            matrix-row[0-2])
                INDEX="${KIND: -1}"; FILE=origin_rotation.cpp; EXPECTED_ENTRY=verify_origin_rotation_matrix
                EXPECTED+=(--z3 -D FORMAL_ESKF_PROOF_SESSION=1 -D "FORMAL_ESKF_PROOF_AXIS=${INDEX}") ;;
            reductions|product3x3x1|product3x3x15)
                FILE=linalg.cpp; EXPECTED_ENTRY=verify_linalg_reductions
                EXPECTED+=(--z3 -D FORMAL_ESKF_PROOF_SESSION_SOLVE=1 -D FORMAL_ESKF_PROOF_LINALG_BACKEND=1
                    -D FORMAL_ESKF_PROOF_ROWS=3 -D FORMAL_ESKF_PROOF_PRODUCT_COLUMNS=3)
                if [[ "${KIND}" == product* ]]; then
                    EXPECTED_ENTRY=verify_linalg_product; EXPECTED+=(-D "FORMAL_ESKF_PROOF_OTHER_COLUMNS=${KIND##*x}")
                fi ;;
            *) fail "unrecognized navigation producer: ${PROFILE}" ;;
        esac
        [[ "${ENTRY}" == "${EXPECTED_ENTRY}" && "${SOURCE_FILE}" == "${PROOF_DIR}/${FILE}" && "$*" == "${EXPECTED[*]}" ]] ||
            fail "navigation producer arguments changed: ${PROFILE}"
        [[ -z "${VISITED[${PROFILE}]:-}" ]] || fail 'duplicate navigation producer'
        VISITED["${PROFILE}"]=1
        COUNT=$((COUNT + 1))
    }
    run_session_navigation_suite
    [[ "${COUNT}" == 25 && "${#VISITED[@]}" == 25 ]] || fail 'navigation producer allocation is incomplete'
)

check_session_solve_arguments()
(
    local BASELINE SESSION_PLAN
    verify()
    {
        [[ " ${ESBMC_ARGUMENTS[*]} " == *' --64 --fp2bv --tuple-node-flattener --z3 '* ]] ||
            fail 'session solve changed the required solver encoding'
        if [[ "${PROFILE}" == session-cholesky-* ]]; then
            [[ " ${ESBMC_ARGUMENTS[*]} " == *' -D FORMAL_ESKF_PROOF_SESSION_SOLVE=1 '* &&
               " ${ESBMC_ARGUMENTS[*]} " == *' -D ESKF_CODEGEN=1 '* ]] ||
                fail 'session solve is not bound to the session backend/profile'
        else
            [[ " ${ESBMC_ARGUMENTS[*]} " != *'FORMAL_ESKF_PROOF_SESSION_SOLVE'* ]] ||
                fail 'legacy solve instrumentation changed'
        fi
        if [[ "${PROFILE}" == *-binary64-* ]]; then
            printf '%s\t%s\t%s\n' "${PROFILE/session-cholesky-/solve-}" "${SOURCE_FILE}" "$*"
        fi
    }
    BASELINE="$(run_solve_suite)"
    SESSION_PLAN="$(run_solve_suite session-solve)"
    [[ "${BASELINE}" == "${SESSION_PLAN}" ]] ||
        fail 'session solve omitted or changed a required shape, column, alias or property'
    [[ "$("${RUNNER}" session-solve --list | grep -c '^PLAN')" == 182 ]] ||
        fail 'session solve command does not expose the complete family'
)

check_session_correction_arguments()
(
    local BASELINE SESSION_PLAN ROW COLUMN COLUMNS PLAN
    verify()
    {
        [[ "${PROFILE}" == *-binary64-* ]] || return 0
        case "${PROFILE}" in
            correction-binary64-unpack3|correction-binary64-validation3x*|correction-binary64-caller3x*) return 0 ;;
        esac
        if [[ "${PROFILE}" == session-* ]]; then
            [[ " ${ESBMC_ARGUMENTS[*]} " == *' -D FORMAL_ESKF_PROOF_SESSION_SOLVE=1 '* &&
               " ${ESBMC_ARGUMENTS[*]} " == *' -D ESKF_CODEGEN=1 '* ]] ||
                fail 'session correction is not bound to the required type/configuration'
        else
            [[ " ${ESBMC_ARGUMENTS[*]} " != *'FORMAL_ESKF_PROOF_SESSION_SOLVE'* ]] ||
                fail 'legacy correction acquired session instrumentation'
        fi
        local NORMAL="${PROFILE/session-generated-update-/correction-generated-}"
        NORMAL="${NORMAL/session-update-/correction-}"
        local OPTIONS=" ${ESBMC_ARGUMENTS[*]} "
        OPTIONS="${OPTIONS/ -D FORMAL_ESKF_PROOF_SESSION_SOLVE=1/}"
        OPTIONS="${OPTIONS/ESKF_CODEGEN=1/ESKF_CODEGEN=0}"
        if [[ "${PROFILE}" == session-update-binary64-entry15x15x*-row* ]]; then
            local PAIR="${PROFILE##*-row}"
            local ROW="${PAIR%-column*}" COLUMN="${PAIR##*-column}"
            local WIDTH="${PROFILE#session-update-binary64-entry15x15x}"
            WIDTH="${WIDTH%%-row*}"
            [[ " ${*} " == *" -D FORMAL_ESKF_PROOF_PRODUCT_COLUMNS=${WIDTH} "* ]] || fail 'session entry width mismatch'
            ((ROW >= 0 && ROW < 15 && COLUMN >= 0 && COLUMN < WIDTH)) || fail 'session entry row is out of range'
            [[ " ${*} " == *" -D FORMAL_ESKF_PROOF_ENTRY_ROW=${ROW} "* ]] || fail 'session row binding mismatch'
            [[ " ${*} " == *" -D FORMAL_ESKF_PROOF_ENTRY_COLUMN=${COLUMN} "* ]] || fail 'session column binding mismatch'
            [[ "${SOURCE_FILE}" == "${PROOF_DIR}/correction_matrix.cpp" &&
               "$1" == verify_correction_entry ]] || fail 'session row uses the wrong source/property'
            ((ROW == 0 && COLUMN == 0)) || return 0
            NORMAL="${NORMAL%-row0-column0}"
            printf '%s\t%s\t%s\t%s\n' "${NORMAL}" "${SOURCE_FILE}" "${OPTIONS}" "${*:1:$#-4}"
        else
            printf '%s\t%s\t%s\t%s\n' "${NORMAL}" "${SOURCE_FILE}" "${OPTIONS}" "$*"
        fi
    }
    BASELINE="$(run_correction_suite; run_correction_generated_suite)"
    SESSION_PLAN="$(run_correction_suite session-correction; run_correction_generated_suite session-correction)"
    [[ "${BASELINE}" == "${SESSION_PLAN}" ]] ||
        fail 'session correction changed a required source, shape, oracle, solver or bound'
    PLAN="$("${RUNNER}" session-correction --list)"
    for COLUMNS in 1 2 3 15; do
        for ((ROW=0; ROW<15; ++ROW)); do
            for ((COLUMN=0; COLUMN<COLUMNS; ++COLUMN)); do
                [[ "$(printf '%s\n' "${PLAN}" | grep -c "session-update-binary64-entry15x15x${COLUMNS}-row${ROW}-column${COLUMN}[[:space:]]")" == 1 ]] ||
                    fail 'session entry row/column partition missing or duplicated'
            done
        done
    done
    [[ "$(printf '%s\n' "${PLAN}" | grep -c '^PLAN')" == 457 ]] ||
        fail 'session correction command omitted a required profile'
)

check_session_aiding_arguments()
(
    local COUNT=0 KIND EXPECTED_FILE EXPECTED_ENTRY SIZE
    verify()
    {
        [[ " ${ESBMC_ARGUMENTS[*]} " == *' -D ESKF_CODEGEN=1 '* &&
           " ${ESBMC_ARGUMENTS[*]} " == *' -D FORMAL_ESKF_PROOF_SESSION_SOLVE=1 '* &&
           " ${ESBMC_ARGUMENTS[*]} " == *' -D FORMAL_ESKF_PROOF_BINARY64=1 '* &&
           " ${ESBMC_ARGUMENTS[*]} " == *' -D FORMAL_ESKF_PROOF_STATE_SIZE=15 '* &&
           " ${ESBMC_ARGUMENTS[*]} " == *' -D ESKF_MAG_TILT=1 '* &&
           " ${ESBMC_ARGUMENTS[*]} " == *' --64 --tuple-node-flattener '* ]] ||
            fail 'session aiding type/configuration changed'
        [[ " $* " == *' --proof-memory 4g --proof-unwind 230 --proof-timeout 240s --multi-property '* ]] ||
            fail 'session aiding proof bounds changed'
        KIND="${PROFILE#session-aiding-binary64-}"
        if [[ "${KIND}" == innovation[123] ]]; then
            [[ " $* " == *' --cvc5 '* && " $* " != *' --fp2bv '* && " $* " != *' --z3 '* ]] ||
                fail 'session innovation floating-point solver changed'
        elif [[ "${KIND}" == magnetic-observation || "${KIND}" == magnetic-projector || "${KIND}" == magnetic-gain || "${KIND}" == accelerometer-jacobian || "${KIND}" == accelerometer-correction ]]; then
            [[ " $* " == *' --bitwuzla --fp2bv '* ]] || fail 'session magnetic observation solver changed'
        else
            [[ " $* " == *' --z3 --fp2bv '* ]] || fail 'session aiding bit-vector solver changed'
        fi
        local FLAG COUNT_FLAG ITEM EXPECTED_COUNT
        for FLAG in --z3 --cvc5 --bitwuzla --fp2bv; do
            COUNT_FLAG=0
            for ITEM in "${ESBMC_ARGUMENTS[@]}" "$@"; do
                if [[ "${ITEM}" == "${FLAG}" ]]; then COUNT_FLAG=$((COUNT_FLAG + 1)); fi
            done
            EXPECTED_COUNT=1
            if [[ "${KIND}" == innovation* ]]; then
                [[ "${FLAG}" == --cvc5 ]] || EXPECTED_COUNT=0
            elif [[ "${KIND}" == magnetic-observation || "${KIND}" == magnetic-projector || "${KIND}" == magnetic-gain || "${KIND}" == accelerometer-jacobian || "${KIND}" == accelerometer-correction ]]; then
                [[ "${FLAG}" == --bitwuzla || "${FLAG}" == --fp2bv ]] || EXPECTED_COUNT=0
            elif [[ "${FLAG}" == --cvc5 || "${FLAG}" == --bitwuzla ]]; then EXPECTED_COUNT=0; fi
            [[ "${COUNT_FLAG}" == "${EXPECTED_COUNT}" ]] || fail 'duplicate or conflicting session aiding solver option'
        done
        case "${KIND}" in
            innovation[123])
                SIZE="${KIND#innovation}"; EXPECTED_FILE=innovation; EXPECTED_ENTRY=innovation
                [[ " $* " == *' -D FORMAL_ESKF_PROOF_ALIAS=0 '* ]] || fail 'innovation alias changed' ;;
            measurement[123]|body-check)
                SIZE="${KIND#measurement}"; EXPECTED_FILE=measurement_fusion; EXPECTED_ENTRY=measurement_fusion
                if [[ "${KIND}" == body-check ]]; then
                    SIZE=3
                    [[ " $* " == *' -D FORMAL_ESKF_PROOF_FUSION_MODEL=5 -D FORMAL_ESKF_PROOF_STEP_ALIAS=0 '* ]] ||
                        fail 'body-vector check binding changed'
                else
                    [[ " $* " == *' -D FORMAL_ESKF_PROOF_STEP_ALIAS=3 '* ]] || fail 'measurement alias changed'
                fi ;;
            magnetic-observation|magnetic-projector|magnetic-gain)
                SIZE=3; EXPECTED_FILE=magnetic_geometry; EXPECTED_ENTRY="${KIND//-/_}" ;;
            magnetic-correction|magnetic-fusion|accelerometer-fusion)
                SIZE=3; EXPECTED_FILE="${KIND//-/_}"; EXPECTED_ENTRY="${EXPECTED_FILE}"
                [[ " $* " == *' -D FORMAL_ESKF_PROOF_STEP_ALIAS=3 '* ]] || fail 'sensor fusion alias changed' ;;
            accelerometer-jacobian|accelerometer-correction)
                SIZE=3; EXPECTED_FILE=observation_models; EXPECTED_ENTRY=observation_jacobian
                [[ " $* " == *' -D FORMAL_ESKF_PROOF_OBSERVATION=7 -D FORMAL_ESKF_PROOF_OBSERVATION_ROTATION=1 '* ]] ||
                    fail 'accelerometer model changed'
                if [[ "${KIND}" == accelerometer-correction ]]; then
                    EXPECTED_FILE=observations; EXPECTED_ENTRY=observation
                    [[ " $* " == *' -D FORMAL_ESKF_PROOF_OBSERVATION_CONTRACT=1 -D FORMAL_ESKF_PROOF_BIAS_CONTROL=1 -D FORMAL_ESKF_PROOF_ALIAS=3 '* ]] ||
                        fail 'accelerometer correction binding changed'
                fi ;;
            *) fail 'unregistered session aiding profile' ;;
        esac
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/${EXPECTED_FILE}.cpp" && "$1" == "verify_${EXPECTED_ENTRY}" &&
           " $* " == *" -D FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=${SIZE} -D FORMAL_ESKF_PROOF_SIZE=${SIZE} "* ]] ||
            fail 'session aiding source/shape binding changed'
        COUNT=$((COUNT + 1))
    }
    run_session_aiding_suite
    [[ "${COUNT}" == 15 ]] || fail 'session aiding family omitted a producer'
)

check_session_height_arguments()
(
    local COUNT=0
    verify()
    {
        local SOURCE STAGE ENTRY="$1" KIND="${PROFILE#session-height-binary64-}"
        shift
        [[ " ${ESBMC_ARGUMENTS[*]} " == *' -D ESKF_CODEGEN=1 '* &&
           " ${ESBMC_ARGUMENTS[*]} " == *' --64 --tuple-node-flattener -D FORMAL_ESKF_PROOF_BINARY64=1 -D FORMAL_ESKF_PROOF_SESSION_SOLVE=1 -D FORMAL_ESKF_PROOF_STATE_SIZE=15 -D FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=1 -D FORMAL_ESKF_PROOF_HEIGHT_LIBRARY=1 '* &&
           " ${ESBMC_ARGUMENTS[*]} " == *" -D FORMAL_ESKF_PROOF_HEIGHT_HEADER=\"${REPO_DIR}/output/esbmc/height-producers/HeightAiding.hpp\" "* ]] ||
            fail 'session height type or current library binding changed'
        local -a EXPECTED=(--proof-memory 4g --proof-unwind 230 --proof-timeout 300s)
        case "${KIND}" in
            dispatch|geometry)
                EXPECTED+=(--multi-property --z3)
                [[ "${SOURCE_FILE}" == "${PROOF_DIR}/session/height_${KIND}.cpp" && "${ENTRY}" == "verify_session_height_${KIND}" ]] || fail 'height dispatch binding changed' ;;
            geographic-reset[01]-stage[0-3])
                [[ "${SOURCE_FILE}" == "${PROOF_DIR}/session/height_geographic_reset.cpp" && "${ENTRY}" == verify_session_geographic_height_reset ]] || fail 'height reset binding changed'
                SOURCE="${KIND#geographic-reset}"; SOURCE="${SOURCE%-stage*}"; STAGE="${KIND##*stage}"
                EXPECTED+=(--bitwuzla --fp2bv -D "FORMAL_ESKF_PROOF_HEIGHT_SOURCE=${SOURCE}"
                    -D "FORMAL_ESKF_PROOF_HEIGHT_STAGE=${STAGE}") ;;
            *) fail 'unknown session height producer' ;;
        esac
        [[ "$*" == "${EXPECTED[*]}" ]] || fail 'session height proof arguments changed'
        COUNT=$((COUNT + 1))
    }
    run_session_height_suite
    [[ "${COUNT}" == 10 ]] || fail 'session height omitted a producer'
)

check_step_arguments()
(
    verify()
    {
        local FUNCTION_NAME="$1" EXPECTED_FUNCTION BITS=0 INS=0 UNWIND=10 APPROX
        local -a EXPECTED
        shift
        [[ "${PROFILE}" != step-binary64-* ]] || BITS=1
        if [[ "${PROFILE}" == *-ins-* ]]; then INS=1; UNWIND=226; fi
        EXPECTED=(--proof-unwind "${UNWIND}")
        [[ "${PROFILE}" != *-nominal-transaction ]] || EXPECTED+=(--proof-timeout 180s)
        EXPECTED+=(-D "FORMAL_ESKF_PROOF_BINARY64=${BITS}" -D "FORMAL_ESKF_PROOF_INS=${INS}")
        case "${PROFILE}" in
            *-ins-rotation-frame)
                EXPECTED_FUNCTION=verify_nominal_rotation_frame
                ;;
            *-quat[01]-nominal-frame|*-ins-quat[01]-nominal-transaction)
                EXPECTED_FUNCTION=verify_nominal_prediction_frame
                [[ "${PROFILE}" != *-transaction ]] || EXPECTED_FUNCTION=verify_nominal_prediction_transaction
                APPROX="${PROFILE#*-quat}"
                EXPECTED+=(-D "ESKF_QUAT_APPROX=${APPROX%%-*}" -D FORMAL_ESKF_PROOF_STEP_FRAME=1)
                ;;
            *-quat[01]-prediction-alias[0-3])
                EXPECTED_FUNCTION=verify_prediction_step
                APPROX="${PROFILE#*-quat}"
                EXPECTED+=(-D "ESKF_QUAT_APPROX=${APPROX%%-*}" -D "FORMAL_ESKF_PROOF_STEP_ALIAS=${PROFILE##*alias}" -D FORMAL_ESKF_PROOF_STEP_CONTRACT=1)
                ;;
            *-reset[01]-injection-alias[0-7])
                EXPECTED_FUNCTION=verify_injection_reset_step
                APPROX="${PROFILE#*-reset}"
                EXPECTED+=(-D "ESKF_RESET_APPROX=${APPROX%%-*}" -D "FORMAL_ESKF_PROOF_STEP_ALIAS=${PROFILE##*alias}" -D FORMAL_ESKF_PROOF_STEP_CONTRACT=1)
                ;;
            *) fail "unexpected step profile: ${PROFILE}" ;;
        esac
        EXPECTED+=(--multi-property)
        if [[ "${PROFILE}" == *-nominal-transaction ]]; then
            EXPECTED+=(--fp2bv --array-flattener --tuple-sym-flattener --z3)
        fi
        [[ "${SOURCE_FILE}" == "${PROOF_DIR}/step.cpp" && "${FUNCTION_NAME}" == "${EXPECTED_FUNCTION}" && "$*" == "${EXPECTED[*]}" ]] ||
            fail "wrong step source, scalar, configuration, mode, boundary or solver arguments: ${PROFILE}"
    }
    run_step_suite
)

check_pcov_arguments()
(
    verify()
    {
        local FUNCTION_NAME="$1" BITS=0 INS=0 UNWIND=10 APPROX EXPECTED_FUNCTION TIME_LIMIT=180s
        local EXPECTED_SOURCE="${PROOF_DIR}/covariance_transition.cpp"
        local -a EXPECTED
        shift
        [[ "${PROFILE}" != pcov-binary64-* ]] || BITS=1
        EXPECTED=(-D "FORMAL_ESKF_PROOF_BINARY64=${BITS}")
        case "${PROFILE}" in
            *-actual-rotation) EXPECTED_FUNCTION=verify_covariance_rotation ;;
            *-actual-quaternion-validation) EXPECTED_FUNCTION=verify_covariance_quaternion_validation ;;
            *-approx[01]-actual-transition)
                EXPECTED_FUNCTION=verify_covariance_transition
                APPROX="${PROFILE#*-approx}"
                EXPECTED+=(-D "ESKF_QUAT_APPROX=${APPROX%%-*}" -D FORMAL_ESKF_PROOF_TRANSITION_CONTRACT=1
                    --64 --fp2bv --tuple-node-flattener)
                ;;
            *-ahrs-actual-noise)
                EXPECTED_FUNCTION=verify_ahrs_process_noise
                EXPECTED_SOURCE="${PROOF_DIR}/process_noise.cpp"
                EXPECTED+=(-D FORMAL_ESKF_PROOF_OPAQUE_MATH=1)
                ;;
            *-ins-actual-noise*)
                EXPECTED_SOURCE="${PROOF_DIR}/process_noise.cpp"
                EXPECTED=(--proof-unwind 145 --proof-timeout 180s "${EXPECTED[@]}" -D FORMAL_ESKF_PROOF_OPAQUE_MATH=1)
                EXPECTED_FUNCTION=verify_ins_storage
                if [[ "${PROFILE}" == *-actual-noise ]]; then
                    EXPECTED_FUNCTION=verify_ins_process_noise
                    if ((BITS)); then TIME_LIMIT=300s; fi
                    EXPECTED=(--proof-unwind 145 --proof-timeout "${TIME_LIMIT}" -D "FORMAL_ESKF_PROOF_BINARY64=${BITS}"
                        -D FORMAL_ESKF_PROOF_OPAQUE_MATH=1 -D FORMAL_ESKF_PROOF_STORAGE_CONTRACT=1 --cvc5)
                else
                    EXPECTED+=(--64 --fp2bv --tuple-node-flattener)
                fi
                ;;
            *-all-ieee-alias[01])
                EXPECTED_SOURCE="${PROOF_DIR}/covariance_prediction.cpp"
                EXPECTED_FUNCTION=verify_predict_covariance
                if [[ "${PROFILE}" == *-ins-* ]]; then INS=1; UNWIND=226; fi
                if ((INS && BITS)); then TIME_LIMIT=300s; fi
                APPROX="${PROFILE#*-approx}"
                EXPECTED=(--proof-unwind "${UNWIND}" --proof-timeout "${TIME_LIMIT}" "${EXPECTED[@]}" -D "FORMAL_ESKF_PROOF_INS=${INS}"
                    -D "ESKF_QUAT_APPROX=${APPROX%%-*}" -D "FORMAL_ESKF_PROOF_ALIAS=${PROFILE##*alias}"
                    -D FORMAL_ESKF_PROOF_PCOV_CONTRACT=1)
                if ((INS)); then EXPECTED+=(--64 --fp2bv --tuple-node-flattener); fi
                ;;
            *) fail "unexpected covariance prediction profile: ${PROFILE}" ;;
        esac
        if [[ "${PROFILE}" != *-ins-actual-noise-storage ]]; then EXPECTED+=(--multi-property); fi
        [[ "${SOURCE_FILE}" == "${EXPECTED_SOURCE}" && "${FUNCTION_NAME}" == "${EXPECTED_FUNCTION}" && "$*" == "${EXPECTED[*]}" ]] ||
            fail "wrong covariance prediction source, scalar, size, mode, alias, boundary or solver arguments: ${PROFILE}"
    }
    run_pcov_suite
)

check_pcov_generated_arguments()
(
    local BEFORE="${ESBMC_ARGUMENTS[*]}" COUNT=0
    verify()
    {
        local ENTRY="$1" BITS=0 EXPECTED_ENTRY EXPECTED_SOURCE APPROX
        local -a EXPECTED
        shift
        [[ " ${ESBMC_ARGUMENTS[*]} " == *' --64 --fp2bv --tuple-node-flattener '* &&
           " ${ESBMC_ARGUMENTS[*]} " == *' -D ESKF_CODEGEN=1 '* &&
           " ${ESBMC_ARGUMENTS[*]} " != *'ESKF_CODEGEN=0'* ]] || fail 'generated caller must select production codegen'
        [[ "${PROFILE}" != *-binary64-* ]] || BITS=1
        EXPECTED=(--proof-unwind 226 --proof-timeout 300s -D "FORMAL_ESKF_PROOF_BINARY64=${BITS}")
        EXPECTED_SOURCE="${PROOF_DIR}/covariance_generated.cpp"
        case "${PROFILE}" in
            *-actual-kernel) EXPECTED_ENTRY=verify_generated_covariance ;;
            *-actual-publisher-alias[01])
                EXPECTED_ENTRY=verify_publish_covariance
                EXPECTED+=(-D "FORMAL_ESKF_PROOF_ALIAS=${PROFILE##*alias}")
                ;;
            *-approx[01]-caller-alias[01])
                EXPECTED_SOURCE="${PROOF_DIR}/covariance_prediction.cpp"
                EXPECTED_ENTRY=verify_predict_covariance
                APPROX="${PROFILE#*-approx}"
                EXPECTED+=(-D FORMAL_ESKF_PROOF_INS=1 -D "ESKF_QUAT_APPROX=${APPROX%%-*}"
                    -D "FORMAL_ESKF_PROOF_ALIAS=${PROFILE##*alias}" -D FORMAL_ESKF_PROOF_PCOV_CONTRACT=1)
                ;;
            *) fail "unexpected generated covariance profile: ${PROFILE}" ;;
        esac
        [[ "${PROFILE}" == *-actual-kernel ]] || EXPECTED+=(--multi-property)
        [[ "${SOURCE_FILE}" == "${EXPECTED_SOURCE}" && "${ENTRY}" == "${EXPECTED_ENTRY}" && "$*" == "${EXPECTED[*]}" ]] ||
            fail "wrong generated covariance source, domain, alias or solver arguments: ${PROFILE}"
        COUNT=$((COUNT + 1))
    }
    run_pcov_generated_suite
    [[ "${COUNT}" == 14 && "${ESBMC_ARGUMENTS[*]}" == "${BEFORE}" ]] || fail 'generated inventory or dense scope changed'
)

check_generated_arguments()
(
    local BEFORE="${ESBMC_ARGUMENTS[*]}" COUNT=0
    verify()
    {
        local ENTRY="$1" ARGS=" $* " BINARY64=0 APPROX ALIAS MODEL SIZE BOUNDARY
        [[ "${PROFILE}" != *-binary64-* ]] || BINARY64=1
        if [[ "${PROFILE}" =~ -model([0-5]) ]]; then
            MODEL="${BASH_REMATCH[1]}"
            case "${MODEL}" in 1|3) SIZE=2 ;; 2) SIZE=1 ;; 0|4|5) SIZE=3 ;; esac
        fi
        if [[ "${PROFILE}" =~ -approx([01])-caller-alias([01]) ]]; then
            APPROX="${BASH_REMATCH[1]}"
            ALIAS="${BASH_REMATCH[2]}"
        fi
        if [[ "${PROFILE}" =~ -alias([0-7])$ ]]; then ALIAS="${BASH_REMATCH[1]}"; fi
        if [[ "${PROFILE}" =~ -boundary([01])$ ]]; then BOUNDARY="${BASH_REMATCH[1]}"; fi
        [[ " ${ESBMC_ARGUMENTS[*]} " == *' --64 --fp2bv --tuple-node-flattener '* &&
           " ${ESBMC_ARGUMENTS[*]} " == *' -D ESKF_CODEGEN=1 '* &&
           " ${ESBMC_ARGUMENTS[*]} " != *ESKF_CODEGEN=0* ]] || fail 'generated source path disabled'
        [[ "${ARGS}" == *' --proof-unwind 226 --proof-timeout 300s '* &&
           "${ARGS}" == *" -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64}"* ]] || fail 'generated domain/timeout mismatch'
        if [[ "${PROFILE}" == reset-generated-*-caller-* ]]; then
            [[ "${SOURCE_FILE}" == "${PROOF_DIR}/reset.cpp" && "${ENTRY}" == verify_reset &&
               "${ARGS}" == *" -D ESKF_RESET_APPROX=${APPROX} "* &&
               "${ARGS}" == *" -D FORMAL_ESKF_PROOF_ALIAS=${ALIAS} "* &&
               "${ARGS}" == *' -D FORMAL_ESKF_PROOF_RESET_CONTRACT=1 '* &&
               "${ARGS}" == *' -D FORMAL_ESKF_PROOF_FINITE_CONTRACT=1 '* ]] || fail 'reset boundary mismatch'
        elif [[ "${PROFILE}" == correction-generated-*-model* ]]; then
            [[ "${ARGS}" == *' -D FORMAL_ESKF_PROOF_STATE_SIZE=15 '* &&
               "${ARGS}" == *" -D FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=${SIZE} "* &&
               "${ARGS}" == *" -D FORMAL_ESKF_PROOF_CORRECTION_MODEL=${MODEL}"* ]] || fail 'correction model mismatch'
            case "${MODEL}:${SIZE}" in 1:2|2:1|3:2|4:3|5:3) ;; *) fail 'wrong model dimension' ;; esac
            if [[ "${PROFILE}" == *-boundary* ]]; then
                [[ "${SOURCE_FILE}" == "${PROOF_DIR}/correction_generated.cpp" &&
                   "${ARGS}" == *" -D FORMAL_ESKF_PROOF_GENERATED_BOUNDARY=${BOUNDARY} "* ]] || fail 'kernel/dispatch boundary mismatch'
            else
                [[ "${SOURCE_FILE}" == "${PROOF_DIR}/correction.cpp" &&
                   "${ARGS}" == *' -D FORMAL_ESKF_PROOF_CORRECTION_CONTRACT=1 '* ]] || fail 'caller boundary mismatch'
            fi
        elif [[ "${PROFILE}" == step-generated-*-jacobian-frame ]]; then
            [[ "${SOURCE_FILE}" == "${PROOF_DIR}/step_correction_frames.cpp" &&
               "${ENTRY}" == verify_correction_jacobian_frame &&
               "${ARGS}" == *' -D FORMAL_ESKF_PROOF_STEP_FRAME=3 '* &&
               "${ARGS}" != *FORMAL_ESKF_PROOF_JACOBIAN_FRAME_CONTRACT=1* &&
               "${ARGS}" == *' --multi-property '* ]] || fail 'actual Jacobian frame producer mismatch'
        elif [[ "${PROFILE}" == step-generated-*-reset[01]-frame ]]; then
            [[ "${SOURCE_FILE}" == "${PROOF_DIR}/step_correction_frames.cpp" &&
               "${ENTRY}" == verify_correction_reset_frame &&
               "${ARGS}" == *' -D FORMAL_ESKF_PROOF_STEP_FRAME=2 '* &&
               "${ARGS}" == *' -D FORMAL_ESKF_PROOF_JACOBIAN_FRAME_CONTRACT=1 '* &&
               "${ARGS}" == *' --multi-property '* ]] || fail 'reset Jacobian frame composition mismatch'
        elif [[ "${PROFILE}" == step-generated-*-correction-* ]]; then
            [[ "${SOURCE_FILE}" == "${PROOF_DIR}/step_correction.cpp" && "${ENTRY}" == verify_correction_step &&
               "${ARGS}" == *" -D FORMAL_ESKF_PROOF_CORRECTION_MODEL=${MODEL} "* &&
               "${ARGS}" == *' -D FORMAL_ESKF_PROOF_BIAS_CONTROL=1 '* &&
               "${ARGS}" == *" -D FORMAL_ESKF_PROOF_STEP_ALIAS=${ALIAS} "* ]] || fail 'generated correction step mismatch'
        fi
        COUNT=$((COUNT + 1))
    }
    run_reset_generated_suite
    [[ "${COUNT}" == 10 ]] || fail 'generated reset inventory incomplete'
    run_correction_generated_suite
    [[ "${COUNT}" == 104 ]] || fail 'generated correction inventory incomplete'
    run_step_generated_suite
    [[ "${COUNT}" == 208 && "${ESBMC_ARGUMENTS[*]}" == "${BEFORE}" ]] || fail 'generated steps or dense scope changed'
)

check_reset_arguments()
(
    verify()
    {
        local FUNCTION_NAME="$1" EXPECTED_FUNCTION=verify_reset BITS=0 INS=0 UNWIND=10 APPROX
        local EXPECTED_SOURCE="${PROOF_DIR}/reset.cpp"
        local -a EXPECTED
        shift
        [[ "${PROFILE}" != reset-binary64-* ]] || BITS=1
        if [[ "${PROFILE}" == *-ins-* ]]; then
            INS=1
            UNWIND=226
        fi
        EXPECTED=(--proof-unwind "${UNWIND}" -D "FORMAL_ESKF_PROOF_BINARY64=${BITS}" -D "FORMAL_ESKF_PROOF_INS=${INS}")
        if ((INS)); then EXPECTED+=(--64 --fp2bv --tuple-node-flattener); fi
        case "${PROFILE}" in
            *-ins-actual-vector-storage)
                EXPECTED_FUNCTION=verify_covariance_vector_storage
                EXPECTED_SOURCE="${PROOF_DIR}/covariance_storage.cpp"
                EXPECTED=(--proof-unwind 16 -D "FORMAL_ESKF_PROOF_BINARY64=${BITS}" --64 --tuple-node-flattener --z3)
                ;;
            *-ins-actual-storage) EXPECTED_FUNCTION=verify_reset_storage ;;
            *-ins-actual-access-row*)
                EXPECTED_FUNCTION=verify_reset_access
                EXPECTED+=(-D "FORMAL_ESKF_PROOF_RESET_ROW=${PROFILE##*row}")
                ;;
            *-ins-actual-entry)
                EXPECTED_FUNCTION=verify_covariance_entry
                EXPECTED+=(-D FORMAL_ESKF_PROOF_DOT_CONTRACT=1 -D FORMAL_ESKF_PROOF_ACCESS_CONTRACT=1)
                ;;
            *-actual-product)
                EXPECTED_FUNCTION=verify_covariance_product
                EXPECTED+=(-D "FORMAL_ESKF_PROOF_PRODUCT_ENTRY_CONTRACT=${INS}")
                ;;
            *-product-contract-sandwich)
                EXPECTED_FUNCTION=verify_reset_sandwich
                EXPECTED+=(-D FORMAL_ESKF_PROOF_PRODUCT_CONTRACT=1)
                ;;
            *-actual-finite) EXPECTED_FUNCTION=verify_reset_finite ;;
            *-mean-all-ieee)
                EXPECTED_FUNCTION=verify_covariance_mean
                EXPECTED=(-D "FORMAL_ESKF_PROOF_BINARY64=${BITS}")
                ;;
            *-actual-dot)
                EXPECTED_FUNCTION=verify_covariance_dot
                EXPECTED=(--proof-unwind 16 -D "FORMAL_ESKF_PROOF_BINARY64=${BITS}" --64 --tuple-node-flattener --z3)
                ;;
            *-actual-finalizer-alias[01])
                EXPECTED_FUNCTION=verify_reset_finish
                EXPECTED+=(-D "FORMAL_ESKF_PROOF_ALIAS=${PROFILE##*alias}" -D FORMAL_ESKF_PROOF_FINITE_CONTRACT=1)
                ;;
            *-approx[01]-all-ieee-alias[01])
                APPROX="${PROFILE#*-approx}"
                EXPECTED+=(-D "FORMAL_ESKF_PROOF_ALIAS=${PROFILE##*alias}" -D "ESKF_RESET_APPROX=${APPROX%%-*}"
                    -D FORMAL_ESKF_PROOF_RESET_CONTRACT=1 -D FORMAL_ESKF_PROOF_FINITE_CONTRACT=1)
                ;;
            *) fail "unexpected reset profile: ${PROFILE}" ;;
        esac
        if [[ "${PROFILE}" != *-ins-actual-storage && "${PROFILE}" != *-ins-actual-access-row* &&
              "${PROFILE}" != *-ins-actual-finalizer-alias* ]]; then
            EXPECTED+=(--multi-property)
        fi
        [[ "${SOURCE_FILE}" == "${EXPECTED_SOURCE}" && "${FUNCTION_NAME}" == "${EXPECTED_FUNCTION}" && "$*" == "${EXPECTED[*]}" ]] ||
            fail "wrong reset function, scalar, size, alias, mode, boundary or solver arguments: ${PROFILE}"
    }
    run_reset_suite
)

check_jacobian_arguments()
(
    # Profile names alone cannot establish that both branch/scalar proofs run.
    verify()
    {
        local FUNCTION_NAME="$1" EXPECTED_FUNCTION=verify_right_jacobian BITS=0
        local -a EXPECTED
        shift
        [[ "${PROFILE}" != jacobian-binary64-* ]] || BITS=1
        EXPECTED=(-D "FORMAL_ESKF_PROOF_BINARY64=${BITS}")
        case "${PROFILE}" in
            *-actual-finite-producer) EXPECTED_FUNCTION=verify_right_jacobian_finite ;;
            *-actual-boundary-witnesses) EXPECTED_FUNCTION=verify_right_jacobian_boundaries ;;
            *-all-ieee-flow|*-entries-branch[01])
                EXPECTED+=(-D FORMAL_ESKF_PROOF_SQUARED_NORM_CONTRACT=1 -D FORMAL_ESKF_PROOF_FINITE_CONTRACT=1)
                if [[ "${PROFILE}" == *-entries-branch[01] ]]; then
                    EXPECTED+=(-D "FORMAL_ESKF_PROOF_JACOBIAN_BRANCH=${PROFILE##*branch}" --z3 --smt-symex-guard)
                fi
                ;;
            *) fail "unexpected Jacobian profile: ${PROFILE}" ;;
        esac
        [[ "${PROFILE}" == *-entries-branch[01] ]] || EXPECTED+=(--multi-property)
        [[ "${PROFILE}" != *-all-ieee-flow ]] || EXPECTED+=(--bitwuzla)
        [[ "${FUNCTION_NAME}" == "${EXPECTED_FUNCTION}" && "$*" == "${EXPECTED[*]}" ]] ||
            fail "wrong Jacobian function, scalar, boundary, branch or solver arguments: ${PROFILE}"
    }
    run_jacobian_suite
)

check_aggregate_encoding()
(
    local BEFORE="${ESBMC_ARGUMENTS[*]}" SUITE_NAME COUNT=0 AGGREGATE_ENCODING
    # Invoked by the dynamically selected run_*_suite below.
    # shellcheck disable=SC2317
    verify()
    {
        local PROFILE_ENCODING="${AGGREGATE_ENCODING}"
        if [[ "${SUITE_NAME}" == correction &&
              ("${PROFILE}" == *-symmetry15 || "$1" == verify_correction_entry) ]] ||
            [[ "${SUITE_NAME}" == linalg && "$1" == verify_linalg_access ]]; then
            PROFILE_ENCODING="${BEFORE} --64 --tuple-node-flattener --bitwuzla"
        fi
        [[ "${ESBMC_ARGUMENTS[*]}" == "${PROFILE_ENCODING}" ]] || fail 'aggregate encoding changed'
        COUNT=$((COUNT + 1))
    }
    for SUITE_NAME in solve injection correction linalg magnetic jacobian bias; do
        case "${SUITE_NAME}" in
            solve|injection) AGGREGATE_ENCODING="${BEFORE} --64 --fp2bv --tuple-node-flattener --z3" ;;
            correction|linalg|magnetic) AGGREGATE_ENCODING="${BEFORE} --64 --tuple-node-flattener --z3" ;;
            jacobian) AGGREGATE_ENCODING="${BEFORE} --64 --tuple-node-flattener" ;;
            bias) AGGREGATE_ENCODING="${BEFORE}" ;;
        esac
        COUNT=0
        "run_${SUITE_NAME}_suite"
        ((COUNT > 0)) || fail 'empty aggregate encoding scope'
        [[ "${ESBMC_ARGUMENTS[*]}" == "${BEFORE}" ]] || fail 'aggregate encoding leaked into another suite'
    done
)

check_sqrt_dependency_arguments()
(
    local COUNT=0 BINARY64 FUNCTION_NAME
    verify()
    {
        FUNCTION_NAME="$1"
        shift
        case "${FUNCTION_NAME}" in
            verify_sqrt_envelope|verify_sqrt_squared_envelope|verify_sqrt_special_values)
                BINARY64=0
                [[ "${PROFILE}" != *binary64-* ]] || BINARY64=1
                [[ "${SOURCE_FILE}" == "${PROOF_DIR}/prediction.cpp" &&
                   "$*" == "--proof-unwind $((17 + 16 * BINARY64)) -D FORMAL_ESKF_PROOF_BINARY64=${BINARY64} --64 --cvc5" ]] ||
                    fail 'sqrt dependency source/domain/solver changed'
                COUNT=$((COUNT + 1)) ;;
        esac
    }
    SUITE=scalar
    run_scalar_suite
    SUITE=prediction
    run_prediction_suite
    [[ "${COUNT}" == 12 ]] || fail 'sqrt dependencies differ between standalone and prediction scopes'
)

check_solver_argument_guard()
{
    local FLAG RESULT
    for FLAG in --smt-during-symex --smt-symex-guard --smt-symex-assume --smt-symex-assert --smt-thread-guard; do
        RESULT=0
        (check_solver_arguments --multi-property "${FLAG}") >/dev/null 2>&1 || RESULT=$?
        [[ "${RESULT}" == 127 ]] || fail "accepted unsupported solver combination: ${FLAG}"
        check_solver_arguments "${FLAG}"
    done
    check_solver_arguments --multi-property --cvc5
}

check_mode_constants()
(
    # Real verifier regression, not ESKF proof evidence. The two constants
    # have identical ESBMC text dumps but must produce different solver results.
    local TEST_WORK_DIR RESULT=0
    TEST_WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/formal-eskf-mode-test.XXXXXX")"
    trap 'rm -r -- "${TEST_WORK_DIR}"' EXIT
    SOURCE_FILE="${REPO_DIR}/tests/esbmc/mode_constants.cpp"
    run_prediction_suite()
    {
        local APPROX
        for APPROX in 0 1; do
            PROFILE="regression-approx${APPROX}"
            verify verify_mode_constants -D "ESKF_QUAT_APPROX=${APPROX}"
        done
    }
    main prediction >"${TEST_WORK_DIR}/solver.log" 2>&1 || RESULT=$?
    if [[ "${RESULT}" != 1 || "${FAILED_CHECKS}" != 1 ]] ||
        ! grep -Fxq $'RESULT\ttests/esbmc/mode_constants.cpp\tregression-approx0\tverify_mode_constants\t0' "${TEST_WORK_DIR}/solver.log" ||
        ! grep -Fxq $'RESULT\ttests/esbmc/mode_constants.cpp\tregression-approx1\tverify_mode_constants\t1' "${TEST_WORK_DIR}/solver.log" ||
        ! grep -q 'VERIFICATION SUCCESSFUL' "${TEST_WORK_DIR}/solver.log" ||
        ! grep -q 'VERIFICATION FAILED' "${TEST_WORK_DIR}/solver.log"; then
        tail -n 60 "${TEST_WORK_DIR}/solver.log" >&2
        fail 'mode-specific verification or suite failure propagation regressed'
    fi
    printf 'ESBMC solver regression: pass (mode 0 passes; mode 1 fails; suite rejects failure)\n'
)

check_rotation_contract_guards()
(
    local TEST_WORK_DIR
    TEST_WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/formal-eskf-contract-test.XXXXXX")"
    trap 'rm -r -- "${TEST_WORK_DIR}"' EXIT
    select_esbmc
    check_esbmc_version
    SOURCE_FILE="${PROOF_DIR}/rotation.cpp"
    PROFILE=regression-wrong-producer-contract
    verify verify_rotation_matrix -D FORMAL_ESKF_PROOF_ROTATION_CONTRACT=1 >"${TEST_WORK_DIR}/producer.log" 2>&1
    if [[ "${FAILED_CHECKS}" != 1 ]] || ! grep -q 'VERIFICATION FAILED' "${TEST_WORK_DIR}/producer.log" ||
        ! grep -q 'Runner error: verify the actual matrix producer' "${TEST_WORK_DIR}/producer.log"; then
        fail 'matrix producer accepted a substituted implementation'
    fi
    PROFILE=regression-missing-action-contract
    verify verify_rotation_action >"${TEST_WORK_DIR}/action.log" 2>&1
    if [[ "${FAILED_CHECKS}" != 2 ]] || ! grep -q 'VERIFICATION FAILED' "${TEST_WORK_DIR}/action.log" ||
        ! grep -q 'Runner error: action requires its explicit matrix summary' "${TEST_WORK_DIR}/action.log"; then
        fail 'action proof accepted a missing matrix contract'
    fi
    printf 'ESBMC contract guard tests: pass (both misconfigurations rejected)\n'
)

check_normalization_contract_guards()
(
    local TEST_WORK_DIR FUNCTION_NAME
    TEST_WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/formal-eskf-normalization-test.XXXXXX")"
    trap 'rm -r -- "${TEST_WORK_DIR}"' EXIT
    select_esbmc
    check_esbmc_version
    SOURCE_FILE="${PROOF_DIR}/normalization.cpp"
    for FUNCTION_NAME in verify_norm_producer verify_division_producer; do
        PROFILE="regression-wrong-${FUNCTION_NAME}-contract"
        verify "${FUNCTION_NAME}" -D FORMAL_ESKF_PROOF_NORMALIZATION_BOUNDARY=1 >"${TEST_WORK_DIR}/${FUNCTION_NAME}.log" 2>&1
        if ! grep -q 'VERIFICATION FAILED' "${TEST_WORK_DIR}/${FUNCTION_NAME}.log" ||
            ! grep -q 'Runner error:.*producer must be actual' "${TEST_WORK_DIR}/${FUNCTION_NAME}.log"; then
            fail "${FUNCTION_NAME} accepted a substituted implementation"
        fi
    done
    PROFILE=regression-wrong-constructor-contract
    verify verify_constructor -D FORMAL_ESKF_PROOF_NORMALIZATION_BOUNDARY=2 \
        -D FORMAL_ESKF_PROOF_CONSTRUCTOR_CONTRACT=1 >"${TEST_WORK_DIR}/constructor.log" 2>&1
    if [[ "${FAILED_CHECKS}" != 3 ]] || ! grep -q 'VERIFICATION FAILED' "${TEST_WORK_DIR}/constructor.log" ||
        ! grep -q 'Runner error: actual quaternion constructor' "${TEST_WORK_DIR}/constructor.log"; then
        fail 'constructor producer accepted a substituted implementation'
    fi
    printf 'ESBMC normalization guard tests: pass (three substituted producers rejected)\n'
)

check_maps_contract_guards()
(
    local TEST_WORK_DIR FUNCTION_NAME
    TEST_WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/formal-eskf-maps-test.XXXXXX")"
    trap 'rm -r -- "${TEST_WORK_DIR}"' EXIT
    select_esbmc
    check_esbmc_version
    SOURCE_FILE="${PROOF_DIR}/maps.cpp"
    for FUNCTION_NAME in verify_squared_norm_producer verify_log_behavior; do
        PROFILE="regression-wrong-${FUNCTION_NAME}-contract"
        verify "${FUNCTION_NAME}" -D FORMAL_ESKF_PROOF_SQUARED_NORM_CONTRACT=1 \
            >"${TEST_WORK_DIR}/${FUNCTION_NAME}.log" 2>&1
        if ! grep -q 'VERIFICATION FAILED' "${TEST_WORK_DIR}/${FUNCTION_NAME}.log" ||
            ! grep -q 'Runner error:.*actual' "${TEST_WORK_DIR}/${FUNCTION_NAME}.log"; then
            fail "${FUNCTION_NAME} accepted a substituted squared norm"
        fi
    done
    PROFILE=regression-missing-exp-contract
    verify verify_exp_behavior -D FORMAL_ESKF_PROOF_CONSTRUCTOR_CONTRACT=1 >"${TEST_WORK_DIR}/exp.log" 2>&1
    if [[ "${FAILED_CHECKS}" != 3 ]] || ! grep -q 'VERIFICATION FAILED' "${TEST_WORK_DIR}/exp.log" ||
        ! grep -q 'Runner error: Exp requires constructor and squared-norm boundaries' "${TEST_WORK_DIR}/exp.log"; then
        fail 'Exp accepted a missing squared-norm contract'
    fi
    printf 'ESBMC map guard tests: pass (three incompatible boundaries rejected)\n'
)

check_noise_contract_guard()
(
    local TEST_WORK_DIR
    TEST_WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/formal-eskf-noise-test.XXXXXX")"
    trap 'rm -r -- "${TEST_WORK_DIR}"' EXIT
    select_esbmc
    check_esbmc_version
    SOURCE_FILE="${PROOF_DIR}/process_noise.cpp"
    PROFILE=regression-wrong-noise-storage-contract
    verify verify_ins_storage --proof-unwind 145 -D FORMAL_ESKF_PROOF_STORAGE_CONTRACT=1 \
        --multi-property --multi-fail-fast 1 >"${TEST_WORK_DIR}/storage.log" 2>&1
    if [[ "${FAILED_CHECKS}" != 1 ]] || ! grep -q 'VERIFICATION FAILED' "${TEST_WORK_DIR}/storage.log" ||
        ! grep -q 'Runner error: storage producer must execute actual assignment and set_zero' "${TEST_WORK_DIR}/storage.log"; then
        fail 'noise dependency proof accepted substituted storage implementations'
    fi
    printf 'ESBMC noise guard test: pass (substituted storage producers rejected)\n'
)

check_injection_contract_guards()
(
    local TEST_WORK_DIR CONTRACT
    TEST_WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/formal-eskf-injection-test.XXXXXX")"
    trap 'rm -r -- "${TEST_WORK_DIR}"' EXIT
    select_esbmc
    check_esbmc_version
    SOURCE_FILE="${PROOF_DIR}/injection.cpp"
    # Check both missing callees (0/0) and an extra constructor summary (1/1).
    # Report all failures: the solver may report a caller mismatch before the
    # explicit configuration guard, so fail-fast would hide the expected label.
    for CONTRACT in 0 1; do
        PROFILE="regression-wrong-injection-contract${CONTRACT}"
        verify verify_ahrs_injection -D "FORMAL_ESKF_PROOF_INJECTION_CONTRACT=${CONTRACT}" \
            -D "FORMAL_ESKF_PROOF_CONSTRUCTOR_CONTRACT=${CONTRACT}" --multi-property \
            >"${TEST_WORK_DIR}/boundary${CONTRACT}.log" 2>&1
        if [[ "${FAILED_CHECKS}" != "$((CONTRACT + 1))" ]] ||
            ! grep -q 'VERIFICATION FAILED' "${TEST_WORK_DIR}/boundary${CONTRACT}.log" ||
            ! grep -q 'Runner error: injection requires Exp/composition summaries and the matching constructor type' \
                "${TEST_WORK_DIR}/boundary${CONTRACT}.log"; then
            fail 'injection proof accepted a missing callee summary or incompatible constructor boundary'
        fi
    done
    printf 'ESBMC injection guard tests: pass (both incompatible boundaries rejected)\n'
)

check_jacobian_solver()
(
    local TEST_WORK_DIR FAULT
    TEST_WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/formal-eskf-jacobian-solver.XXXXXX")"
    trap 'rm -r -- "${TEST_WORK_DIR}"' EXIT
    select_esbmc
    check_esbmc_version
    SOURCE_FILE="${REPO_DIR}/tests/esbmc/jacobian_checks.cpp"
    for FAULT in 0 1; do
        PROFILE="regression-jacobian-fault${FAULT}"
        verify verify_jacobian_checks -D "FORMAL_ESKF_PROOF_CHECK_FAULT=${FAULT}" \
            -D FORMAL_ESKF_PROOF_SQUARED_NORM_CONTRACT=1 -D FORMAL_ESKF_PROOF_FINITE_CONTRACT=1 \
            -D FORMAL_ESKF_PROOF_JACOBIAN_BRANCH=0 --cvc5 --smt-symex-guard \
            >"${TEST_WORK_DIR}/fault${FAULT}.log" 2>&1
    done
    if [[ "${FAILED_CHECKS}" != 1 ]] || ! grep -q 'VERIFICATION SUCCESSFUL' "${TEST_WORK_DIR}/fault0.log" ||
        ! grep -q 'VERIFICATION FAILED' "${TEST_WORK_DIR}/fault1.log" ||
        ! grep -q 'Regression: a changed Jacobian entry must be rejected' "${TEST_WORK_DIR}/fault1.log"; then
        tail -n 20 "${TEST_WORK_DIR}/fault0.log" >&2
        tail -n 20 "${TEST_WORK_DIR}/fault1.log" >&2
        fail 'Jacobian solver regression must accept the correct matrix and reject a changed entry'
    fi
    printf 'ESBMC Jacobian solver regression: pass (correct entries pass; changed entry fails)\n'
)

check_jacobian_contract_guards()
(
    local TEST_WORK_DIR NORM
    TEST_WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/formal-eskf-jacobian-test.XXXXXX")"
    trap 'rm -r -- "${TEST_WORK_DIR}"' EXIT
    select_esbmc
    check_esbmc_version
    SOURCE_FILE="${PROOF_DIR}/right_jacobian.cpp"
    for NORM in 0 1; do
        PROFILE="regression-missing-jacobian-summary${NORM}"
        verify verify_right_jacobian -D "FORMAL_ESKF_PROOF_SQUARED_NORM_CONTRACT=${NORM}" \
            -D "FORMAL_ESKF_PROOF_FINITE_CONTRACT=$((1 - NORM))" --multi-property \
            >"${TEST_WORK_DIR}/caller${NORM}.log" 2>&1
        if [[ "${FAILED_CHECKS}" != "$((NORM + 1))" ]] ||
            ! grep -q 'VERIFICATION FAILED' "${TEST_WORK_DIR}/caller${NORM}.log" ||
            ! grep -q 'Runner error: right Jacobian requires norm and final-predicate summaries' "${TEST_WORK_DIR}/caller${NORM}.log"; then
            fail 'Jacobian caller accepted a missing summary'
        fi
    done
    PROFILE=regression-substituted-jacobian-predicate
    verify verify_right_jacobian_finite -D FORMAL_ESKF_PROOF_FINITE_CONTRACT=1 --multi-property \
        >"${TEST_WORK_DIR}/producer.log" 2>&1
    if [[ "${FAILED_CHECKS}" != 3 ]] || ! grep -q 'VERIFICATION FAILED' "${TEST_WORK_DIR}/producer.log" ||
        ! grep -q 'Runner error: matrix-finite producer must be actual' "${TEST_WORK_DIR}/producer.log"; then
        fail 'Jacobian producer accepted a substituted predicate'
    fi
    PROFILE=regression-substituted-jacobian-boundary
    verify verify_right_jacobian_boundaries -D FORMAL_ESKF_PROOF_SQUARED_NORM_CONTRACT=1 --multi-property \
        >"${TEST_WORK_DIR}/boundary.log" 2>&1
    if [[ "${FAILED_CHECKS}" != 4 ]] || ! grep -q 'VERIFICATION FAILED' "${TEST_WORK_DIR}/boundary.log" ||
        ! grep -q 'Runner error: right-Jacobian boundary witnesses require the actual squared norm' "${TEST_WORK_DIR}/boundary.log"; then
        fail 'Jacobian witnesses accepted a substituted norm'
    fi
    printf 'ESBMC Jacobian guard tests: pass (four incompatible boundaries rejected)\n'
)

check_reset_contract_guards()
(
    local TEST_WORK_DIR FUNCTION_NAME FLAGS EXPECTED RESULT_COUNT=0
    local -a ARGUMENTS
    TEST_WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/formal-eskf-reset-test.XXXXXX")"
    trap 'rm -r -- "${TEST_WORK_DIR}"' EXIT
    select_esbmc
    check_esbmc_version
    SOURCE_FILE="${PROOF_DIR}/reset.cpp"
    while IFS='|' read -r FUNCTION_NAME FLAGS EXPECTED; do
        read -r -a ARGUMENTS <<< "${FLAGS}"
        PROFILE="regression-reset-boundary-${RESULT_COUNT}"
        verify "${FUNCTION_NAME}" --proof-unwind 226 "${ARGUMENTS[@]}" --multi-property >"${TEST_WORK_DIR}/${RESULT_COUNT}.log" 2>&1
        RESULT_COUNT=$((RESULT_COUNT + 1))
        if [[ "${FAILED_CHECKS}" != "${RESULT_COUNT}" ]] ||
            ! grep -q 'VERIFICATION FAILED' "${TEST_WORK_DIR}/$((RESULT_COUNT - 1)).log" ||
            ! grep -F "${EXPECTED}" "${TEST_WORK_DIR}/$((RESULT_COUNT - 1)).log" | grep -q 'FAILED:'; then
            tail -n 60 "${TEST_WORK_DIR}/$((RESULT_COUNT - 1)).log" >&2
            fail "reset proof accepted an incompatible boundary: ${FUNCTION_NAME} ${FLAGS}"
        fi
    done <<'CASES'
verify_reset|-D FORMAL_ESKF_PROOF_RESET_CONTRACT=0|Runner error: reset caller requires its explicit callee summaries
verify_reset|-D FORMAL_ESKF_PROOF_RESET_CONTRACT=1|Runner error: reset caller requires its explicit callee summaries
verify_reset_sandwich|-D FORMAL_ESKF_PROOF_PRODUCT_CONTRACT=0|Runner error: actual sandwich requires only its product summary
verify_reset_sandwich|-D FORMAL_ESKF_PROOF_PRODUCT_CONTRACT=1 -D FORMAL_ESKF_PROOF_RESET_CONTRACT=1|Runner error: actual sandwich requires only its product summary
verify_covariance_product|-D FORMAL_ESKF_PROOF_PRODUCT_CONTRACT=1|Runner error: actual covariance product requires the matching entry boundary
verify_covariance_product|-D FORMAL_ESKF_PROOF_INS=1|Runner error: actual covariance product requires the matching entry boundary
verify_covariance_entry|-D FORMAL_ESKF_PROOF_INS=1|Runner error: actual INS entry requires dot and access summaries
verify_covariance_entry|-D FORMAL_ESKF_PROOF_INS=1 -D FORMAL_ESKF_PROOF_DOT_CONTRACT=1|Runner error: actual INS entry requires dot and access summaries
verify_covariance_entry|-D FORMAL_ESKF_PROOF_INS=1 -D FORMAL_ESKF_PROOF_ACCESS_CONTRACT=1|Runner error: actual INS entry requires dot and access summaries
verify_covariance_entry|-D FORMAL_ESKF_PROOF_INS=1 -D FORMAL_ESKF_PROOF_PRODUCT_ENTRY_CONTRACT=1 -D FORMAL_ESKF_PROOF_DOT_CONTRACT=1 -D FORMAL_ESKF_PROOF_ACCESS_CONTRACT=1|Runner error: actual INS entry requires dot and access summaries
verify_covariance_dot|-D FORMAL_ESKF_PROOF_DOT_CONTRACT=1|Runner error: covariance dot producer must be actual
verify_reset_finish|-D FORMAL_ESKF_PROOF_FINITE_CONTRACT=0|Runner error: actual covariance finalizer requires only the finite-predicate summary
verify_reset_finish|-D FORMAL_ESKF_PROOF_FINITE_CONTRACT=1 -D FORMAL_ESKF_PROOF_RESET_CONTRACT=1|Runner error: actual covariance finalizer requires only the finite-predicate summary
verify_reset_finite|-D FORMAL_ESKF_PROOF_FINITE_CONTRACT=1|Runner error: covariance finite predicate must be actual
verify_reset_storage|-D FORMAL_ESKF_PROOF_INS=0|Runner error: reset storage producer requires actual INS storage
verify_reset_storage|-D FORMAL_ESKF_PROOF_INS=1 -D FORMAL_ESKF_PROOF_ACCESS_CONTRACT=1|Runner error: reset storage producer requires actual INS storage
CASES
    printf 'ESBMC reset guard tests: pass (%d incompatible boundaries rejected)\n' "${RESULT_COUNT}"
)

check_runtime_input_regressions()
(
    local TEST_WORK_DIR CASE RESULT ENTRY LABEL SOURCE
    local -a ARGUMENTS
    TEST_WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/formal-eskf-runtime-input.XXXXXX")"
    trap 'rm -r -- "${TEST_WORK_DIR}"' EXIT
    select_esbmc
    check_esbmc_version
    python3 - "${REPO_DIR}" "${TEST_WORK_DIR}" <<'PY_MUTATIONS'
import pathlib
import shutil
import sys
ROOT, OUTPUT = map(pathlib.Path, sys.argv[1:])
CASES = {
    'timing': ('include/formal_eskf/runtime/history/timing.hpp', 'static_cast<std::size_t>(intervals) + 1', 'static_cast<std::size_t>(intervals) + 2'),
    'period': ('include/formal_eskf/runtime/history/imu_input.hpp', 'sample.angular_period_us < timing.minimum_period_us',
               'sample.angular_period_us <= timing.minimum_period_us'),
    'reporting': ('apps/px4/module/InnovationRatio.hpp', 'innovation > 0. ? ratio', 'innovation > 0. ? -ratio'),
}
for CASE, (HEADER, OLD, NEW) in CASES.items():
    DEST = OUTPUT / CASE
    for NAME in ('include/formal_eskf/runtime/history/imu_history.hpp',
                 'include/formal_eskf/runtime/history/imu_input.hpp',
                 'include/formal_eskf/runtime/history/timing.hpp',
                 'apps/px4/module/DeploymentProfile.hpp',
                 'apps/px4/module/InnovationRatio.hpp'):
        RELATIVE = pathlib.Path(NAME)
        TARGET = DEST / RELATIVE
        TARGET.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(ROOT / RELATIVE, TARGET)
    TARGET = DEST / HEADER
    TEXT = TARGET.read_text()
    assert TEXT.count(OLD) == 1
    TARGET.write_text(TEXT.replace(OLD, NEW, 1))
    HARNESS = 'innovation_reporting.cpp' if CASE == 'reporting' else 'delayed_input.cpp'
    TARGET = DEST / 'formal/cpp/esbmc' / HARNESS
    TARGET.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(ROOT / 'formal/cpp/esbmc' / HARNESS, TARGET)
    if CASE == 'reporting':
        # Concrete fault witness only; the successful producer profile remains
        # fully symbolic. Avoid asking the solver to search double arithmetic.
        with TARGET.open('a') as FILE:
            FILE.write('\nvoid verify_reporting_mutation() { verify_innovation_reporting({1U, 0.1}, 2001U, 2.0, 0.2); }\n')
DEST = OUTPUT / 'nominal'
TARGET = DEST / 'include/formal_eskf/eskf/prediction.hpp'
TARGET.parent.mkdir(parents=True, exist_ok=True)
TEXT = (ROOT / 'include/formal_eskf/eskf/prediction.hpp').read_text()
START = TEXT.index('[[nodiscard]] Status predict_nominal(configuration::Ins::NominalState')
OLD = '    using value_type = typename Linalg::value_type;'
TAIL = TEXT[START:]
assert OLD in TAIL
TARGET.write_text(TEXT[:START] + TAIL.replace(OLD, OLD + '\n    output.p_n(0U) = value_type{0};', 1))
TARGET = DEST / 'formal/cpp/esbmc/step.cpp'
TARGET.parent.mkdir(parents=True, exist_ok=True)
shutil.copy2(ROOT / 'formal/cpp/esbmc/step.cpp', TARGET)
with TARGET.open('a') as FILE:
    FILE.write('''
void verify_nominal_mutation()
{
    State state;
    state.p_n(0U) = Scalar{1};
    verify_nominal_prediction_transaction(state, Imu{}, Scalar{0}, Parameters{}, LeafResults{});
}
''')
DEST = OUTPUT / 'rotation'
TARGET = DEST / 'include/formal_eskf/so3/operations.hpp'
TARGET.parent.mkdir(parents=True, exist_ok=True)
TEXT = (ROOT / 'include/formal_eskf/so3/operations.hpp').read_text()
OLD = '    return to_rotation_matrix(quaternion) * vector;'
assert TEXT.count(OLD) == 1
TARGET.write_text(TEXT.replace(OLD, '    const_cast<linalg::Vector<Linalg, 3U> &>(vector)(0) = 0;\n' + OLD))
TARGET = DEST / 'formal/cpp/esbmc/step.cpp'
TARGET.parent.mkdir(parents=True, exist_ok=True)
shutil.copy2(ROOT / 'formal/cpp/esbmc/step.cpp', TARGET)
PY_MUTATIONS
    for CASE in timing period reporting nominal rotation; do
        SOURCE=delayed_input.cpp
        ARGUMENTS=()
        case "${CASE}" in
            timing) ENTRY=verify_timing_configuration; LABEL='Delayed timing: complete widened configuration' ;;
            period) ENTRY=verify_imu_input; LABEL='IMU history: exact timestamp, period, clipping' ;;
            reporting) SOURCE=innovation_reporting.cpp; ENTRY=verify_reporting_mutation; LABEL='Innovation reporting: exact double-precision' ;;
            nominal)
                SOURCE=step.cpp; ENTRY=verify_nominal_mutation
                LABEL='Output prediction dependency: nominal failure frame state.p_n'
                ARGUMENTS=(-D FORMAL_ESKF_PROOF_INS=1 -D FORMAL_ESKF_PROOF_STEP_FRAME=1)
                ;;
            rotation)
                SOURCE=step.cpp; ENTRY=verify_nominal_rotation_frame
                LABEL='Nominal rotation producer preserves every quaternion and vector input coefficient'
                ARGUMENTS=(-D FORMAL_ESKF_PROOF_INS=1)
                ;;
        esac
        RESULT=0
        "${ESBMC_COMMAND}" "${TEST_WORK_DIR}/${CASE}/formal/cpp/esbmc/${SOURCE}" -I "${TEST_WORK_DIR}/${CASE}/include" "${ESBMC_ARGUMENTS[@]}" \
            -I "${PROOF_DIR}" -I "${REPO_DIR}/apps/px4/module" \
            --function "${ENTRY}" --unwind 226 --timeout 120s --memlimit 4g --cvc5 "${ARGUMENTS[@]}" \
            >"${TEST_WORK_DIR}/${CASE}.log" 2>&1 || RESULT=$?
        if [[ "${RESULT}" != 1 ]] || ! grep -q 'VERIFICATION FAILED' "${TEST_WORK_DIR}/${CASE}.log" ||
            ! grep -A4 'Violated property:' "${TEST_WORK_DIR}/${CASE}.log" | grep -Fq "${LABEL}"; then
            tail -n 35 "${TEST_WORK_DIR}/${CASE}.log" >&2
            fail "runtime input mutation was not detected: ${CASE}"
        fi
    done
    printf 'ESBMC runtime input regressions: pass (timing capacity, inclusive period boundary, reporting sign, nominal rollback, rotation purity)\n'
)

check_ring_buffer_regressions()
(
    local TEST_WORK_DIR CASE ENTRY LABEL RESULT HISTORY
    TEST_WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/formal-eskf-buffer-test.XXXXXX")"
    trap 'rm -r -- "${TEST_WORK_DIR}"' EXIT
    select_esbmc
    check_esbmc_version
    # Mutate isolated header copies. The production worktree is never edited.
    python3 - "${REPO_DIR}" "${TEST_WORK_DIR}" <<'PY_MUTATIONS'
import pathlib
import sys
SOURCE = pathlib.Path(sys.argv[1], "include/formal_eskf/runtime/history/ring_buffer.hpp").read_text()
MUTATIONS = {
    "age": ("timestamp - time_us < max_age_us", "timestamp - time_us <= max_age_us"),
    "wrap": ("m_oldest = next(m_oldest);", "m_oldest = m_oldest;"),
    "clear": ("m_samples.fill(Sample{});", "/* deliberately skip clearing */"),
}
for CASE, (OLD, NEW) in MUTATIONS.items():
    assert OLD in SOURCE
    OUTPUT = pathlib.Path(sys.argv[2], CASE, "formal_eskf/runtime/history/ring_buffer.hpp")
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(SOURCE.replace(OLD, NEW, 1))
PY_MUTATIONS
    for CASE in age wrap clear; do
        case "${CASE}" in
            age) ENTRY=verify_buffer_default_window; LABEL='default window: strict 100 ms' ;;
            wrap) ENTRY=verify_buffer_push; LABEL='push: exact occupancy' ;;
            clear) ENTRY=verify_buffer_reset; LABEL='buffer: every backing slot is cleared' ;;
        esac
        RESULT=0
        "${ESBMC_COMMAND}" "${PROOF_DIR}/ring_buffer.cpp" -I "${TEST_WORK_DIR}/${CASE}" "${ESBMC_ARGUMENTS[@]}" \
            --function "${ENTRY}" --unwind 5 --timeout 60s --memlimit 2g --boolector \
            -D FORMAL_ESKF_PROOF_CAPACITY=3 >"${TEST_WORK_DIR}/${CASE}.log" 2>&1 || RESULT=$?
        if [[ "${RESULT}" != 1 ]] || ! grep -q 'VERIFICATION FAILED' "${TEST_WORK_DIR}/${CASE}.log" ||
            ! grep -Fq "${LABEL}" "${TEST_WORK_DIR}/${CASE}.log"; then
            tail -n 35 "${TEST_WORK_DIR}/${CASE}.log" >&2
            fail "ring buffer mutation was not detected: ${CASE}"
        fi
    done
    for HISTORY in 0 1 2; do
        RESULT=0
        "${ESBMC_COMMAND}" "${REPO_DIR}/tests/esbmc/ring_buffer_checks.cpp" "${ESBMC_ARGUMENTS[@]}" \
            --function verify_buffer_seed_reachable --unwind 5 --timeout 60s --memlimit 2g --boolector \
            -D FORMAL_ESKF_PROOF_CAPACITY=3 -D "FORMAL_ESKF_TEST_HISTORY=${HISTORY}" \
            >"${TEST_WORK_DIR}/history${HISTORY}.log" 2>&1 || RESULT=$?
        if [[ "${RESULT}" != 1 ]] || ! grep -Fq 'buffer seed: requested wrapped history is reachable' "${TEST_WORK_DIR}/history${HISTORY}.log" ||
            ! grep -q 'VERIFICATION FAILED' "${TEST_WORK_DIR}/history${HISTORY}.log"; then
            tail -n 35 "${TEST_WORK_DIR}/history${HISTORY}.log" >&2
            fail "ring buffer history premises are empty: ${HISTORY}"
        fi
    done
    RESULT=0
    "${ESBMC_COMMAND}" "${PROOF_DIR}/ring_buffer.cpp" "${ESBMC_ARGUMENTS[@]}" \
        --function verify_buffer_initialization --unwind 1 --timeout 60s --memlimit 2g --boolector \
        -D FORMAL_ESKF_PROOF_CAPACITY=3 >"${TEST_WORK_DIR}/unwind.log" 2>&1 || RESULT=$?
    if [[ "${RESULT}" != 1 ]] || ! grep -q 'VERIFICATION FAILED' "${TEST_WORK_DIR}/unwind.log" ||
        ! grep -qi 'unwinding assertion' "${TEST_WORK_DIR}/unwind.log"; then
        tail -n 35 "${TEST_WORK_DIR}/unwind.log" >&2
        fail 'ring buffer proof did not reject insufficient unwinding'
    fi
    printf 'ESBMC ring buffer regressions: pass (3 mutations; 3 reachable histories; insufficient unwinding rejected)\n'
)

check_reset_regressions()
(
    local TEST_WORK_DIR BINARY64 CASE RESULT EXPECTED LABEL FUNCTION_NAME
    local -a ARGUMENTS
    TEST_WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/formal-eskf-reset-regression.XXXXXX")"
    trap 'rm -r -- "${TEST_WORK_DIR}"' EXIT
    select_esbmc
    check_esbmc_version
    for BINARY64 in 0 1; do
        for CASE in copy fault default comparison; do
            EXPECTED=0
            LABEL='VERIFICATION SUCCESSFUL'
            FUNCTION_NAME=verify_reset_regression
            ARGUMENTS=(-D FORMAL_ESKF_PROOF_INS=1 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}")
            case "${CASE}" in
                comparison) FUNCTION_NAME=verify_reset_comparison ;;
                fault)
                    EXPECTED=1
                    LABEL='E-RESET regression: copied IEEE values and the last covariance cell are checked'
                    ARGUMENTS+=(-D FORMAL_ESKF_TEST_FAULT=1)
                    ;;
                default)
                    EXPECTED=1
                    LABEL='E-RESET regression: the default is the closed-form right Jacobian'
                    ARGUMENTS+=(-D ESKF_RESET_APPROX=1)
                    ;;
            esac
            RESULT=0
            "${ESBMC_COMMAND}" "${REPO_DIR}/tests/esbmc/reset_checks.cpp" "${ESBMC_ARGUMENTS[@]}" \
                --unwind 226 --timeout 120s --memlimit 4g --function "${FUNCTION_NAME}" \
                "${ARGUMENTS[@]}" --multi-property >"${TEST_WORK_DIR}/${BINARY64}-${CASE}.log" 2>&1 || RESULT=$?
            if [[ "${RESULT}" != "${EXPECTED}" ]] || ! grep -Fq "${LABEL}" "${TEST_WORK_DIR}/${BINARY64}-${CASE}.log"; then
                tail -n 60 "${TEST_WORK_DIR}/${BINARY64}-${CASE}.log" >&2
                fail "reset verifier regression failed: binary64=${BINARY64}, ${CASE}"
            fi
        done
    done
    printf 'ESBMC reset regressions: pass (IEEE copies; last-cell faults; default mode; all-cell comparison)\n'
)

check_pcov_contract_guards()
(
    local TEST_WORK_DIR FILE FUNCTION_NAME FLAGS EXPECTED RESULT_COUNT=0 RESULT
    local -a ARGUMENTS
    TEST_WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/formal-eskf-pcov-guard.XXXXXX")"
    trap 'rm -r -- "${TEST_WORK_DIR}"' EXIT
    select_esbmc
    check_esbmc_version
    while IFS='|' read -r FILE FUNCTION_NAME FLAGS EXPECTED; do
        read -r -a ARGUMENTS <<< "${FLAGS}"
        RESULT=0
        "${ESBMC_COMMAND}" "${PROOF_DIR}/${FILE}" "${ESBMC_ARGUMENTS[@]}" \
            --unwind 10 --timeout 120s --memlimit 4g --function "${FUNCTION_NAME}" \
            "${ARGUMENTS[@]}" --multi-property >"${TEST_WORK_DIR}/${RESULT_COUNT}.log" 2>&1 || RESULT=$?
        if [[ "${RESULT}" != 1 ]] || ! grep -q 'VERIFICATION FAILED' "${TEST_WORK_DIR}/${RESULT_COUNT}.log" ||
            ! grep -F 'FAILED:' "${TEST_WORK_DIR}/${RESULT_COUNT}.log" | grep -Fq "${EXPECTED}"; then
            tail -n 30 "${TEST_WORK_DIR}/${RESULT_COUNT}.log" >&2
            fail "covariance prediction guard did not reject the incompatible boundary: ${FUNCTION_NAME} ${FLAGS}"
        fi
        RESULT_COUNT=$((RESULT_COUNT + 1))
    done <<'CASES'
covariance_prediction.cpp|verify_predict_covariance|-D FORMAL_ESKF_PROOF_PCOV_CONTRACT=0|Runner error: E-PCOV requires only its explicit caller summaries
covariance_prediction.cpp|verify_predict_covariance|-D FORMAL_ESKF_PROOF_PCOV_CONTRACT=1 -D FORMAL_ESKF_PROOF_CONSTRUCTOR_CONTRACT=1|Runner error: E-PCOV requires only its explicit caller summaries
covariance_transition.cpp|verify_covariance_transition|-D FORMAL_ESKF_PROOF_TRANSITION_CONTRACT=0|Runner error: transition producer requires only Exp and rotation summaries
covariance_transition.cpp|verify_covariance_transition|-D FORMAL_ESKF_PROOF_TRANSITION_CONTRACT=1 -D FORMAL_ESKF_PROOF_CONSTRUCTOR_CONTRACT=1|Runner error: transition producer requires only Exp and rotation summaries
covariance_transition.cpp|verify_covariance_rotation|-D FORMAL_ESKF_PROOF_TRANSITION_CONTRACT=1|Runner error: covariance rotation producer must execute the actual implementation
covariance_transition.cpp|verify_covariance_quaternion_validation|-D FORMAL_ESKF_PROOF_TRANSITION_CONTRACT=1|Runner error: covariance quaternion validation must execute the actual implementation
CASES
    printf 'ESBMC covariance prediction guards: pass (%d incompatible boundaries rejected)\n' "${RESULT_COUNT}"
)

check_pcov_generated_regressions()
(
    local TEST_WORK_DIR CASE ENTRY LABEL RESULT SOURCE
    local -a ARGUMENTS SOLVER_ARGUMENTS GENERATED_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}"
        --64 --fp2bv --tuple-node-flattener)
    TEST_WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/formal-eskf-pcov-generated.XXXXXX")"
    trap 'rm -r -- "${TEST_WORK_DIR}"' EXIT
    select_esbmc
    check_esbmc_version
    # Corrupt isolated copies only; each counterexample must name the intended
    # semantic assertion. Parse errors, timeouts and solver failures do not pass.
    python3 - "${REPO_DIR}" "${TEST_WORK_DIR}" <<'PY_MUTATIONS'
import pathlib
import sys
ROOT, OUTPUT = map(pathlib.Path, sys.argv[1:])
MUTATIONS = {
    'scale-dt': ('covariance_prediction.hpp', 'auto const bias_transition = negative_R * dt;',
                 'auto const bias_transition = negative_R * (dt + typename Linalg::value_type{1});'),
    'scale-input': ('covariance_prediction.hpp', 'auto const bias_transition = negative_R * dt;',
                    'auto const bias_transition = R * dt;'),
    'noise': ('covariance_prediction.hpp', 'ins_covariance(F_x, covariance, R, Q_i)',
              'ins_covariance(F_x, covariance, R, decltype(Q_i){})'),
    'mirror': ('generated/ins_covariance.hpp', 'result(14U, 13U) = result(13U, 14U);',
               'result(14U, 13U) = value_type{0};'),
    'finite': ('covariance.hpp', 'if (!linalg::all_finite(candidate))', 'if (false)'),
    'average': ('covariance.hpp', 'output = candidate;',
                'output = candidate; output(0U, 1U) = typename Linalg::value_type{0.5} * candidate(0U, 1U) + '
                'typename Linalg::value_type{0.5} * candidate(0U, 1U);'),
}
for CASE, (FILE, OLD, NEW) in MUTATIONS.items():
    RELATIVE = pathlib.Path('formal_eskf/eskf', FILE)
    SOURCE = (ROOT / 'include' / RELATIVE).read_text()
    assert OLD in SOURCE
    TARGET = OUTPUT / CASE / RELATIVE
    TARGET.parent.mkdir(parents=True, exist_ok=True)
    TARGET.write_text(SOURCE.replace(OLD, NEW, 1))
PY_MUTATIONS
    for CASE in noise mirror finite average scale-dt scale-input; do
        SOURCE="${PROOF_DIR}/covariance_generated.cpp"
        ARGUMENTS=()
        SOLVER_ARGUMENTS=(--multi-property)
        case "${CASE}" in
            noise)
                SOURCE="${PROOF_DIR}/covariance_prediction.cpp"
                ENTRY=verify_predict_covariance
                LABEL='E-PCOV generated: complete discretized noise reaches kernel'
                ARGUMENTS=(-D FORMAL_ESKF_PROOF_INS=1 -D FORMAL_ESKF_PROOF_PCOV_CONTRACT=1)
                ;;
            scale-dt|scale-input)
                SOURCE="${PROOF_DIR}/covariance_prediction.cpp"
                ENTRY=verify_predict_covariance
                LABEL='E-PCOV scale: exactly three ordered blocks use the original dt'
                [[ "${CASE}" != scale-input ]] || LABEL='E-PCOV scale: third block is the complete negative OLD rotation'
                ARGUMENTS=(-D FORMAL_ESKF_PROOF_INS=1 -D FORMAL_ESKF_PROOF_PCOV_CONTRACT=1)
                ;;
            mirror) SOLVER_ARGUMENTS=(); ENTRY=verify_generated_covariance; LABEL='Generated covariance: every off-diagonal pair is mirrored' ;;
            finite) ENTRY=verify_publish_covariance; LABEL='E-PCOV publisher: reject exactly non-finite candidates' ;;
            average) ENTRY=verify_publish_covariance; LABEL='E-PCOV publisher: exact copy without averaging on success' ;;
        esac
        RESULT=0
        "${ESBMC_COMMAND}" "${SOURCE}" -I "${TEST_WORK_DIR}/${CASE}" "${GENERATED_ARGUMENTS[@]}" \
            --function "${ENTRY}" --unwind 226 --timeout 300s --memlimit 4g "${SOLVER_ARGUMENTS[@]}" \
            "${ARGUMENTS[@]}" >"${TEST_WORK_DIR}/${CASE}.log" 2>&1 || RESULT=$?
        if [[ "${RESULT}" != 1 ]] || ! grep -q 'VERIFICATION FAILED' "${TEST_WORK_DIR}/${CASE}.log" ||
            ! grep -A4 'Violated property:' "${TEST_WORK_DIR}/${CASE}.log" | grep -Fq "${LABEL}"; then
            tail -n 35 "${TEST_WORK_DIR}/${CASE}.log" >&2
            fail "generated covariance mutation was not detected: ${CASE}"
        fi
    done
    printf 'ESBMC generated covariance regressions: pass (noise wiring, mirroring, finite rejection, extra averaging, scale operands)\n'
)

check_generated_routing_regressions()
(
    local TEST_WORK_DIR CASE RESULT ENTRY LABEL SOURCE
    local -a ARGUMENTS GENERATED_ARGUMENTS=("${ESBMC_ARGUMENTS[@]/ESKF_CODEGEN=0/ESKF_CODEGEN=1}"
        --64 --fp2bv --tuple-node-flattener)
    TEST_WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/formal-eskf-generated-routing.XXXXXX")"
    trap 'rm -r -- "${TEST_WORK_DIR}"' EXIT
    select_esbmc
    check_esbmc_version
    python3 - "${REPO_DIR}" "${TEST_WORK_DIR}" <<'PY_MUTATIONS'
import pathlib
import sys
ROOT, OUTPUT = map(pathlib.Path, sys.argv[1:])
MUTATIONS = {
    'reset-frame': ('injection.hpp', 'matrix3_type G_theta;',
                    'matrix3_type G_theta; output(14U, 14U) = typename Linalg::value_type{0};'),
    'jacobian': ('injection.hpp', 'generated::ins_reset(covariance, G_theta)',
                 'generated::ins_reset(covariance, linalg::Matrix<Linalg, 3U, 3U>{})'),
    'body-vector': ('correction_products.hpp', '{H(2U, 7U), H(0U, 8U), H(1U, 6U)}',
                    '{H(2U, 8U), H(0U, 8U), H(1U, 6U)}'),
    'correlation': ('correction_products.hpp', 'generated::ins_body_vector_joseph(P, A, K, V)',
                    'generated::ins_body_vector_joseph(P, A, K, linalg::Matrix<Linalg, 3U, 3U>{})'),
}
for CASE, (FILE, OLD, NEW) in MUTATIONS.items():
    RELATIVE = pathlib.Path('formal_eskf/eskf', FILE)
    SOURCE = (ROOT / 'include' / RELATIVE).read_text()
    assert OLD in SOURCE
    TARGET = OUTPUT / CASE / RELATIVE
    TARGET.parent.mkdir(parents=True, exist_ok=True)
    TARGET.write_text(SOURCE.replace(OLD, NEW, 1))
PY_MUTATIONS
    for CASE in jacobian body-vector correlation reset-frame; do
        SOURCE="${PROOF_DIR}/correction_generated.cpp"
        ARGUMENTS=(-D FORMAL_ESKF_PROOF_STATE_SIZE=15 -D FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=3
            -D FORMAL_ESKF_PROOF_CORRECTION_MODEL=5 -D FORMAL_ESKF_PROOF_GENERATED_BOUNDARY=1)
        case "${CASE}" in
            jacobian)
                SOURCE="${PROOF_DIR}/reset.cpp"
                ENTRY=verify_reset
                LABEL='E-RESET generated: every exact or first-order J entry reaches the kernel'
                ARGUMENTS=(-D FORMAL_ESKF_PROOF_INS=1 -D FORMAL_ESKF_PROOF_RESET_CONTRACT=1
                    -D FORMAL_ESKF_PROOF_FINITE_CONTRACT=1 -D ESKF_RESET_APPROX=1)
                ;;
            reset-frame)
                SOURCE="${PROOF_DIR}/step_correction_frames.cpp"
                ENTRY=verify_correction_reset_frame
                LABEL='E-STEP-CORRECT frame: actual reset preserves its complete output on failure'
                ARGUMENTS=(-D FORMAL_ESKF_PROOF_STATE_SIZE=15 -D FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=3
                    -D FORMAL_ESKF_PROOF_STEP_FRAME=2 -D FORMAL_ESKF_PROOF_JACOBIAN_FRAME_CONTRACT=1
                    -D ESKF_RESET_APPROX=0 --multi-property)
                ;;
            body-vector)
                ENTRY=verify_generated_cross
                LABEL='Generated correction: body vector extracted from the correct skew-Jacobian entries'
                ;;
            correlation)
                ENTRY=verify_generated_joseph
                LABEL='Generated correction: selected Joseph kernel receives original P, full A/K/V exactly once'
                ;;
        esac
        RESULT=0
        "${ESBMC_COMMAND}" "${SOURCE}" -I "${TEST_WORK_DIR}/${CASE}" "${GENERATED_ARGUMENTS[@]}" \
            --function "${ENTRY}" --unwind 226 --timeout 300s --memlimit 4g \
            "${ARGUMENTS[@]}" >"${TEST_WORK_DIR}/${CASE}.log" 2>&1 || RESULT=$?
        if [[ "${RESULT}" != 1 ]] || ! grep -q 'VERIFICATION FAILED' "${TEST_WORK_DIR}/${CASE}.log" ||
            ! grep -A4 'Violated property:' "${TEST_WORK_DIR}/${CASE}.log" | grep -Fq "${LABEL}"; then
            tail -n 35 "${TEST_WORK_DIR}/${CASE}.log" >&2
            fail "generated routing mutation was not detected: ${CASE}"
        fi
    done
    printf 'ESBMC generated routing regressions: pass (reset Jacobian, body-vector extraction, correlated noise, failure publication)\n'
)

check_pcov_regressions()
(
    local TEST_WORK_DIR BINARY64 CASE RESULT EXPECTED LABEL
    local -a ARGUMENTS
    TEST_WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/formal-eskf-pcov-regression.XXXXXX")"
    trap 'rm -r -- "${TEST_WORK_DIR}"' EXIT
    select_esbmc
    check_esbmc_version
    for BINARY64 in 0 1; do
        for CASE in ieee fault default; do
            EXPECTED=0
            LABEL='VERIFICATION SUCCESSFUL'
            ARGUMENTS=(-D FORMAL_ESKF_PROOF_INS=1 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}")
            case "${CASE}" in
                fault)
                    EXPECTED=1
                    LABEL='E-PCOV: all noise blocks and every unaffected covariance entry reach finalization'
                    ARGUMENTS+=(-D FORMAL_ESKF_TEST_FAULT=1)
                    ;;
                default)
                    EXPECTED=1
                    LABEL='E-PCOV regression: default prediction uses Exp'
                    ARGUMENTS+=(-D ESKF_QUAT_APPROX=1)
                    ;;
            esac
            RESULT=0
            "${ESBMC_COMMAND}" "${REPO_DIR}/tests/esbmc/pcov_checks.cpp" "${ESBMC_ARGUMENTS[@]}" \
                --unwind 226 --timeout 120s --memlimit 4g --function verify_pcov_regression \
                "${ARGUMENTS[@]}" --multi-property >"${TEST_WORK_DIR}/${BINARY64}-${CASE}.log" 2>&1 || RESULT=$?
            if [[ "${RESULT}" != "${EXPECTED}" ]] || ! grep -Fq "${LABEL}" "${TEST_WORK_DIR}/${BINARY64}-${CASE}.log" ||
                { ((EXPECTED)) && ! grep -F 'FAILED:' "${TEST_WORK_DIR}/${BINARY64}-${CASE}.log" | grep -Fq "${LABEL}"; }; then
                tail -n 30 "${TEST_WORK_DIR}/${BINARY64}-${CASE}.log" >&2
                fail "covariance prediction regression failed: binary64=${BINARY64}, ${CASE}"
            fi
        done
    done
    printf 'ESBMC covariance prediction regressions: pass (IEEE candidate, last-cell faults and default mode; both scalars)\n'
)

check_step_contract_guards()
(
    local TEST_WORK_DIR FUNCTION_NAME FLAGS EXPECTED RESULT COUNT=0
    local -a ARGUMENTS
    TEST_WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/formal-eskf-step-guard.XXXXXX")"
    trap 'rm -r -- "${TEST_WORK_DIR}"' EXIT
    select_esbmc
    check_esbmc_version
    while IFS='|' read -r FUNCTION_NAME FLAGS EXPECTED; do
        read -r -a ARGUMENTS <<< "${FLAGS}"
        RESULT=0
        "${ESBMC_COMMAND}" "${PROOF_DIR}/step.cpp" "${ESBMC_ARGUMENTS[@]}" \
            --unwind 10 --timeout 120s --memlimit 4g --function "${FUNCTION_NAME}" \
            "${ARGUMENTS[@]}" --multi-property >"${TEST_WORK_DIR}/${COUNT}.log" 2>&1 || RESULT=$?
        if [[ "${RESULT}" != 1 ]] || ! grep -q 'VERIFICATION FAILED' "${TEST_WORK_DIR}/${COUNT}.log" ||
            ! grep -F 'FAILED:' "${TEST_WORK_DIR}/${COUNT}.log" | grep -Fq "${EXPECTED}"; then
            tail -n 30 "${TEST_WORK_DIR}/${COUNT}.log" >&2
            fail "step guard did not reject the incompatible boundary: ${FUNCTION_NAME} ${FLAGS}"
        fi
        COUNT=$((COUNT + 1))
    done <<'CASES'
verify_prediction_step|-D FORMAL_ESKF_PROOF_STEP_CONTRACT=0|Runner error: step caller requires only component summaries
verify_injection_reset_step|-D FORMAL_ESKF_PROOF_STEP_CONTRACT=0|Runner error: step caller requires only component summaries
verify_prediction_step|-D FORMAL_ESKF_PROOF_STEP_CONTRACT=1 -D FORMAL_ESKF_PROOF_STEP_FRAME=1|Runner error: step caller requires only component summaries
verify_nominal_prediction_frame|-D FORMAL_ESKF_PROOF_STEP_FRAME=0|Runner error: nominal frame producer requires only quaternion leaf summaries
verify_nominal_prediction_frame|-D FORMAL_ESKF_PROOF_STEP_FRAME=1 -D FORMAL_ESKF_PROOF_STEP_CONTRACT=1|Runner error: nominal frame producer requires only quaternion leaf summaries
verify_prediction_step|-D FORMAL_ESKF_PROOF_STEP_CONTRACT=1 -D FORMAL_ESKF_PROOF_STEP_ALIAS=4|Runner error: prediction has exactly four alias arrangements
verify_injection_reset_step|-D FORMAL_ESKF_PROOF_STEP_CONTRACT=1 -D FORMAL_ESKF_PROOF_STEP_ALIAS=8|Runner error: injection/reset has exactly eight alias arrangements
CASES
    printf 'ESBMC step guards: pass (%d incompatible boundaries/aliases rejected)\n' "${COUNT}"
)

check_step_regressions()
(
    local TEST_WORK_DIR BINARY64
    TEST_WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/formal-eskf-step-regression.XXXXXX")"
    trap 'rm -r -- "${TEST_WORK_DIR}"' EXIT
    select_esbmc
    check_esbmc_version
    for BINARY64 in 0 1; do
        if ! "${ESBMC_COMMAND}" "${REPO_DIR}/tests/esbmc/step_checks.cpp" "${ESBMC_ARGUMENTS[@]}" \
            --unwind 226 --timeout 120s --memlimit 4g --function verify_step_regression \
            -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D FORMAL_ESKF_PROOF_INS=1 \
            -D FORMAL_ESKF_PROOF_STEP_CONTRACT=1 -D FORMAL_ESKF_PROOF_STEP_ALIAS=7 \
            --multi-property >"${TEST_WORK_DIR}/${BINARY64}.log" 2>&1 ||
            ! grep -q 'VERIFICATION SUCCESSFUL' "${TEST_WORK_DIR}/${BINARY64}.log"; then
            tail -n 30 "${TEST_WORK_DIR}/${BINARY64}.log" >&2
            fail "step signed-zero/non-finite/full-in-place fixture failed: binary64=${BINARY64}"
        fi
    done
    printf 'ESBMC step regressions: pass (both transactions, symbolic statuses and full in-place output; both scalars)\n'
)

check_step_correction_contract_guards()
(
    local TEST_WORK_DIR SOURCE_NAME FUNCTION_NAME FLAGS EXPECTED RESULT COUNT=0
    local -a ARGUMENTS
    TEST_WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/formal-eskf-step-correction-guard.XXXXXX")"
    trap 'rm -r -- "${TEST_WORK_DIR}"' EXIT
    select_esbmc
    check_esbmc_version
    while IFS='|' read -r SOURCE_NAME FUNCTION_NAME FLAGS EXPECTED; do
        read -r -a ARGUMENTS <<< "${FLAGS}"
        RESULT=0
        "${ESBMC_COMMAND}" "${PROOF_DIR}/${SOURCE_NAME}.cpp" "${ESBMC_ARGUMENTS[@]}" \
            --unwind 10 --timeout 120s --memlimit 4g --function "${FUNCTION_NAME}" \
            "${ARGUMENTS[@]}" --multi-property >"${TEST_WORK_DIR}/${COUNT}.log" 2>&1 || RESULT=$?
        if [[ "${RESULT}" != 1 ]] || ! grep -q 'VERIFICATION FAILED' "${TEST_WORK_DIR}/${COUNT}.log" ||
            ! grep -F 'FAILED:' "${TEST_WORK_DIR}/${COUNT}.log" | grep -Fq "${EXPECTED}"; then
            tail -n 30 "${TEST_WORK_DIR}/${COUNT}.log" >&2
            fail "correction step guard did not reject the incompatible configuration: ${FLAGS}"
        fi
        COUNT=$((COUNT + 1))
    done <<'CASES'
step_correction|verify_correction_step|-D FORMAL_ESKF_PROOF_STEP_CONTRACT=0|Runner error: correction step requires only four component summaries and a valid alias
step_correction|verify_correction_step|-D FORMAL_ESKF_PROOF_STEP_CONTRACT=1 -D FORMAL_ESKF_PROOF_STEP_FRAME=1|Runner error: correction step requires only four component summaries and a valid alias
step_correction|verify_correction_step|-D FORMAL_ESKF_PROOF_STEP_CONTRACT=1 -D FORMAL_ESKF_PROOF_STEP_ALIAS=4|Runner error: correction step requires only four component summaries and a valid alias
step_correction|verify_correction_step|-D FORMAL_ESKF_PROOF_STEP_CONTRACT=1 -D FORMAL_ESKF_PROOF_ARITHMETIC_CONTRACT=1|Runner error: correction step requires only four component summaries and a valid alias
step_correction_frames|verify_correction_injection_frame|-D FORMAL_ESKF_PROOF_STEP_FRAME=0|Runner error: correction injection frame requires actual component and quaternion code
step_correction_frames|verify_correction_injection_frame|-D FORMAL_ESKF_PROOF_STEP_FRAME=1 -D FORMAL_ESKF_PROOF_STEP_CONTRACT=1|Runner error: correction injection frame requires actual component and quaternion code
step_correction_frames|verify_correction_jacobian_frame|-D FORMAL_ESKF_PROOF_STEP_FRAME=2|Runner error: Jacobian input frame requires the actual same-backend producer
step_correction_frames|verify_correction_jacobian_frame|-D FORMAL_ESKF_PROOF_STEP_FRAME=3 -D FORMAL_ESKF_PROOF_JACOBIAN_FRAME_CONTRACT=1|Runner error: Jacobian input frame requires the actual same-backend producer
step_correction_frames|verify_correction_reset_frame|-D FORMAL_ESKF_PROOF_STEP_FRAME=1|Runner error: correction reset frame requires the declared same-type producer boundaries
step_correction_frames|verify_correction_reset_frame|-D FORMAL_ESKF_PROOF_STEP_FRAME=2 -D FORMAL_ESKF_PROOF_FINITE_CONTRACT=1|Runner error: correction reset frame requires the declared same-type producer boundaries
CASES
    printf 'ESBMC correction step guards: pass (%d incompatible boundaries/aliases rejected)\n' "${COUNT}"
)

check_step_correction_regressions()
(
    local TEST_WORK_DIR BINARY64
    TEST_WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/formal-eskf-step-correction-regression.XXXXXX")"
    trap 'rm -r -- "${TEST_WORK_DIR}"' EXIT
    select_esbmc
    check_esbmc_version
    for BINARY64 in 0 1; do
        if ! "${ESBMC_COMMAND}" "${REPO_DIR}/tests/esbmc/step_correction_checks.cpp" "${ESBMC_ARGUMENTS[@]}" \
            --unwind 226 --timeout 120s --memlimit 4g --function verify_correction_step_regression \
            -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D FORMAL_ESKF_PROOF_STATE_SIZE=15 \
            -D FORMAL_ESKF_PROOF_STEP_CONTRACT=1 -D FORMAL_ESKF_PROOF_STEP_ALIAS=3 \
            --multi-property >"${TEST_WORK_DIR}/${BINARY64}.log" 2>&1 ||
            ! grep -q 'VERIFICATION SUCCESSFUL' "${TEST_WORK_DIR}/${BINARY64}.log"; then
            tail -n 30 "${TEST_WORK_DIR}/${BINARY64}.log" >&2
            fail "correction step IEEE/full-in-place fixture failed: binary64=${BINARY64}"
        fi
    done
    printf 'ESBMC correction step regressions: pass (four symbolic statuses, signed zero, last-cell NaN and in-place outputs; both scalars)\n'
)

check_solve_contract_guards()
(
    local TEST_WORK_DIR SOURCE_NAME FUNCTION_NAME FLAGS EXPECTED RESULT COUNT=0
    local -a ARGUMENTS
    TEST_WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/formal-eskf-solve-guard.XXXXXX")"
    trap 'rm -r -- "${TEST_WORK_DIR}"' EXIT
    select_esbmc
    check_esbmc_version
    while IFS='|' read -r SOURCE_NAME FUNCTION_NAME FLAGS EXPECTED; do
        read -r -a ARGUMENTS <<< "${FLAGS}"
        RESULT=0
        "${ESBMC_COMMAND}" "${PROOF_DIR}/${SOURCE_NAME}" "${ESBMC_ARGUMENTS[@]}" \
            --unwind 10 --timeout 120s --memlimit 4g --function "${FUNCTION_NAME}" \
            -D FORMAL_ESKF_PROOF_SIZE=1 -D FORMAL_ESKF_PROOF_COLUMNS=1 \
            "${ARGUMENTS[@]}" --multi-property >"${TEST_WORK_DIR}/${COUNT}.log" 2>&1 || RESULT=$?
        if [[ "${RESULT}" != 1 ]] || ! grep -q 'VERIFICATION FAILED' "${TEST_WORK_DIR}/${COUNT}.log" ||
            ! grep -F 'FAILED:' "${TEST_WORK_DIR}/${COUNT}.log" | grep -Fq "${EXPECTED}"; then
            tail -n 30 "${TEST_WORK_DIR}/${COUNT}.log" >&2
            fail "solve guard did not reject the incompatible boundary: ${FUNCTION_NAME} ${FLAGS}"
        fi
        COUNT=$((COUNT + 1))
    done <<'CASES'
solve.cpp|verify_cholesky_arithmetic|-D FORMAL_ESKF_PROOF_ARITHMETIC_CONTRACT=1|Runner error: arithmetic producer must be actual
solve_coefficients.cpp|verify_factor_equations||Runner error: equations require arithmetic contracts
solve_coefficients.cpp|verify_forward_equations||Runner error: equations require arithmetic contracts
solve_coefficients.cpp|verify_backward_equations||Runner error: equations require arithmetic contracts
solve_flow.cpp|verify_solve_orchestration||Runner error: orchestration requires only helper summaries
solve_flow.cpp|verify_left_solve||Runner error: left solve requires kernel and symmetry summaries
solve_flow.cpp|verify_right_solve||Runner error: right solve requires only left solve summary
solve_flow.cpp|verify_solve_symmetry|-D FORMAL_ESKF_PROOF_SOLVE_BOUNDARY=2|Runner error: symmetry producer must be actual
solve_flow.cpp|verify_solve_orchestration|-D FORMAL_ESKF_PROOF_SOLVE_BOUNDARY=1 -D FORMAL_ESKF_PROOF_ALIAS=2|Runner error: kernel supports separate/identical read-only inputs
CASES
    printf 'ESBMC solve guards: pass (%d incompatible boundaries/aliases rejected)\n' "${COUNT}"
)

check_solve_regressions()
(
    local TEST_WORK_DIR BINARY64 FAULT RESULT
    TEST_WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/formal-eskf-solve-regression.XXXXXX")"
    trap 'rm -r -- "${TEST_WORK_DIR}"' EXIT
    select_esbmc
    check_esbmc_version
    for BINARY64 in 0 1; do
        for FAULT in 0 1; do
            RESULT=0
            "${ESBMC_COMMAND}" "${REPO_DIR}/tests/esbmc/solve_checks.cpp" "${ESBMC_ARGUMENTS[@]}" \
                --unwind 10 --timeout 120s --memlimit 4g --function verify_solve_regression \
                -D FORMAL_ESKF_PROOF_SIZE=2 -D FORMAL_ESKF_PROOF_COLUMNS=3 \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_CHECK_FAULT=${FAULT}" \
                --multi-property >"${TEST_WORK_DIR}/${BINARY64}-${FAULT}.log" 2>&1 || RESULT=$?
            if ((FAULT == 0)); then
                if [[ "${RESULT}" != 0 ]] || ! grep -q 'VERIFICATION SUCCESSFUL' "${TEST_WORK_DIR}/${BINARY64}-${FAULT}.log"; then
                    fail 'Cholesky success/failure regression did not pass'
                fi
            else
                if [[ "${RESULT}" == 0 ]] || ! grep -q 'VERIFICATION FAILED' "${TEST_WORK_DIR}/${BINARY64}-${FAULT}.log" ||
                    ! grep -q 'Regression: all solution coefficients, including last-cell faults' "${TEST_WORK_DIR}/${BINARY64}-${FAULT}.log"; then
                    fail 'Cholesky last-cell fault was not detected'
                fi
            fi
        done
    done
    printf 'ESBMC solve regressions: pass (success/failure witnesses and last-cell faults; both scalars)\n'
)

check_correction_contract_guards()
(
    local TEST_WORK_DIR SOURCE_NAME FUNCTION_NAME FLAGS EXPECTED RESULT COUNT=0
    local -a ARGUMENTS
    TEST_WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/formal-eskf-correction-guard.XXXXXX")"
    trap 'rm -r -- "${TEST_WORK_DIR}"' EXIT
    select_esbmc
    check_esbmc_version
    while IFS='|' read -r SOURCE_NAME FUNCTION_NAME FLAGS EXPECTED; do
        read -r -a ARGUMENTS <<< "${FLAGS}"
        RESULT=0
        "${ESBMC_COMMAND}" "${PROOF_DIR}/${SOURCE_NAME}" "${ESBMC_ARGUMENTS[@]}" \
            --unwind 226 --timeout 120s --memlimit 4g --function "${FUNCTION_NAME}" \
            "${ARGUMENTS[@]}" >"${TEST_WORK_DIR}/${COUNT}.log" 2>&1 || RESULT=$?
        if [[ "${RESULT}" != 1 ]] || ! grep -q 'VERIFICATION FAILED' "${TEST_WORK_DIR}/${COUNT}.log" ||
            ! grep -Fq "${EXPECTED}" "${TEST_WORK_DIR}/${COUNT}.log"; then
            tail -n 30 "${TEST_WORK_DIR}/${COUNT}.log" >&2
            fail "correction guard did not reject incompatible boundaries: ${FUNCTION_NAME} ${FLAGS}"
        fi
        COUNT=$((COUNT + 1))
    done <<'CASES'
correction.cpp|verify_correction||Runner error: correction requires only
correction.cpp|verify_correction|-D FORMAL_ESKF_PROOF_CORRECTION_CONTRACT=2|Runner error: correction requires only
correction.cpp|verify_correction|-D FORMAL_ESKF_PROOF_CORRECTION_CONTRACT=1 -D FORMAL_ESKF_PROOF_STATE_SIZE=15 -D FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=15|Runner error: correction requires only
correction.cpp|verify_correction_validation|-D FORMAL_ESKF_PROOF_CORRECTION_CONTRACT=1|Runner error: correction validation requires only
correction.cpp|verify_correction_unpack|-D FORMAL_ESKF_PROOF_CORRECTION_CONTRACT=1|Runner error: correction unpack must be actual
correction_sandwich.cpp|verify_correction_sandwich||Runner error: sandwich requires only
correction_matrix.cpp|verify_correction_finite|-D FORMAL_ESKF_PROOF_FINITE_CONTRACT=1|Runner error: correction finite predicate must be actual
correction_matrix.cpp|verify_correction_finish||Runner error: correction finalizer must be actual
correction_matrix.cpp|verify_correction_symmetry|-D FORMAL_ESKF_PROOF_FINITE_CONTRACT=1|Runner error: correction symmetry producer must be actual
correction_matrix.cpp|verify_correction_product||Runner error: correction product requires only
correction_matrix.cpp|verify_correction_entry|-D FORMAL_ESKF_PROOF_PRODUCT_BOUNDARY=1|Runner error: correction entry requires only
correction_matrix.cpp|verify_correction_dot|-D FORMAL_ESKF_PROOF_PRODUCT_BOUNDARY=2|Runner error: correction dot must be actual
correction_matrix.cpp|verify_correction_add|-D FORMAL_ESKF_PROOF_CORRECTION_CONTRACT=1|Runner error: correction elementwise producer must be actual
correction_matrix.cpp|verify_correction_subtract|-D FORMAL_ESKF_PROOF_PRODUCT_BOUNDARY=1|Runner error: correction elementwise producer must be actual
CASES
    printf 'ESBMC correction guards: pass (%d incompatible boundaries/shapes rejected)\n' "${COUNT}"
)

check_correction_regressions()
(
    local TEST_WORK_DIR BINARY64 FAULT RESULT EXPECTED LABEL COUNT=0
    TEST_WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/formal-eskf-correction-regression.XXXXXX")"
    trap 'rm -r -- "${TEST_WORK_DIR}"' EXIT
    select_esbmc
    check_esbmc_version
    for BINARY64 in 0 1; do
        # A small actual-LLT witness supplements the arbitrary-input, composed
        # 3/15-state proofs. Do not expand a second monolithic 15-state proof:
        # full-size numerical integration is covered by test_eskf_correction.
        for FAULT in 0 1 2; do
            RESULT=0
            EXPECTED=1
            case "${FAULT}" in
                0) EXPECTED=0; LABEL='VERIFICATION SUCCESSFUL' ;;
                1) LABEL='Regression: full correlated Joseph covariance, including last-cell faults' ;;
                2) LABEL='Regression: every correction coordinate, including the last' ;;
            esac
            "${ESBMC_COMMAND}" "${REPO_DIR}/tests/esbmc/correction_checks.cpp" "${ESBMC_ARGUMENTS[@]}" \
                --unwind 226 --timeout 180s --memlimit 4g --function verify_correction_regression \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D FORMAL_ESKF_PROOF_STATE_SIZE=3 \
                -D FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=1 -D FORMAL_ESKF_PROOF_SIZE=1 \
                -D "FORMAL_ESKF_PROOF_CHECK_FAULT=${FAULT}" >"${TEST_WORK_DIR}/${COUNT}.log" 2>&1 || RESULT=$?
            if [[ "${RESULT}" != "${EXPECTED}" ]] ||
                ! grep -Fq "${LABEL}" "${TEST_WORK_DIR}/${COUNT}.log" ||
                { ((FAULT != 0)) && ! grep -q 'VERIFICATION FAILED' "${TEST_WORK_DIR}/${COUNT}.log"; }; then
                tail -n 30 "${TEST_WORK_DIR}/${COUNT}.log" >&2
                fail "correction witness/fault failed: binary64=${BINARY64} fault=${FAULT}"
            fi
            COUNT=$((COUNT + 1))
        done
    done
    printf 'ESBMC correction regressions: pass (%d coupled 3-state witnesses/last-cell faults; both scalars)\n' "${COUNT}"
)

check_linalg_contract_guards()
(
    local TEST_WORK_DIR KIND BACKEND RESULT COUNT=0
    TEST_WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/formal-eskf-linalg-guard.XXXXXX")"
    trap 'rm -r -- "${TEST_WORK_DIR}"' EXIT
    select_esbmc
    check_esbmc_version
    for KIND in storage access elementwise transpose block reductions symmetry vector product; do
        for BACKEND in 0 1; do
            RESULT=0
            "${ESBMC_COMMAND}" "${PROOF_DIR}/linalg.cpp" "${ESBMC_ARGUMENTS[@]}" \
                --unwind 226 --timeout 120s --memlimit 4g --function "verify_linalg_${KIND}" \
                -D "FORMAL_ESKF_PROOF_LINALG_BACKEND=${BACKEND}" -D FORMAL_ESKF_PROOF_FINITE_CONTRACT=1 \
                >"${TEST_WORK_DIR}/${COUNT}.log" 2>&1 || RESULT=$?
            if [[ "${RESULT}" != 1 ]] || ! grep -q 'VERIFICATION FAILED' "${TEST_WORK_DIR}/${COUNT}.log" ||
                ! grep -Fq "Runner error: linalg ${KIND/elementwise/arithmetic}" "${TEST_WORK_DIR}/${COUNT}.log"; then
                tail -n 30 "${TEST_WORK_DIR}/${COUNT}.log" >&2
                fail "linalg producer admitted a summary: ${KIND} backend=${BACKEND}"
            fi
            COUNT=$((COUNT + 1))
        done
    done
    printf 'ESBMC linalg guards: pass (%d incompatible producer summaries rejected)\n' "${COUNT}"
)

check_observation_regressions()
(
    local TEST_WORK_DIR PROFILE COUNT=0
    TEST_WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/formal-eskf-observation-native.XXXXXX")"
    trap 'rm -r -- "${TEST_WORK_DIR}"' EXIT
    verify()
    {
        local FUNCTION_NAME="$1"
        local -a ARGUMENTS
        shift
        [[ "$1" == --proof-unwind ]] || fail 'observation native regression expected a bounded profile'
        shift 2
        if [[ "$1" == --z3 ]]; then shift; fi
        ARGUMENTS=("$@")
        case "${FUNCTION_NAME}" in
            verify_observation_rotation) ARGUMENTS+=(-D FORMAL_ESKF_TEST_PRODUCER=1) ;;
        esac
        "${CXX:-g++}" -std=c++20 -O0 -Wall -Wextra -Werror -I "${REPO_DIR}/include" -I "${PROOF_DIR}/include" \
            "${ARGUMENTS[@]}" "${REPO_DIR}/tests/esbmc/observation_checks.cpp" -o "${TEST_WORK_DIR}/witness"
        "${TEST_WORK_DIR}/witness" >"${TEST_WORK_DIR}/native.log" 2>&1 || {
            cat "${TEST_WORK_DIR}/native.log" >&2
            fail "observation native regression failed: ${FUNCTION_NAME} ${ARGUMENTS[*]}"
        }
        COUNT=$((COUNT + 1))
    }
    run_observations_suite
    [[ "${COUNT}" == 82 ]] || fail 'incomplete observation native inventory'
    printf 'ESBMC observation native regressions: pass (82 profiles; nine data cases; all nine caller statuses)\n'
)

check_observation_contract_guards()
(
    local TEST_WORK_DIR SOURCE FUNCTION_NAME FLAGS RESULT COUNT=0
    local -a ARGUMENTS
    TEST_WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/formal-eskf-observation-guard.XXXXXX")"
    trap 'rm -r -- "${TEST_WORK_DIR}"' EXIT
    select_esbmc
    check_esbmc_version
    while IFS='|' read -r SOURCE FUNCTION_NAME FLAGS; do
        read -r -a ARGUMENTS <<<"${FLAGS}"
        RESULT=0
        "${ESBMC_COMMAND}" "${PROOF_DIR}/${SOURCE}.cpp" "${ESBMC_ARGUMENTS[@]}" \
            --unwind 226 --timeout 120s --memlimit 4g --function "${FUNCTION_NAME}" \
            -D ESKF_MAG_TILT=0 "${ARGUMENTS[@]}" >"${TEST_WORK_DIR}/${COUNT}.log" 2>&1 || RESULT=$?
        if [[ "${RESULT}" != 1 ]] || ! grep -q 'VERIFICATION FAILED' "${TEST_WORK_DIR}/${COUNT}.log" ||
            ! grep -Fq 'Runner error: observation' "${TEST_WORK_DIR}/${COUNT}.log"; then
            tail -n 30 "${TEST_WORK_DIR}/${COUNT}.log" >&2
            fail "observation guard did not reject wrong model/dimensions/boundary/alias: ${FLAGS}"
        fi
        COUNT=$((COUNT + 1))
    done <<'CASES'
observations|verify_observation|-D FORMAL_ESKF_PROOF_OBSERVATION=4 -D FORMAL_ESKF_PROOF_OBSERVATION_ROTATION=1
observations|verify_observation|-D FORMAL_ESKF_PROOF_OBSERVATION=4 -D FORMAL_ESKF_PROOF_OBSERVATION_ROTATION=1 -D FORMAL_ESKF_PROOF_OBSERVATION_CONTRACT=1 -D FORMAL_ESKF_PROOF_ALIAS=4
observations|verify_observation|-D FORMAL_ESKF_PROOF_OBSERVATION=4 -D FORMAL_ESKF_PROOF_OBSERVATION_CONTRACT=1
observations|verify_observation|-D FORMAL_ESKF_PROOF_OBSERVATION=7 -D FORMAL_ESKF_PROOF_STATE_SIZE=15 -D FORMAL_ESKF_PROOF_OBSERVATION_CONTRACT=1
observation_models|verify_observation_jacobian|-D FORMAL_ESKF_PROOF_OBSERVATION=4 -D FORMAL_ESKF_PROOF_STATE_SIZE=15 -D FORMAL_ESKF_PROOF_OBSERVATION_ROTATION=1
observation_models|verify_observation_jacobian|-D FORMAL_ESKF_PROOF_OBSERVATION=4 -D FORMAL_ESKF_PROOF_OBSERVATION_ROTATION=1 -D FORMAL_ESKF_PROOF_FINITE_CONTRACT=1
observation_models|verify_observation_rotation|-D FORMAL_ESKF_PROOF_OBSERVATION=4 -D FORMAL_ESKF_PROOF_OBSERVATION_ROTATION=1
CASES
    printf 'ESBMC observation guards: pass (%d incompatible configurations rejected)\n' "${COUNT}"
)

check_scalar_contract_guards()
(
    local TEST_WORK_DIR BINARY64 KIND MODE ALIAS LABEL RESULT COUNT=0
    TEST_WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/formal-eskf-scalar-guard.XXXXXX")"
    trap 'rm -r -- "${TEST_WORK_DIR}"' EXIT
    select_esbmc
    check_esbmc_version
    for BINARY64 in 0 1; do
        for KIND in primitives backend sqrt sin_cos atan2 sqrt-alias sin_cos-alias atan2-alias; do
            MODE=0; ALIAS=0
            case "${KIND}" in
                primitives) MODE=1 ;;
                *-alias) MODE=1; ALIAS=4 ;;
            esac
            KIND="${KIND%-alias}"
            LABEL="${KIND/sin_cos/sincos}"
            RESULT=0
            "${ESBMC_COMMAND}" "${PROOF_DIR}/scalar.cpp" "${ESBMC_ARGUMENTS[@]}" \
                --unwind 10 --timeout 120s --memlimit 4g --function "verify_scalar_${KIND}" \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D "FORMAL_ESKF_PROOF_SCALAR_LIBM=${MODE}" \
                -D "FORMAL_ESKF_PROOF_ALIAS=${ALIAS}" >"${TEST_WORK_DIR}/${COUNT}.log" 2>&1 || RESULT=$?
            if [[ "${RESULT}" != 1 ]] || ! grep -q 'VERIFICATION FAILED' "${TEST_WORK_DIR}/${COUNT}.log" ||
                ! grep -Fq "Runner error: scalar ${LABEL}" "${TEST_WORK_DIR}/${COUNT}.log"; then
                tail -n 30 "${TEST_WORK_DIR}/${COUNT}.log" >&2
                fail "scalar proof admitted wrong model/alias: ${KIND} binary64=${BINARY64} alias=${ALIAS}"
            fi
            COUNT=$((COUNT + 1))
        done
    done
    printf 'ESBMC scalar guards: pass (%d incompatible models/aliases rejected)\n' "${COUNT}"
)

check_reference_preflight()
{
    local PROBE_RESULT=0 PROBE_OUTPUT='VERIFICATION SUCCESSFUL' PROBE_FAIL_ENTRY='' ESBMC_COMMAND=reference_probe
    # Invoked indirectly through ESBMC_COMMAND by the preflight helper.
    # shellcheck disable=SC2317
    reference_probe()
    {
        local ENTRY
        for ENTRY in identity constructor scalar choice_epoch implicit_member; do
            if [[ "$*" == "${REPO_DIR}/tests/esbmc/reference_checks.cpp --std c++20 --64 --assign-param-nondet --quiet --unwind 70 --timeout 15s --memlimit 1g --function verify_reference_${ENTRY} --z3" ]]; then
                printf '%s\n' "${PROBE_OUTPUT}"
                [[ "${ENTRY}" != "${PROBE_FAIL_ENTRY}" ]] || return 1
                return "${PROBE_RESULT}"
            fi
        done
        return 2
    }
    check_reference_support
    for PROBE_FAIL_ENTRY in identity constructor scalar choice_epoch implicit_member; do
        if (check_reference_support) >/dev/null 2>&1; then
            fail "unsupported reference ${PROBE_FAIL_ENTRY} passed the preflight"
        fi
    done
    PROBE_FAIL_ENTRY=''
    PROBE_OUTPUT='incomplete result'
    if (check_reference_support) >/dev/null 2>&1; then
        fail 'incomplete reference evidence passed the preflight'
    fi
    unset -f reference_probe
}

check_comparison_preflight()
{
    local PROBE_RESULT=0 PROBE_OUTPUT='VERIFICATION SUCCESSFUL' ESBMC_COMMAND=comparison_probe
    # Invoked indirectly through ESBMC_COMMAND by the preflight helper.
    # shellcheck disable=SC2317
    comparison_probe()
    {
        [[ "$1" == "${REPO_DIR}/tests/esbmc/comparison_checks.cpp" && "$*" == *'--function verify_comparison_'*' --z3' ]] || return 2
        printf '%s\n' "${PROBE_OUTPUT}"
        return "${PROBE_RESULT}"
    }
    check_comparison_support
    PROBE_RESULT=1
    if (check_comparison_support) >/dev/null 2>&1; then
        fail 'unsupported defaulted comparisons passed the preflight'
    fi
    PROBE_RESULT=0
    PROBE_OUTPUT='incomplete result'
    if (check_comparison_support) >/dev/null 2>&1; then
        fail 'incomplete defaulted comparisons passed the preflight'
    fi
    unset -f comparison_probe
}

check_array_copy_preflight()
{
    local PROBE_RESULT=0 PROBE_OUTPUT='VERIFICATION SUCCESSFUL' ESBMC_COMMAND=array_copy_probe
    # shellcheck disable=SC2317
    array_copy_probe()
    {
        [[ "$*" == "${REPO_DIR}/tests/esbmc/array_copy_checks.cpp --std c++20 --64 --assign-param-nondet --quiet --unwind 128 --timeout 15s --memlimit 1g --function verify_array_copy_members --tuple-node-flattener --z3 --fp2bv" ]] || return 2
        printf '%s\n' "${PROBE_OUTPUT}"
        return "${PROBE_RESULT}"
    }
    check_array_copy_support
    PROBE_RESULT=1
    if (check_array_copy_support) >/dev/null 2>&1; then
        fail 'unsupported array copies passed the preflight'
    fi
    PROBE_RESULT=0
    PROBE_OUTPUT='incomplete result'
    if (check_array_copy_support) >/dev/null 2>&1; then
        fail 'incomplete array copy evidence passed the preflight'
    fi
    unset -f array_copy_probe
}

check_prediction_storage_preflight()
(
    local ESBMC_COMMAND=prediction_storage_probe MODE=pass
    # shellcheck disable=SC2317
    prediction_storage_probe()
    {
        local ENTRY="${!#}"
        [[ "$*" == "${REPO_DIR}/tests/esbmc/session_prediction_storage_checks.cpp --std c++20 -I ${REPO_DIR}/include -I ${PROOF_DIR}/include --64 --assign-param-nondet --quiet --unwind 5 --timeout 30s --memlimit 1g --array-flattener --tuple-node-flattener --z3 --fp2bv -D FORMAL_ESKF_PROOF_BINARY64=1 --function ${ENTRY}" ]] || return 2
        if [[ "${ENTRY}" == verify_prediction_storage ]]; then
            [[ "${MODE}" != incomplete ]] || return 0
            printf 'VERIFICATION SUCCESSFUL\n'
            [[ "${MODE}" != tool-error ]] || return 2
            return 0
        fi
        [[ "${MODE}" != false-negative ]] || return 0
        [[ "${MODE}" != missing-counterexample ]] && printf 'Violated property:\n'
        if [[ "${MODE}" == wrong-assertion ]]; then
            printf 'unrelated assertion\n'
        elif [[ "${ENTRY}" == verify_prediction_storage_fill ]]; then
            printf 'Prediction caller cannot fill abstracted ring storage\n'
        else
            printf 'Prediction caller cannot index abstracted ring storage\n'
        fi
        return 1
    }
    check_prediction_storage_support
    for MODE in incomplete tool-error false-negative missing-counterexample wrong-assertion; do
        if (check_prediction_storage_support) >/dev/null 2>&1; then
            fail "invalid prediction storage preflight evidence accepted: ${MODE}"
        fi
    done
)

check_temporary_preflight()
{
    local PROBE_RESULT=0 PROBE_OUTPUT='VERIFICATION SUCCESSFUL' ESBMC_COMMAND=temporary_probe
    # Invoked indirectly by check_temporary_support.
    # shellcheck disable=SC2317
    temporary_probe()
    {
        [[ "$*" == "${REPO_DIR}/tests/esbmc/temporary_checks.cpp --std c++20 --64 --assign-param-nondet --quiet --unwind 25 --timeout 15s --memlimit 1g --function verify_temporary_pairs --z3" ]] || return 2
        printf '%s\n' "${PROBE_OUTPUT}"
        return "${PROBE_RESULT}"
    }
    check_temporary_support
    PROBE_RESULT=1
    if (check_temporary_support) >/dev/null 2>&1; then
        fail 'unsupported pointer temporaries passed the preflight'
    fi
    PROBE_RESULT=0
    PROBE_OUTPUT='incomplete result'
    if (check_temporary_support) >/dev/null 2>&1; then
        fail 'incomplete pointer temporaries passed the preflight'
    fi
    unset -f temporary_probe
}

check_temporary_regressions()
(
    select_esbmc
    check_esbmc_version
    local WORK_DIR ENTRY RESULT LOG COMPILER OPTIMIZATION GCC_DIR
    local -a COMPILER_FLAGS
    WORK_DIR="$(mktemp -d)"
    trap 'rm -rf -- "${WORK_DIR}"' EXIT
    LOG="${WORK_DIR}/negative.log"
    SOURCE_FILE="${REPO_DIR}/tests/esbmc/temporary_checks.cpp"
    GCC_DIR="$(dirname -- "$(g++-11 -print-file-name=libstdc++.a)")"
    for COMPILER in g++-11 clang++-18; do
        COMPILER_FLAGS=()
        if [[ "${COMPILER}" == clang++-18 ]]; then
            COMPILER_FLAGS=("--gcc-install-dir=${GCC_DIR}")
        fi
        for OPTIMIZATION in -O0 -O2; do
            "${COMPILER}" "${COMPILER_FLAGS[@]}" -std=c++20 "${OPTIMIZATION}" -Wall -Wextra -Werror -DFORMAL_ESKF_NATIVE \
                "${SOURCE_FILE}" -o "${WORK_DIR}/native"
            "${WORK_DIR}/native"
        done
    done
    for ENTRY in literal array function pairs scalar; do
        PROFILE="temporary-${ENTRY}"
        verify "verify_temporary_${ENTRY}" --proof-unwind 25 --proof-timeout 30s --proof-memory 1g --64 --z3
    done
    ((FAILED_CHECKS == 0)) || fail 'materialized pointer semantics are unsupported'
    for ENTRY in literal array; do
        RESULT=0
        "${ESBMC_COMMAND}" "${SOURCE_FILE}" "${ESBMC_ARGUMENTS[@]}" --64 --unwind 25 --timeout 30s --memlimit 1g \
            --function "reject_temporary_${ENTRY}" --z3 >"${LOG}" 2>&1 || RESULT=$?
        if ! python3 - "${LOG}" "${ENTRY}" "${RESULT}" <<'CHECK'
from pathlib import Path
import re
import sys
TEXT = Path(sys.argv[1]).read_text()
PROPERTIES = re.findall(r"Violated property:\s*\n(.*?)(?:\n\s*\n|\Z)", TEXT, re.S)
VALID = (sys.argv[3] == "1" and "VERIFICATION FAILED" in TEXT
         and any("negative temporary " + sys.argv[2] in PROPERTY for PROPERTY in PROPERTIES))
raise SystemExit(0 if VALID else 1)
CHECK
        then
            cat "${LOG}"
            fail "temporary negative control ${ENTRY} did not fail at its intended assertion"
        fi
    done
    check_temporary_support
    printf 'ESBMC temporary checks: pass (5 positive; 2 negative; 4 native compiler/profile runs)\n'
)

check_frame_preflight()
{
    local PROBE_RESULT=0 ESBMC_COMMAND=frame_probe
    # Invoked indirectly through ESBMC_COMMAND by the preflight helper.
    # shellcheck disable=SC2317
    frame_probe()
    {
        [[ "$1" == "${REPO_DIR}/tests/esbmc/frame_checks.cpp" && "$*" == *"--function verify_literals --z3" ]] || return 2
        return "${PROBE_RESULT}"
    }
    check_frame_support
    PROBE_RESULT=1
    if (check_frame_support) >/dev/null 2>&1; then
        fail 'unsupported IEEE frame semantics passed the preflight'
    fi
    unset -f frame_probe
}

check_frame_regressions()
(
    select_esbmc
    check_esbmc_version
    local ENTRY RESULT LOG BINARY64 EXPECTED
    LOG="$(mktemp)"
    trap 'rm -f -- "${LOG}"' EXIT
    SOURCE_FILE="${REPO_DIR}/tests/esbmc/frame_checks.cpp"
    for BINARY64 in 0 1; do
        for ENTRY in relation literals round_trip reference value negation nan; do
            PROFILE="frame-binary$((32 + 32 * BINARY64))-${ENTRY}"
            verify "verify_${ENTRY}" --proof-unwind 10 --proof-timeout 30s --proof-memory 1g \
                --64 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" --z3
        done
        for ENTRY in zero_collapse overwrite nan_rejection; do
            case "${ENTRY}" in
                zero_collapse) EXPECTED='negative control: zero collapse' ;;
                overwrite) EXPECTED='negative control: changed value' ;;
                nan_rejection) EXPECTED='negative control: rejected NaN classification' ;;
            esac
            RESULT=0
            "${ESBMC_COMMAND}" "${SOURCE_FILE}" "${ESBMC_ARGUMENTS[@]}" --64 \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" --unwind 10 --timeout 30s --memlimit 1g \
                --function "reject_${ENTRY}" --z3 >"${LOG}" 2>&1 || RESULT=$?
            if ! python3 - "${LOG}" "${EXPECTED}" "${RESULT}" <<'CHECK'
from pathlib import Path
import re
import sys

TEXT = Path(sys.argv[1]).read_text()
PROPERTIES = re.findall(r"Violated property:\s*\n(.*?)(?:\n\s*\n|\Z)", TEXT, re.S)
VALID = (sys.argv[3] == "1" and "VERIFICATION FAILED" in TEXT
         and any(sys.argv[2] in PROPERTY for PROPERTY in PROPERTIES))
raise SystemExit(0 if VALID else 1)
CHECK
            then
                cat "${LOG}"
                fail "IEEE frame negative control ${ENTRY} did not fail at its intended assertion"
            fi
        done
    done
    ((FAILED_CHECKS == 0)) || fail 'IEEE frame semantics are unsupported; see the verification guide tool patch'
    printf 'ESBMC IEEE frame checks: pass (14 positive; 6 negative controls)\n'
)

check_initialization_preflight()
{
    local PROBE_RESULT=0 PROBE_COUNT=0 ESBMC_COMMAND=initialization_probe
    # Each command substitution has its own shell; inspect the two calls in
    # separate runs so a rejected binary64 profile cannot be silently skipped.
    # Invoked indirectly through ESBMC_COMMAND by the preflight helper.
    # shellcheck disable=SC2317
    initialization_probe()
    {
        [[ "$*" == "${REPO_DIR}/tests/esbmc/initialization_checks.cpp --std c++20 --64 --quiet --unwind 70 --timeout 30s --memlimit 1g -D FORMAL_ESKF_PROOF_BINARY64="[01]" --function verify_initialization --z3" ]] || return 2
        [[ "${PROBE_RESULT}" == 0 || "$*" != *"FORMAL_ESKF_PROOF_BINARY64=${PROBE_COUNT} "* ]]
    }
    check_initialization_support
    PROBE_RESULT=1
    for PROBE_COUNT in 0 1; do
        if (check_initialization_support) >/dev/null 2>&1; then
            fail "unsupported binary$((32 + 32 * PROBE_COUNT)) initialization passed the preflight"
        fi
    done
    unset -f initialization_probe
}

check_initialization_regressions()
(
    select_esbmc
    check_esbmc_version
    local ENTRY RESULT BINARY64 EXPECTED WORK_DIR COMPILER OPTIMIZATION GCC_DIR
    local COMPILER_FLAGS=()
    local -a ENTRIES=(default partial nested effects partial_effects constructor_effects empty builtin
                     explicit_order scalar_order nested_partial direct_object copy_object local_lifetime
                     constant_initialization dynamic_initialization)
    local -a ASSERTIONS=('Array filler default member values'
        'Array filler preserves explicit prefix and initializes suffix'
        'Nested array filler initializes every record'
        'Each default member initializer executes separately and in order'
        'Only omitted elements execute the default member initializer'
        'Each omitted element calls a distinct default constructor'
        'Empty array invokes no element constructors'
        'Builtin record and scalar arrays retain their initialization semantics'
        'Explicit prefix and omitted suffix preserve evaluation order'
        'Const scalar arrays preserve explicit order and zero filler'
        'Nested partial scalar arrays preserve all values'
        'Direct construction preserves member identity and effects'
        'Copy construction invokes one constructor on the destination'
        'Local construction has one object lifetime'
        'Constant initialization precedes template uses'
        'Nonconstant initializers retain their order and side effects')
    WORK_DIR="$(mktemp -d)"
    trap 'rm -rf -- "${WORK_DIR}"' EXIT
    ulimit -c 0
    SOURCE_FILE="${REPO_DIR}/tests/esbmc/initialization_checks.cpp"
    for BINARY64 in 0 1; do
        GCC_DIR="$(dirname -- "$(g++-11 -print-file-name=libstdc++.a)")"
        for COMPILER in g++-11 clang++-18; do
            COMPILER_FLAGS=()
            if [[ "${COMPILER}" == clang++-18 ]]; then
                COMPILER_FLAGS=("--gcc-install-dir=${GCC_DIR}")
            fi
            for OPTIMIZATION in -O0 -O2; do
                "${COMPILER}" "${COMPILER_FLAGS[@]}" -std=c++20 "${OPTIMIZATION}" -Wall -Wextra -Werror -DNATIVE \
                    -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" "${SOURCE_FILE}" -o "${WORK_DIR}/native"
                "${WORK_DIR}/native"
            done
        done
        for ENTRY in "${!ENTRIES[@]}"; do
            PROFILE="initialization-binary$((32 + 32 * BINARY64))-${ENTRIES[ENTRY]}"
            verify "verify_${ENTRIES[ENTRY]}" --proof-unwind 70 --proof-timeout 30s --proof-memory 1g \
                --64 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" --z3
            EXPECTED="${ASSERTIONS[ENTRY]}"
            RESULT=0
            "${ESBMC_COMMAND}" "${SOURCE_FILE}" "${ESBMC_ARGUMENTS[@]}" --64 \
                -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" -D MUTATION=1 \
                --unwind 70 --timeout 30s --memlimit 1g --function "verify_${ENTRIES[ENTRY]}" \
                --z3 >"${WORK_DIR}/negative.log" 2>&1 || RESULT=$?
            if ! python3 - "${WORK_DIR}/negative.log" "${EXPECTED}" "${RESULT}" <<'CHECK'
from pathlib import Path
import re
import sys

TEXT = Path(sys.argv[1]).read_text()
PROPERTIES = re.findall(r"Violated property:\s*\n(.*?)(?:\n\s*\n|\Z)", TEXT, re.S)
VALID = (sys.argv[3] == "1" and "VERIFICATION FAILED" in TEXT
         and any(sys.argv[2] in PROPERTY for PROPERTY in PROPERTIES))
raise SystemExit(0 if VALID else 1)
CHECK
            then
                cat "${WORK_DIR}/negative.log"
                fail "initialization negative control ${ENTRIES[ENTRY]} did not fail at its intended assertion"
            fi
        done
    done
    SOURCE_FILE="${REPO_DIR}/tests/esbmc/initialization_checks.c"
    "${CC:-cc}" -std=c11 -Wall -Wextra -Werror -DNATIVE "${SOURCE_FILE}" -o "${WORK_DIR}/native-c"
    "${WORK_DIR}/native-c"
    PROFILE=initialization-c-arrays
    RESULT=0
    "${ESBMC_COMMAND}" "${SOURCE_FILE}" --std c11 --64 --quiet --unwind 10 \
        --timeout 30s --memlimit 1g --function verify_c_arrays --z3 || RESULT=$?
    printf 'RESULT\t%s\t%s\tverify_c_arrays\t%d\n' "${SOURCE_FILE#"${REPO_DIR}/"}" "${PROFILE}" "${RESULT}"
    ((RESULT == 0)) || fail 'C array initialization regression failed'
    ((FAILED_CHECKS == 0)) || fail 'aggregate initialization semantics are unsupported; see the verification guide tool patch'
    check_initialization_support
    printf 'ESBMC initialization checks: pass (%d positive; %d negative controls; native C/C++ comparison)\n' \
        "$((2 * ${#ENTRIES[@]} + 1))" "$((2 * ${#ENTRIES[@]}))"
)

check_array_copy_regressions()
(
    select_esbmc
    check_esbmc_version
    local ENTRY RESULT LOG COMPILER OPTIMIZATION BINARY64 INDEX WORK_DIR GCC_DIR FLATTEN
    local -a COMPILER_FLAGS ARRAY_FLAGS POSITIVES NEGATIVES
    WORK_DIR="$(mktemp -d)"
    trap 'rm -rf -- "${WORK_DIR}"' EXIT
    LOG="${WORK_DIR}/result.log"
    SOURCE_FILE="${REPO_DIR}/tests/esbmc/array_copy_checks.cpp"
    GCC_DIR="$(dirname -- "$(g++-11 -print-file-name=libstdc++.a)")"
    for COMPILER in g++-11 clang++-18; do
        COMPILER_FLAGS=()
        if [[ "${COMPILER}" == clang++-18 ]]; then
            COMPILER_FLAGS=("--gcc-install-dir=${GCC_DIR}")
        fi
        for OPTIMIZATION in -O0 -O2; do
            for BINARY64 in 0 1; do
                "${COMPILER}" "${COMPILER_FLAGS[@]}" -std=c++20 "${OPTIMIZATION}" -Wall -Wextra -Werror \
                    -DFORMAL_ESKF_NATIVE -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" \
                    "${SOURCE_FILE}" -o "${WORK_DIR}/native"
                "${WORK_DIR}/native"
                for INDEX in 1 2 3 4 5 6 7 8 9; do
                    RESULT=0
                    { "${WORK_DIR}/native" "${INDEX}"; } >"${LOG}" 2>&1 || RESULT=$?
                    if ((RESULT != 134)) || ! grep -q Assertion "${LOG}"; then
                        fail 'native array copy negative did not reach its assertion'
                    fi
                done
            done
        done
    done
    for FLATTEN in 0 1; do
        ARRAY_FLAGS=()
        POSITIVES=(value move drain scalar members nested overlap representation)
        NEGATIVES=(first last alias zero member_frame member_copy nested_copy byte_range)
        if ((FLATTEN)); then
            ARRAY_FLAGS=(--array-flattener)
            # Session selection requires flattened arrays. The additional indexed
            # copy qualification is scoped to that actual registered encoding.
            POSITIVES+=(indexed_read)
            NEGATIVES+=(indexed_read)
        fi
        for BINARY64 in 0 1; do
            for ENTRY in "${POSITIVES[@]}"; do
                PROFILE="array-copy-flat${FLATTEN}-binary$((32 + BINARY64 * 32))-${ENTRY}"
                verify "verify_array_copy_${ENTRY}" --proof-unwind 128 --proof-timeout 30s --proof-memory 1g \
                    --64 -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" "${ARRAY_FLAGS[@]}" --tuple-node-flattener --z3 --fp2bv
            done
            for ENTRY in "${NEGATIVES[@]}"; do
                RESULT=0
                "${ESBMC_COMMAND}" "${SOURCE_FILE}" "${ESBMC_ARGUMENTS[@]}" --64 --unwind 128 --timeout 30s --memlimit 1g \
                    -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" --function "verify_negative_array_copy_${ENTRY}" \
                    "${ARRAY_FLAGS[@]}" --tuple-node-flattener --z3 --fp2bv >"${LOG}" 2>&1 || RESULT=$?
                if ((RESULT != 1)) || ! grep -q 'Violated property:' "${LOG}" || ! grep -q "negative array copy ${ENTRY}" "${LOG}"; then
                    cat "${LOG}"
                    fail "array copy negative control ${ENTRY} did not fail at its intended assertion"
                fi
            done
            for ENTRY in source destination; do
                RESULT=0
                "${ESBMC_COMMAND}" "${SOURCE_FILE}" "${ESBMC_ARGUMENTS[@]}" --64 --unwind 128 --timeout 30s --memlimit 1g \
                    -D "FORMAL_ESKF_PROOF_BINARY64=${BINARY64}" --function "verify_invalid_copy_${ENTRY}" \
                    "${ARRAY_FLAGS[@]}" --tuple-node-flattener --z3 --fp2bv >"${LOG}" 2>&1 || RESULT=$?
                if ((RESULT != 1)) || ! grep -q 'Violated property:' "${LOG}" ||
                    ! grep -Eq 'out of bounds|memory segment' "${LOG}"; then
                    cat "${LOG}"
                    fail "invalid ${ENTRY} range escaped the memory-copy safety checks"
                fi
            done
        done
    done
    ((FAILED_CHECKS == 0)) || fail 'trivial record array copying is unsupported'
    RESULT=0
    "${ESBMC_COMMAND}" "${REPO_DIR}/tests/esbmc/array_copy_unsupported.cpp" "${ESBMC_ARGUMENTS[@]}" --64 \
        --function verify_nontrivial_array_copy --goto-functions-only >"${LOG}" 2>&1 || RESULT=$?
    if ((RESULT != 6)) || ! grep -q 'Nontrivial array-element construction is not supported' "${LOG}"; then
        cat "${LOG}"
        fail 'nontrivial construction was not rejected at its explicit conversion boundary'
    fi
    printf 'ESBMC array-copy checks: pass (34 positive; 34 negative; 8 invalid ranges; 1 unsupported boundary; 8 native profiles and 72 native negatives)\n'
)

check_comparison_regressions()
(
    select_esbmc
    check_esbmc_version
    local ENTRY RESULT LOG COMPILER OPTIMIZATION
    local WORK_DIR GCC_DIR
    local -a COMPILER_FLAGS
    WORK_DIR="$(mktemp -d)"
    trap 'rm -rf -- "${WORK_DIR}"' EXIT
    LOG="${WORK_DIR}/negative.log"
    SOURCE_FILE="${REPO_DIR}/tests/esbmc/comparison_checks.cpp"
    GCC_DIR="$(dirname -- "$(g++-11 -print-file-name=libstdc++.a)")"
    for COMPILER in g++-11 clang++-18; do
        COMPILER_FLAGS=()
        if [[ "${COMPILER}" == clang++-18 ]]; then
            COMPILER_FLAGS=("--gcc-install-dir=${GCC_DIR}")
        fi
        for OPTIMIZATION in -O0 -O2; do
            "${COMPILER}" "${COMPILER_FLAGS[@]}" -std=c++20 "${OPTIMIZATION}" -Wall -Wextra -Werror -DFORMAL_ESKF_NATIVE \
                "${SOURCE_FILE}" -o "${WORK_DIR}/native"
            "${WORK_DIR}/native"
        done
    done
    for ENTRY in flags nested temporary instances named; do
        PROFILE="comparison-${ENTRY}"
        verify "verify_comparison_${ENTRY}" --proof-unwind 10 --proof-timeout 30s --proof-memory 1g --z3
    done
    ((FAILED_CHECKS == 0)) || fail 'defaulted equality is unsupported; see the model qualification guide'
    for ENTRY in flags nested temporary; do
        RESULT=0
        "${ESBMC_COMMAND}" "${SOURCE_FILE}" "${ESBMC_ARGUMENTS[@]}" --unwind 10 --timeout 30s --memlimit 1g \
            --function "verify_negative_comparison_${ENTRY}" --z3 >"${LOG}" 2>&1 || RESULT=$?
        if ((RESULT != 1)) || ! grep -q 'Violated property:' "${LOG}" || ! grep -q "negative comparison ${ENTRY}" "${LOG}"; then
            cat "${LOG}"
            fail "comparison negative control ${ENTRY} did not fail at its intended assertion"
        fi
    done
    printf 'ESBMC comparison checks: pass (5 positive; 3 negative; 4 native compiler/profile runs)\n'
)

check_reference_regressions()
(
    select_esbmc
    check_esbmc_version
    local ENTRY RESULT LOG WORK_DIR COMPILER OPTIMIZATION GCC_DIR
    local COMPILER_FLAGS=()
    WORK_DIR="$(mktemp -d)"
    LOG="${WORK_DIR}/result.log"
    trap 'rm -rf -- "${WORK_DIR}"' EXIT
    SOURCE_FILE="${REPO_DIR}/tests/esbmc/reference_checks.cpp"
    GCC_DIR="$(dirname -- "$(g++-11 -print-file-name=libstdc++.a)")"
    for COMPILER in g++-11 clang++-18; do
        COMPILER_FLAGS=()
        if [[ "${COMPILER}" == clang++-18 ]]; then
            COMPILER_FLAGS=("--gcc-install-dir=${GCC_DIR}")
        fi
        for OPTIMIZATION in -O0 -O2; do
            "${COMPILER}" "${COMPILER_FLAGS[@]}" -std=c++20 "${OPTIMIZATION}" -Wall -Wextra -Werror -DFORMAL_ESKF_NATIVE \
                "${SOURCE_FILE}" -o "${WORK_DIR}/native"
            "${WORK_DIR}/native"
        done
    done
    for ENTRY in identity write pointer array function conditional loop branch argument constructor return nested_argument scalar scalar_argument scalar_return scalar_temporary choice_epoch choice_reassignment choice_guard choice_nested implicit_member implicit_const implicit_assignment implicit_constant implicit_nested implicit_epoch; do
        PROFILE="reference-${ENTRY}"
        verify "verify_reference_${ENTRY}" --proof-unwind 70 --proof-timeout 30s --proof-memory 1g --z3
    done
    ((FAILED_CHECKS == 0)) || fail 'reference semantics are unsupported; see the verification guide tool patch'
    for ENTRY in identity write calls conditional argument constructor return scalar scalar_argument scalar_return choice_epoch implicit_member implicit_assignment implicit_nested; do
        RESULT=0
        "${ESBMC_COMMAND}" "${SOURCE_FILE}" "${ESBMC_ARGUMENTS[@]}" --unwind 70 --timeout 30s --memlimit 1g \
            --function "verify_negative_${ENTRY}" --z3 >"${LOG}" 2>&1 || RESULT=$?
        if ((RESULT != 1)) || ! grep -q 'Violated property:' "${LOG}" || ! grep -q "negative ${ENTRY}" "${LOG}"; then
            cat "${LOG}"
            fail "reference negative control ${ENTRY} did not fail at its intended assertion"
        fi
    done
    RESULT=0
    "${ESBMC_COMMAND}" "${SOURCE_FILE}" "${ESBMC_ARGUMENTS[@]}" --unwind 70 --timeout 30s --memlimit 1g \
        --function verify_invalid_choice_bounds --z3 >"${LOG}" 2>&1 || RESULT=$?
    if ((RESULT != 1)) || ! grep -q 'Violated property:' "${LOG}" ||
        ! grep -A4 '^Violated property:' "${LOG}" | grep -q 'dereference failure: array bounds violated'; then
        cat "${LOG}"
        fail 'conditional pointer bounds control did not retain its safety check'
    fi
    printf 'ESBMC reference checks: pass (26 positive; 15 negative; 4 native compiler/profile runs)\n'
)

check_output_prediction_regressions()
(
    local SESSION="${1:-0}"
    select_esbmc
    check_esbmc_version
    # The mutations apply to an isolated production header. Fixed witnesses
    # check oracle sensitivity; the registered symbolic profiles remain required.
    python3 - "${REPO_DIR}" "${ESBMC_COMMAND}" "${SESSION}" <<'PYTHON'
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(sys.argv[1])
TOOL = sys.argv[2]
SESSION = sys.argv[3] == "1"
HEADER = Path("include/formal_eskf/runtime/session/output_predictor.hpp")
SOURCE = (ROOT / HEADER).read_text()
START = SOURCE.index("::predict(")
END = SOURCE.index("\ntemplate <", START)
BODY = SOURCE[START:END]
CASES = [
    ("success", 0, 0, None, None, None),
    ("failed-propagation", 0, 1, None, None, None),
    ("workspace", 1, 0, None, None, None),
    ("epoch", 0, 0, "interval.start_time_us != m_current.time_us", "interval.start_time_us == m_current.time_us",
     "Output prediction exact guard precedence"),
    ("early-publication", 0, 1, "auto const imu = interval.sample.mean_rates();",
     "m_current = candidate;\n    auto const imu = interval.sample.mean_rates();",
     "Output complete owner frame: m_current.p_n"),
    ("rate-operation", 0, 0, "imu.angular_rate_b + m_angular_rate_correction - m_gyro_bias",
     "imu.angular_rate_b + m_angular_rate_correction + m_gyro_bias",
     "Output rate addition follows successful history publication"),
    ("staging-write", 1, 0, "m_rebase.prepared = false;",
     "m_staged[63].time_us = interval.time_us;\n    m_rebase.prepared = false;",
     "Output selected workspace frame: time_us"),
]
with tempfile.TemporaryDirectory(prefix="formal-eskf-output-controls-") as DIRECTORY:
    WORK = Path(DIRECTORY)
    for BITS in ((1,) if SESSION else (0, 1)):
        for NAME, FRAME, FAILURE, OLD, NEW, EXPECTED in CASES:
            INCLUDES = []
            if OLD is not None:
                if BODY.count(OLD) != 1:
                    raise SystemExit(f"mutation binding changed: {NAME}")
                DESTINATION = WORK / NAME / HEADER
                DESTINATION.parent.mkdir(parents=True, exist_ok=True)
                DESTINATION.write_text(SOURCE[:START] + BODY.replace(OLD, NEW) + SOURCE[END:])
                INCLUDES = ["-I", str(WORK / NAME / "include")]
            COMMAND = [TOOL, str(ROOT / "tests/esbmc/output_prediction_checks.cpp"), *INCLUDES,
                       "--std", "c++20", "--64", "--assign-param-nondet", "--quiet", "--z3",
                       "--unwind", "70", "--timeout", "120s", "--memlimit", "4g",
                       "--function", "verify_output_prediction_witness",
                       "-I", str(ROOT / "formal/cpp/esbmc/include"), "-I", str(ROOT / "include"),
                       "-I", str(ROOT / "formal/cpp/esbmc"), "-D", "ESKF_CODEGEN=1",
                       "-D", f"FORMAL_ESKF_PROOF_BINARY64={BITS}",
                       "-D", "FORMAL_ESKF_PROOF_FRAME_FIRST=0", "-D", "FORMAL_ESKF_PROOF_FRAME_END=0",
                       "-D", "FORMAL_ESKF_PROOF_SLOT=63", "-D", f"FORMAL_ESKF_PROOF_WITNESS_FRAME={FRAME}",
                       "-D", f"FORMAL_ESKF_PROOF_WITNESS_FAILURE={FAILURE}"]
            if SESSION:
                COMMAND += ["-D", "FORMAL_ESKF_PROOF_SESSION_OUTPUT=1"]
            RESULT = subprocess.run(COMMAND, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
            if EXPECTED is None:
                OK = RESULT.returncode == 0 and "VERIFICATION SUCCESSFUL" in RESULT.stdout
            else:
                VIOLATION = RESULT.stdout.rsplit("Violated property:", 1)[-1]
                OK = (RESULT.returncode == 1 and "Violated property:" in RESULT.stdout
                      and "VERIFICATION FAILED" in VIOLATION and EXPECTED in VIOLATION)
            if not OK:
                print(RESULT.stdout, file=sys.stderr)
                raise SystemExit(f"output control failed: binary{32 + 32 * BITS} {NAME}")
            print(f"Output control: binary{32 + 32 * BITS} {NAME}: pass", flush=True)
print(f"ESBMC output controls: pass ({3 if SESSION else 6} positive; {4 if SESSION else 8} semantic negative controls)")
PYTHON
)

check_height_process_regressions()
(
    select_esbmc
    check_esbmc_version
    python3 - "${REPO_DIR}" "${ESBMC_COMMAND}" <<'PYTHON'
from pathlib import Path
import subprocess
import os
import sys
import tempfile

ROOT = Path(sys.argv[1])
TOOL = sys.argv[2]
CASES = [
    ('success', 0, None, None, None),
    ('late-limit-failure', 1, None, None, None),
    ('numerical-reset', 2, None, None, None),
    ('stale-receipt', 3, None, None, None),
    ('prior-bias', 0, 'prediction, sample.altitude, aid.bias.value, observation,',
     'prediction, sample.altitude, aid.bias.value + value_type{1}, observation,',
     'Height process: observation preparation receives PRIOR bias'),
    ('diagnostic-sign', 0, 'diagnostic.innovation = aid.fusion.innovation(0U);',
     'diagnostic.innovation = -aid.fusion.innovation(0U);',
     'Height frame: complete raw diagnostic events'),
    ('covariance-frame', 1, 'aid.fusion = measurement.fusion;',
     'aid.fusion = measurement.fusion; covariance(14, 7) = value_type{1};',
     'Height frame: every matrix coefficient'),
    ('reset-authority', 2, 'if (m_reference == Source::none)', 'if (m_reference != Source::none)',
     'Height frame: reference, warmup counter'),
    ('stale-startup', 3, 'if (barometer && !receipt_recent)', 'if (false)',
     'Height frame: bias value'),
]
with tempfile.TemporaryDirectory(prefix='formal-eskf-height-controls-') as DIRECTORY:
    WORK = Path(DIRECTORY)
    HEADER = WORK / 'base' / 'HeightAiding.hpp'
    subprocess.run([sys.executable, str(ROOT / 'formal/cpp/esbmc/height_source.py'),
                    str(HEADER.parent), '--library-only'], check=True)
    SOURCE = HEADER.read_text()
    START = SOURCE.index('void HeightAiding<Linalg, Geography>::process(')
    END = SOURCE.index('\ntemplate <', START)
    BODY = SOURCE[START:END]
    for BITS in (0, 1):
        for SENSOR in (0, 1):
            for NAME, WITNESS, BEFORE, AFTER, EXPECTED in CASES:
                if SENSOR == 1 and NAME == 'stale-receipt':
                    NAME = 'gnss-startup'
                if SENSOR == 1 and NAME == 'stale-startup':
                    NAME = 'gnss-initialization'
                    BEFORE = 'm_gnss_reference_initialized = true;'
                    AFTER = 'm_gnss_reference_initialized = false;'
                    EXPECTED = 'Height frame: reference initialization and precision'
                INPUT = HEADER
                if BEFORE is not None:
                    assert BODY.count(BEFORE) == 1, NAME
                    INPUT = WORK / (NAME + '.hpp')
                    INPUT.write_text(SOURCE[:START] + BODY.replace(BEFORE, AFTER) + SOURCE[END:])
                COMMAND = [TOOL, str(ROOT / 'tests/esbmc/height_process_checks.cpp'),
                           '--std', 'c++20', '--64', '--quiet', '--z3', '--unwind', '230',
                           '--timeout', '120s', '--memlimit', '4g', '--function', 'verify_height_process_witness',
                           '-I', str(ROOT / 'formal/cpp/esbmc/include'), '-I', str(ROOT / 'include'),
                           '-I', str(ROOT / 'formal/cpp/esbmc'), '-D', 'ESKF_CODEGEN=1',
                           '-D', 'FORMAL_ESKF_PROOF_STATE_SIZE=15', '-D', 'FORMAL_ESKF_PROOF_MEASUREMENT_SIZE=1',
                           '-D', 'FORMAL_ESKF_PROOF_HEIGHT_LIBRARY=1',
                           '-D', f'FORMAL_ESKF_PROOF_HEIGHT_HEADER="{INPUT}"',
                           '-D', f'FORMAL_ESKF_PROOF_HEIGHT_SOURCE={SENSOR}', '-D', f'FORMAL_ESKF_PROOF_BINARY64={BITS}', '-D', f'FORMAL_ESKF_PROOF_WITNESS={WITNESS}']
                RESULT = subprocess.run(COMMAND, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
                if EXPECTED is None:
                    OK = RESULT.returncode == 0 and 'VERIFICATION SUCCESSFUL' in RESULT.stdout
                else:
                    VIOLATION = RESULT.stdout.rsplit('Violated property:', 1)[-1]
                    OK = RESULT.returncode == 1 and 'Violated property:' in RESULT.stdout and 'VERIFICATION FAILED' in VIOLATION and EXPECTED in VIOLATION
                if not OK:
                    print(RESULT.stdout, file=sys.stderr)
                    sys.exit(f'height control failed: binary{32 + 32 * BITS} source{SENSOR} {NAME}')
                print(f'Height control: binary{32 + 32 * BITS} source{SENSOR} {NAME}: pass', flush=True)
    for BITS in (0, 1):
        for SENSOR in (0, 1):
            for WITNESS in range(4):
                for OPTIMIZATION in ('-O0', '-O2'):
                    COMMAND = [os.environ.get('CXX', 'c++'), '-std=c++20', OPTIMIZATION,
                               '-Wall', '-Wextra', '-Werror',
                               '-I', str(ROOT / 'include'), '-I', str(ROOT / 'formal/cpp/esbmc'),
                               '-DESKF_CODEGEN=1', '-DFORMAL_ESKF_PROOF_STATE_SIZE=15',
                               '-DFORMAL_ESKF_PROOF_MEASUREMENT_SIZE=1', '-DFORMAL_ESKF_TEST_NATIVE=1',
                               '-DFORMAL_ESKF_PROOF_HEIGHT_LIBRARY=1',
                               f'-DFORMAL_ESKF_PROOF_HEIGHT_HEADER="{HEADER}"',
                               f'-DFORMAL_ESKF_PROOF_HEIGHT_SOURCE={SENSOR}',
                               f'-DFORMAL_ESKF_PROOF_BINARY64={BITS}', f'-DFORMAL_ESKF_PROOF_WITNESS={WITNESS}',
                               str(ROOT / 'tests/esbmc/height_process_checks.cpp'), '-o', str(WORK / 'native')]
                    subprocess.run(COMMAND, check=True)
                    subprocess.run([str(WORK / 'native')], check=True)
print('ESBMC height controls: pass (16 positive; 20 semantic negative; 32 native witnesses)')
PYTHON
)

check_lambda_preflight()
{
    local PROBE_RESULT=0 ESBMC_COMMAND=lambda_probe
    # shellcheck disable=SC2317
    lambda_probe()
    {
        [[ "$1" == "${REPO_DIR}/tests/esbmc/lambda_checks.cpp" && "$*" == *"--function verify_lambda_identity --z3" ]] || return 2
        return "${PROBE_RESULT}"
    }
    check_lambda_support
    PROBE_RESULT=1
    if (check_lambda_support) >/dev/null 2>&1; then
        fail 'unsupported lambda identity passed the preflight'
    fi
    unset -f lambda_probe
}

check_lambda_regressions()
(
    select_esbmc
    check_esbmc_version
    local ENTRY RESULT LOG
    LOG="$(mktemp)"
    trap 'rm -f -- "${LOG}"' EXIT
    SOURCE_FILE="${REPO_DIR}/tests/esbmc/lambda_checks.cpp"
    for ENTRY in identity capture instances; do
        PROFILE="lambda-${ENTRY}"
        verify "verify_lambda_${ENTRY}" --proof-unwind 5 --proof-timeout 30s --proof-memory 1g --z3
    done
    ((FAILED_CHECKS == 0)) || fail 'template-local lambda semantics are unsupported'
    for ENTRY in identity capture instances; do
        RESULT=0
        "${ESBMC_COMMAND}" "${SOURCE_FILE}" "${ESBMC_ARGUMENTS[@]}" --unwind 5 --timeout 30s --memlimit 1g \
            --function "verify_negative_lambda_${ENTRY}" --z3 >"${LOG}" 2>&1 || RESULT=$?
        if ((RESULT != 1)) || ! grep -q 'Violated property:' "${LOG}" || ! grep -q "negative lambda ${ENTRY}" "${LOG}"; then
            cat "${LOG}"
            fail "lambda negative control ${ENTRY} did not fail at its intended assertion"
        fi
    done
    check_lambda_support
    printf 'ESBMC lambda checks: pass (3 positive; 3 negative controls)\n'
)

RUN_SOLVER=0
case "${1:-}" in
    '') ;;
    --solver) RUN_SOLVER=1 ; shift ;;
    --frames)
        (($# == 1)) || fail '--frames takes no other arguments'
        check_frame_regressions
        exit 0
        ;;
    --initialization)
        (($# == 1)) || fail '--initialization takes no other arguments'
        check_initialization_regressions
        exit 0
        ;;
    --bias-stability)
        (($# == 1)) || fail '--bias-stability takes no other arguments'
        python3 "${TEST_DIR}/session_bias_stability_proofs.py"
        exit 0
        ;;
    --session-handoff)
        (($# == 1)) || fail '--session-handoff takes no other arguments'
        python3 "${TEST_DIR}/session_handoff_proofs.py"
        exit 0
        ;;
    --session-origin-frames)
        (($# == 1)) || fail '--session-origin-frames takes no other arguments'
        python3 "${TEST_DIR}/origin_transaction_proofs.py" --frames
        exit 0
        ;;
    --session-origin)
        (($# == 1)) || fail '--session-origin takes no other arguments'
        python3 "${TEST_DIR}/origin_transaction_proofs.py"
        python3 "${TEST_DIR}/attachment_proofs.py"
        python3 "${TEST_DIR}/attachment_proofs.py" --partitions
        exit
        ;;
    --session-frames)
        (($# == 1)) || fail '--session-frames takes no other arguments'
        python3 "${TEST_DIR}/navigation_frame_proofs.py"
        exit 0
        ;;
    --session-geography)
        (($# == 1)) || fail '--session-geography takes no other arguments'
        python3 "${TEST_DIR}/geographic_leaf_proofs.py"
        exit 0
        ;;
    --output-rebase)
        (($# == 1)) || fail '--output-rebase takes no other arguments'
        python3 "${TEST_DIR}/output_rebase_proofs.py"
        exit 0
        ;;
    --session-coordinate)
        (($# == 1)) || fail '--session-coordinate takes no other arguments'
        python3 "${TEST_DIR}/coordinate_proofs.py"
        exit 0
        ;;
    --session-feedback)
        (($# == 1)) || fail '--session-feedback takes no other arguments'
        python3 "${TEST_DIR}/session_feedback_proofs.py"
        python3 "${TEST_DIR}/session_guard_proofs.py"
        python3 "${TEST_DIR}/session_guard_apply_proofs.py"
        exit ;;
    --magnetic-producers)
        (($# == 1)) || fail '--magnetic-producers takes no other arguments'
        python3 "${TEST_DIR}/magnetic_producer_proofs.py"
        exit ;;
    --gravity-producers)
        (($# == 1)) || fail '--gravity-producers takes no other arguments'
        python3 "${REPO_DIR}/tests/tools/gravity_producer_proofs.py"
        exit ;;
    --aiding-producers)
        (($# == 1)) || fail '--aiding-producers takes no other arguments'
        python3 "${TEST_DIR}/aiding_producer_proofs.py"
        exit 0 ;;
    --session-prediction)
        (($# == 1)) || fail '--session-prediction takes no other arguments'
        python3 "${TEST_DIR}/session_prediction_proofs.py"
        exit 0
        ;;
    --session-selection)
        (($# == 1)) || fail '--session-selection takes no other arguments'
        python3 "${TEST_DIR}/session_selection_proofs.py"
        exit 0
        ;;
    --session-reporting)
        (($# == 1)) || fail '--session-reporting takes no other arguments'
        python3 "${TEST_DIR}/session_reporting_proofs.py"
        exit 0
        ;;
    --session-control)
        (($# == 1)) || fail '--session-control takes no other arguments'
        python3 "${TEST_DIR}/session_control_proofs.py"
        exit 0
        ;;
    --session-construction)
        (($# == 1)) || fail '--session-construction takes no other arguments'
        python3 "${TEST_DIR}/session_construction_proofs.py"
        exit 0
        ;;
    --session-startup)
        (($# == 1)) || fail '--session-startup takes no other arguments'
        python3 "${TEST_DIR}/session_startup_proofs.py"
        python3 "${TEST_DIR}/session_prior_proofs.py"
        python3 "${TEST_DIR}/session_navigation_proofs.py"
        python3 "${TEST_DIR}/session_tilt_proofs.py"
        exit 0
        ;;
    --session-admission)
        (($# == 1)) || fail '--session-admission takes no other arguments'
        python3 "${TEST_DIR}/session_admission_proofs.py"
        exit 0
        ;;
    --session-height)
        (($# == 1)) || fail '--session-height takes no other arguments'
        python3 "${TEST_DIR}/session_height_producers.py"
        exit 0 ;;
    --correction-producers)
        (($# == 1)) || fail '--correction-producers takes no other arguments'
        PYTHONDONTWRITEBYTECODE=1 python3 "${TEST_DIR}/correction_proofs.py"
        exit 0
        ;;
    --session-noise)
        (($# == 1)) || fail '--session-noise takes no other arguments'
        python3 "${TEST_DIR}/session_noise_proofs.py"
        exit 0
        ;;
    --session-height-process)
        (($# == 1)) || fail '--session-height-process takes no other arguments'
        python3 "${TEST_DIR}/session_height_process_proofs.py"
        python3 "${TEST_DIR}/session_height_helper_proofs.py"
        python3 "${TEST_DIR}/session_height_recovery_proofs.py"
        exit 0 ;;
    --session-height-update)
        (($# == 1)) || fail '--session-height-update takes no other arguments'
        python3 "${REPO_DIR}/tests/tools/session_height_update_proofs.py"
        exit
        ;;
    --session-numerical)
        (($# == 1)) || fail '--session-numerical takes no other arguments'
        python3 "${REPO_DIR}/tests/tools/session_numerical_proofs.py"
        exit
        ;;
    --session-aiding)
        (($# == 1)) || fail '--session-aiding takes no other arguments'
        python3 "${TEST_DIR}/session_aiding_proofs.py"
        exit 0 ;;
    --session-navigation)
        (($# == 1)) || fail '--session-navigation takes no other arguments'
        python3 "${TEST_DIR}/session_navigation_producers.py"
        exit 0
        ;;
    --solve-producers)
        (($# == 1)) || fail '--solve-producers takes no other arguments'
        PYTHONDONTWRITEBYTECODE=1 python3 "${TEST_DIR}/solve_proofs.py"
        exit 0
        ;;
    --session-seed)
        (($# == 1)) || fail '--session-seed takes no other arguments'
        python3 "${TEST_DIR}/session_seed_proofs.py"
        exit 0
        ;;
    --startup)
        (($# == 1)) || fail '--startup takes no other arguments'
        select_esbmc
        check_esbmc_version
        check_reference_support
        check_frame_support
        check_initialization_support
        check_lambda_support
        FORMAL_ESKF_ESBMC="${ESBMC_COMMAND}" python3 "${TEST_DIR}/startup_proofs.py"
        exit 0
        ;;
    --codegen)
        (($# == 1)) || fail '--codegen takes no other arguments'
        check_pcov_generated_regressions
        check_generated_routing_regressions
        exit 0
        ;;
    --output-feedback|--output-reset)
        (($# == 1)) || fail "${1} takes no other arguments"
        python3 "${TEST_DIR}/output_proofs.py" "${1#--output-}"
        exit 0
        ;;
    --imu-history)
        (($# == 1)) || fail "--imu-history takes no other arguments"
        python3 "${TEST_DIR}/imu_history_proofs.py"
        exit 0
        ;;
    --session-output-prediction)
        (($# == 1)) || fail '--session-output-prediction takes no other arguments'
        check_output_prediction_regressions 1
        exit 0
        ;;
    --session-output-feedback)
        (($# == 1)) || fail '--session-output-feedback takes no other arguments'
        python3 "${TEST_DIR}/output_proofs.py" feedback --session
        exit 0
        ;;
    --output-prediction)
        (($# == 1)) || fail '--output-prediction takes no other arguments'
        check_output_prediction_regressions
        exit 0
        ;;
    --height-process)
        (($# == 1)) || fail '--height-process takes no other arguments'
        check_height_process_regressions
        exit 0
        ;;
    --lambdas)
        (($# == 1)) || fail '--lambdas takes no other arguments'
        check_lambda_regressions
        exit 0
        ;;
    --temporaries)
        (($# == 1)) || fail '--temporaries takes no other arguments'
        check_temporary_regressions
        exit 0
        ;;
    --array-copies)
        (($# == 1)) || fail '--array-copies takes no other arguments'
        check_array_copy_regressions
        exit 0
        ;;
    --comparisons)
        (($# == 1)) || fail '--comparisons takes no other arguments'
        check_comparison_regressions
        exit 0
        ;;
    --references)
        (($# == 1)) || fail '--references takes no other arguments'
        check_reference_regressions
        exit 0
        ;;
    --help|-h)
        printf 'Usage: %s [--solver|--references|--temporaries|--comparisons|--array-copies|--frames|--initialization|--lambdas|--output-prediction|--output-feedback|--session-output-prediction|--session-output-feedback|--output-reset|--codegen|--height-process|--startup|--session-seed|--solve-producers|--correction-producers|--session-height-process|--session-navigation|--session-numerical|--session-height-update|--session-noise|--session-aiding|--session-height|--session-admission|--session-startup|--session-control|--session-construction|--session-reporting|--session-selection|--session-prediction|--session-handoff|--session-feedback|--session-coordinate|--session-origin|--session-origin-frames|--session-frames|--session-geography|--output-rebase|--magnetic-producers|--gravity-producers|--aiding-producers|--imu-history|--bias-stability]\n' "${0##*/}"
        printf 'Check the profile inventory; --solver also runs a real ESBMC negative regression.\n'
        printf '%s\n' '--temporaries qualifies decayed pointer temporaries with native, positive and negative controls.'
        printf '%s\n' '--array-copies qualifies trivial record-array copy/move/return and fail-closed unsupported construction.'
        printf '%s\n' '--comparisons qualifies defaulted member equality with native, positive and negative controls.'
        printf '%s\n' '--frames runs only IEEE representation and bit-cast tool qualification cases.'
        printf '%s\n' '--bias-stability checks monitor, session and library native/mutation controls, not ESBMC.'
        printf '%s\n' '--session-reporting checks diagnostic native witnesses and semantic mutations; it does not run ESBMC.'
        printf '%s\n' '--imu-history checks current history native witnesses and semantic mutations, not ESBMC.'
        printf '%s\n' '--session-handoff checks actual IMU selection/routing and semantic mutations, not ESBMC.'
        printf '%s\n' '--session-selection and --session-prediction check native witnesses and semantic mutations, not ESBMC.'
        printf '%s\n' '--session-construction checks native cold-state/dependency witnesses and semantic mutations; it does not run ESBMC.'
        printf '%s\n' '--session-startup checks native caller/rate/model witnesses and semantic mutations; it does not run ESBMC.'
        printf '%s\n' '--session-admission checks native admission/reset witnesses and semantic mutations; it does not run ESBMC.'
        printf '%s\n' '--session-seed checks native seed witnesses and production semantic mutations; it does not run ESBMC.'
        printf '%s\n' '--solve-producers checks legacy/session Cholesky native witnesses and named mutations; it does not run ESBMC.'
        printf '%s\n' '--correction-producers checks actual coupled correction witnesses and output corruption controls; it does not run ESBMC.'
        printf '%s\n' '--startup checks native/solver witnesses and semantic mutations of startup owners.'
        printf '%s\n' '--output-feedback and --output-reset check native source correspondence and semantic mutations, not ESBMC.'
        printf '%s\n' '--codegen runs real ESBMC negative controls for generated kernel wiring, mirroring and publication.'
        printf '%s\n' '--output-prediction checks positive witnesses and production semantic mutations.'
        printf '%s\n' '--lambdas checks template-local closure identity with positive and negative controls.'
        printf '%s\n' '--references runs only the reference-address tool qualification cases.'
        printf '%s\n' '--initialization compares aggregate initialization with native C/C++ and checks tool regressions.'
        exit 0
        ;;
    *) fail "unknown argument: $1" ;;
esac
(($# == 0)) || fail 'too many arguments'
check_property_results
check_plan
check_session_origin_arguments
check_session_frames_arguments
check_session_geography_arguments
check_output_rebase_arguments
check_session_coordinate_arguments
check_session_feedback_arguments
check_session_construction_arguments
check_matrix_initialization_unwind
check_innovation_loop_unwind
check_session_resource_arguments
check_session_control_arguments
check_session_selection_arguments
check_bias_stability_arguments
check_session_handoff_arguments
check_session_prediction_arguments
check_session_reporting_arguments
check_session_startup_arguments
check_session_admission_arguments
check_session_seed_arguments
check_startup_arguments
check_bias_reset_arguments
check_geodesy_arguments
check_codegen_arguments
check_ring_buffer_arguments
check_magnetic_runtime_arguments
check_accelerometer_arguments
check_height_arguments
check_height_owner_arguments
check_height_correction_arguments
check_height_source_boundary
check_module_callers_arguments
PYTHONDONTWRITEBYTECODE=1 python3 "${REPO_DIR}/tests/tools/test_module_callers.py" --offline
check_module_flow_arguments
check_module_source_boundary
check_delayed_input_arguments
check_delayed_views_arguments
check_delayed_seed_arguments
check_delayed_storage_arguments
check_delayed_history_arguments
check_delayed_observations_arguments
check_delayed_output_arguments
check_delayed_output_arguments 1
check_output_step_extraction
check_ring_step_extraction
check_selection_step_extraction
python3 "${TEST_DIR}/session_prediction_proofs.py" --source-binding
python3 "${TEST_DIR}/continuity_proofs.py" --source-binding
python3 "${TEST_DIR}/attachment_proofs.py" --source-binding
check_navigation_recovery_arguments
check_navigation_reset_arguments
check_gnss_lifecycle_arguments
check_gnss_quality_arguments
check_imu_prediction_arguments
check_imu_inhibition_arguments
check_vertical_health_arguments
check_imu_policies_arguments
check_fusion_arguments
check_magnetic_arguments
check_bias_arguments
check_innovation_arguments
check_prediction_rejection_arguments
check_jacobian_arguments
check_reset_arguments
check_pcov_arguments
check_pcov_generated_arguments
check_generated_arguments
check_step_arguments
check_solve_arguments
check_session_solve_arguments
check_session_correction_arguments
check_session_numerical_arguments
check_session_height_update_arguments
check_session_noise_arguments
check_session_aiding_arguments
check_session_height_arguments
check_session_navigation_arguments
check_session_height_process_arguments
check_correction_arguments
check_step_correction_arguments
check_linalg_arguments
check_origin_rebase_arguments
check_frame_helpers_arguments
check_barometric_arguments
check_height_datum_arguments
check_power_arguments
check_scalar_arguments
check_observations_arguments
check_aggregate_encoding
check_sqrt_dependency_arguments
check_solver_argument_guard
check_reference_preflight
check_comparison_preflight
check_array_copy_preflight
check_prediction_storage_preflight
check_temporary_preflight
check_frame_preflight
check_initialization_preflight
check_lambda_preflight
printf 'ESBMC inventory tests: pass (10075 profiles; 678 entry points; all shards)\n'
if ((RUN_SOLVER)); then
    check_runtime_input_regressions
    check_ring_buffer_regressions
    check_mode_constants
    check_rotation_contract_guards
    check_normalization_contract_guards
    check_maps_contract_guards
    check_noise_contract_guard
    check_injection_contract_guards
    check_jacobian_solver
    check_jacobian_contract_guards
    check_reset_contract_guards
    check_reset_regressions
    check_pcov_contract_guards
    check_pcov_regressions
    check_pcov_generated_regressions
    check_generated_routing_regressions
    check_step_contract_guards
    check_step_regressions
    check_step_correction_contract_guards
    check_step_correction_regressions
    check_solve_contract_guards
    check_solve_regressions
    check_correction_contract_guards
    check_correction_regressions
    check_linalg_contract_guards
    check_scalar_contract_guards
    check_observation_contract_guards
    check_observation_regressions
fi
