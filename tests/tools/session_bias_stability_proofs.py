#!/usr/bin/env python3
"""Native source and semantic controls for bias qualification and session wiring."""

import shutil
import tempfile
from pathlib import Path

from session_seed_proofs import REPO_DIR, compile_witness, invoke

MONITOR = 'include/formal_eskf/runtime/sensors/imu/bias_stability.hpp'
STEPS = 'include/formal_eskf/runtime/session/ins_session_steps.hpp'
CASES = [('bias_monitor', [f'-DFORMAL_ESKF_PROOF_BINARY64={SCALAR}',
                           f'-DFORMAL_ESKF_PROOF_BIAS_NORM_CONTRACT={SUMMARY}'])
         for SCALAR in (0, 1) for SUMMARY in (0, 1)]
CASES += [('bias_stability', []), ('bias_handoff', [])]
CASES += [('fusion_protocol', [f'-DESKF_ZUPT={ENABLED}']) for ENABLED in (0, 1)]
MUTATIONS = [
    ('duplicate-epoch', MONITOR, 'bias_monitor',
     'estimate_us <= m_state.estimate_us', 'estimate_us < m_state.estimate_us',
     'Bias qualification rejects stale epochs'),
    ('takeoff-clear', MONITOR, 'bias_monitor',
     'if (conditions.takeoff)', 'if (false && conditions.takeoff)',
     'Bias distance uses the post-takeoff anchor'),
    ('held-time', MONITOR, 'bias_monitor',
     'if (conditions.held ||', 'if (false ||',
     'Bias qualification counts only uninterrupted eligible time'),
    ('missing-health', MONITOR, 'bias_monitor',
     'conditions.enabled && conditions.tilt_aligned && conditions.health_available &&',
     'conditions.enabled && conditions.tilt_aligned &&',
     'Bias anchor changes only'),
    ('stable-equality', MONITOR, 'bias_monitor',
     'm_state.stable = m_state.eligible_us > stable_duration_us;',
     'm_state.stable = m_state.eligible_us >= stable_duration_us;',
     'Bias qualification counts only uninterrupted eligible time'),
    ('band-equality', MONITOR, 'bias_monitor',
     'if (distance > band)', 'if (distance >= band)',
     'Bias qualification counts only uninterrupted eligible time'),
    ('duration-wrap', MONITOR, 'bias_monitor',
     'm_state.eligible_us += std::min(elapsed, remaining);',
     'm_state.eligible_us += elapsed; (void)remaining;',
     'Bias qualification counts only uninterrupted eligible time'),
    ('pause-duration', MONITOR, 'bias_monitor',
     '        m_state.last_eligible_us = 0;\n        m_state.learning = false;',
     '        m_state.eligible_us = 0;\n        m_state.last_eligible_us = 0;\n        m_state.learning = false;',
     'Bias qualification counts only uninterrupted eligible time'),
    ('accel-diagonal', STEPS, 'bias_stability',
     'accel_variance(axis) = m_covariance(9 + axis, 9 + axis);',
     'accel_variance(axis) = m_covariance(12 + axis, 12 + axis);',
     'Each monitor receives its three matching diagonal variances'),
    ('evaluation-clock', STEPS, 'bias_stability',
     'auto const evaluation_us = m_imu_history.latest_time_us();',
     'auto const evaluation_us = m_completed_fusion_us;',
     'Bias monitor receives its actual estimate'),
    ('completion-reuse', STEPS, 'bias_stability',
     '    m_bias_stability_completion = m_completed_fusion_us;\n    m_bias_stability_hold = false;',
     '    m_bias_stability_hold = false;',
     'Session evaluates each bias monitor at most once'),
    ('gyro-enable', STEPS, 'bias_stability',
     'conditions.enabled = parameters.gyroscope_enabled;',
     'conditions.enabled = parameters.accelerometer_enabled;',
     'Session forwards the shared health mask'),
    ('unknown-land', STEPS, 'bias_stability',
     '    if (m_imu_context.land.known)\n    {\n        bool const in_air',
     '    if (true)\n    {\n        bool const in_air',
     'Session forwards the shared health mask'),
    ('hold-consumption', STEPS, 'bias_stability',
     '    m_bias_stability_completion = m_completed_fusion_us;\n    m_bias_stability_hold = false;',
     '    m_bias_stability_completion = m_completed_fusion_us;',
     'Session consumes hold evidence'),
    ('gyro-identity', STEPS, 'bias_handoff',
     'm_imu_source_changes.gyroscope_time_us = sample.time_us;\n'
     '        m_gyroscope_stability.reset(sample.source.gyroscope_id, sample.source.gyroscope_calibration);',
     'm_imu_source_changes.gyroscope_time_us = sample.time_us;\n'
     '        m_gyroscope_stability.reset(sample.source.accelerometer_id, sample.source.accelerometer_calibration);',
     'Only an admitted gyroscope handoff clears'),
    ('handoff-watermark', STEPS, 'bias_handoff',
     '        m_bias_stability_completion = m_completed_fusion_us;\n        m_zero_velocity.break_rest();',
     '        m_zero_velocity.break_rest();',
     'Source handoff consumes the old completion'),
    ('handoff-rest', STEPS, 'bias_handoff',
     '        m_bias_stability_completion = m_completed_fusion_us;\n        m_zero_velocity.break_rest();',
     '        m_bias_stability_completion = m_completed_fusion_us;',
     'Source handoff consumes the old completion'),
    ('completion-duration', MONITOR, 'fusion_protocol',
     '        m_state.last_eligible_us = 0;\n        m_state.learning = false;',
     '        m_state.eligible_us = 0;\n        m_state.last_eligible_us = 0;\n        m_state.learning = false;',
     'Skipped bias monitoring retains anchors'),
]


def model_controls(WORK):
    SOURCE = (REPO_DIR / 'formal/cpp/esbmc/bias_stability.cpp').read_text()
    FIXTURE = (REPO_DIR / 'tests/esbmc/session_bias_monitor_checks.cpp').read_text()
    CASES = (
        ('minimum-tie', 'if (*next < result)', 'if (*next <= result)',
         'Bias extrema retain first ties'),
        ('maximum-order', 'if (result < *next)', 'if (*next < result)',
         'Bias extrema retain first ties'),
        ('permission-failure', 'if (!predicate(*first))', 'if (false && !predicate(*first))',
         'Bias permission traversal accepts empty/all-true'),
    )
    for NAME, BEFORE, AFTER, PROPERTY in CASES:
        if SOURCE.count(BEFORE) != 1:
            raise RuntimeError(f'Nonunique library model mutation: {NAME}')
        MODEL = WORK / f'{NAME}.cpp'
        MODEL.write_text(SOURCE.replace(BEFORE, AFTER))
        CONTROL = WORK / f'{NAME}-fixture.cpp'
        CONTROL.write_text(FIXTURE.replace(
            '#include "../../formal/cpp/esbmc/bias_stability.cpp"', f'#include "{MODEL}"'))
        for SCALAR in (0, 1):
            BINARY = WORK / f'{NAME}-{SCALAR}.bin'
            COMMAND = ['g++-11', '-std=c++20', '-O2', '-Wall', '-Wextra', '-Werror',
                       '-DFORMAL_ESKF_TEST_NATIVE=1', f'-DFORMAL_ESKF_PROOF_BINARY64={SCALAR}',
                       '-DESKF_CODEGEN=1', '-I', str(REPO_DIR / 'formal/cpp/esbmc'),
                       '-I', str(REPO_DIR / 'include'), str(CONTROL), '-o', str(BINARY)]
            CODE, TEXT = invoke(COMMAND, WORK / f'{NAME}-{SCALAR}.build.log', 90)
            if CODE:
                raise RuntimeError(f'Library model control compile failed: {NAME}: {TEXT}')
            CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}-{SCALAR}.run.log', 90)
            if CODE == 0 or PROPERTY not in TEXT:
                raise RuntimeError(f'Library model control missed {NAME}: {TEXT}')
    print('Bias library semantic controls: pass (6 mutations)', flush=True)



def norm_controls(WORK):
    ANCHOR = 'value_type const result = scalar_math_type::sqrt(squared_norm(vector));'
    CASES = (
        ('norm-argument', 'value_type const result = scalar_math_type::sqrt(value_type{0});'),
        ('norm-return', 'value_type const result = scalar_math_type::sqrt(squared_norm(vector)) + value_type{1};'),
    )
    FIXTURE = (REPO_DIR / 'tests/esbmc/session_bias_monitor_checks.cpp').read_text()
    for NAME, REPLACEMENT in CASES:
        PROOFS = WORK / NAME
        shutil.copytree(REPO_DIR / 'formal/cpp/esbmc', PROOFS,
                        ignore=shutil.ignore_patterns('__pycache__'))
        HEADER = PROOFS / 'support.hpp'
        ORIGINAL = HEADER.read_text()
        if ORIGINAL.count(ANCHOR) != 1:
            raise RuntimeError(f'Nonunique norm producer mutation: {NAME}')
        HEADER.write_text(ORIGINAL.replace(ANCHOR, REPLACEMENT))
        CONTROL = WORK / f'{NAME}-fixture.cpp'
        CONTROL.write_text(FIXTURE.replace(
            '#include "../../formal/cpp/esbmc/bias_stability.cpp"',
            f'#include "{PROOFS / "bias_stability.cpp"}"'))
        for SCALAR in (0, 1):
            BINARY = WORK / f'{NAME}-{SCALAR}.bin'
            COMMAND = ['g++-11', '-std=c++20', '-O2', '-Wall', '-Wextra', '-Werror',
                       '-DFORMAL_ESKF_TEST_NATIVE=1', f'-DFORMAL_ESKF_PROOF_BINARY64={SCALAR}',
                       '-DESKF_CODEGEN=1', '-I', str(REPO_DIR / 'include'),
                       str(CONTROL), '-o', str(BINARY)]
            CODE, TEXT = invoke(COMMAND, WORK / f'{NAME}-{SCALAR}.build.log', 90)
            if CODE:
                raise RuntimeError(f'Norm producer control compile failed: {NAME}: {TEXT}')
            CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}-{SCALAR}.run.log', 90)
            if CODE == 0 or 'Bias norm producer forwards the exact ordered squared norm' not in TEXT:
                raise RuntimeError(f'Norm producer control missed {NAME}: {TEXT}')
    print('Bias norm producer controls: pass (4 mutations)', flush=True)


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-bias-stability-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPTIMIZATION in ('-O0', '-O2'):
                for INDEX, (KIND, DEFINES) in enumerate(CASES):
                    NAME = f'{COMPILER}-{OPTIMIZATION[1:]}-{INDEX}'
                    BINARY = compile_witness(COMPILER, OPTIMIZATION, KIND, DEFINES, WORK, NAME)
                    CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 90)
                    if CODE:
                        raise RuntimeError(f'{NAME}: {TEXT}')
        print(f'Bias stability native controls: pass ({4 * len(CASES)} compiler/profile runs)', flush=True)

        for NAME, HEADER, KIND, BEFORE, AFTER, PROPERTY in MUTATIONS:
            ORIGINAL = (REPO_DIR / HEADER).read_text()
            if ORIGINAL.count(BEFORE) != 1:
                raise RuntimeError(f'Nonunique mutation anchor: {NAME}')
            OVERLAY = WORK / NAME
            TARGET = OVERLAY / HEADER
            TARGET.parent.mkdir(parents=True)
            TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
            BINARY = compile_witness('g++-11', '-O2', KIND, [], WORK, NAME, OVERLAY)
            CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 90)
            if CODE == 0 or PROPERTY not in TEXT:
                raise RuntimeError(f'{NAME} did not reach its intended assertion: {TEXT}')
            print(f'Bias stability semantic control: detected {NAME}', flush=True)
        print(f'Bias stability semantic controls: pass ({len(MUTATIONS)} mutations)', flush=True)
        # Repeat the caller mutations against the summarized norm boundary.
        for NAME, HEADER, KIND, BEFORE, AFTER, PROPERTY in MUTATIONS:
            if KIND != 'bias_monitor':
                continue
            OVERLAY = WORK / NAME
            BINARY = compile_witness('g++-11', '-O2', KIND,
                                     ['-DFORMAL_ESKF_PROOF_BIAS_NORM_CONTRACT=1'],
                                     WORK, NAME + '-summary', OVERLAY)
            CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}-summary.run.log', 90)
            if CODE == 0 or PROPERTY not in TEXT:
                raise RuntimeError(f'{NAME} summary missed its intended assertion: {TEXT}')
        print('Bias summarized-caller controls: pass (8 mutations)', flush=True)
        model_controls(WORK)
        norm_controls(WORK)


if __name__ == '__main__':
    main()
