#!/usr/bin/env python3
"""Native witnesses and semantic controls for session IMU admission proofs."""

from pathlib import Path
import tempfile

from session_seed_proofs import compile_witness, invoke, REPO_DIR

SESSION = 'include/formal_eskf/runtime/session/ins_session_steps.hpp'
VERTICAL = 'include/formal_eskf/runtime/sensors/imu/vertical_acceleration_health.hpp'
CASES = [[], ['-DFORMAL_ESKF_TEST_FRAME=1'], ['-DFORMAL_ESKF_TEST_VERTICAL_RESET=1']]
MUTATIONS = [
    ('age-boundary', SESSION, [],
     'arrival_us - sample.time_us > m_settings.output.maximum_age_us',
     'arrival_us - sample.time_us >= m_settings.output.maximum_age_us',
     'Startup admission uses increasing fresh time'),
    ('bias-permissions', SESSION, [],
     '        m_bias_learning_result = {};\n        reset_imu_observations();',
     '        reset_imu_observations();',
     'Rejected startup input clears stale bias permissions'),
    ('gravity-history', SESSION, [],
     '    m_gravity.reset_samples();\n    m_average_imu_interval',
     '    m_average_imu_interval',
     'Rejected startup input discards pending gravity history'),
    ('main-frame', SESSION, ['-DFORMAL_ESKF_TEST_FRAME=1'],
     '        m_bias_learning_result = {};\n        reset_imu_observations();',
     '        m_covariance(14, 14) = 0;\n        m_bias_learning_result = {};\n        reset_imu_observations();',
     'Admission preserves every main estimate coefficient'),
    ('startup-frame', SESSION, ['-DFORMAL_ESKF_TEST_FRAME=1'],
     '        m_bias_learning_result = {};\n        reset_imu_observations();',
     '        m_startup.reset();\n        m_bias_learning_result = {};\n        reset_imu_observations();',
     'Startup read-only operation preserves'),
    ('vertical-clock', VERTICAL, ['-DFORMAL_ESKF_TEST_VERTICAL_RESET=1'],
     'void reset() { m_state = {}; }',
     'void reset() { auto time = m_state.last_update_time_us; m_state = {}; m_state.last_update_time_us = time; }',
     'Vertical reset clears every qualification flag and clock'),
]


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-session-admission-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPTIMIZATION in ('-O0', '-O2'):
                for INDEX, DEFINES in enumerate(CASES):
                    NAME = f'{COMPILER}-{OPTIMIZATION[1:]}-{INDEX}'
                    BINARY = compile_witness(COMPILER, OPTIMIZATION, 'admission', DEFINES, WORK, NAME)
                    CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 15)
                    if CODE:
                        raise RuntimeError(f'native control failed: {NAME}\n{TEXT}')
        print(f'Session admission native controls: pass ({4 * len(CASES)} compiler/profile runs)', flush=True)

        for NAME, HEADER, DEFINES, BEFORE, AFTER, PROPERTY in MUTATIONS:
            ORIGINAL = (REPO_DIR / HEADER).read_text()
            if ORIGINAL.count(BEFORE) != 1:
                raise RuntimeError(f'mutation no longer uniquely binds production: {NAME}')
            OVERLAY = WORK / NAME
            TARGET = OVERLAY / HEADER
            TARGET.parent.mkdir(parents=True)
            TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
            BINARY = compile_witness('g++-11', '-O2', 'admission', DEFINES, WORK, NAME, OVERLAY)
            CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 15)
            if CODE == 0 or PROPERTY not in TEXT:
                raise RuntimeError(f'mutation did not fail its intended assertion: {NAME}\n{TEXT}')
            print(f'Session admission semantic control: detected {NAME}', flush=True)
        print(f'Session admission semantic controls: pass ({len(MUTATIONS)} mutations)', flush=True)


if __name__ == '__main__':
    main()
