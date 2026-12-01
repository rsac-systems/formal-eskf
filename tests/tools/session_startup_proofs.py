#!/usr/bin/env python3
"""Native and semantic controls for ordinary startup routing and admission models."""

from pathlib import Path
import tempfile

from session_seed_proofs import compile_witness, invoke, REPO_DIR

SESSION = 'include/formal_eskf/runtime/session/ins_session_steps.hpp'
CASES = [('startup', []), ('startup', ['-DFORMAL_ESKF_TEST_ADMISSION_CONTRACT=1']),
         ('startup', ['-DFORMAL_ESKF_TEST_ADMISSION_CONTRACT=1', '-DFORMAL_ESKF_TEST_FRAME=1']),
         ('rates', [])]
MUTATIONS = [
    ('cold-running-branch', '    if (m_initialized)\n    {\n        if (!admit_imu',
     '    if (!m_initialized)\n    {\n        if (!admit_imu',
     'An uninitialized startup event cannot enter'),
    ('startup-source-reset', '        m_startup.reset();\n        m_filtered_imu_source = sample.source;',
     '        m_filtered_imu_source = sample.source;',
     'A changed startup source discards prior collection'),
    ('independent-periods',
     'm_startup.update(imu, sample.angular_interval_s(), sample.acceleration_interval_s())',
     'm_startup.update(imu, sample.angular_interval_s(), sample.angular_interval_s())',
     'Ordinary startup forwards both independent periods'),
    ('premature-covariance', '    if (!m_startup.update(imu,',
     '    m_covariance(14, 14) = 0;\n    if (!m_startup.update(imu,',
     'Ordinary startup publishes no covariance'),
    ('missing-handoff', '    (void)seed(seed_state, seed_covariance, sample, arrival_us);',
     '    (void)arrival_us;', 'Ordinary startup performs collection'),
    ('numerical-failure-bypass', '    if (!check(m_startup.seed(seed_state, seed_covariance)))',
     '    if (!check(m_startup.seed(seed_state, seed_covariance)) && false)',
     'Ordinary startup hands the exact complete numerical seed'),
    ('context-epoch',
     '    if (!m_startup.update(imu,',
     '    ++m_imu_context.time_us;\n    if (!m_startup.update(imu,',
     'Startup collection binds the complete source identity'),
]

RATE_MUTATIONS = [
    ('rate-period', '    auto const accel_dt = acceleration_interval_s();',
     '    auto const accel_dt = angular_interval_s();', 'Session mean force uses each velocity coefficient'),
    ('rate-axis', 'delta_angle_b(2) / dt', 'delta_angle_b(1) / dt',
     'Session mean angular rates use each angle coefficient'),
]


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-session-startup-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPTIMIZATION in ('-O0', '-O2'):
                for INDEX, (KIND, DEFINES) in enumerate(CASES):
                    NAME = f'{COMPILER}-{OPTIMIZATION[1:]}-{INDEX}'
                    BINARY = compile_witness(COMPILER, OPTIMIZATION, KIND, DEFINES, WORK, NAME)
                    CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 15)
                    if CODE:
                        raise RuntimeError(f'native control failed: {NAME}\n{TEXT}')
        print(f'Session startup native controls: pass ({4 * len(CASES)} compiler/profile runs)', flush=True)

        ENTRIES = [(SESSION, 'startup', M) for M in MUTATIONS]
        ENTRIES += [('include/formal_eskf/runtime/history/imu_input.hpp', 'rates', M) for M in RATE_MUTATIONS]
        for HEADER, KIND, (NAME, BEFORE, AFTER, PROPERTY) in ENTRIES:
            ORIGINAL = (REPO_DIR / HEADER).read_text()
            if ORIGINAL.count(BEFORE) != 1:
                raise RuntimeError(f'mutation no longer uniquely binds production: {NAME}')
            OVERLAY = WORK / NAME
            TARGET = OVERLAY / HEADER
            TARGET.parent.mkdir(parents=True)
            TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
            BINARY = compile_witness('g++-11', '-O2', KIND, [], WORK, NAME, OVERLAY)
            CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 15)
            if CODE == 0 or PROPERTY not in TEXT:
                raise RuntimeError(f'mutation did not fail its intended assertion: {NAME}\n{TEXT}')
            print(f'Session startup semantic control: detected {NAME}', flush=True)
        print(f'Session startup semantic controls: pass ({len(ENTRIES)} mutations)', flush=True)


if __name__ == '__main__':
    main()
