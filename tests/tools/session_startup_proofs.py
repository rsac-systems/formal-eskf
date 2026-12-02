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


# Frames use the existing independent startup fixtures and failure combinations.
# Each route retains the same producer contracts as its functional query.
FRAME_GROUPS = ('metadata', 'navigation', 'inertial', 'aiding', 'diagnostics',
                'imu-history', 'output-history', 'observation-history')
FRAME_ROUTES = [('ordinary', 'startup', []), ('attitude', 'prior', []),
                ('navigation', 'navigation_prior', []), ('seed', 'seed', []),
                ('prepared-seed', 'seed', ['-DFORMAL_ESKF_PROOF_PRIOR=1'])]


def frame_controls(WORK):
    CASES = [(ROUTE, KIND, [*DEFINES, f'-DFORMAL_ESKF_PROOF_STARTUP_FRAME={FRAME}'], GROUP)
             for ROUTE, KIND, DEFINES in FRAME_ROUTES
             for FRAME, GROUP in enumerate(FRAME_GROUPS, 1)]
    for COMPILER in ('g++-11', 'clang++-18'):
        for OPTIMIZATION in ('-O0', '-O2'):
            NAME = f'{COMPILER}-{OPTIMIZATION[1:]}-startup-array-boundary'
            BINARY = compile_witness(COMPILER, OPTIMIZATION, 'startup_array', [], WORK, NAME)
            CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 15)
            if CODE:
                raise RuntimeError(f'startup array boundary failed: {NAME}\n{TEXT}')
            for ROUTE, KIND, DEFINES, GROUP in CASES:
                SLOTS = [0, 127] if GROUP.endswith('-history') else [None]
                for SLOT in SLOTS:
                    FLAGS = DEFINES + ([] if SLOT is None else [f'-DFORMAL_ESKF_TEST_HISTORY_SLOT={SLOT}'])
                    NAME = f'{COMPILER}-{OPTIMIZATION[1:]}-{ROUTE}-{GROUP}-{SLOT}-frame'
                    BINARY = compile_witness(COMPILER, OPTIMIZATION, KIND, FLAGS, WORK, NAME)
                    CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 15)
                    if CODE:
                        raise RuntimeError(f'startup frame witness failed: {NAME}\n{TEXT}')
    COUNT = sum(8 if GROUP.endswith('-history') else 4 for _, _, _, GROUP in CASES)
    print(f'Startup frame native witnesses: pass ({COUNT} compiler/profile runs)', flush=True)
    print('Startup array boundary controls: pass (4 compiler/profile runs)', flush=True)

    ORIGINAL = (REPO_DIR / SESSION).read_text()
    for ROUTE, KIND, DEFINES, GROUP in CASES:
        if KIND == 'seed':
            BEFORE = '    typename observation_history_type::Seed seed;'
        elif KIND == 'startup':
            BEFORE = '    m_operation = InsOperation::input;\n    ++m_imu_admissions;'
        else:
            BEFORE = '    if (!m_configured || !m_parameters_valid || m_fault || m_initialized || m_phase != Phase::idle ||'
        if GROUP == 'metadata':
            WRITE = '++m_session_id;'
            PROPERTY = 'Startup retains every unrelated scalar protocol'
        elif GROUP.endswith('-history'):
            WRITE = {'imu-history': 'm_imu_history.m_samples.m_samples[63].time_us = 0;',
                     'output-history': 'm_output.m_staged[63].p_n(1) = 0.;',
                     'observation-history': 'm_observations.m_barometer.m_samples[127].sample.altitude_m = 0.;'}[GROUP]
            PROPERTY = 'Startup caller retains complete history metadata and every physical payload'
        elif GROUP == 'navigation':
            WRITE = ('m_startup.m_ready = false;' if ROUTE != 'ordinary'
                     else 'm_origin_control.output_axes(2, 1) = 0.;')
            PROPERTY = 'Startup retains complete unrelated nested owners'
        else:
            WRITE = {'inertial': 'm_bias_learning.m_angular_rate_peak = 0.;',
                     'aiding': 'm_barometric.m_maximum_altitude_m = 0.;',
                     'diagnostics': 'm_gravity_source.gyroscope_calibration = 0;'}[GROUP]
            PROPERTY = 'Startup retains complete unrelated nested owners'
        if ORIGINAL.count(BEFORE) != 1:
            raise RuntimeError(f'startup frame mutation no longer uniquely binds {ROUTE}')
        NAME = f'{ROUTE}-{GROUP}-frame-mutation'
        OVERLAY = WORK / NAME
        TARGET = OVERLAY / SESSION
        TARGET.parent.mkdir(parents=True)
        TARGET.write_text(ORIGINAL.replace(BEFORE, '    ' + WRITE + '\n' + BEFORE))
        BINARY = compile_witness('g++-11', '-O2', KIND, DEFINES, WORK, NAME, OVERLAY)
        CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 15)
        if CODE == 0 or PROPERTY not in TEXT:
            raise RuntimeError(f'startup frame mutation missed its assertion: {NAME}\n{TEXT}')
        print(f'Startup frame semantic control: detected {NAME}', flush=True)
    print(f'Startup frame semantic controls: pass ({len(CASES)} mutations)', flush=True)


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-session-startup-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        frame_controls(WORK)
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
