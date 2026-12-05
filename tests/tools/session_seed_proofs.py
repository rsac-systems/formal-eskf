#!/usr/bin/env python3
"""Native witnesses and source-semantic controls for the session seed boundary."""

from pathlib import Path
import shutil
import subprocess
import tempfile

REPO_DIR = Path(__file__).resolve().parents[2]
SESSION = 'include/formal_eskf/runtime/session/'
HISTORY = 'include/formal_eskf/runtime/history/'
CASES = [('library', []), ('context', []), ('seed_geography', []), ('seed', []),
         ('seed', ['-DFORMAL_ESKF_PROOF_PRIOR=1'])]
CASES += [('participant', [f'-DFORMAL_ESKF_TEST_PARTICIPANT={MODE}']) for MODE in range(4)]
CASES += [('participant', [f'-DFORMAL_ESKF_TEST_PARTICIPANT={MODE}', '-DFORMAL_ESKF_TEST_FRAME=1'])
          for MODE in (0, 1, 3)]
# (Name, header, witness, defines, unique source fragment, replacement, expected assertion.)
MUTATIONS = [
    ('main-covariance', SESSION + 'ins_session_steps.hpp', 'seed', [],
     '    m_covariance = seed_covariance;', '    (void)seed_covariance;\n    m_covariance(14, 14) = 0;',
     'Only the complete seed publishes main state'),
    ('premature-readiness', SESSION + 'ins_session_steps.hpp', 'seed', [],
     '    if (!check_timing(m_imu_history.seed(sample, arrival_us)',
     '    m_initialized = true;\n    if (!check_timing(m_imu_history.seed(sample, arrival_us)',
     'No main seed output is exposed'),
    ('output-epoch', SESSION + 'ins_session_steps.hpp', 'seed', [],
     'm_output.seed(seed_state, m_time_us)', 'm_output.seed(seed_state, m_time_us + 1)',
     'Output seed follows observation seed'),
    ('prepared-height', SESSION + 'ins_session_steps.hpp', 'seed', ['-DFORMAL_ESKF_PROOF_PRIOR=1'],
     '        m_height_aiding = *prepared_height;', '        (void)prepared_height;',
     'Prepared height is copied completely'),
    ('gyro-identity', SESSION + 'ins_session_steps.hpp', 'seed', [],
     '    m_gyroscope_stability.reset(sample.source.gyroscope_id, sample.source.gyroscope_calibration);\n    return true;',
     '    m_gyroscope_stability.reset(sample.source.accelerometer_id, sample.source.gyroscope_calibration);\n    return true;',
     'Only a complete seed resets bias qualification'),
    ('context-flag', HISTORY + 'observation_history.hpp', 'context', [],
     'in_ground_effect(c.land.in_ground_effect)', 'in_ground_effect(false)',
     'Compact context retains every epoch'),
    ('context-store', HISTORY + 'ring_buffer.hpp', 'context', [],
     '    m_samples[m_write] = sample;', '    (void)sample;',
     'Typed context storage publishes every field'),
    ('imu-copy', HISTORY + 'imu_history.hpp', 'participant', ['-DFORMAL_ESKF_TEST_PARTICIPANT=0'],
     '    m_previous = sample;\n    m_fusion_time_us = sample.time_us;',
     '    m_fusion_time_us = sample.time_us;', 'IMU seed retains the complete admitted input'),
    ('imu-history', HISTORY + 'imu_history.hpp', 'participant',
     ['-DFORMAL_ESKF_TEST_PARTICIPANT=0', '-DFORMAL_ESKF_TEST_FRAME=1'],
     '    m_previous = sample;\n    m_fusion_time_us = sample.time_us;',
     '    m_samples[63].time_us = 0;\n    m_previous = sample;\n    m_fusion_time_us = sample.time_us;',
     'IMU seed preserves every field'),
    ('output-bias', SESSION + 'output_predictor.hpp', 'participant', ['-DFORMAL_ESKF_TEST_PARTICIPANT=1'],
     '    m_current = {time_us, time_us, 0, state.q_nb, state.v_n, state.p_n};\n    m_accel_bias = state.b_a;',
     '    m_current = {time_us, time_us, 0, state.q_nb, state.v_n, state.p_n};\n    m_accel_bias = state.b_g;',
     'Output seed publishes all position, velocity and bias'),
    ('output-workspace', SESSION + 'output_predictor.hpp', 'participant',
     ['-DFORMAL_ESKF_TEST_PARTICIPANT=1', '-DFORMAL_ESKF_TEST_FRAME=1'],
     '    m_current = {time_us, time_us, 0, state.q_nb, state.v_n, state.p_n};',
     '    m_staged[63].time_us = 1;\n    m_current = {time_us, time_us, 0, state.q_nb, state.v_n, state.p_n};',
     'Output seed preserves all sixty-four'),
    ('continuity-clock', SESSION + 'ins_continuity.hpp', 'participant', ['-DFORMAL_ESKF_TEST_PARTICIPANT=2'],
     '        m_state.epoch_us = m_state.translation_attempt_us = m_state.heading_attempt_us = time_us;',
     '        m_state.epoch_us = m_state.translation_attempt_us = m_state.heading_attempt_us = time_us + 1;',
     'Continuity seed accepts its complete parameter/epoch domain'),
    ('observation-clock', HISTORY + 'observation_history.hpp', 'participant', ['-DFORMAL_ESKF_TEST_PARTICIPANT=3'],
     '    m_seed_time_us = epoch;\n    m_latest_time_us = epoch;',
     '    m_seed_time_us = epoch + 1;\n    m_latest_time_us = epoch;',
     'Observation seed accepts only a configured unseeded owner'),
    ('observation-history', HISTORY + 'observation_history.hpp', 'participant',
     ['-DFORMAL_ESKF_TEST_PARTICIPANT=3', '-DFORMAL_ESKF_TEST_FRAME=1'],
     '    m_seed_time_us = epoch;\n    m_latest_time_us = epoch;',
     '    m_barometer[127].sample.altitude_m = 0;\n    m_seed_time_us = epoch;\n    m_latest_time_us = epoch;',
     'Observation seed preserves every field of all barometer'),
    ('observation-context-frame', HISTORY + 'observation_history.hpp', 'participant',
     ['-DFORMAL_ESKF_TEST_PARTICIPANT=3', '-DFORMAL_ESKF_TEST_FRAME=1'],
     '    m_seed_time_us = epoch;\n    m_latest_time_us = epoch;',
     '    m_context.m_samples[127].time_us = 0;\n    m_seed_time_us = epoch;\n    m_latest_time_us = epoch;',
     'Observation caller preserves every other physical context slot'),

]


# Each mutation changes a different retained geographic owner during the real
# seed transaction. Distinct pre-states prevent a zero/default fixture from
# hiding a spurious reset. The checker includes actual child calls.
for NAME, WRITE in (
    ('geographic-scratch', 'm_navigation_frame.m_candidate.covariance(14, 14) = 0.;'),
    ('geographic-reference', 'm_navigation_frame.m_reference.m_C_ne(2, 1) = 0.;'),
    ('geographic-generation', '++m_navigation_frame.m_generation;'),
    ('geographic-origin', 'm_origin.projection.m_time_us = 0;'),
    ('geographic-datum', 'm_height_datum.m_separation = 0.;'),
    ('geographic-control', 'm_origin_control.success_time_us = 0;'),
    ('geographic-axes', 'm_origin_control.output_axes(2, 1) = 0.;'),
    ('geographic-msl', 'm_msl_initialized = false;'),
    ('geographic-velocity', 'm_velocity_seed_time_us = 0;'),
):
    MUTATIONS.append((
        NAME, SESSION + 'ins_session_steps.hpp', 'seed_geography', [],
        '    seed.context = m_imu_context;',
        f'    {WRITE}\n    seed.context = m_imu_context;',
        'Actual seed participants retain the complete unrelated geographic owner',
    ))

MUTATIONS.append((
    'geographic-partial-failure', SESSION + 'ins_session_steps.hpp', 'seed_geography', [],
    '                      m_output.seed(seed_state, m_time_us) && m_continuity.seed(m_time_us)))\n    {',
    '                      m_output.seed(seed_state, m_time_us) && m_continuity.seed(m_time_us)))\n    {\n        m_origin.time_us = 0;',
    'Actual seed participants retain the complete unrelated geographic owner',
))


def invoke(COMMAND, LOG, TIMEOUT):
    with LOG.open('w') as STREAM:
        RESULT = subprocess.run(COMMAND, cwd=REPO_DIR, stdout=STREAM, stderr=subprocess.STDOUT,
                                timeout=TIMEOUT, check=False)
    return RESULT.returncode, LOG.read_text(errors='replace')


def compile_witness(COMPILER, OPTIMIZATION, KIND, DEFINES, WORK, NAME, OVERLAY=None, SOURCE=None):
    FLAGS = []
    if COMPILER.startswith('clang'):
        GCC_DIR = Path(subprocess.check_output(['g++-11', '-print-file-name=libstdc++.a'], text=True).strip()).parent
        FLAGS = [f'--gcc-install-dir={GCC_DIR}']
    BINARY = WORK / f'{NAME}.bin'
    SCALAR = [] if any(FLAG.startswith('-DFORMAL_ESKF_PROOF_BINARY64=') for FLAG in DEFINES) else [
        '-DFORMAL_ESKF_PROOF_BINARY64=1']
    COMMAND = [COMPILER, *FLAGS, '-std=c++20', OPTIMIZATION, '-Wall', '-Wextra', '-Werror',
               '-DFORMAL_ESKF_TEST_NATIVE=1', *SCALAR, '-DESKF_CODEGEN=1', *DEFINES]
    if OVERLAY:
        COMMAND += ['-I', str(OVERLAY / 'include')]
    if SOURCE is None:
        SOURCE = REPO_DIR / f'tests/esbmc/session_{KIND}_checks.cpp'
    COMMAND += ['-I', str(REPO_DIR / 'include'), str(SOURCE), '-o', str(BINARY)]
    CODE, TEXT = invoke(COMMAND, WORK / f'{NAME}.build.log', 90)
    if CODE:
        raise RuntimeError(f'control compile failed: {NAME}\n{TEXT}')
    return BINARY


def native_controls(WORK):
    for COMPILER in ('g++-11', 'clang++-18'):
        if not shutil.which(COMPILER):
            raise RuntimeError(f'required compiler missing: {COMPILER}')
        for OPTIMIZATION in ('-O0', '-O2'):
            for INDEX, (KIND, DEFINES) in enumerate(CASES):
                NAME = f'{COMPILER}-{OPTIMIZATION[1:]}-{INDEX}'
                BINARY = compile_witness(COMPILER, OPTIMIZATION, KIND, DEFINES, WORK, NAME)
                CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 15)
                if CODE:
                    raise RuntimeError(f'native control failed: {NAME}\n{TEXT}')
    print(f'Session seed native controls: pass ({4 * len(CASES)} compiler/profile runs)', flush=True)


def semantic_controls(WORK):
    for NAME, HEADER, KIND, DEFINES, BEFORE, AFTER, PROPERTY in MUTATIONS:
        ORIGINAL = (REPO_DIR / HEADER).read_text()
        if ORIGINAL.count(BEFORE) != 1:
            raise RuntimeError(f'mutation no longer uniquely binds production: {NAME}')
        OVERLAY = WORK / NAME
        TARGET = OVERLAY / HEADER
        TARGET.parent.mkdir(parents=True)
        TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
        BINARY = compile_witness('g++-11', '-O2', KIND, DEFINES, WORK, NAME, OVERLAY)
        CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 15)
        if CODE == 0 or PROPERTY not in TEXT:
            raise RuntimeError(f'mutation did not fail its intended assertion: {NAME}\n{TEXT}')
        print(f'Session seed semantic control: detected {NAME}', flush=True)
    print(f'Session seed native semantic controls: pass ({len(MUTATIONS)} mutations)', flush=True)


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-session-seed-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        native_controls(WORK)
        semantic_controls(WORK)


if __name__ == '__main__':
    main()
