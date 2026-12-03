#!/usr/bin/env python3
"""Native witnesses and semantic controls for direct IMU prediction wiring."""

import hashlib
import json
import shutil
import tempfile
from pathlib import Path
import sys

from session_seed_proofs import REPO_DIR, compile_witness, invoke

sys.path.insert(0, str(REPO_DIR / 'formal/cpp/esbmc/session'))
import prediction_steps

STEPS = 'include/formal_eskf/runtime/session/ins_session_steps.hpp'
MUTATIONS = [
    ('premature-completion', STEPS,
     '    m_bias_stability_hold |= held;',
     '    m_completed_fusion_us = interval.time_us; m_bias_stability_hold |= held;',
     'Prediction never publishes completed fusion'),
    ('rest-eligibility', STEPS,
     '        !held && !changed && sample.accelerometer_clipping == 0 && sample.gyroscope_clipping == 0;',
     '        !changed && sample.accelerometer_clipping == 0 && sample.gyroscope_clipping == 0;',
     'Delayed source, hold and clipping'),
    ('stale-filter-source', STEPS,
     '        m_magnetic.heading.reset_acceleration();\n        m_filtered_imu_source = sample.source;',
     '        m_magnetic.heading.reset_acceleration();',
     'Delayed source, hold and clipping'),
    ('gravity-provenance', STEPS,
     '            report(Group::gravity).change_source();',
     '            /* retain last source report */',
     'Prediction source change clears'),
    ('unknown-health', STEPS,
     '    if (!sample.accelerometer_clipping_available)\n    {\n        m_vertical_health.reset();\n    }',
     '    /* retain health despite missing clipping evidence */',
     'Prediction invalidates complete health'),
    ('held-rates', STEPS,
     'm_state, m_covariance, interval.held_rate,',
     'm_state, m_covariance, imu,',
     'Hold and real prediction use distinct'),
    ('held-epoch', STEPS,
     '            m_covariance_time_us = interval.start_time_us + interval.hold_period_us;',
     '            m_time_us = interval.start_time_us + interval.hold_period_us;',
     'A completed hold advances only covariance time'),
    ('real-duration', STEPS,
     'm_state, m_covariance, imu, sample.angular_interval_s(), m_parameters, sample.accelerometer_clipping,',
     'm_state, m_covariance, imu, sample.acceleration_interval_s(), m_parameters, sample.accelerometer_clipping,',
     'Hold and real prediction use distinct'),
    ('real-clipping', STEPS,
     'm_state, m_covariance, imu, sample.angular_interval_s(), m_parameters, sample.accelerometer_clipping,',
     'm_state, m_covariance, imu, sample.angular_interval_s(), m_parameters, 0,',
     'Hold and real prediction use distinct'),
    ('real-epoch', STEPS,
     '    m_time_us = sample.time_us;\n    m_covariance_time_us = m_time_us;\n    ++m_statistics.predictions;',
     '    m_time_us = sample.time_us;\n    ++m_statistics.predictions;',
     'Successful real prediction publishes matching'),
    ('retained-covariance', STEPS,
     '    m_time_us = sample.time_us;\n    m_covariance_time_us = m_time_us;\n    ++m_statistics.predictions;',
     '    m_covariance(14, 14) = 0;\n    m_time_us = sample.time_us;\n    m_covariance_time_us = m_time_us;\n    ++m_statistics.predictions;',
     'Prediction retains each latest producer commit'),
    ('retained-state', STEPS,
     '    m_time_us = sample.time_us;\n    m_covariance_time_us = m_time_us;\n    ++m_statistics.predictions;',
     '    m_state.p_n(0) = 0;\n    m_time_us = sample.time_us;\n    m_covariance_time_us = m_time_us;\n    ++m_statistics.predictions;',
     'Prediction retains each latest producer commit'),
    ('prediction-count', STEPS, '    ++m_statistics.predictions;',
     '    m_statistics.predictions += 2;',
     'Prediction counters distinguish'),
    ('bias-failure', STEPS,
     '    if (!update_imu_bias(protection_sample, imu))',
     '    if (!update_imu_bias(protection_sample, imu) && false)',
     'Prediction follows the complete delayed-input'),
    ('health-after-fault', STEPS,
     '    if (m_fault || !update_imu_health(sample))',
     '    if (!update_imu_health(sample) || m_fault)',
     'Prediction follows the complete delayed-input'),
    ('retained-heading', 'include/formal_eskf/runtime/sensors/magnetic/magnetometer.hpp',
     '        m_state.horizontal_acceleration = value_type{0};',
     '        m_state.horizontal_acceleration = value_type{0}; m_state.consistent = false;',
     'Prediction clears maneuver evidence'),
    ('gravity-lifetime', 'include/formal_eskf/runtime/session/ins_session_attitude.hpp',
     '    sampler.reset();\n    active = false;',
     '    sampler.reset();\n    samples = 0;\n    active = false;',
     'Prediction resets only required gravity history'),
]


def check_binding():
    from source_binding import check_source_binding
    RELATIVE = Path('formal/cpp/esbmc/session/prediction_steps.py')
    if not check_source_binding(REPO_DIR, RELATIVE, prediction_steps, 'requires review'):
        return
    with tempfile.TemporaryDirectory(prefix='formal-eskf-prediction-binding-') as DIRECTORY:
        FIXTURE = Path(DIRECTORY) / 'repo'
        for NAME in prediction_steps.PINS:
            TARGET = FIXTURE / NAME
            TARGET.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(REPO_DIR / NAME, TARGET)
        ORIGINAL_ROOT = prediction_steps.REPO_DIR
        prediction_steps.REPO_DIR = FIXTURE
        try:
            OUTPUT = FIXTURE / 'output'
            prediction_steps.generate(OUTPUT)
            SNAPSHOT = {str(P.relative_to(OUTPUT)): P.read_bytes() for P in OUTPUT.rglob('*') if P.is_file()}
            MANIFEST = json.loads(SNAPSHOT['prediction-steps.json'])
            assert MANIFEST['source_sha256'] == prediction_steps.PINS
            for NAME, SHA in MANIFEST['overlay_sha256'].items():
                assert hashlib.sha256(SNAPSHOT[NAME]).hexdigest() == SHA
            ORIGINAL = (FIXTURE / prediction_steps.STEPS).read_text()
            BODY = prediction_steps.body(ORIGINAL)
            assert ''.join(prediction_steps.split(BODY)) == BODY
            assert prediction_steps.body(SNAPSHOT[prediction_steps.STEPS].decode()) == BODY
            assert MANIFEST['phase_sha256'] == [hashlib.sha256(P.encode()).hexdigest()
                                               for P in prediction_steps.split(BODY)]
            for NAME in prediction_steps.PINS:
                TARGET = FIXTURE / NAME
                ORIGINAL = TARGET.read_bytes()
                TARGET.write_bytes(ORIGINAL + b'\n// changed source\n')
                try:
                    prediction_steps.generate(OUTPUT)
                except ValueError as ERROR:
                    assert NAME in str(ERROR) and 'requires review' in str(ERROR)
                else:
                    raise AssertionError('stale source binding accepted')
                TARGET.write_bytes(ORIGINAL)
                assert SNAPSHOT == {str(P.relative_to(OUTPUT)): P.read_bytes()
                                    for P in OUTPUT.rglob('*') if P.is_file()}
            for NAME in ('include', 'formal', 'tests', 'scripts', 'configs', 'integrations'):
                try:
                    prediction_steps.generate(FIXTURE / NAME)
                except ValueError as ERROR:
                    assert 'must not replace' in str(ERROR)
                else:
                    raise AssertionError('source-tree output accepted')
            MANIFEST_FILE = OUTPUT / 'prediction-steps.json'
            for KIND in ('symlink', 'hardlink'):
                MANIFEST_FILE.unlink()
                SOURCE = FIXTURE / prediction_steps.HEADER
                BEFORE = SOURCE.read_bytes()
                if KIND == 'symlink':
                    MANIFEST_FILE.symlink_to(SOURCE)
                else:
                    MANIFEST_FILE.hardlink_to(SOURCE)
                try:
                    prediction_steps.generate(OUTPUT)
                except ValueError as ERROR:
                    assert 'links' in str(ERROR)
                else:
                    raise AssertionError('linked output accepted')
                assert SOURCE.read_bytes() == BEFORE
                MANIFEST_FILE.unlink()
                MANIFEST_FILE.write_bytes(SNAPSHOT['prediction-steps.json'])
            assert SNAPSHOT == {str(P.relative_to(OUTPUT)): P.read_bytes()
                                for P in OUTPUT.rglob('*') if P.is_file()}
        finally:
            prediction_steps.REPO_DIR = ORIGINAL_ROOT
    print('Prediction source binding controls: pass', flush=True)


def check_storage(WORK):
    for COMPILER in ('g++-11', 'clang++-18'):
        for OPTIMIZATION in ('-O0', '-O2'):
            NAME = f'storage-{COMPILER}-{OPTIMIZATION[1:]}'
            BINARY = compile_witness(COMPILER, OPTIMIZATION, 'prediction_storage', [], WORK, NAME)
            CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 30)
            if CODE:
                raise RuntimeError(f'{NAME}: {TEXT}')
            for MODE, MESSAGE in (('i', 'cannot index'), ('c', 'cannot index'), ('f', 'cannot fill')):
                CODE, TEXT = invoke([str(BINARY), MODE], WORK / f'{NAME}-{MODE}.run.log', 30)
                if CODE == 0 or MESSAGE not in TEXT:
                    raise RuntimeError(f'{NAME}-{MODE} missed its assertion: {TEXT}')
    print('Prediction storage controls: pass (4 native profiles; 12 named negatives)', flush=True)


def main():
    check_binding()
    with tempfile.TemporaryDirectory(prefix='formal-eskf-prediction-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        check_storage(WORK)
        OVERLAY = WORK / 'steps'
        prediction_steps.generate(OVERLAY)
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPTIMIZATION in ('-O0', '-O2'):
                for SOURCE_STEPS in (False, True):
                    NAME = f'{COMPILER}-{OPTIMIZATION[1:]}-{SOURCE_STEPS}'
                    DEFINES = ['-DFORMAL_ESKF_TEST_PREDICTION_PHASES=1'] if SOURCE_STEPS else []
                    BINARY = compile_witness(COMPILER, OPTIMIZATION, 'prediction_protocol', DEFINES, WORK, NAME,
                                             OVERLAY if SOURCE_STEPS else None)
                    CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 60)
                    if CODE:
                        raise RuntimeError(f'{NAME}: {TEXT}')
        print('Prediction native controls: pass (8 actual/phase compiler/profile runs)', flush=True)

        # Qualify every projected producer-record row against the actual body
        # and each phase contract. Full-record controls above remain separate.
        for ROW in range(15):
            NAME = f'projected-row-{ROW}'
            DEFINES = ['-DFORMAL_ESKF_TEST_PREDICTION_PHASES=1',
                       f'-DFORMAL_ESKF_PROOF_PREDICTION_ROW={ROW}']
            BINARY = compile_witness('g++-11', '-O2', 'prediction_protocol', DEFINES, WORK, NAME, OVERLAY)
            CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 60)
            if CODE:
                raise RuntimeError(f'{NAME}: {TEXT}')
        print('Prediction row-projection controls: pass (all 15 rows)', flush=True)

        for NAME, HEADER, BEFORE, AFTER, PROPERTY in MUTATIONS:
            ORIGINAL = (REPO_DIR / HEADER).read_text()
            if ORIGINAL.count(BEFORE) != 1:
                raise RuntimeError(f'Nonunique mutation anchor: {NAME}')
            OVERLAY = WORK / NAME
            prediction_steps.generate(OVERLAY)
            TARGET = OVERLAY / HEADER
            TARGET.parent.mkdir(parents=True, exist_ok=True)
            CONTENT = TARGET.read_text() if TARGET.exists() else ORIGINAL
            EXPECTED = 2 if HEADER == prediction_steps.STEPS else 1
            if CONTENT.count(BEFORE) != EXPECTED:
                raise RuntimeError(f'Actual/phase mutation no longer complete: {NAME}')
            TARGET.write_text(CONTENT.replace(BEFORE, AFTER))
            for SOURCE_STEPS in (False, True):
                MODE = f'{NAME}-{SOURCE_STEPS}'
                DEFINES = ['-DFORMAL_ESKF_TEST_PREDICTION_PHASES=1'] if SOURCE_STEPS else []
                BINARY = compile_witness('g++-11', '-O2', 'prediction_protocol', DEFINES, WORK, MODE, OVERLAY)
                CODE, TEXT = invoke([str(BINARY)], WORK / f'{MODE}.run.log', 60)
                if CODE == 0 or PROPERTY not in TEXT:
                    raise RuntimeError(f'{MODE} did not reach its intended assertion: {TEXT}')
            print(f'Prediction semantic control: detected {NAME}', flush=True)
        print(f'Prediction semantic controls: pass ({len(MUTATIONS)} mutations)', flush=True)


if __name__ == '__main__':
    if sys.argv[1:] == ['--source-binding']:
        check_binding()
    elif sys.argv[1:] == ['--storage']:
        with tempfile.TemporaryDirectory(prefix='formal-eskf-prediction-storage-') as DIRECTORY:
            check_storage(Path(DIRECTORY))
    elif not sys.argv[1:]:
        main()
    else:
        raise SystemExit('usage: session_prediction_proofs.py [--source-binding|--storage]')
