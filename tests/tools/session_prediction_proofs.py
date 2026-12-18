#!/usr/bin/env python3
"""Native witnesses and semantic controls for direct IMU prediction wiring."""

import hashlib
import json
import re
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
            OUTPUT = FIXTURE / 'output/esbmc/steps'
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
            LIBRARY = FIXTURE / 'output/esbmc/library'
            prediction_steps.generate_navigation(LIBRARY)
            LIBRARY_HEADER = LIBRARY / prediction_steps.NAVIGATION
            MODEL = LIBRARY_HEADER.read_text()
            NAVIGATION = (FIXTURE / prediction_steps.NAVIGATION).read_text()
            assert re.sub(r'std::formal_eskf_proof_(min|max)', r'std::\1', MODEL) == NAVIGATION
            LIBRARY_MANIFEST = json.loads((LIBRARY / 'navigation-library.json').read_text())
            assert LIBRARY_MANIFEST['source_sha256'] == {
                prediction_steps.NAVIGATION: prediction_steps.PINS[prediction_steps.NAVIGATION]}
            assert LIBRARY_MANIFEST['overlay_sha256'] == {
                prediction_steps.NAVIGATION: hashlib.sha256(MODEL.encode()).hexdigest()}
            HEIGHT = FIXTURE / 'output/esbmc/height-transaction'
            prediction_steps.generate_height(HEIGHT)
            HEIGHT_SNAPSHOT = {str(P.relative_to(HEIGHT)): P.read_bytes()
                               for P in HEIGHT.rglob('*') if P.is_file()}
            HEIGHT_HEADER = HEIGHT_SNAPSHOT[prediction_steps.HEADER].decode()
            assert HEIGHT_HEADER.replace(
                'std::FormalEskfHeightSessions<typename height_type::DiagnosticUpdate, 2> height{};',
                'std::array<typename height_type::DiagnosticUpdate, 2> height{};') == (
                    FIXTURE / prediction_steps.HEADER).read_text()
            assert HEIGHT_SNAPSHOT[prediction_steps.NAVIGATION].decode() == MODEL
            HEIGHT_MANIFEST = json.loads(HEIGHT_SNAPSHOT['height-transaction.json'])
            for NAME, SHA in HEIGHT_MANIFEST['overlay_sha256'].items():
                assert hashlib.sha256(HEIGHT_SNAPSHOT[NAME]).hexdigest() == SHA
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
                if NAME == prediction_steps.NAVIGATION:
                    try:
                        prediction_steps.generate_navigation(LIBRARY)
                    except ValueError as ERROR:
                        assert NAME in str(ERROR) and 'requires review' in str(ERROR)
                    else:
                        raise AssertionError('stale navigation library binding accepted')
                    assert LIBRARY_HEADER.read_text() == MODEL
                if NAME in (prediction_steps.HEADER, prediction_steps.NAVIGATION):
                    try:
                        prediction_steps.generate_height(HEIGHT)
                    except ValueError as ERROR:
                        assert NAME in str(ERROR) and 'requires review' in str(ERROR)
                    else:
                        raise AssertionError('stale height transaction binding accepted')
                    assert HEIGHT_SNAPSHOT == {str(P.relative_to(HEIGHT)): P.read_bytes()
                                               for P in HEIGHT.rglob('*') if P.is_file()}
                TARGET.write_bytes(ORIGINAL)
                assert SNAPSHOT == {str(P.relative_to(OUTPUT)): P.read_bytes()
                                    for P in OUTPUT.rglob('*') if P.is_file()}
            for NAME in ('include', 'formal', 'tests', 'scripts', 'configs', 'apps', 'integrations'):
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


def check_producers(WORK):
    FLAGS = ['-DFORMAL_ESKF_PROOF_SESSION=1', '-fno-fast-math', '-ffp-contract=off']
    for COMPILER in ('g++-11', 'clang++-18'):
        for OPTIMIZATION in ('-O0', '-O2'):
            for CALLER in (0, 1):
                NAME = f'producer-{COMPILER}-{OPTIMIZATION[1:]}-{CALLER}'
                DEFINES = [*FLAGS, f'-DFORMAL_ESKF_PROOF_IMU_PREDICTION_CALLER={CALLER}']
                BINARY = compile_witness(COMPILER, OPTIMIZATION, 'imu_prediction', DEFINES, WORK, NAME)
                CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 30)
                if CODE:
                    raise RuntimeError(f'{NAME}: {TEXT}')
    print('Prediction producer controls: pass (8 same-session-type native profiles)', flush=True)

    HEADER = 'include/formal_eskf/runtime/sensors/imu/imu.hpp'
    ORIGINAL = (REPO_DIR / HEADER).read_text()
    CONTROLS = [
        ('noise-clipping', 0,
         'if (conditions.bad_vertical_acceleration || conditions.accelerometer_clipped[axis])',
         'if (conditions.bad_vertical_acceleration)',
         'IMU prediction producer: actual same-type selection'),
        ('bias-equality', 0,
         'if (covariance(9U + axis, 9U + axis) >= noise.specific_force_variance(axis))',
         'if (covariance(9U + axis, 9U + axis) > noise.specific_force_variance(axis))',
         'IMU prediction producer: actual same-type in-place inhibition'),
        ('gyro-bias-equality', 0,
         'if (covariance(12U + axis, 12U + axis) >= noise.angular_rate_variance(axis))',
         'if (covariance(12U + axis, 12U + axis) > noise.angular_rate_variance(axis))',
         'IMU prediction producer: actual same-type in-place inhibition'),
        ('clipping-route', 1,
         'conditions.accelerometer_clipped[axis] = (accelerometer_clipping & (1U << axis)) != 0U;',
         'conditions.accelerometer_clipped[axis] = false;',
         'IMU prediction: decode each current clipping bit exactly'),
        ('prediction-period', 1,
         'return predict(state, covariance, imu, dt, step_parameters, state, covariance);',
         '(void)dt; return predict(state, covariance, imu, typename Linalg::value_type{0}, '
         'step_parameters, state, covariance);',
         'IMU prediction: forward the unchanged prior'),
    ]
    for NAME, CALLER, BEFORE, AFTER, PROPERTY in CONTROLS:
        if ORIGINAL.count(BEFORE) != 1:
            raise RuntimeError(f'Nonunique producer mutation anchor: {NAME}')
        OVERLAY = WORK / NAME
        TARGET = OVERLAY / HEADER
        TARGET.parent.mkdir(parents=True, exist_ok=True)
        TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
        DEFINES = [*FLAGS, f'-DFORMAL_ESKF_PROOF_IMU_PREDICTION_CALLER={CALLER}']
        BINARY = compile_witness('g++-11', '-O2', 'imu_prediction', DEFINES, WORK, NAME, OVERLAY)
        CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 30)
        if CODE == 0 or PROPERTY not in TEXT:
            raise RuntimeError(f'{NAME} missed its intended assertion: {TEXT}')
        print(f'{NAME}: detected {TEXT.strip()}', flush=True)
    print(f'Prediction producer semantic controls: pass ({len(CONTROLS)} mutations)', flush=True)


def check_step(WORK):
    SOURCE = REPO_DIR / 'tests/esbmc/step_checks.cpp'
    FLAGS = ['-DFORMAL_ESKF_PROOF_STEP_CONTRACT=1', '-fno-fast-math', '-ffp-contract=off']
    # The unchanged generic transaction oracle runs with its original backend
    # and the session's exact type. All status pairs and permitted aliases remain.
    for COMPILER in ('g++-11', 'clang++-18'):
        for OPTIMIZATION in ('-O0', '-O2'):
            for SESSION, INS, BINARY64 in ((0, 0, 0), (0, 0, 1), (0, 1, 0), (0, 1, 1), (1, 1, 1)):
                NAME = f'step-{COMPILER}-{OPTIMIZATION[1:]}-{SESSION}-{INS}-{BINARY64}'
                BINARY = compile_witness(COMPILER, OPTIMIZATION, 'step',
                                          [*FLAGS, f'-DFORMAL_ESKF_PROOF_SESSION={SESSION}',
                                           f'-DFORMAL_ESKF_PROOF_INS={INS}', f'-DFORMAL_ESKF_PROOF_BINARY64={BINARY64}'],
                                          WORK, NAME, SOURCE=SOURCE)
                CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 30)
                if CODE or '648 alias/status combinations, both transactions' not in TEXT:
                    raise RuntimeError(f'{NAME}: {TEXT}')
    print('Prediction step controls: pass (20 native profiles; 648 cases per profile)', flush=True)

    HEADER = 'include/formal_eskf/eskf/covariance_prediction.hpp'
    ORIGINAL = (REPO_DIR / HEADER).read_text()
    CALL = '    Status const covariance_status = predict_covariance(state, covariance, imu, dt, parameters, covariance_output);'
    CONTROLS = [
        ('step-updated-linearization', CALL, CALL.replace('(state,', '(state_candidate,'),
         'E-STEP: INS covariance prediction receives OLD state'),
        ('step-early-publication', CALL, '    state_output = state_candidate;\n' + CALL,
         'E-STEP: no state or covariance publication before both callees succeed'),
        ('step-wrong-period', CALL, CALL.replace('imu, dt,', 'imu, typename Linalg::value_type{0},'),
         'E-STEP: covariance prediction receives the same IMU, parameters and dt'),
    ]
    for NAME, BEFORE, AFTER, PROPERTY in CONTROLS:
        if ORIGINAL.count(BEFORE) != 1:
            raise RuntimeError(f'Nonunique step mutation anchor: {NAME}')
        OVERLAY = WORK / NAME
        TARGET = OVERLAY / HEADER
        TARGET.parent.mkdir(parents=True, exist_ok=True)
        TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
        BINARY = compile_witness('g++-11', '-O2', 'step',
                                  [*FLAGS, '-DFORMAL_ESKF_PROOF_SESSION=1', '-DFORMAL_ESKF_PROOF_INS=1'], WORK, NAME,
                                  OVERLAY, SOURCE=SOURCE)
        CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 30)
        if CODE == 0 or PROPERTY not in TEXT:
            raise RuntimeError(f'{NAME} missed its intended assertion: {TEXT}')
    print(f'Prediction step semantic controls: pass ({len(CONTROLS)} mutations)', flush=True)


def check_startup_storage(WORK):
    # These guards concern the operation model, not a native Session constructor:
    # constructing GroundEffect legitimately clears storage outside the caller claim.
    for COMPILER in ('g++-11', 'clang++-18'):
        for OPTIMIZATION in ('-O0', '-O2'):
            NAME = f'startup-storage-{COMPILER}-{OPTIMIZATION[1:]}'
            BINARY = compile_witness(COMPILER, OPTIMIZATION, 'startup_array', [], WORK, NAME)
            CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 30)
            if CODE or 'Startup array boundary: read, write and fill rejected' not in TEXT:
                raise RuntimeError(f'{NAME}: {TEXT}')
    print('Startup storage guards: pass (4 native profiles)', flush=True)


def native_profiles(WORK, KIND, EXPECTED, DEFINES=(), TIMEOUT=30, OVERLAY=None):
    for COMPILER in ('g++-11', 'clang++-18'):
        for OPTIMIZATION in ('-O0', '-O2'):
            NAME = f'{KIND}-{COMPILER}-{OPTIMIZATION[1:]}'
            BINARY = compile_witness(COMPILER, OPTIMIZATION, KIND, list(DEFINES), WORK, NAME, OVERLAY)
            CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', TIMEOUT)
            if CODE or EXPECTED not in TEXT:
                raise RuntimeError(f'{NAME}: {TEXT}')


def mutation_controls(WORK, KIND, HEADER, CONTROLS, TIMEOUT=30, DEFINES=()):
    ORIGINAL = (REPO_DIR / HEADER).read_text()
    for NAME, BEFORE, AFTER, PROPERTY in CONTROLS:
        if ORIGINAL.count(BEFORE) != 1:
            raise RuntimeError(f'Nonunique {KIND} mutation anchor: {NAME}')
        OVERLAY = WORK / NAME
        TARGET = OVERLAY / HEADER
        TARGET.parent.mkdir(parents=True, exist_ok=True)
        TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
        BINARY = compile_witness('g++-11', '-O2', KIND, list(DEFINES), WORK, NAME, OVERLAY)
        CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', TIMEOUT)
        if CODE == 0 or PROPERTY not in TEXT:
            raise RuntimeError(f'{NAME} missed its intended assertion: {TEXT}')
        print(f'{KIND} control {NAME}: {TEXT.strip()}', flush=True)


def check_magnetic_completion(WORK):
    native_profiles(WORK, 'magnetic_completion', 'Magnetic completion native cases:', ['-fno-fast-math', '-ffp-contract=off'])
    CONTROLS = [
        ('magnetic-completion-tilt',
         '    if (!m_tilt_alignment.aligned())\n    {\n        return;\n    }\n\n    auto sample = m_pending_magnetic;',
         '    auto sample = m_pending_magnetic;', 'Magnetic completion follows every guard'),
        ('magnetic-post-feedback-view',
         '    auto const & lifecycle = m_magnetic.lifecycle.state();\n    if (lifecycle.filter_reset)',
         '    auto const lifecycle = m_magnetic.lifecycle.state();\n    if (lifecycle.filter_reset)',
         'Magnetic completion revokes heading at both lifecycle transitions'),
        ('magnetic-reset-action',
         '    if (lifecycle.action == magnetic_lifecycle_type::Action::reset)',
         '    if (previous.action == magnetic_lifecycle_type::Action::reset)',
         'Magnetic completion follows every guard'),
        ('magnetic-completion-filter-failure',
         '    if (sample.usable && !check(m_magnetic.filter.update(sample.field_b)))',
         '    if (sample.usable && !check(m_magnetic.filter.update(sample.field_b)) && false)',
         'Magnetic completion counts outcomes only'),
        ('magnetic-completion-reset-failure',
         '    if (!check(reset_status))', '    if (!check(reset_status) && false)',
         'Magnetic completion counts outcomes only'),
        ('magnetic-completion-reset-result',
         '.record_reset(epoch, reset_status, succeeded(reset_status));',
         '.record_reset(epoch, reset_status, true);',
         'Magnetic completion reports the actual reset result'),
        ('magnetic-completion-count',
         '    m_magnetic.corrections += fused;', '    m_magnetic.corrections += fused + 1;',
         'Magnetic completion counts outcomes only'),
    ]
    mutation_controls(WORK, 'magnetic_completion', STEPS, CONTROLS)
    print('Magnetic completion controls: pass (4 native profiles, 7 mutations)', flush=True)


def check_magnetic_selection(WORK):
    native_profiles(WORK, 'magnetic_selection', 'Magnetic selection native cases:', ['-fno-fast-math', '-ffp-contract=off'])
    HEADER = 'include/formal_eskf/runtime/session/ins_session_attitude.hpp'
    CONTROLS = [
        ('magnetic-future', 'input.time_us > m_time_us)', 'false)',
         'Magnetic consumption uses each nonfuture'),
        ('magnetic-age-equality', 'm_time_us - sample.time_us < m_settings.magnetic.timing.maximum_interval_us',
         'm_time_us - sample.time_us <= m_settings.magnetic.timing.maximum_interval_us',
         'Magnetic consumption uses each nonfuture'),
        ('magnetic-generation', 'input.generation != m_magnetic.generation &&',
         'false &&', 'Magnetic interrupted source clears qualification/filter'),
        ('magnetic-land-precedence', 'if (m_magnetic.context.land.known)',
         'if (m_magnetic.context.land.known && !m_magnetic.context.vehicle.known)',
         'Magnetic conditions use selected land precedence'),
        ('magnetic-current-source', 'm_observations.magnetic_generation() == m_magnetic.generation',
         'true', 'Magnetic conditions use selected land precedence'),
    ]
    mutation_controls(WORK, 'magnetic_selection', HEADER, CONTROLS)
    CONTROLS = [
        ('magnetic-request-clear', '    m_model_request = {};\n    m_phase = Phase::fusion_completion;',
         '    m_phase = Phase::fusion_completion;', 'Magnetic begin captures conditions'),
        ('magnetic-tilt-required', 'm_pending_magnetic.usable && m_tilt_alignment.aligned()',
         'm_pending_magnetic.usable', 'Magnetic begin captures conditions'),
    ]
    mutation_controls(WORK, 'magnetic_selection', STEPS, CONTROLS)
    print('Magnetic selection controls: pass (4 native profiles, 7 mutations)', flush=True)


def check_magnetic_request(WORK):
    native_profiles(WORK, 'magnetic_request', 'Magnetic request native cases:', ['-fno-fast-math', '-ffp-contract=off'])
    print('Magnetic request controls: pass (4 actual-storage native profiles)', flush=True)
    CONTROLS = [
        ('magnetic-frame-refusal',
         'if (!admission.within_domain || !admission.within_frame)',
         'if (!admission.within_domain)',
         'Magnetic request uses qualified attached position'),
        ('magnetic-dateline', 'longitude = longitude == 180. ? -180. : longitude;',
         '(void)longitude;',
         'Magnetic request publishes all coordinates'),
        ('magnetic-origin-condition',
         'm_pending_origin_updated = m_origin.time_us > m_mag_model_origin_time;',
         'm_pending_origin_updated = false;',
         'Magnetic request captures position and origin conditions'),
        ('magnetic-early-lookup',
         '        m_phase = Phase::magnetic_model;',
         '        m_phase = Phase::magnetic_model; m_magnetic_model.m_last_lookup_time = m_time_us;',
         'Magnetic request does not prematurely consume'),
        ('magnetic-response-conditions',
         'm_magnetic_model.update(m_time_us, model, m_pending_position_valid, m_pending_origin_updated);',
         'm_magnetic_model.update(m_time_us, model, false, false);',
         'Magnetic response forwards the original request conditions'),
        ('magnetic-unrequested-provider',
         'm_model_request.required ? model : std::nullopt', 'model',
         'Magnetic response seeds once from current settings'),
        ('magnetic-missing-count',
         'm_statistics.mag_model_unavailable += !model.has_value();',
         'm_statistics.mag_model_unavailable += model.has_value();',
         'Magnetic response counts missing updates'),
    ]
    mutation_controls(WORK, 'magnetic_request', STEPS, CONTROLS)
    print(f'Magnetic request semantic controls: pass ({len(CONTROLS)} mutations)', flush=True)


def check_gnss_fusion(WORK):
    native_profiles(WORK, 'gnss_fusion', 'GNSS fusion sequence native cases:', TIMEOUT=90)
    HEADER = 'include/formal_eskf/runtime/session/ins_session_navigation.hpp'
    CONTROLS = [
        ('gnss-sequence-generation',
         'm_observations.gnss_generation() == m_gnss.generation',
         'true', 'GNSS sequence retains actual control or the latest child lifecycle including failure writes'),
        ('gnss-sequence-readiness',
         'bool const velocity_ready = aligned && m_navigation_frame.axes_known();',
         'bool const velocity_ready = m_navigation_frame.axes_known();',
         'GNSS sequence retains actual control or the latest child lifecycle including failure writes'),
        ('gnss-sequence-recovery-axis',
         'continuity_type::direction(observation_frame.rotation, 0)',
         'continuity_type::direction(observation_frame.rotation, 2)',
         'GNSS sequence uses North and East'),
        ('gnss-sequence-quality',
         '    if (!gps_good())\n    {\n        // A still-active source',
         '    if (false)\n    {\n        // A still-active source',
         'GNSS sequence preserves all admission, recovery, health-only and first-failure routes'),
        ('gnss-sequence-position-order',
         'if (!fuse_gps_velocity(observation) || !fuse_gps_position())',
         'if (!fuse_gps_position() || !fuse_gps_velocity(observation))',
         'GNSS sequence fuses velocity once before position with the unchanged prepared observation'),
        ('gnss-sequence-age',
         'm_statistics.max_fusion_age = std::max(m_statistics.max_fusion_age, m_time_us - m_gnss.sample.time_us);',
         'm_statistics.max_fusion_age = std::max(m_statistics.max_fusion_age, m_time_us - m_gnss.input.sample.stamp.time_us);',
         'GNSS maximum fusion age'),
    ]
    mutation_controls(WORK, 'gnss_fusion', HEADER, CONTROLS, TIMEOUT=90)
    print('GNSS fusion sequence controls: pass (4 native profiles, 6 mutations)', flush=True)


def check_gnss_lifecycle(WORK):
    native_profiles(WORK, 'gnss_lifecycle', 'GNSS lifecycle native cases:', TIMEOUT=90)
    HEADER = 'include/formal_eskf/runtime/sensors/gnss/gnss_lifecycle.hpp'
    CONTROLS = [
        ('gnss-numerical-request',
         'new_sample && accepted && conditions.numerical_reset_required && !group.recovery_required',
         'false', 'GNSS lifecycle: exact validation'),
        ('gnss-unqualified-recovery',
         'new_sample && accepted && conditions.numerical_reset_required && !group.recovery_required',
         'new_sample && conditions.numerical_reset_required && !group.recovery_required',
         'GNSS lifecycle: exact validation'),
        ('gnss-persistent-repair',
         'group.stop_reason == StopReason::numerical_intervention)',
         '(group.stop_reason == StopReason::numerical_intervention || group.stop_reason == StopReason::fusion_failed))',
         'GNSS lifecycle: exact validation'),
        ('gnss-borrowed-recovery',
         '    if (horizontal_was_active && !m_state.horizontal_position.active && !m_state.velocity.active)',
         '    const_cast<Conditions &>(conditions).velocity.numerical_reset_required = '
         '!conditions.velocity.numerical_reset_required;\n'
         '    if (horizontal_was_active && !m_state.horizontal_position.active && !m_state.velocity.active)',
         'GNSS lifecycle: update preserves all borrowed'),
    ]
    mutation_controls(WORK, 'gnss_lifecycle', HEADER, CONTROLS, TIMEOUT=90)
    print('GNSS lifecycle controls: pass (4 native profiles, 4 mutations)', flush=True)


def check_gnss_sample(WORK):
    native_profiles(WORK, 'gnss_sample', 'GNSS sample conversion native cases: 75', ['-fno-fast-math', '-ffp-contract=off'])
    print('GNSS sample controls: pass (4 actual-storage native profiles)', flush=True)
    HEADER = 'include/formal_eskf/runtime/session/ins_session_navigation.hpp'
    CONTROLS = [
        ('sample-clock', '    sample.time_us = m_gnss.input.time_us;\n    sample.fix_type = gps.fix_type;',
         '    sample.time_us = gps.stamp.time_us;\n    sample.fix_type = gps.fix_type;',
         'GNSS quality sample preserves selected time'),
        ('sample-down-sign', 'm_gnss.previous_altitude - gps.altitude_msl_m',
         'gps.altitude_msl_m - m_gnss.previous_altitude', 'GNSS displacement uses projected horizontal metres'),
        ('sample-height-fallback', 'm_gnss.previous_ellipsoid_altitude - gps.altitude_ellipsoid_m',
         'm_gnss.previous_altitude - gps.altitude_msl_m', 'GNSS displacement uses projected horizontal metres'),
    ]
    mutation_controls(WORK, 'gnss_sample', HEADER, CONTROLS)
    print(f'GNSS sample semantic controls: pass ({len(CONTROLS)} mutations)', flush=True)


def check_gnss_quality(WORK):
    native_profiles(WORK, 'gnss_quality', 'GNSS quality admission native cases:', ['-fno-fast-math', '-ffp-contract=off'], TIMEOUT=45)
    print('GNSS quality admission controls: pass (4 actual-storage native profiles)', flush=True)
    HEADER = 'include/formal_eskf/runtime/session/ins_session_navigation.hpp'
    CONTROLS = [
        ('quality-consumption', '    m_gnss.sample_time_us = m_gnss.input.time_us;',
         '    /* omit consumed watermark */', 'GNSS consumed and source watermarks'),
        ('quality-logical-source',
         '(gps.stamp.source.logical_stream_id == 0 && gps.stamp.source.device_id != m_gnss.device_id)',
         '(gps.stamp.source.device_id != m_gnss.device_id)',
         'GNSS source/metadata changes reset only'),
        ('quality-datum-epoch', 'update_height_datum(gps.stamp.time_us,',
         'update_height_datum(m_gnss.input.time_us,',
         'GNSS datum admission forwards the raw physical epoch'),
        ('quality-datum-spoof', ' && !gps.spoofed &&', ' &&',
         'GNSS admission orders conversion'),
        ('quality-datum-accuracy', 'gps.vertical_accuracy_m <= m_gnss.quality_parameters.maximum_vertical_accuracy',
         'gps.vertical_accuracy_m < m_gnss.quality_parameters.maximum_vertical_accuracy',
         'GNSS admission orders conversion'),
        ('quality-datum-range', 'std::abs(separation) <= maximum_separation_m',
         'separation <= maximum_separation_m', 'GNSS admission orders conversion'),
        ('quality-datum-step', 'std::abs(separation - m_height_datum.separation_m()) <= maximum_separation_step_m',
         'separation - m_height_datum.separation_m() <= maximum_separation_step_m',
         'GNSS admission orders conversion'),
        ('quality-datum-mask', 'if (complete && m_initialized &&', 'if (complete && m_gnss_fusion.any() && m_initialized &&',
         'GNSS admission orders conversion'),
        ('quality-monitor-epoch', 'm_gnss.quality.update(sample, motion, m_time_us, m_gnss.quality_parameters)',
         'm_gnss.quality.update(sample, motion, m_gnss.input.time_us, m_gnss.quality_parameters)',
         'GNSS quality monitor receives the complete conversion result'),
        ('quality-invalid-call',
         'if (m_gnss.quality_result.decision == GnssQualityDecision::invalid_call)',
         'if (m_gnss.quality_result.decision == GnssQualityDecision::invalid_call && false)',
         'GNSS reference advances after a consumed quality result'),
        ('quality-diagnostic-epoch', '    m_gnss_quality_epoch = evaluation_epoch(m_gnss.input);',
         '    m_gnss_quality_epoch = evaluation_epoch(m_gnss.input);\n'
         '    m_gnss_quality_epoch.raw_time_us = m_gnss.input.time_us;',
         'GNSS quality diagnostics retain raw, arrival, selection'),
    ]
    mutation_controls(WORK, 'gnss_quality', HEADER, CONTROLS, TIMEOUT=45)
    print(f'GNSS quality semantic controls: pass ({len(CONTROLS)} mutations)', flush=True)


def check_gnss_availability(WORK):
    native_profiles(WORK, 'gnss_availability', 'GNSS availability native cases:', ['-fno-fast-math', '-ffp-contract=off'])
    for GROUP, ORDER in ((0, 0), (1, 0), (1, 1), (2, 0), (2, 1)):
        native_profiles(WORK, 'gnss_availability', 'GNSS availability native cases:',
                        [f'-DFORMAL_ESKF_PROOF_GNSS_GROUP={GROUP}', f'-DFORMAL_ESKF_PROOF_GNSS_ORDER={ORDER}'])
    print('GNSS availability controls: pass (24 actual-storage native profiles)', flush=True)
    HEADER = 'include/formal_eskf/runtime/session/ins_session_navigation.hpp'
    CONTROLS = [
        ('gnss-velocity-required',
         'return m_gnss_fusion.any() && m_gnss.metadata_valid && gps.velocity_valid &&',
         'return m_gnss_fusion.any() && m_gnss.metadata_valid && (static_cast<void>(gps.velocity_valid), true) &&',
         'GNSS availability requires enabled aiding'),
        ('gnss-quality-required',
         'm_gnss.quality_result.decision == formal_eskf::runtime::GnssQualityDecision::accepted;',
         'm_gnss.quality_result.decision != formal_eskf::runtime::GnssQualityDecision::invalid_call;',
         'GNSS availability requires enabled aiding'),
        ('gnss-independent-velocity',
         'auto const & group = m_gnss.lifecycle.state().velocity;',
         'auto const & group = m_gnss.lifecycle.state().horizontal_position;',
         'GNSS group availability requires its own'),
    ]
    mutation_controls(WORK, 'gnss_availability', HEADER, CONTROLS)
    print(f'GNSS availability semantic controls: pass ({len(CONTROLS)} mutations)', flush=True)


def check_innovation_reset(WORK):
    for SIZE in (2, 3):
        native_profiles(WORK, 'innovation_reset', f'Innovation reset: {SIZE} events',
                        [f'-DFORMAL_ESKF_PROOF_EVENT_COUNT={SIZE}'])
    HEADER = 'include/formal_eskf/runtime/session/ins_session.hpp'
    CONTROLS = [
        ('innovation-not-cleared', '            event = {};\n            event.clear = true;',
         '            event.clear = true;', 'Innovation clearing establishes all event fields'),
        ('innovation-no-clear-flag', '            event = {};\n            event.clear = true;',
         '            event = {};', 'Innovation clearing establishes all event fields'),
        ('innovation-negative-zero', '            event = {};\n            event.clear = true;',
         '            event = {};\n            event.innovation = -0.;\n            event.clear = true;',
         'Innovation clearing establishes all event fields'),
    ]
    mutation_controls(WORK, 'innovation_reset', HEADER, CONTROLS)
    print('Innovation reset controls: pass (8 native profiles, 3 mutations)', flush=True)


def check_ground_wiring(WORK):
    native_profiles(WORK, 'ground_wiring', 'Ground-effect wiring cases: 512 disabled, 512 enabled')
    HEADER = 'include/formal_eskf/runtime/session/ins_session_navigation.hpp'
    CONTROLS = [
        ('ground-event-epoch', 'event.time_us != latest->time_us', 'false',
         'Ground-effect receipt is optional'),
        ('ground-delayed-horizon', 'delayed != nullptr ? delayed->time_us : m_time_us', '((void)delayed, m_time_us)',
         'Ground-effect ingress preserves every provenance field'),
        ('ground-half-period', 'm_ground_effect.push(event, m_observations.half_period_us(),',
         'm_ground_effect.push(event, 0,', 'Ground-effect ingress preserves every provenance field'),
        ('ground-delay-sign', 'latest->time_us - horizon', 'horizon - latest->time_us',
         'Ground-effect ingress preserves every provenance field'),
        ('ground-update-clock', 'check_timing(m_ground_effect.update(m_time_us));',
         'check_timing(m_ground_effect.update(m_time_us + 1));',
         'Ground-effect delayed update uses the actual estimator horizon'),
        ('ground-ignored-failure', 'check_timing(m_ground_effect.update(m_time_us));',
         '(void)m_ground_effect.update(m_time_us);',
         'Ground-effect delayed failure latches one timing fault'),
    ]
    mutation_controls(WORK, 'ground_wiring', HEADER, CONTROLS)
    print('Ground-effect wiring controls: pass (4 native profiles, 6 mutations)', flush=True)


def check_navigation_models(WORK):
    OVERLAY = WORK / 'navigation-model'
    prediction_steps.generate_navigation(OVERLAY)
    for KIND, EXPECTED in [('gnss_observation', 'GNSS observation native cases: 576'),
                           ('gnss_position', 'GNSS position transaction native cases: 2304'),
                           ('height_fusion', 'Height transaction native cases: 13312')]:
        native_profiles(WORK, KIND, EXPECTED, ['-fno-fast-math', '-ffp-contract=off'], OVERLAY=OVERLAY)
    HEIGHT_OVERLAY = WORK / 'height-transaction'
    prediction_steps.generate_height(HEIGHT_OVERLAY)
    HEIGHT_WORK = WORK / 'height-storage-controls'
    HEIGHT_WORK.mkdir()
    native_profiles(HEIGHT_WORK, 'height_fusion', 'Height transaction native cases: 13312',
                    ['-DFORMAL_ESKF_PROOF_HEIGHT_ARRAY=1', '-fno-fast-math', '-ffp-contract=off'],
                    OVERLAY=HEIGHT_OVERLAY)
    print('Navigation library bindings: pass (16 native profiles)', flush=True)
    ARITHMETIC_WORK = WORK / 'arithmetic-caller-controls'
    ARITHMETIC_WORK.mkdir()
    native_profiles(ARITHMETIC_WORK, 'gnss_observation', 'GNSS observation native cases: 576',
                    ['-DFORMAL_ESKF_PROOF_SQUARE_CONTRACT=1', '-DFORMAL_ESKF_PROOF_OFFSET_CONTRACT=1',
                     '-fno-fast-math', '-ffp-contract=off'], OVERLAY=OVERLAY)
    print('GNSS arithmetic contract caller: pass (4 native profiles)', flush=True)


def check_height_fusion(WORK):
    native_profiles(WORK, 'height_fusion', 'Height transaction native cases: 13312',
                    ['-fno-fast-math', '-ffp-contract=off'], TIMEOUT=90)
    CONTROLS = [
        ('height-offset-sign', 'gps.altitude_msl_m + offset(2),', 'gps.altitude_msl_m - offset(2),',
         'Height forwards separate source epochs'),
        ('height-datum-order',
         'm_height_datum.to_msl(origin.point.height_ellipsoid_m, origin_altitude)',
         'm_height_datum.to_msl(current.point.height_ellipsoid_m, origin_altitude)',
         'Height converts origin then current ellipsoid heights'),
        ('height-reset-axis', 'continuity.recover_position(basis, {false, false, true})',
         'continuity.recover_position(basis, {true, false, false})', 'Height recovers only Down continuity'),
        ('height-early-reference', '    auto next_state = m_state;\n    auto next_covariance = m_covariance;\n    auto const result = height_owner.update(',
         '    m_origin = publication_origin;\n    m_msl_initialized = msl_initialized;\n    auto next_state = m_state;\n    auto next_covariance = m_covariance;\n    auto const result = height_owner.update(',
         'Height exposes a new MSL reference only after the entire update'),
        ('height-failed-owner', '    if (!check(result.status))\n    {\n        record_height(result, false);',
         '    if (!check(result.status))\n    {\n        m_height_aiding = height_owner;\n        record_height(result, false);',
         'Height publishes all staged numerical and lifecycle owners together'),
        ('height-height-only-authority', 'm_gnss_fusion.height                          ? height_type::GnssMode::fusion',
         'm_gnss_fusion.any()                           ? height_type::GnssMode::fusion',
         'Height forwards separate source epochs'),
    ]
    mutation_controls(WORK, 'height_fusion', 'include/formal_eskf/runtime/session/ins_session_navigation.hpp',
                      CONTROLS, TIMEOUT=90)
    CONTRACTS = ['-DFORMAL_ESKF_PROOF_SQUARE_CONTRACT=1', '-DFORMAL_ESKF_PROOF_OFFSET_CONTRACT=1']
    native_profiles(WORK, 'height_fusion', 'Height transaction native cases: 13312',
                    [*CONTRACTS, '-fno-fast-math', '-ffp-contract=off'], TIMEOUT=90)
    ROUTING = [
        ('height-offset-frame',
         'auto const offset = frame.rotation * gnss_position_offset();\n        gnss =',
         'auto const offset = matrix3_type::identity() * gnss_position_offset();\n        gnss =',
         'Height rotates the complete receiver offset'),
        ('height-noise-floor',
         'square(std::max(gps.vertical_accuracy_m, m_settings.height.minimum_gnss_noise_m))',
         'square(gps.vertical_accuracy_m)', 'Height squares the ordered floored vertical noise'),
    ]
    mutation_controls(WORK, 'height_fusion', 'include/formal_eskf/runtime/session/ins_session_navigation.hpp',
                      ROUTING, TIMEOUT=90, DEFINES=CONTRACTS)
    print('Height transaction controls: pass (8 native profiles, 8 mutations)', flush=True)


def check_gnss_position(WORK):
    native_profiles(WORK, 'gnss_position', 'GNSS position transaction native cases: 2304',
                    ['-fno-fast-math', '-ffp-contract=off'])
    CONTROLS = [
        ('gnss-position-offset-sign',
         'vector2_type::from_row_major({-offset(0), -offset(1)})',
         'vector2_type::from_row_major({offset(0), -offset(1)})',
         'GNSS position negates the rotated receiver offset'),
        ('gnss-position-reset-axes',
         'frame, NavigationReset::horizontal_position, vector3(xy(0), xy(1), 0)',
         'frame, NavigationReset::velocity, vector3(xy(0), xy(1), 0)',
         'GNSS position stages only horizontal recovery'),
        ('gnss-position-early-commit',
         '        if (!check(status) ||\n            !check(lifecycle.record_reset(LifecycleGroup::horizontal_position,',
         '        m_state = next_state;\n        if (!check(status) ||\n            !check(lifecycle.record_reset(LifecycleGroup::horizontal_position,',
         'GNSS position synchronizes output before committing'),
        ('gnss-position-noise-ceiling',
         'm_settings.gnss.maximum_position_noise_m));',
         'm_settings.gnss.minimum_position_noise_m));',
         'GNSS position clamps accuracy before squaring'),
        ('gnss-position-reset-report',
         'report(Group::gnss_position).record_reset(epoch, m_failure_status, false);',
         'report(Group::gnss_position).record_reset(epoch, m_failure_status, true);',
         'GNSS position reports preparation, correction and reset'),
    ]
    mutation_controls(WORK, 'gnss_position', 'include/formal_eskf/runtime/session/ins_session_navigation.hpp', CONTROLS)
    DEFINES = ['-fno-fast-math', '-ffp-contract=off',
               '-DFORMAL_ESKF_PROOF_SQUARE_CONTRACT=1', '-DFORMAL_ESKF_PROOF_OFFSET_CONTRACT=1']
    native_profiles(WORK, 'gnss_position', 'GNSS position transaction native cases: 2304', DEFINES)
    CONTRACT_CONTROLS = [
        ('position-contracted-offset',
         'auto const offset = frame.rotation * gnss_position_offset();\n    auto const xy =',
         'auto const offset = frame.rotation * (-gnss_position_offset());\n    auto const xy =',
         'GNSS position rotates the complete receiver offset'),
        ('position-contracted-square',
         'm_settings.gnss.maximum_position_noise_m));',
         'm_settings.gnss.minimum_position_noise_m));',
         'GNSS position squares the ordered bounded noise'),
    ]
    mutation_controls(WORK, 'gnss_position', 'include/formal_eskf/runtime/session/ins_session_navigation.hpp',
                      CONTRACT_CONTROLS, DEFINES=DEFINES)
    print('GNSS position controls: pass (8 native profiles, 7 mutations)', flush=True)


def check_gnss_velocity(WORK):
    native_profiles(WORK, 'gnss_velocity', 'GNSS velocity transaction native cases: 1792',
                    ['-fno-fast-math', '-ffp-contract=off'])
    CONTROLS = [
        ('gnss-velocity-reset-axes',
         'observation.frame, NavigationReset::velocity,',
         'observation.frame, NavigationReset::vertical_velocity,',
         'GNSS velocity stages the requested axes'),
        ('gnss-velocity-early-commit',
         '        if (!check(status) || !check(lifecycle.record_reset(LifecycleGroup::velocity,',
         '        m_state = next_state;\n        if (!check(status) || !check(lifecycle.record_reset(LifecycleGroup::velocity,',
         'GNSS velocity synchronizes output before committing'),
        ('gnss-velocity-feedback-failure',
         'if (!record_gps_fusion(LifecycleGroup::velocity, result.fusion.decision, result.fusion.status))',
         'if (!record_gps_fusion(LifecycleGroup::velocity, result.fusion.decision, result.fusion.status) && false)',
         'GNSS velocity tests recovery using delayed time'),
        ('gnss-velocity-reset-seed', '        m_velocity_seed_time_us = m_time_us;',
         '        m_velocity_seed_time_us = m_gnss.sample.time_us;',
         'GNSS velocity only a complete full reset reseeds velocity'),
        ('gnss-velocity-reset-report',
         'report(Group::gnss_velocity).record_reset(epoch, m_failure_status, false);',
         'report(Group::gnss_velocity).record_reset(epoch, m_failure_status, true);',
         'GNSS velocity reports each correction and staged reset'),
    ]
    mutation_controls(WORK, 'gnss_velocity', 'include/formal_eskf/runtime/session/ins_session_navigation.hpp', CONTROLS)
    print('GNSS velocity controls: pass (4 native profiles, 5 mutations)', flush=True)


def check_gnss_feedback(WORK):
    native_profiles(WORK, 'gnss_feedback', 'GNSS feedback native cases: 1024')
    CONTROLS = [
        ('gnss-feedback-order',
         'if (!check(m_gnss.lifecycle.record_fusion(group, m_gnss.sample.time_us, decision)) || !check(status))',
         'if (!check(status) || !check(m_gnss.lifecycle.record_fusion(group, m_gnss.sample.time_us, decision)))',
         'GNSS feedback consumes actual lifecycle authority'),
        ('gnss-feedback-epoch', 'm_gnss.lifecycle.record_fusion(group, m_gnss.sample.time_us, decision)',
         'm_gnss.lifecycle.record_fusion(group, m_time_us, decision)',
         'GNSS feedback consumes actual lifecycle authority'),
        ('gnss-feedback-failed-limit',
         '        if (!check(formal_eskf::runtime::limit_bias(m_state, m_settings.bias_limits)))',
         '        if (!check(formal_eskf::runtime::limit_bias(m_state, m_settings.bias_limits)) && false)',
         'GNSS feedback consumes actual lifecycle authority'),
        ('gnss-feedback-rejection-owner',
         'group == gnss_lifecycle_type::Group::velocity ? m_gnss.velocity_rejected : m_gnss.position_rejected',
         'true ? m_gnss.velocity_rejected : m_gnss.position_rejected',
         'GNSS feedback counts only completed outcomes'),
    ]
    mutation_controls(WORK, 'gnss_feedback', 'include/formal_eskf/runtime/session/ins_session_navigation.hpp', CONTROLS)
    print('GNSS feedback controls: pass (4 native profiles, 4 mutations)', flush=True)


def check_gnss_observation(WORK):
    native_profiles(WORK, 'gnss_observation', 'GNSS observation native cases: 576',
                    ['-fno-fast-math', '-ffp-contract=off'])
    CONTROLS = [
        ('gnss-observation-offset-sign',
         'gps.velocity_n - observation.frame.rotation * gnss_velocity_offset(imu)',
         'gps.velocity_n + observation.frame.rotation * gnss_velocity_offset(imu)',
         'GNSS observation subtracts the rotated receiver offset'),
        ('gnss-observation-vertical-noise',
         'm_settings.gnss.vertical_variance_multiplier * variance', 'variance',
         'GNSS observation squares the configured noise floor'),
        ('gnss-observation-noise-floor',
         'std::max(gps.speed_accuracy_m_s, m_settings.gnss.minimum_velocity_noise_m_s)',
         'std::min(gps.speed_accuracy_m_s, m_settings.gnss.minimum_velocity_noise_m_s)',
         'GNSS observation squares the configured noise floor'),
    ]
    mutation_controls(WORK, 'gnss_observation', 'include/formal_eskf/runtime/session/ins_session_navigation.hpp', CONTROLS)
    mutation_controls(WORK, 'gnss_observation', 'include/formal_eskf/runtime/session/ins_session.hpp', [
        ('session-square-product', 'static value_type square(value_type x) { return x * x; }',
         'static value_type square(value_type x) { return x + x; }',
         'Session square preserves the binary64 multiplication result')])
    mutation_controls(WORK, 'gnss_observation', 'include/formal_eskf/linalg/matrix.hpp', [
        ('session-offset-product',
         'Linalg::template multiply<Rows, Columns, OtherColumns>(m_storage, other.m_storage, result.m_storage);\n    return result;',
         'Linalg::template multiply<Rows, Columns, OtherColumns>(m_storage, other.m_storage, result.m_storage);\n    return -result;',
         'Session offset product preserves the ordered binary64 dot product')])
    print('GNSS observation controls: pass (4 native profiles, 5 mutations)', flush=True)


def check_gnss_health(WORK):
    native_profiles(WORK, 'gnss_health', 'GNSS health native cases: 192')
    CONTROLS = [
        ('gnss-health-down-sign', '-evidence.fusion_innovation(2)', 'evidence.fusion_innovation(2)',
         'GNSS health preserves previous vertical evidence on failure and uses the Down innovation sign'),
        ('gnss-health-failure-preservation', '    if (!check(evidence.gate.status))',
         '    if (!check(evidence.gate.status) && false)',
         'GNSS health preserves previous vertical evidence on failure and uses the Down innovation sign'),
        ('gnss-health-unavailable-ratios',
         'evidence.gate.diagnostics_valid ? evidence.gate.test_ratio : vector3(NAN, NAN, NAN)',
         'evidence.gate.test_ratio',
         'GNSS health retains ratios on failure and marks unavailable diagnostics as NaN'),
    ]
    mutation_controls(WORK, 'gnss_health', 'include/formal_eskf/runtime/session/ins_session_navigation.hpp', CONTROLS)
    print('GNSS health controls: pass (4 native profiles, 3 mutations)', flush=True)


def check_covariance(WORK):
    SOURCE = 'tests/esbmc/session_covariance_checks.cpp'
    for COMPILER in ('g++-11', 'clang++-18'):
        for OPTIMIZATION in ('-O0', '-O2'):
            for SESSION, BINARY64 in ((0, 0), (0, 1), (1, 1)):
                for CALLER in (0, 1):
                    for ALIAS in (0, 1):
                        NAME = f'covariance-{COMPILER}-{OPTIMIZATION[1:]}-{SESSION}-{BINARY64}-{CALLER}-{ALIAS}'
                        FLAGS = [f'-DFORMAL_ESKF_PROOF_SESSION={SESSION}', f'-DFORMAL_ESKF_PROOF_BINARY64={BINARY64}',
                                 '-DFORMAL_ESKF_PROOF_INS=1', f'-DFORMAL_ESKF_PROOF_PCOV_CONTRACT={CALLER}',
                                 f'-DFORMAL_ESKF_PROOF_ALIAS={ALIAS}', '-fno-fast-math', '-ffp-contract=off']
                        BINARY = compile_witness(COMPILER, OPTIMIZATION, 'covariance', FLAGS, WORK, NAME, SOURCE=SOURCE)
                        CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 30)
                        EXPECTED = 'Covariance caller native cases: 648' if CALLER else 'Covariance kernel/publication native cases: 8'
                        if CODE or EXPECTED not in TEXT:
                            raise RuntimeError(f'{NAME}: {TEXT}')
    CONTROLS = [
        ('covariance-finite-publication', 'include/formal_eskf/eskf/covariance.hpp', 0,
         '    if (!linalg::all_finite(candidate))\n    {\n        return Status::non_finite_result;\n    }\n    output = candidate;',
         '    output = candidate;', 'E-PCOV publisher: reject exactly non-finite candidates'),
        ('covariance-kernel-arguments', 'include/formal_eskf/eskf/covariance_prediction.hpp', 1,
         'detail::generated::ins_covariance(F_x, covariance, R, Q_i)',
         'detail::generated::ins_covariance(covariance, F_x, R, Q_i)',
         'E-PCOV: every F_x block, sign, dt evaluation order and untouched zero/identity'),
    ]
    for NAME, HEADER, CALLER, BEFORE, AFTER, PROPERTY in CONTROLS:
        ORIGINAL = (REPO_DIR / HEADER).read_text()
        if ORIGINAL.count(BEFORE) != 1:
            raise RuntimeError(f'Nonunique covariance mutation anchor: {NAME}')
        OVERLAY = WORK / NAME
        TARGET = OVERLAY / HEADER
        TARGET.parent.mkdir(parents=True, exist_ok=True)
        TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
        FLAGS = ['-DFORMAL_ESKF_PROOF_SESSION=1', '-DFORMAL_ESKF_PROOF_INS=1',
                 f'-DFORMAL_ESKF_PROOF_PCOV_CONTRACT={CALLER}', '-DFORMAL_ESKF_PROOF_ALIAS=0']
        BINARY = compile_witness('g++-11', '-O2', 'covariance', FLAGS, WORK, NAME, OVERLAY, SOURCE)
        CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 30)
        if CODE == 0 or PROPERTY not in TEXT:
            raise RuntimeError(f'{NAME} missed its intended assertion: {TEXT}')
        print(f'covariance control {NAME}: {TEXT.strip()}', flush=True)
    print('Covariance session/type controls: pass (48 native profiles, 2 mutations)', flush=True)


def check_magnetic_fusion(WORK):
    native_profiles(WORK, 'magnetic_fusion', 'Magnetic fusion native cases: 1024')
    HEADER = 'include/formal_eskf/runtime/session/ins_session_attitude.hpp'
    CONTROLS = [
        ('magnetic-fusion-permissions',
         'm_covariance, m_bias_learning_result.bias_update, m_settings.magnetic.checks);',
         'm_covariance, {}, m_settings.magnetic.checks);',
         'Magnetic fusion passes actual in-place state/P'),
        ('magnetic-fusion-feedback-order',
         'if (!check(m_magnetic.lifecycle.record_fusion(sample.time_us, fusion.decision)) || !check(fusion.status))',
         'if (!check(fusion.status) || !check(m_magnetic.lifecycle.record_fusion(sample.time_us, fusion.decision)))',
         'Magnetic fusion records its actual outcome and preserves the first fault'),
        ('magnetic-fusion-feedback-time',
         'm_magnetic.lifecycle.record_fusion(sample.time_us, fusion.decision)',
         'm_magnetic.lifecycle.record_fusion(m_time_us, fusion.decision)',
         'Magnetic fusion always feeds back its decision'),
        ('magnetic-fusion-unconditional-limit',
         'return fusion.decision != formal_eskf::runtime::FusionDecision::fused ||',
         'return false ||',
         'Magnetic fusion limits bias only'),
    ]
    mutation_controls(WORK, 'magnetic_fusion', HEADER, CONTROLS)
    print('Magnetic fusion controls: pass (4 native profiles, 4 mutations)', flush=True)


def check_magnetic_preparation(WORK):
    native_profiles(WORK, 'magnetic_preparation', 'Magnetic preparation native cases: 2048')
    HEADER = 'include/formal_eskf/runtime/session/ins_session_attitude.hpp'
    CONTROLS = [
        ('magnetic-preparation-unusable', '    if (!sample.usable)\n    {\n        return status_type::success;\n    }',
         '    if (false)\n    {\n        return status_type::success;\n    }',
         'Magnetic preparation transforms references only for a usable sample'),
        ('magnetic-preparation-health',
         '        auto const * health = m_magnetic_model.available() ? &health_n : nullptr;',
         '        auto const * health = &health_n;',
         'Magnetic preparation qualifies field after heading'),
        ('magnetic-preparation-event', '        event.field_accepted = m_magnetic.observation.field.accepted;',
         '        event.field_accepted = true;',
         'Magnetic preparation revokes heading only'),
        ('magnetic-preparation-reference',
         '    m_magnetic_quality_epoch.reference_id = m_magnetic_model.reference_id();',
         '    m_magnetic_quality_epoch.reference_id = 0;',
         'Magnetic preparation publishes quality with actual measurement'),
    ]
    mutation_controls(WORK, 'magnetic_preparation', HEADER, CONTROLS)
    print('Magnetic preparation controls: pass (4 native profiles, 4 mutations)', flush=True)


def check_gravity_fusion(WORK):
    native_profiles(WORK, 'gravity_fusion', 'Gravity fusion native cases: 2048',
                    ['-fno-fast-math', '-ffp-contract=off'])
    CONTRACT_WORK = WORK / 'weight-contract'
    CONTRACT_WORK.mkdir()
    native_profiles(CONTRACT_WORK, 'gravity_fusion', 'Gravity fusion native cases: 2048',
                    ['-DFORMAL_ESKF_PROOF_GRAVITY_WEIGHT_CONTRACT=1', '-fno-fast-math', '-ffp-contract=off'])
    HEADER = 'include/formal_eskf/runtime/session/ins_session_attitude.hpp'
    CONTROLS = [
        ('gravity-duration', 'sample.acceleration_period_us, clipping_mask,',
         'sample.angular_period_us, clipping_mask,', 'Gravity sampler receives acceleration duration'),
        ('gravity-angle-integral',
         'static_cast<double>(sample.angular_period_us) / sample.acceleration_period_us',
         'static_cast<double>(sample.acceleration_period_us) / sample.angular_period_us',
         'Gravity preserves specific force and preserves angle integral'),
        ('gravity-missing-clipping',
         'm_gravity.clipping_available && sample.accelerometer_clipping_available',
         'm_gravity.clipping_available || sample.accelerometer_clipping_available',
         'Gravity diagnostics retain actual source, epochs, missing clipping'),
        ('gravity-partial-observation', 'if (!observation.ready)', 'if (false)',
         'Gravity corrects only complete intervals'),
        ('gravity-failed-limit-count',
         'if (fused && !check(formal_eskf::runtime::limit_bias(m_state, m_settings.bias_limits)))',
         'if (fused && !check(formal_eskf::runtime::limit_bias(m_state, m_settings.bias_limits)) && false)',
         'Gravity distinguishes mode activity'),
        ('gravity-rejected-progress', 'm_gravity.corrections += fused;',
         'm_gravity.corrections += update.conditions.sample_eligible;', 'Gravity distinguishes mode activity'),
        ('gravity-diagnostic-epoch',
         'gravity_epoch(sample, observation.interval_us, clipping_available)',
         'gravity_epoch(sample, sample.acceleration_period_us, clipping_available)',
         'Gravity diagnostics retain actual source'),
    ]
    mutation_controls(WORK, 'gravity_fusion', HEADER, CONTROLS)
    mutation_controls(WORK, 'gravity_fusion', 'include/formal_eskf/linalg/operations.hpp', [
        ('gravity-weight-product',
         'return Linalg::template dot<Size>(detail::MatrixAccess::storage(left), detail::MatrixAccess::storage(right));',
         'return -Linalg::template dot<Size>(detail::MatrixAccess::storage(left), detail::MatrixAccess::storage(right));',
         'Session gravity weight preserves the ordered binary64 squared norm')])
    mutation_controls(WORK, 'gravity_fusion', 'include/formal_eskf/runtime/session/ins_diagnostics.hpp', [
        ('gravity-ratio-axis', 'test_ratio[axis] = result.test_ratio(axis);',
         'test_ratio[axis] = result.test_ratio(0);', 'Gravity diagnostics retain actual source')])
    print(f'Gravity fusion controls: pass (8 native profiles, {len(CONTROLS) + 2} mutations)', flush=True)


def check_ground_effect(WORK):
    native_profiles(WORK, 'ground_effect', 'Ground-effect native cases:')
    print('Ground-effect controls: pass (4 native profiles)', flush=True)
    HEADER = 'include/formal_eskf/runtime/sensors/height/ground_effect.hpp'
    CONTROLS = [
        ('ground-selection-time', 'event.time_us -= half_period_us;',
         'event.time_us -= 0;', 'Ground effect admission accounts once'),
        ('ground-rate-equality', 'event.time_us - m_last_selection_us < lag_us /',
         'event.time_us - m_last_selection_us <= lag_us /', 'Ground effect admits only new source events'),
        ('ground-premature-renewal', 'm_last_processing_us = processing;',
         'm_last_processing_us = processing; m_state.last_detection_us = processing;',
         'Ground effect admission accounts once'),
        ('ground-false-renewal', 'else if (selected && event.request)',
         'else if (m_state.event.request)', 'Ground effect adopts the newest eligible event'),
        ('ground-hold-equality', 'time_us - m_state.last_detection_us > m_hold_us',
         'time_us - m_state.last_detection_us >= m_hold_us',
         'Ground effect adopts the newest eligible event'),
        ('ground-reset-default', 'm_state = {};',
         'm_state = {}; m_state.event.in_air = false;', 'Ground effect reset clears its latch'),
    ]
    mutation_controls(WORK, 'ground_effect', HEADER, CONTROLS)
    print(f'Ground-effect semantic controls: pass ({len(CONTROLS)} mutations)', flush=True)
    check_ground_steps(WORK)


def check_ground_steps(WORK):
    sys.path.insert(0, str(REPO_DIR / 'formal/cpp/esbmc'))
    import ground_steps
    DIRECTORY = WORK / 'ground-steps'
    DIRECTORY.mkdir()
    OVERLAY = DIRECTORY / 'overlay'
    ground_steps.generate(OVERLAY / 'include')
    DEFINES = ['-DFORMAL_ESKF_PROOF_GROUND_STEPS=1']
    native_profiles(DIRECTORY, 'ground_effect', 'Ground-effect source-step cases:',
                    DEFINES, OVERLAY=OVERLAY)

    HEADER = ground_steps.HEADER
    ORIGINAL = (OVERLAY / HEADER).read_text()
    START = ORIGINAL.index('    // Verification-only data-free phases;')
    METHODS = ORIGINAL[START:ORIGINAL.index('private:\n', START)]
    CONTROLS = [
        ('prefix-boundary', 'stamp > time_us', 'stamp >= time_us',
         'Ground source prefix matches the full ledger'),
        ('single-due-event', 'due != 0 &&', 'due > 1 &&',
         'Ground source'),
        ('eligible-count', '++eligible;', 'eligible += 2;',
         'Ground source phases agree with the complete original owner update'),
        ('expired-count', '++m_counts.expired;', 'm_counts.expired += 2;',
         'Ground source phases agree with the complete original owner update'),
        ('count-age-equality', 'time_us - stamp < RingBuffer', 'time_us - stamp <= RingBuffer',
         'Ground source loops agree on the eligible population'),
        ('ring-epoch', 'pop_first_older_than(time_us, &event)', 'pop_first_older_than(time_us + 1, &event)',
         'Ground source'),
        ('hold-renewal', 'else if (selected && event.request)', 'else if (m_state.event.request)',
         'Ground source phases agree with the complete original owner update'),
    ]
    for NAME, BEFORE, AFTER, PROPERTY in CONTROLS:
        if METHODS.count(BEFORE) != 1:
            raise RuntimeError(f'Nonunique ground-step mutation: {NAME}')
        MUTATED = DIRECTORY / NAME
        shutil.copytree(OVERLAY, MUTATED)
        (MUTATED / HEADER).write_text(ORIGINAL.replace(METHODS, METHODS.replace(BEFORE, AFTER)))
        BINARY = compile_witness('g++-11', '-O2', 'ground_effect', DEFINES,
                                 DIRECTORY, NAME, MUTATED)
        CODE, TEXT = invoke([str(BINARY)], DIRECTORY / f'{NAME}.run.log', 30)
        if CODE == 0 or PROPERTY not in TEXT:
            raise RuntimeError(f'ground-step mutation missed its assertion: {NAME}\n{TEXT}')

    # Every bound source must reject a changed fingerprint before extraction.
    ORIGINAL_ROOT = ground_steps.REPO_DIR
    try:
        for INDEX, NAME in enumerate(ground_steps.PINS):
            STALE = DIRECTORY / f'stale-{INDEX}'
            for SOURCE in ground_steps.PINS:
                TARGET = STALE / SOURCE
                TARGET.parent.mkdir(parents=True, exist_ok=True)
                TARGET.write_bytes((REPO_DIR / SOURCE).read_bytes() + (b'\n' if SOURCE == NAME else b''))
            ground_steps.REPO_DIR = STALE
            try:
                ground_steps.generate(DIRECTORY / f'rejected-{INDEX}')
            except ValueError as ERROR:
                if str(ERROR) != f'source correspondence requires review: {NAME}':
                    raise
            else:
                raise RuntimeError(f'ground-step stale source was accepted: {NAME}')
    finally:
        ground_steps.REPO_DIR = ORIGINAL_ROOT
    print(f'Ground-effect source steps: pass (4 native profiles, {len(CONTROLS)} mutations, '
          f'{len(ground_steps.PINS)} stale-source controls)', flush=True)


def check_covariance_witness(WORK):
    DEFINES = ['-DFORMAL_ESKF_PROOF_COVARIANCE_WITNESS=1']
    native_profiles(WORK, 'covariance_witness', 'Covariance witness native cases: 14400', DEFINES)
    BINARY = compile_witness('g++-11', '-O2', 'covariance_witness', DEFINES, WORK, 'witness-negative')
    for MODE, PROPERTY in [('missing', 'requires an initialized independent witness'),
                           ('repeated', 'selected once from the complete coefficient domain'),
                           ('range', 'selected once from the complete coefficient domain')]:
        CODE, TEXT = invoke([str(BINARY), MODE], WORK / f'witness-{MODE}.log', 15)
        if CODE == 0 or PROPERTY not in TEXT:
            raise RuntimeError(f'Covariance witness {MODE} guard missed: {TEXT}')

    HEADER = REPO_DIR / 'formal/cpp/esbmc/session/frame_relation.hpp'
    ORIGINAL = HEADER.read_text()
    CONTROLS = [
        ('missing-column', ': row.c14;', ': row.c0;'),
        ('missing-row', ': rows.c14;', ': rows.c0;'),
    ]
    for NAME, BEFORE, AFTER in CONTROLS:
        if ORIGINAL.count(BEFORE) != 1:
            raise RuntimeError(f'Nonunique witness mutation: {NAME}')
        OVERLAY = WORK / NAME
        OVERLAY.mkdir()
        MUTATED = OVERLAY / 'frame_relation.hpp'
        MUTATED.write_text(ORIGINAL.replace(BEFORE, AFTER))
        HARNESS = OVERLAY / 'covariance_witness.cpp'
        HARNESS.write_text((HEADER.parent / 'covariance_witness.cpp').read_text().replace(
            '"frame_relation.hpp"', f'"{MUTATED}"'))
        SOURCE = OVERLAY / 'checks.cpp'
        SOURCE.write_text((REPO_DIR / 'tests/esbmc/session_covariance_witness_checks.cpp').read_text().replace(
            '"../../formal/cpp/esbmc/session/covariance_witness.cpp"', f'"{HARNESS}"'))
        BINARY = compile_witness('g++-11', '-O2', 'covariance_witness', [*DEFINES, '-I', str(HEADER.parent)],
                                 WORK, NAME, SOURCE=SOURCE)
        CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.log', 15)
        if CODE == 0 or 'Covariance selector retains every row and column' not in TEXT:
            raise RuntimeError(f'{NAME} missed its selector assertion: {TEXT}')
    print('Covariance witness controls: pass (4 native profiles, 3 guard failures, 2 selector mutations)', flush=True)


def main():
    check_binding()
    with tempfile.TemporaryDirectory(prefix='formal-eskf-prediction-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        check_covariance_witness(WORK)
        check_storage(WORK)
        check_startup_storage(WORK)
        check_producers(WORK)
        check_step(WORK)
        check_magnetic_completion(WORK)
        check_magnetic_selection(WORK)
        check_magnetic_request(WORK)
        check_gnss_availability(WORK)
        check_gnss_sample(WORK)
        check_gnss_quality(WORK)
        check_gravity_fusion(WORK)
        check_magnetic_preparation(WORK)
        check_magnetic_fusion(WORK)
        check_covariance(WORK)
        check_gnss_health(WORK)
        check_gnss_observation(WORK)
        check_gnss_feedback(WORK)
        check_navigation_models(WORK)
        check_gnss_position(WORK)
        check_gnss_velocity(WORK)
        check_height_fusion(WORK)
        check_ground_effect(WORK)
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
    elif sys.argv[1:] == ['--startup-storage']:
        with tempfile.TemporaryDirectory(prefix='formal-eskf-startup-storage-') as DIRECTORY:
            check_startup_storage(Path(DIRECTORY))
    elif sys.argv[1:] == ['--step']:
        with tempfile.TemporaryDirectory(prefix='formal-eskf-session-step-') as DIRECTORY:
            check_step(Path(DIRECTORY))
    elif sys.argv[1:] == ['--producers']:
        with tempfile.TemporaryDirectory(prefix='formal-eskf-prediction-producers-') as DIRECTORY:
            check_producers(Path(DIRECTORY))
    elif sys.argv[1:] == ['--magnetic-completion']:
        with tempfile.TemporaryDirectory(prefix='formal-eskf-magnetic-completion-') as DIRECTORY:
            check_magnetic_completion(Path(DIRECTORY))
    elif sys.argv[1:] == ['--magnetic-selection']:
        with tempfile.TemporaryDirectory(prefix='formal-eskf-magnetic-selection-') as DIRECTORY:
            check_magnetic_selection(Path(DIRECTORY))
    elif sys.argv[1:] == ['--magnetic-request']:
        with tempfile.TemporaryDirectory(prefix='formal-eskf-magnetic-request-') as DIRECTORY:
            check_magnetic_request(Path(DIRECTORY))
    elif sys.argv[1:] == ['--gnss-fusion']:
        with tempfile.TemporaryDirectory(prefix='formal-eskf-gnss-fusion-') as DIRECTORY:
            check_gnss_fusion(Path(DIRECTORY))
    elif sys.argv[1:] == ['--gnss-lifecycle']:
        with tempfile.TemporaryDirectory(prefix='formal-eskf-gnss-lifecycle-') as DIRECTORY:
            check_gnss_lifecycle(Path(DIRECTORY))
    elif sys.argv[1:] == ['--gnss-sample']:
        with tempfile.TemporaryDirectory(prefix='formal-eskf-gnss-sample-') as DIRECTORY:
            check_gnss_sample(Path(DIRECTORY))
    elif sys.argv[1:] == ['--navigation-models']:
        with tempfile.TemporaryDirectory(prefix='formal-eskf-navigation-models-') as DIRECTORY:
            check_navigation_models(Path(DIRECTORY))
    elif sys.argv[1:] == ['--gnss-position']:
        with tempfile.TemporaryDirectory(prefix='formal-eskf-gnss-position-') as DIRECTORY:
            check_gnss_position(Path(DIRECTORY))
    elif sys.argv[1:] == ['--height-fusion']:
        with tempfile.TemporaryDirectory(prefix='formal-eskf-height-fusion-') as DIRECTORY:
            check_height_fusion(Path(DIRECTORY))
    elif sys.argv[1:] == ['--covariance-witness']:
        with tempfile.TemporaryDirectory(prefix='formal-eskf-covariance-witness-') as DIRECTORY:
            check_covariance_witness(Path(DIRECTORY))
    elif sys.argv[1:] == ['--gnss-velocity']:
        with tempfile.TemporaryDirectory(prefix='formal-eskf-gnss-velocity-') as DIRECTORY:
            check_gnss_velocity(Path(DIRECTORY))
    elif sys.argv[1:] == ['--gnss-feedback']:
        with tempfile.TemporaryDirectory(prefix='formal-eskf-gnss-feedback-') as DIRECTORY:
            check_gnss_feedback(Path(DIRECTORY))
    elif sys.argv[1:] == ['--gnss-observation']:
        with tempfile.TemporaryDirectory(prefix='formal-eskf-gnss-observation-') as DIRECTORY:
            check_gnss_observation(Path(DIRECTORY))
    elif sys.argv[1:] == ['--gnss-health']:
        with tempfile.TemporaryDirectory(prefix='formal-eskf-gnss-health-') as DIRECTORY:
            check_gnss_health(Path(DIRECTORY))
    elif sys.argv[1:] == ['--gnss-quality']:
        with tempfile.TemporaryDirectory(prefix='formal-eskf-gnss-quality-') as DIRECTORY:
            check_gnss_quality(Path(DIRECTORY))
    elif sys.argv[1:] == ['--gnss-availability']:
        with tempfile.TemporaryDirectory(prefix='formal-eskf-gnss-availability-') as DIRECTORY:
            check_gnss_availability(Path(DIRECTORY))
    elif sys.argv[1:] == ['--innovation-reset']:
        with tempfile.TemporaryDirectory(prefix='formal-eskf-innovation-reset-') as DIRECTORY:
            check_innovation_reset(Path(DIRECTORY))
    elif sys.argv[1:] == ['--ground-wiring']:
        with tempfile.TemporaryDirectory(prefix='formal-eskf-ground-wiring-') as DIRECTORY:
            check_ground_wiring(Path(DIRECTORY))
    elif sys.argv[1:] == ['--covariance']:
        with tempfile.TemporaryDirectory(prefix='formal-eskf-session-covariance-') as DIRECTORY:
            check_covariance(Path(DIRECTORY))
    elif sys.argv[1:] == ['--magnetic-fusion']:
        with tempfile.TemporaryDirectory(prefix='formal-eskf-magnetic-fusion-') as DIRECTORY:
            check_magnetic_fusion(Path(DIRECTORY))
    elif sys.argv[1:] == ['--magnetic-preparation']:
        with tempfile.TemporaryDirectory(prefix='formal-eskf-magnetic-preparation-') as DIRECTORY:
            check_magnetic_preparation(Path(DIRECTORY))
    elif sys.argv[1:] == ['--gravity-fusion']:
        with tempfile.TemporaryDirectory(prefix='formal-eskf-gravity-fusion-') as DIRECTORY:
            check_gravity_fusion(Path(DIRECTORY))
    elif sys.argv[1:] == ['--ground-effect']:
        with tempfile.TemporaryDirectory(prefix='formal-eskf-ground-effect-') as DIRECTORY:
            check_ground_effect(Path(DIRECTORY))
    elif not sys.argv[1:]:
        main()
    else:
        raise SystemExit('usage: session_prediction_proofs.py '
                         '[--source-binding|--storage|--startup-storage|--producers|--step|--magnetic-completion|--magnetic-selection|--magnetic-request|--gnss-availability|--gnss-lifecycle|--gnss-fusion|--gnss-sample|--gnss-quality|--gnss-health|--gnss-observation|--gnss-feedback|--covariance-witness|--gnss-velocity|--gnss-position|--height-fusion|--navigation-models|--gravity-fusion|--magnetic-preparation|--magnetic-fusion|--covariance|--ground-effect|--ground-wiring|--innovation-reset]')
