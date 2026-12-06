#!/usr/bin/env python3
"""Native controls for origin selection and coordinated publication contracts."""

from pathlib import Path
import sys
import shutil
import tempfile

from session_seed_proofs import REPO_DIR, compile_witness, invoke

HEADER = 'include/formal_eskf/runtime/session/ins_session_frames.hpp'
CASES = ('origin_selection', 'origin_rebase', 'origin_attachment')
MUTATIONS = (
    ('attachment-participant-order', 'origin_attachment',
     """    if (succeeded(status))
    {
        status = heading.rebase(candidate.rotation);
    }
    if (succeeded(status))
    {
        status = tilt.rebase(candidate.state.q_nb, candidate.covariance.template block<6, 6, 3, 3>());
    }""",
     """    if (succeeded(status))
    {
        status = tilt.rebase(candidate.state.q_nb, candidate.covariance.template block<6, 6, 3, 3>());
    }
    if (succeeded(status))
    {
        status = heading.rebase(candidate.rotation);
    }""",
     'Attachment preserves producer order, optional branches and first-failure precedence'),
    ('selection-datum-preservation', 'origin_selection', 'void InsSession<Linalg, Layout>::update_origin()\n{', 'void InsSession<Linalg, Layout>::update_origin()\n{\n    m_origin_control.datum_frame.m_initialized = !m_origin_control.datum_frame.m_initialized;', 'Origin selection preserves the height datum frame'),
    ('selection-relative-height-preservation', 'origin_selection', 'void InsSession<Linalg, Layout>::update_origin()\n{', 'void InsSession<Linalg, Layout>::update_origin()\n{\n    m_origin_control.relative_height_ellipsoid_m = 919.;', 'Origin selection preserves the height datum frame'),
    ('rebase-datum-preservation', 'origin_rebase', 'm_origin_control.output_axes = m_origin_control.output_axes * linalg::transpose(candidate.transform.rotation);', 'm_origin_control.output_axes = m_origin_control.output_axes * linalg::transpose(candidate.transform.rotation);\n    m_origin_control.datum_frame.m_initialized = !m_origin_control.datum_frame.m_initialized;', 'Origin transaction preserves datum ownership'),
    ('rebase-relative-height-preservation', 'origin_rebase', 'm_origin_control.output_axes = m_origin_control.output_axes * linalg::transpose(candidate.transform.rotation);', 'm_origin_control.output_axes = m_origin_control.output_axes * linalg::transpose(candidate.transform.rotation);\n    m_origin_control.relative_height_ellipsoid_m = 919.;', 'Origin transaction preserves datum ownership'),
    ('rebase-attempt-clock-preservation', 'origin_rebase', 'm_origin_control.output_axes = m_origin_control.output_axes * linalg::transpose(candidate.transform.rotation);', 'm_origin_control.output_axes = m_origin_control.output_axes * linalg::transpose(candidate.transform.rotation);\n    ++m_origin_control.attempt_time_us;', 'Origin transaction preserves datum ownership'),
    ('rebase-success-clock-preservation', 'origin_rebase', 'm_origin_control.output_axes = m_origin_control.output_axes * linalg::transpose(candidate.transform.rotation);', 'm_origin_control.output_axes = m_origin_control.output_axes * linalg::transpose(candidate.transform.rotation);\n    ++m_origin_control.success_time_us;', 'Origin transaction preserves datum ownership'),
    ('attachment-lever-arm-sign', 'origin_attachment',
     'geographic_matrix<geographic_backend_type>(-(axes * gnss_position_offset()))',
     'geographic_matrix<geographic_backend_type>(axes * gnss_position_offset())',
     'Attachment subtracts the rotated GNSS lever arm'),
    ('attachment-datum-epoch', 'origin_attachment',
     'datum.update(gps.stamp.time_us, gps.altitude_ellipsoid_m, gps.altitude_msl_m)',
     'datum.update(m_time_us, gps.altitude_ellipsoid_m, gps.altitude_msl_m)',
     'Attachment updates a copied datum from one paired raw GNSS epoch'),
    ('attachment-height-anchor', 'origin_attachment',
     'anchor = m_state.p_n - linalg::transpose(axes) * vector3(0, 0, down);',
     'anchor = m_state.p_n + linalg::transpose(axes) * vector3(0, 0, down);',
     'Attachment prepares the original state and covariance'),
    ('attachment-generation', 'origin_attachment',
     'continuity.rebase(candidate.transform.rotation, m_navigation_frame.generation());',
     'continuity.rebase(candidate.transform.rotation, m_navigation_frame.generation() + 1);',
     'First attachment preserves the initial generation'),
    ('attachment-height-publication', 'origin_attachment',
     'm_height_aiding = height;\n    m_height_datum = datum;',
     '(void)height;\n    m_height_datum = datum;',
     'Attachment reports only after every prepared participant'),
    ('attachment-innovation-clear', 'origin_attachment',
     '    record_output_reset(before, after, {});\n    clear_innovations(m_innovations.position);',
     '    record_output_reset(before, after, {});',
     'Attachment clears only completed position/velocity diagnostics'),
    ('selection-trigger', 'origin_selection',
     'if (!delayed.request || !delayed.within_domain', 'if (!current.request || !delayed.within_domain',
     'Origin selection keeps current-axis refresh'),
    ('selection-current-epoch', 'origin_selection',
     'frame_admission(m_state.p_n, m_state.v_n, output.time_us)',
     'frame_admission(m_state.p_n, m_state.v_n, m_time_us)',
     'Origin selection evaluates both estimates'),
    ('selection-attempt-clock', 'origin_selection',
     '    m_origin_control.attempt_time_us = m_time_us;',
     '    m_origin_control.attempt_time_us = m_time_us + 1;',
     'Origin selection records the attempt'),
    ('selection-axis-lever-arm', 'origin_selection',
     'output.p_n - so3::rotate(output.q_nb, m_sensor_positions.imu_b)',
     'output.p_n + so3::rotate(output.q_nb, m_sensor_positions.imu_b)',
     'Origin axis refresh evaluates the current body point'),
    ('rebase-output-epoch', 'origin_rebase',
     'm_output.fusion_time_us() != m_time_us || m_imu_history.fusion_time_us() != m_time_us)\n    {\n        return status_type::domain_error;',
     'm_imu_history.fusion_time_us() != m_time_us)\n    {\n        return status_type::domain_error;',
     'Origin transaction preserves admission'),
    ('rebase-current-transform', 'origin_rebase',
     'candidate.transform.rotation * output.p_n + candidate.transform.translation',
     'candidate.transform.rotation * output.p_n - candidate.transform.translation',
     'Origin transaction checks the complete transformed'),
    ('rebase-next-provenance', 'origin_rebase',
     'continuity.rebase(candidate.transform.rotation, m_navigation_frame.generation() + 1)',
     'continuity.rebase(candidate.transform.rotation, m_navigation_frame.generation())',
     'Origin transaction stages numerical provenance'),
    ('rebase-post-rotation', 'origin_rebase',
     'm_origin_control.output_axes = m_origin_control.output_axes * linalg::transpose(candidate.transform.rotation);',
     'm_origin_control.output_axes = m_origin_control.output_axes * candidate.transform.rotation;',
     'Origin transaction publishes staged participants'),
)


def run(WORK, NAME, KIND, COMPILER='g++-11', OPTIMIZATION='-O2', OVERLAY=None, DEFINES=()):
    BINARY = compile_witness(COMPILER, OPTIMIZATION, KIND,
                             ['-fno-fast-math', '-ffp-contract=off', *DEFINES], WORK, NAME, OVERLAY)
    return invoke([str(BINARY)], WORK / f'{NAME}.run.log', 30)



def storage_controls():
    # Frame 4 observes the disabled ground-effect event with physical storage;
    # IMU/output/context payloads must still reject access at this caller boundary.
    with tempfile.TemporaryDirectory(prefix='formal-eskf-origin-storage-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        for FRAME in (0, 4):
            FLAGS = ['-DFORMAL_ESKF_PROOF_STARTUP_ARRAY=1', f'-DFORMAL_ESKF_PROOF_ORIGIN_FRAME={FRAME}']
            for COMPILER in ('g++-11', 'clang++-18'):
                for OPTIMIZATION in ('-O0', '-O2'):
                    NAME = f'{COMPILER}-{OPTIMIZATION[1:]}-attachment-storage-{FRAME}'
                    CODE, TEXT = run(WORK, NAME, 'origin_attachment', COMPILER, OPTIMIZATION, DEFINES=FLAGS)
                    if CODE:
                        raise RuntimeError(f'{NAME}: {TEXT}')
        FLAGS = ['-DFORMAL_ESKF_PROOF_STARTUP_ARRAY=1', '-DFORMAL_ESKF_PROOF_ORIGIN_FRAME=4']
        ORIGINAL = (REPO_DIR / HEADER).read_text()
        BEFORE = 'bool InsSession<Linalg, Layout>::attach_navigation()\n{'
        assert ORIGINAL.count(BEFORE) == 1
        for NAME, ACCESS, PROPERTY in (
                ('imu-read', '(void)m_imu_history.m_samples[0].time_us;',
                 'Startup caller must not access history payload storage'),
                ('output-write', 'm_output.m_staged[63].time_us = 0;',
                 'Startup caller must not access history payload storage'),
                ('observation-read', '(void)m_observations.m_context.m_samples[127].time_us;',
                 'Startup caller must not access history payload storage'),
                ('ground-event-write', '++m_ground_effect.m_history.m_samples[0].time_us;',
                 'Origin transaction preserves every unrelated nested owner')):
            OVERLAY = WORK / NAME
            TARGET = OVERLAY / HEADER
            TARGET.parent.mkdir(parents=True)
            TARGET.write_text(ORIGINAL.replace(BEFORE, BEFORE + '\n    ' + ACCESS))
            CODE, TEXT = run(WORK, NAME, 'origin_attachment', OVERLAY=OVERLAY, DEFINES=FLAGS)
            if CODE == 0 or PROPERTY not in TEXT:
                raise RuntimeError(f'{NAME} missed its intended assertion: {TEXT}')
            print(f'Origin storage control: detected {NAME}', flush=True)
        print('Origin storage controls: pass (8 compiler profiles; 4 mutations)', flush=True)


def observer_controls():
    BASE = 'formal/cpp/esbmc/'
    MUTATIONS = (
        ('ned-origin', BASE + 'session/origin_participants.hpp',
         'frame_relation::same_matrix(a.m_origin_e, b.m_origin_e)',
         'Direct NED observer equals the independent indexed frame relation'),
        ('covariance', BASE + 'session/origin_participants.hpp',
         'same_covariance(x.covariance, y.covariance)',
         'Direct origin observer equals the complete flattened frame'),
        ('height-parameters', BASE + 'height_state_support.hpp',
         'equal &= (same(a.maximum_altitude_m, b.maximum_altitude_m));',
         'Eager height parameter observer preserves every original comparison'),
        ('height-bias', BASE + 'height_state_support.hpp',
         'equal &= (same(a.negative_time, b.negative_time));',
         'Eager height bias observer preserves every original comparison'),
        ('height-source', BASE + 'session/height_frame.hpp',
         'equal &= (a.generation == b.generation);',
         'Eager source observer preserves every original comparison'),
        ('height-owner', BASE + 'session/height_frame.hpp',
         'equal &= (same(a.m_barometer_lpf, b.m_barometer_lpf));',
         'Eager height owner observer preserves every original comparison'),
        ('heading', BASE + 'session/origin_participants.hpp',
         'equal &= (a.m_heading_seed_pending == b.m_heading_seed_pending);',
         'Eager heading observer preserves every original comparison'),
        ('tilt', BASE + 'session/origin_participants.hpp',
         'unsigned equal = a.m_aligned == b.m_aligned;',
         'Eager tilt observer preserves every original comparison'),
    )
    SOURCE = Path('tests/esbmc/session_origin_observers_checks.cpp')
    with tempfile.TemporaryDirectory(prefix='formal-eskf-origin-observers-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPTIMIZATION in ('-O0', '-O2'):
                for WITNESS in (0, 1):
                    NAME = f'{COMPILER}-{OPTIMIZATION[1:]}-observers-{WITNESS}'
                    BINARY = compile_witness(COMPILER, OPTIMIZATION, 'origin_observers',
                                             ['-fno-fast-math', '-ffp-contract=off',
                                              f'-DFORMAL_ESKF_PROOF_COVARIANCE_WITNESS={WITNESS}'], WORK, NAME)
                    CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 30)
                    if CODE:
                        raise RuntimeError(f'{NAME}: {TEXT}')
        for NAME, HEADER, BEFORE, PROPERTY in MUTATIONS:
            ORIGINAL = (REPO_DIR / HEADER).read_text()
            if ORIGINAL.count(BEFORE) != 1:
                raise RuntimeError(f'Nonunique origin observer mutation: {NAME}')
            OVERLAY = WORK / NAME
            shutil.copytree(REPO_DIR / 'formal/cpp/esbmc', OVERLAY / 'formal/cpp/esbmc',
                            ignore=shutil.ignore_patterns('__pycache__'))
            (OVERLAY / SOURCE).parent.mkdir(parents=True)
            shutil.copy2(REPO_DIR / SOURCE, OVERLAY / SOURCE)
            CONFIG = OVERLAY / 'integrations/px4/module'
            CONFIG.mkdir(parents=True)
            for FILE in ('DeploymentProfile.hpp', 'DeploymentConfig.hpp'):
                shutil.copy2(REPO_DIR / 'integrations/px4/module' / FILE, CONFIG / FILE)
            AFTER = 'unsigned equal = 1;' if NAME == 'tilt' else ('true' if NAME in ('covariance', 'ned-origin') else '')
            (OVERLAY / HEADER).write_text(ORIGINAL.replace(BEFORE, AFTER))
            BINARY = compile_witness('g++-11', '-O2', 'origin_observers',
                                     ['-fno-fast-math', '-ffp-contract=off',
                                      f'-DFORMAL_ESKF_PROOF_HEIGHT_HEADER="{REPO_DIR}/include/formal_eskf/runtime/sensors/height/height_aiding.hpp"'],
                                     WORK, NAME, SOURCE=OVERLAY / SOURCE)
            CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 30)
            if CODE == 0 or PROPERTY not in TEXT:
                raise RuntimeError(f'{NAME} missed its intended observer assertion: {TEXT}')
            print(f'Origin observer control: detected {NAME}', flush=True)
        print('Origin observer controls: pass (8 compiler/witness profiles; 8 mutations)', flush=True)


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-origin-transaction-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPTIMIZATION in ('-O0', '-O2'):
                for KIND in CASES:
                    NAME = f'{COMPILER}-{OPTIMIZATION[1:]}-{KIND}'
                    CODE, TEXT = run(WORK, NAME, KIND, COMPILER, OPTIMIZATION)
                    if CODE:
                        raise RuntimeError(f'{NAME}: {TEXT}')
        print(f'Origin transaction controls: pass ({4 * len(CASES)} compiler/profile runs)', flush=True)
        ORIGINAL = (REPO_DIR / HEADER).read_text()
        for NAME, KIND, BEFORE, AFTER, PROPERTY in MUTATIONS:
            if ORIGINAL.count(BEFORE) != 1:
                raise RuntimeError(f'Nonunique origin mutation: {NAME}')
            OVERLAY = WORK / NAME
            TARGET = OVERLAY / HEADER
            TARGET.parent.mkdir(parents=True)
            TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
            CODE, TEXT = run(WORK, NAME, KIND, OVERLAY=OVERLAY)
            if CODE == 0 or PROPERTY not in TEXT:
                raise RuntimeError(f'{NAME} did not reach its intended assertion: {TEXT}')
            print(f'Origin transaction control: detected {NAME}', flush=True)
        print(f'Origin transaction semantic controls: pass ({len(MUTATIONS)} mutations)', flush=True)




def frame_controls(PROFILES=None):
    if PROFILES is None:
        PROFILES = [(FRAME, 127) for FRAME in range(1, 9)] + [(6, 0), (7, 0), (8, 0)]
    MARKERS = {
        'origin_selection': 'void InsSession<Linalg, Layout>::update_origin()\n{',
        'origin_rebase': ('InsSession<Linalg, Layout>::rebase_navigation(FrameAdmission const & delayed, '
                          'FrameAdmission const & current)\n{'),
        'origin_attachment': 'bool InsSession<Linalg, Layout>::attach_navigation()\n{',
    }
    WRITES = {
        8: ('m_output.m_accel_bias(0) = 917.;',
            'Origin caller preserves output fields outside the declared producer footprint'),
        1: ('++m_session_id;', 'Origin transaction preserves every unrelated protocol field'),
        2: ('m_startup.m_collected = !m_startup.m_collected;', 'Origin transaction preserves every unrelated nested owner'),
        3: ('m_vertical_health.m_state.bad_sample = !m_vertical_health.m_state.bad_sample;',
            'Origin transaction preserves every unrelated nested owner'),
        4: ('m_magnetic.filter.m_initialized = !m_magnetic.filter.m_initialized;',
            'Origin transaction preserves every unrelated nested owner'),
        5: ('m_innovations.magnetic[0].clear = !m_innovations.magnetic[0].clear;',
            'Origin transaction preserves every unrelated nested owner'),
        6: ('++m_imu_history.m_samples[FORMAL_ESKF_TEST_HISTORY_SLOT % Layout::imu_capacity].time_us;',
            'Origin transaction preserves source identities, complete metadata and raw history payloads'),
        7: ('++m_observations.m_context.m_samples[FORMAL_ESKF_TEST_HISTORY_SLOT % Layout::context_capacity].time_us;',
            'Origin transaction preserves source identities, complete metadata and raw history payloads'),
    }
    with tempfile.TemporaryDirectory(prefix='formal-eskf-origin-frames-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPTIMIZATION in ('-O0', '-O2'):
                for KIND in CASES:
                    for FRAME, SLOT in PROFILES:
                        NAME = f'{COMPILER}-{OPTIMIZATION[1:]}-{KIND}-{FRAME}-{SLOT}'
                        DEFINES = [f'-DFORMAL_ESKF_PROOF_ORIGIN_FRAME={FRAME}',
                                   f'-DFORMAL_ESKF_TEST_HISTORY_SLOT={SLOT}']
                        CODE, TEXT = run(WORK, NAME, KIND, COMPILER, OPTIMIZATION, DEFINES=DEFINES)
                        if CODE:
                            raise RuntimeError(f'origin frame control failed: {NAME}\n{TEXT}')
        print(f'Origin retained-owner controls: pass ({4 * len(CASES) * len(PROFILES)} profiles)', flush=True)

        ORIGINAL = (REPO_DIR / HEADER).read_text()
        for KIND in CASES:
            MARKER = MARKERS[KIND]
            if ORIGINAL.count(MARKER) != 1:
                raise RuntimeError(f'origin frame mutation no longer uniquely binds {KIND}')
            for FRAME, SLOT in PROFILES:
                NAME = f'{KIND}-frame-write-{FRAME}-{SLOT}'
                WRITE, PROPERTY = WRITES[FRAME]
                OVERLAY = WORK / NAME
                TARGET = OVERLAY / HEADER
                TARGET.parent.mkdir(parents=True)
                TARGET.write_text(ORIGINAL.replace(MARKER, MARKER + '\n    ' + WRITE))
                DEFINES = [f'-DFORMAL_ESKF_PROOF_ORIGIN_FRAME={FRAME}',
                           f'-DFORMAL_ESKF_TEST_HISTORY_SLOT={SLOT}']
                CODE, TEXT = run(WORK, NAME, KIND, OVERLAY=OVERLAY, DEFINES=DEFINES)
                if CODE == 0 or PROPERTY not in TEXT:
                    raise RuntimeError(f'origin frame mutation missed its assertion: {NAME}\n{TEXT}')
                print(f'Origin retained-owner control: detected {NAME}', flush=True)


if __name__ == '__main__':
    if len(sys.argv) == 1:
        main()
    elif sys.argv[1:] == ['--observers']:
        observer_controls()
    elif sys.argv[1:] == ['--storage']:
        storage_controls()
    elif sys.argv[1:] == ['--frames']:
        frame_controls()
    else:
        raise SystemExit('usage: origin_transaction_proofs.py [--frames|--observers|--storage]')
