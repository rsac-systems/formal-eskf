#!/usr/bin/env python3
"""Native witnesses and semantic controls for the navigation-prior caller."""

from pathlib import Path
import tempfile

from session_seed_proofs import compile_witness, invoke, REPO_DIR

HEADER = 'include/formal_eskf/runtime/session/ins_session_steps.hpp'
CASES = [('navigation_prior', []), ('prior_origin', []), ('prior_height', [])]
MUTATIONS = [
    ('navigation-speed', 'speed > m_settings.origin.maximum_speed_m_s ||', 'false ||',
     'Attitude prior enforces entry'),
    ('navigation-latitude', 'std::abs(position.latitude_deg) > m_settings.origin.maximum_latitude_deg ||',
     'false ||', 'Attitude prior enforces entry'),
    ('navigation-height', 'position.height_ellipsoid_m > m_settings.origin.maximum_height_m ||',
     'false ||', 'Attitude prior enforces entry'),
    ('navigation-variance', 'seed_covariance(3 + axis, 3 + axis) = vv;',
     'seed_covariance(3 + axis, 3 + axis) = pv;', 'Navigation prior hands off its velocity'),
    ('navigation-cross-block', 'seed_covariance(3 + axis, 3 + axis) = vv;',
     'seed_covariance(3 + axis, 3 + axis) = vv;\n            seed_covariance(axis, 3 + axis) = pv;',
     'Navigation prior hands off its velocity'),
    ('navigation-velocity', 'seed_state.v_n = navigation->velocity_n;', '(void)navigation->velocity_n;',
     'Navigation prior hands off its velocity'),
    ('navigation-variance-admission', 'pv <= 0 || !std::isfinite(vv) || vv <= 0',
     'pv < 0 || !std::isfinite(vv) || vv < 0', 'Attitude prior enforces entry'),
    ('navigation-early-origin', '        m_navigation_frame = frame;',
     '        m_navigation_frame = frame;\n        ++m_origin_control.attempt_time_us;',
     'Initial navigation does not fabricate a rebase'),
    ('navigation-frame-copy', '        m_navigation_frame = frame;', '        (void)frame;',
     'Navigation success publishes both prepared NED'),
    ('navigation-datum-copy', '        m_height_datum = datum;', '        (void)datum;',
     'Navigation success publishes the paired datum'),
    ('navigation-datum-sign', 'datum.update(sample.time_us, position.height_ellipsoid_m, navigation->altitude_msl_m)',
     'datum.update(sample.time_us, navigation->altitude_msl_m, position.height_ellipsoid_m)',
     'Navigation success publishes the paired datum'),
    ('navigation-height-seed', 'height.initialize(sample.time_us, navigation->altitude_msl_m)',
     'height.initialize(sample.time_us, position.height_ellipsoid_m)',
     'Navigation height preparation uses the copied live height'),
    ('navigation-height-alias', '    auto height = m_height_aiding;', '    auto & height = m_height_aiding;',
     'Navigation preparation leaves the live height owner'),
    ('navigation-height-handoff',
     'seed(seed_state, seed_covariance, sample, arrival_us, navigation != nullptr ? &height : nullptr)',
     'seed(seed_state, seed_covariance, sample, arrival_us, nullptr)',
     'Navigation prior hands off its velocity'),
    ('navigation-velocity-epoch', '        m_velocity_seed_time_us = m_time_us;',
     '        m_velocity_seed_time_us = m_time_us + 1;', 'Navigation success publishes the paired datum'),
    ('navigation-projection-axis', 'origin.projection.set_origin(position.latitude_deg, position.longitude_deg, sample.time_us)',
     'origin.projection.set_origin(position.longitude_deg, position.latitude_deg, sample.time_us)',
     'Navigation success preserves the fixed-map origin'),
]


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-navigation-prior-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPTIMIZATION in ('-O0', '-O2'):
                for INDEX, (KIND, DEFINES) in enumerate(CASES):
                    NAME = f'{COMPILER}-{OPTIMIZATION[1:]}-{INDEX}'
                    BINARY = compile_witness(COMPILER, OPTIMIZATION, KIND, DEFINES, WORK, NAME)
                    CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 30)
                    if CODE:
                        raise RuntimeError(f'native navigation witness failed: {NAME}\n{TEXT}')
        print(f'Navigation prior native controls: pass ({4 * len(CASES)} compiler/profile runs)', flush=True)

        ENTRIES = [(HEADER, 'navigation_prior', M) for M in MUTATIONS]
        ENTRIES += [('include/formal_eskf/geodesy/local_ned.hpp', 'prior_origin',
                     ('origin-input-frame', '    vector_type origin_e;',
                      '    const_cast<GeodeticPosition &>(origin).height_ellipsoid_m = 0;\n    vector_type origin_e;',
                      'Actual session origin producer preserves'))]
        ENTRIES += [('include/formal_eskf/runtime/frames/navigation_frame.hpp', 'navigation_prior',
                     ('navigation-scratch', '            m_reference = m_working;',
                      '            m_reference = m_working;\n            m_candidate.covariance(14, 14) = 1;',
                      'Navigation success publishes both prepared NED'))]
        ENTRIES += [('include/formal_eskf/runtime/frames/navigation_frame.hpp', 'navigation_prior',
                     ('navigation-reference', '            m_reference = m_working;',
                      '            (void)m_working;', 'Navigation success publishes both prepared NED'))]
        ENTRIES += [('include/formal_eskf/runtime/frames/navigation_frame.hpp', 'navigation_prior',
                     ('navigation-default-transform', '    transform_type m_to_reference{}, m_next_reference{};',
                      '    transform_type m_to_reference{linalg::Matrix<Linalg, 3, 3>{}, vector_type{}}, m_next_reference{};',
                      'Navigation success publishes both prepared NED'))]
        ENTRIES += [('include/formal_eskf/runtime/sensors/height/height_aiding.hpp', 'prior_height', M)
                    for M in [
                        ('prior-height-origin', '        m_origin_altitude = origin_altitude;',
                         '        m_origin_altitude = 0;', 'Prepared startup height uses its supplied origin'),
                        ('prior-height-history', '        *this = HeightAiding{m_parameters, m_precision};',
                         '        (void)m_parameters;', 'Prepared startup height uses its supplied origin'),
                        ('prior-height-epoch', '        m_started = now_us;', '        m_started = now_us + 1;',
                         'Prepared startup height uses its supplied origin'),
                    ]]
        for SOURCE, KIND, (NAME, BEFORE, AFTER, PROPERTY) in ENTRIES:
            ORIGINAL = (REPO_DIR / SOURCE).read_text()
            if ORIGINAL.count(BEFORE) != 1:
                raise RuntimeError(f'mutation no longer uniquely binds production: {NAME}')
            OVERLAY = WORK / NAME
            TARGET = OVERLAY / SOURCE
            TARGET.parent.mkdir(parents=True)
            TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
            DEFINES = []
            if KIND == 'prior_height':
                DEFINES = [f'-DFORMAL_ESKF_PROOF_HEIGHT_HEADER="{TARGET}"']
            BINARY = compile_witness('g++-11', '-O2', KIND, DEFINES, WORK, NAME, OVERLAY)
            CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 30)
            if CODE == 0 or PROPERTY not in TEXT:
                raise RuntimeError(f'mutation did not fail its intended assertion: {NAME}\n{TEXT}')
            print(f'Navigation prior semantic control: detected {NAME}', flush=True)
        print(f'Navigation prior semantic controls: pass ({len(ENTRIES)} mutations)', flush=True)


if __name__ == '__main__':
    main()
