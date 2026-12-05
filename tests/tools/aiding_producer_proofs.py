#!/usr/bin/env python3
"""Native and mutation controls for session-typed GNSS and magnetic producers."""

from pathlib import Path
import tempfile

from session_seed_proofs import REPO_DIR, compile_witness, invoke

SENSORS = 'include/formal_eskf/runtime/sensors/'
GNSS = SENSORS + 'gnss/gnss_quality.hpp'
FILTER = SENSORS + 'magnetic/magnetometer.hpp'
REFERENCE = SENSORS + 'magnetic/magnetic_reference.hpp'
MODEL = SENSORS + 'magnetic/magnetic_model.hpp'
CASES = [('gnss_quality', [f'-DFORMAL_ESKF_PROOF_GNSS_BOUNDARY={MODE}']) for MODE in range(3)]
CASES += [('magnetic_filter', []), ('bias_limits', ['-DFORMAL_ESKF_PROOF_STATE_SIZE=15'])]
CASES += [('magnetic_reference', [f'-DFORMAL_ESKF_PROOF_MAG_REFERENCE_CONTRACT={MODE}'])
          for MODE in range(4)]
CASES += [('magnetic_model', [f'-DFORMAL_ESKF_PROOF_MODEL_LEVEL_ALIAS={ALIAS}']) for ALIAS in range(3)]

# Each negative control must reach the relevant property, not a build failure.
MUTATIONS = [
    ('bias-bound', SENSORS + 'imu/imu.hpp', 'bias_limits', ['-DFORMAL_ESKF_PROOF_STATE_SIZE=15'],
     'state.b_g(axis) = std::clamp(state.b_g(axis), -limits.gyroscope, limits.gyroscope);',
     'state.b_g(axis) = state.b_g(axis);',
     'R-BIAS-LIMITS: symmetric coefficient bounds'),
    ('bias-frame', SENSORS + 'imu/imu.hpp', 'bias_limits', ['-DFORMAL_ESKF_PROOF_STATE_SIZE=15'],
     '    if (!scalar::is_finite<math_type>(limits.accelerometer)',
     '    state.p_n(0) = 0;\n    if (!scalar::is_finite<math_type>(limits.accelerometer)',
     'R-BIAS-LIMITS: preserve all non-bias state'),
    ('quality-health-equality', GNSS, 'gnss_quality', ['-DFORMAL_ESKF_PROOF_GNSS_BOUNDARY=0'],
     'recovered && elapsed > parameters.minimum_health_time_us',
     'recovered && elapsed >= parameters.minimum_health_time_us',
     'GNSS quality: exact strict initial/recovery timing'),
    ('quality-restart', GNSS, 'gnss_quality', ['-DFORMAL_ESKF_PROOF_GNSS_BOUNDARY=0'],
     '        m_last_pass_us = 0U;', '        m_last_pass_us = 0U; m_qualified = false;',
     'GNSS quality: restart clears only recent health times'),
    ('quality-first-delta', GNSS, 'gnss_quality', ['-DFORMAL_ESKF_PROOF_GNSS_BOUNDARY=1'],
     'm_previous_position_valid ? sample.position_delta_n(axis) : value_type{0}',
     'm_previous_position_valid ? value_type{0} : sample.position_delta_n(axis)',
     'GNSS motion: horizontal norms consume the two filtered vectors in order'),
    ('quality-stale-time', GNSS, 'gnss_quality', ['-DFORMAL_ESKF_PROOF_GNSS_BOUNDARY=2'],
     'sample.time_us <= m_sample_time_us', 'sample.time_us < m_sample_time_us',
     'GNSS quality: caller establishes motion-stage validity'),
    ('filter-reseed', FILTER, 'magnetic_filter', [],
     '!m_initialized || reseed ? sample', '!m_initialized || (reseed && false) ? sample',
     'R-MAGNETOMETER-FILTER: first/reseed sample replaces history'),
    ('filter-publication', FILTER, 'magnetic_filter', [],
     '    m_field_b = candidate;', '    m_field_b = sample;',
     'R-MAGNETOMETER-FILTER: first/reseed sample replaces history'),
    ('reference-clock', REFERENCE, 'magnetic_reference', ['-DFORMAL_ESKF_PROOF_MAG_REFERENCE_CONTRACT=2'],
     'now_us <= m_update_time_us', 'now_us < m_update_time_us',
     'R-MAGNETIC-REFERENCE: exact clock/position/origin admission'),
    ('reference-revision', REFERENCE, 'magnetic_reference', ['-DFORMAL_ESKF_PROOF_MAG_REFERENCE_CONTRACT=1'],
     '    ++m_state.reference_id;', '    m_state.reference_id += 2;',
     'R-MAGNETIC-REFERENCE: successful adoption publishes the supplied model'),
    ('reference-down', REFERENCE, 'magnetic_reference', ['-DFORMAL_ESKF_PROOF_MAG_REFERENCE_CONTRACT=3'],
     'field(2U) = sample.strength * inclination.sine;',
     'field(2U) = -(sample.strength * inclination.sine);',
     'R-MAGNETIC-REFERENCE: all three NED coefficients retain exact ordered IEEE products'),
    ('model-attempt', MODEL, 'magnetic_model', [],
     '    ++m_lookup_count;', '    /* omitted attempt */',
     'Magnetic model: attempts advance scheduling'),
    ('model-clock-equality', MODEL, 'magnetic_model', [],
     'now_us - m_last_lookup_time > m_lookup_interval_us',
     'now_us - m_last_lookup_time >= m_lookup_interval_us',
     'Magnetic model: strict lookup threshold'),
    ('model-heading-priority', MODEL, 'magnetic_model', [],
     'settings.geographic_heading && candidate.available()',
     'settings.geographic_heading && candidate.available() && false',
     'Magnetic model: selected declination reaches each primitive with one horizontal norm'),
]


def run_witness(WORK, NAME, KIND, DEFINES, COMPILER='g++-11', OPTIMIZATION='-O2', OVERLAY=None):
    SOURCE = REPO_DIR / f'tests/esbmc/{KIND}_checks.cpp'
    BINARY = compile_witness(COMPILER, OPTIMIZATION, KIND, DEFINES, WORK, NAME, OVERLAY, SOURCE)
    return invoke([str(BINARY)], WORK / f'{NAME}.run.log', 30)


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-aiding-producers-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        COUNT = 0
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPTIMIZATION in ('-O0', '-O2'):
                for SESSION in (0, 1):
                    for INDEX, (KIND, DEFINES) in enumerate(CASES):
                        NAME = f'{COMPILER}-{OPTIMIZATION[1:]}-session{SESSION}-{INDEX}'
                        CODE, TEXT = run_witness(WORK, NAME, KIND,
                                                 [f'-DFORMAL_ESKF_PROOF_SESSION={SESSION}', *DEFINES],
                                                 COMPILER, OPTIMIZATION)
                        if CODE:
                            raise RuntimeError(f'{NAME}: {TEXT}')
                        COUNT += 1
        print(f'Aiding producer controls: pass ({COUNT} compiler/type/profile runs)', flush=True)

        for NAME, HEADER, KIND, DEFINES, BEFORE, AFTER, PROPERTY in MUTATIONS:
            ORIGINAL = (REPO_DIR / HEADER).read_text()
            if ORIGINAL.count(BEFORE) != 1:
                raise RuntimeError(f'Nonunique mutation anchor: {NAME}')
            OVERLAY = WORK / NAME
            TARGET = OVERLAY / HEADER
            TARGET.parent.mkdir(parents=True, exist_ok=True)
            TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
            CODE, TEXT = run_witness(WORK, NAME, KIND, ['-DFORMAL_ESKF_PROOF_SESSION=1', *DEFINES], OVERLAY=OVERLAY)
            if CODE == 0 or PROPERTY not in TEXT:
                raise RuntimeError(f'{NAME} did not reach its intended assertion: {TEXT}')
            print(f'Aiding producer control: detected {NAME}', flush=True)
        print(f'Aiding producer semantic controls: pass ({len(MUTATIONS)} mutations)', flush=True)


if __name__ == '__main__':
    main()
