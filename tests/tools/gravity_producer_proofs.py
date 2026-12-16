#!/usr/bin/env python3
"""Native and mutation controls for exact-session gravity sampler producers."""

from pathlib import Path
import tempfile

from session_seed_proofs import REPO_DIR, compile_witness, invoke

HEADER = 'include/formal_eskf/runtime/sensors/gravity/accelerometer.hpp'
CASES = [
    ['-DFORMAL_ESKF_TEST_GRAVITY_PRODUCER=0'],
    ['-DFORMAL_ESKF_TEST_GRAVITY_PRODUCER=1', '-DFORMAL_ESKF_PROOF_SAMPLE_CONTRACT=1'],
    ['-DFORMAL_ESKF_TEST_GRAVITY_PRODUCER=2'],
    ['-DFORMAL_ESKF_TEST_GRAVITY_PRODUCER=3'],
    ['-DFORMAL_ESKF_TEST_GRAVITY_PRODUCER=4'],
]
MUTATIONS = [
    ('clear-minimum', 2,
     'm_average_period_us * 0.5);', 'm_average_period_us * 0.25);',
     'clear: exact round/cast/count and target/minimum equations'),
    ('integration-prior', 1,
     'so3::inverse_rotate(delta_q, m_delta_velocity) +', 'vector_type{} +',
     'integration validates increments, propagates Exp failure and checks rotated result'),
    ('integration-force', 1,
     'auto const delta_velocity = imu.specific_force_b * dt;',
     'auto const delta_velocity = imu.angular_rate_b * dt;',
     'newest dt-scaled increment is inverse-rotated exactly once'),
    ('interval-equality', 3,
     'static_cast<double>(interval_us) > m_target_period_us;',
     'static_cast<double>(interval_us) >= m_target_period_us;',
     'sample owner: quotient scalar and order'),
    ('unknown-clipping', 3,
     'm_clipping_mask < 0 || clipping_mask < 0 ? -1 : m_clipping_mask | clipping_mask;',
     'm_clipping_mask < 0 || clipping_mask < 0 ? 0 : m_clipping_mask | clipping_mask;',
     'sample owner: exact m_clipping_mask'),
    ('magnitude-filter', 4,
     '    m_filtered_specific_force_b = candidate;',
     '    m_filtered_specific_force_b = specific_force_b;',
     'R-ACCELEROMETER-MAGNITUDE: seed or fixed-alpha filter'),
    ('magnitude-overflow-publication', 4,
     '    auto const squared_norm = linalg::squared_norm(candidate);',
     '    if (!linalg::all_finite(candidate)) { m_filtered_specific_force_b = candidate; }\n'
     '    auto const squared_norm = linalg::squared_norm(candidate);',
     'R-ACCELEROMETER-MAGNITUDE: failure preserves all history'),
    ('clipping-third-axis', 4,
     'conditions.clipped[0U] || conditions.clipped[1U] || conditions.clipped[2U]',
     'conditions.clipped[0U] || conditions.clipped[1U]',
     'R-ACCELEROMETER-CONDITIONS: exact status'),
]


def run(WORK, NAME, DEFINES, COMPILER='g++-11', OPTIMIZATION='-O2', OVERLAY=None):
    SOURCE = REPO_DIR / 'tests/esbmc/gravity_producer_checks.cpp'
    BINARY = compile_witness(COMPILER, OPTIMIZATION, 'gravity_producer', DEFINES,
                             WORK, NAME, OVERLAY, SOURCE)
    return invoke([str(BINARY)], WORK / f'{NAME}.run.log', 30)


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-gravity-producers-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        COUNT = 0
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPTIMIZATION in ('-O0', '-O2'):
                for SESSION in (0, 1):
                    # Session checks use binary64. The portable magnitude guard supports both formats.
                    PROFILES = CASES if SESSION else [*CASES, [*CASES[4], '-DFORMAL_ESKF_PROOF_BINARY64=0']]
                    for INDEX, DEFINES in enumerate(PROFILES):
                        NAME = f'{COMPILER}-{OPTIMIZATION[1:]}-session{SESSION}-{INDEX}'
                        CODE, TEXT = run(WORK, NAME, [f'-DFORMAL_ESKF_PROOF_SESSION={SESSION}', *DEFINES],
                                         COMPILER, OPTIMIZATION)
                        if CODE:
                            raise RuntimeError(f'{NAME}: {TEXT}')
                        COUNT += 1
        print(f'Gravity producer controls: pass ({COUNT} compiler/type/profile runs)', flush=True)

        ORIGINAL = (REPO_DIR / HEADER).read_text()
        for NAME, INDEX, BEFORE, AFTER, PROPERTY in MUTATIONS:
            if ORIGINAL.count(BEFORE) != 1:
                raise RuntimeError(f'Nonunique gravity mutation anchor: {NAME}')
            OVERLAY = WORK / NAME
            TARGET = OVERLAY / HEADER
            TARGET.parent.mkdir(parents=True)
            TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
            CODE, TEXT = run(WORK, NAME, ['-DFORMAL_ESKF_PROOF_SESSION=1', *CASES[INDEX]], OVERLAY=OVERLAY)
            if CODE == 0 or PROPERTY not in TEXT:
                raise RuntimeError(f'{NAME} did not reach its intended assertion: {TEXT}')
            print(f'Gravity producer control: detected {NAME}', flush=True)
        print(f'Gravity producer semantic controls: pass ({len(MUTATIONS)} mutations)', flush=True)


if __name__ == '__main__':
    main()
