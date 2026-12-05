#!/usr/bin/env python3
"""Native and mutation controls for magnetic geometry and heading producers."""

from pathlib import Path
import tempfile

from session_seed_proofs import REPO_DIR, compile_witness, invoke

HEADING = 'include/formal_eskf/runtime/sensors/magnetic/magnetometer.hpp'
FIELD = 'include/formal_eskf/runtime/sensors/magnetic/magnetic_field.hpp'
CASES = [(f'geometry-{MODE}', ['-DFORMAL_ESKF_TEST_MAGNETIC_PART=0',
                              f'-DFORMAL_ESKF_PROOF_MAG_GEOMETRY_MODE={MODE}']) for MODE in range(5)]
CASES += [('heading-producers', ['-DFORMAL_ESKF_TEST_MAGNETIC_PART=1'])]
CASES += [(f'heading-{MODE}', ['-DFORMAL_ESKF_TEST_MAGNETIC_PART=1',
                             '-DFORMAL_ESKF_PROOF_HEADING_CALLER=1',
                             f'-DFORMAL_ESKF_PROOF_HEADING_MODE={MODE}']) for MODE in range(3)]
CASES += [('forward', ['-DFORMAL_ESKF_TEST_MAGNETIC_PART=2'])]
CASES += [(f'check-{ALIAS}-{VALUES}', ['-DFORMAL_ESKF_TEST_MAGNETIC_PART=2',
                                    '-DFORMAL_ESKF_PROOF_MAG_CHECK_CONTRACT=1',
                                    f'-DFORMAL_ESKF_PROOF_MAG_HEALTH_ALIAS={ALIAS}',
                                    f'-DFORMAL_ESKF_PROOF_MAG_CHECK_VALUES={VALUES}'])
          for ALIAS in range(4) for VALUES in (0, 1)]
MUTATIONS = [
    ('total-field', FIELD, 'geometry-1',
     'horizontal_squared + field(2U) * field(2U)', 'horizontal_squared',
     'total strength then horizontal squared magnitude'),
    ('heading-angle-order', FIELD, 'geometry-2',
     'measured_n(1U), measured_n(0U), measured_heading',
     'measured_n(0U), measured_n(1U), measured_heading',
     'exact y,x order reaches checked atan2'),
    ('filtered-down', HEADING, 'heading-producers',
     'auto const candidate = m_acceleration + (acceleration_n - m_acceleration) * alpha;',
     'auto candidate = m_acceleration + (acceleration_n - m_acceleration) * alpha;\n    candidate(2) = 0;',
     'all three force axes are filtered'),
    ('reset-pending-seed', HEADING, 'heading-producers',
     'm_state.consistent = true;\n        m_heading_seed_pending = false;',
     'm_state.consistent = true;\n        m_heading_seed_pending = true;',
     'full, IMU-gap and successful-alignment resets'),
    ('post-rebase-seed', HEADING, 'heading-1',
     'candidate.filtered_innovation = m_heading_seed_pending',
     'candidate.filtered_innovation = false',
     'full successful heading history'),
    ('seed-consumption', HEADING, 'heading-0',
     'm_state = candidate;\n    m_heading_seed_pending = false;\n    return Status::success;',
     'm_state = candidate;\n    m_heading_seed_pending = true;\n    return Status::success;',
     'only a complete angular update consumes'),
    ('heading-threshold-equality', HEADING, 'heading-1',
     'scalar::absolute<math_type>(candidate.filtered_innovation) >= parameters.heading_noise',
     'scalar::absolute<math_type>(candidate.filtered_innovation) > parameters.heading_noise',
     'full successful heading history'),
]


def run(WORK, NAME, DEFINES, COMPILER='g++-11', OPTIMIZATION='-O2', OVERLAY=None):
    SOURCE = REPO_DIR / 'tests/esbmc/magnetic_geometry_checks.cpp'
    BINARY = compile_witness(COMPILER, OPTIMIZATION, 'magnetic_geometry',
                             [*DEFINES, '-fno-fast-math', '-ffp-contract=off'], WORK, NAME, OVERLAY, SOURCE)
    return invoke([str(BINARY)], WORK / f'{NAME}.run.log', 30)


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-magnetic-producers-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        COUNT = 0
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPTIMIZATION in ('-O0', '-O2'):
                for SESSION, BINARY64 in ((1, 1), (0, 0), (0, 1)):
                    # All session bindings are new. Legacy heading oracles also
                    # changed for the current full-force history and seed flag.
                    for KIND, DEFINES in CASES:
                        if SESSION == 0 and not KIND.startswith('heading'):
                            continue
                        NAME = f'{COMPILER}-{OPTIMIZATION[1:]}-s{SESSION}-b{BINARY64}-{KIND}'
                        FLAGS = [f'-DFORMAL_ESKF_PROOF_SESSION={SESSION}',
                                 f'-DFORMAL_ESKF_PROOF_BINARY64={BINARY64}', *DEFINES]
                        CODE, TEXT = run(WORK, NAME, FLAGS, COMPILER, OPTIMIZATION)
                        if CODE:
                            raise RuntimeError(f'{NAME}: {TEXT}')
                        COUNT += 1
        print(f'Magnetic producer controls: pass ({COUNT} compiler/type/profile runs)', flush=True)

        for NAME, HEADER, KIND, BEFORE, AFTER, PROPERTY in MUTATIONS:
            ORIGINAL = (REPO_DIR / HEADER).read_text()
            if ORIGINAL.count(BEFORE) != 1:
                raise RuntimeError(f'Nonunique magnetic mutation anchor: {NAME}')
            OVERLAY = WORK / NAME
            TARGET = OVERLAY / HEADER
            TARGET.parent.mkdir(parents=True)
            TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
            FLAGS = ['-DFORMAL_ESKF_PROOF_SESSION=1', *dict(CASES)[KIND]]
            CODE, TEXT = run(WORK, NAME, FLAGS, OVERLAY=OVERLAY)
            if CODE == 0 or PROPERTY not in TEXT:
                raise RuntimeError(f'{NAME} did not reach its intended assertion: {TEXT}')
            print(f'Magnetic producer control: detected {NAME}', flush=True)
        print(f'Magnetic producer semantic controls: pass ({len(MUTATIONS)} mutations)', flush=True)


if __name__ == '__main__':
    main()
