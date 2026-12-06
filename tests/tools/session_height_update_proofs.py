#!/usr/bin/env python3
"""Native transaction controls for current height authority and receipt handling."""
from pathlib import Path
import tempfile

from session_seed_proofs import REPO_DIR, compile_witness, invoke

SOURCE = REPO_DIR / 'tests/esbmc/session_height_update_checks.cpp'
HEADER = 'include/formal_eskf/runtime/sensors/height/height_aiding.hpp'
COMMON = ['-DFORMAL_ESKF_PROOF_SESSION_SOLVE=1', '-DFORMAL_ESKF_PROOF_BINARY64=1',
          '-DFORMAL_ESKF_PROOF_STATE_SIZE=15', '-DFORMAL_ESKF_PROOF_MEASUREMENT_SIZE=1',
          '-DFORMAL_ESKF_PROOF_HEIGHT_LIBRARY=1', '-fno-fast-math', '-ffp-contract=off']
MUTATIONS = [
    ('missing-state-publication', 0, '    state = next_state;', '    (void)next_state;',
     'Height frame: every matrix coefficient'),
    ('missing-covariance-publication', 0, '    covariance = next_covariance;', '    (void)next_covariance;',
     'Height frame: every matrix coefficient'),
    ('receipt-clock', 0, 'barometer_receipt.latest_time_us < now_us', 'false',
     'Height update: receipt generation and prior-stage success determine exactly the permitted source calls'),
    ('premature-publication', 0,
     'if (!succeeded(result.status))\n        {\n            Result failure;',
     'if (!succeeded(result.status))\n        {\n            state = next_state;\n            Result failure;',
     'Height frame: every matrix coefficient'),
    ('reset-permission', 0, 'numerical_reset_required && result.height_resets == 0', '!numerical_reset_required && result.height_resets == 0',
     'Height update: receipt age and reset permission use their separate clocks and prior result'),
    ('gnss-authority', 1, 'source == Source::gnss && gnss_mode != GnssMode::fusion', 'false',
     'Height update: only fusion authority can process a GNSS correction'),
]


def main():
    import sys
    sys.path.insert(0, str(REPO_DIR / 'formal/cpp/esbmc'))
    from height_source import library_models
    ORIGINAL = (REPO_DIR / HEADER).read_text()
    with tempfile.TemporaryDirectory(prefix='formal-eskf-height-update-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        PREPARED = WORK / 'HeightAiding.hpp'
        PREPARED.write_text(library_models(ORIGINAL))
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPT in ('-O0', '-O2'):
                for MODE in (0, 1, 2):
                    NAME = f'{COMPILER}-{OPT[1:]}-mode{MODE}'
                    FLAGS = [*COMMON, f'-DFORMAL_ESKF_PROOF_HEIGHT_GNSS_MODE={MODE}',
                             f'-DFORMAL_ESKF_PROOF_HEIGHT_HEADER="{PREPARED}"']
                    BINARY = compile_witness(COMPILER, OPT, str(MODE), FLAGS, WORK, NAME, SOURCE=SOURCE)
                    CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.log', 30)
                    if CODE:
                        raise RuntimeError(f'{NAME}: {TEXT}')
        for NAME, MODE, BEFORE, AFTER, ASSERTION in MUTATIONS:
            if ORIGINAL.count(BEFORE) != 1:
                raise RuntimeError(f'{NAME}: source binding is not unique')
            MUTATED = WORK / f'{NAME}.hpp'
            MUTATED.write_text(library_models(ORIGINAL.replace(BEFORE, AFTER)))
            FLAGS = [*COMMON, f'-DFORMAL_ESKF_PROOF_HEIGHT_GNSS_MODE={MODE}',
                     f'-DFORMAL_ESKF_PROOF_HEIGHT_HEADER="{MUTATED}"']
            BINARY = compile_witness('g++-11', '-O2', str(MODE), FLAGS, WORK, NAME, SOURCE=SOURCE)
            CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.log', 30)
            if CODE == 0 or ASSERTION not in TEXT:
                raise RuntimeError(f'{NAME}: expected assertion not reached: {TEXT}')
    print(f'Height update native controls: pass (12 compiler/profile runs; {len(MUTATIONS)} named mutations)')


if __name__ == '__main__':
    main()
