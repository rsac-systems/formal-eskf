#!/usr/bin/env python3
"""Native numerical controls for the correction producer backend bindings."""

from pathlib import Path
import tempfile

from session_seed_proofs import REPO_DIR, compile_witness, invoke

SOURCE = REPO_DIR / 'tests/esbmc/correction_checks.cpp'
FLAGS = ['-DFORMAL_ESKF_PROOF_STATE_SIZE=15', '-DFORMAL_ESKF_PROOF_MEASUREMENT_SIZE=1',
         '-fno-fast-math', '-ffp-contract=off']


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-correction-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        for SESSION in (0, 1):
            DEFINES = [*FLAGS, f'-DFORMAL_ESKF_PROOF_SESSION_SOLVE={SESSION}']
            for COMPILER in ('g++-11', 'clang++-18'):
                for OPT in ('-O0', '-O2'):
                    NAME = f'{COMPILER}-{OPT[1:]}-session{SESSION}'
                    BINARY = compile_witness(COMPILER, OPT, 'correction', DEFINES, WORK, NAME, SOURCE=SOURCE)
                    CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.log', 15)
                    if CODE:
                        raise RuntimeError(f'{NAME}: {TEXT}')
            for FAULT, ASSERTION in (
                (1, 'Regression: full correlated Joseph covariance, including last-cell faults'),
                (2, 'Regression: every correction coordinate, including the last'),
            ):
                NAME = f'last-cell-{FAULT}-session{SESSION}'
                BINARY = compile_witness('g++-11', '-O2', 'correction',
                                         [*DEFINES, f'-DFORMAL_ESKF_PROOF_CHECK_FAULT={FAULT}'],
                                         WORK, NAME, SOURCE=SOURCE)
                CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.log', 15)
                if CODE == 0 or ASSERTION not in TEXT:
                    raise RuntimeError(f'{NAME} did not reach its named assertion: {TEXT}')
        for COLUMNS in (1, 2, 3, 15):
            for COMPILER in ('g++-11', 'clang++-18'):
                NAME = f'{COMPILER}-entry-indices-{COLUMNS}'
                DEFINES = ['-DFORMAL_ESKF_PROOF_SESSION_SOLVE=1',
                           '-DFORMAL_ESKF_PROOF_ROWS=15', '-DFORMAL_ESKF_PROOF_INNER=15',
                           f'-DFORMAL_ESKF_PROOF_PRODUCT_COLUMNS={COLUMNS}',
                           '-DFORMAL_ESKF_PROOF_PRODUCT_BOUNDARY=2',
                           '-fno-fast-math', '-ffp-contract=off']
                BINARY = compile_witness(COMPILER, '-O2', 'entry', DEFINES, WORK, NAME,
                                         SOURCE=REPO_DIR / 'tests/esbmc/correction_entry_checks.cpp')
                CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.log', 15)
                if CODE:
                    raise RuntimeError(f'{NAME}: {TEXT}')
        print('Correction native controls: pass (16 compiler/profile runs; all 315 matrix-entry indices; 4 output corruption controls)')


if __name__ == '__main__':
    main()
