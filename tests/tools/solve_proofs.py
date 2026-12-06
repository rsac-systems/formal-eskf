#!/usr/bin/env python3
"""Native witnesses and semantic controls for legacy and session Cholesky proofs."""

from pathlib import Path
import tempfile

from session_seed_proofs import REPO_DIR, compile_witness, invoke

SOURCE = REPO_DIR / 'tests/esbmc/solve_checks.cpp'
HEADER = Path('include/formal_eskf/linalg/backend/cholesky.hpp')
FLAGS = ['-DFORMAL_ESKF_PROOF_SIZE=2', '-DFORMAL_ESKF_PROOF_COLUMNS=3',
         '-fno-fast-math', '-ffp-contract=off']
MUTATIONS = [
    ('wrong-quotient', 'return numerator / denominator;', 'return numerator * denominator;',
     'Regression: non-diagonal LLT success is reachable'),
    ('wrong-backward-entry', 'Backend::coefficient(factor, inner, row)',
     'Backend::coefficient(factor, row, inner)',
     'Regression: all solution coefficients, including last-cell faults'),
    ('accept-zero-pivot', 'if (residual <= value_type{0})', 'if (residual < value_type{0})',
     'F-SOLVE factor: scalar root receives a finite positive pivot'),
]


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-solve-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        for SESSION in (0, 1):
            DEFINES = [*FLAGS, f'-DFORMAL_ESKF_PROOF_SESSION_SOLVE={SESSION}']
            for COMPILER in ('g++-11', 'clang++-18'):
                for OPT in ('-O0', '-O2'):
                    NAME = f'{COMPILER}-{OPT[1:]}-session{SESSION}'
                    BINARY = compile_witness(COMPILER, OPT, 'solve', DEFINES, WORK, NAME, SOURCE=SOURCE)
                    CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.log', 15)
                    if CODE:
                        raise RuntimeError(f'{NAME}: {TEXT}')
            ORIGINAL = (REPO_DIR / HEADER).read_text()
            for MUTATION, BEFORE, AFTER, ASSERTION in MUTATIONS:
                if ORIGINAL.count(BEFORE) != 1:
                    raise RuntimeError(f'Nonunique production mutation: {MUTATION}')
                NAME = f'{MUTATION}-session{SESSION}'
                OVERLAY = WORK / NAME
                TARGET = OVERLAY / HEADER
                TARGET.parent.mkdir(parents=True)
                TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
                BINARY = compile_witness('g++-11', '-O2', 'solve', DEFINES, WORK, NAME,
                                         OVERLAY=OVERLAY, SOURCE=SOURCE)
                CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.log', 15)
                if CODE == 0 or ASSERTION not in TEXT:
                    raise RuntimeError(f'{NAME} did not reach its named assertion: {TEXT}')
        print('Cholesky native controls: pass (8 compiler/profile runs; 6 named mutations)')


if __name__ == '__main__':
    main()
