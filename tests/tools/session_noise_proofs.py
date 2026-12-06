#!/usr/bin/env python3
"""Same-type noise/storage witnesses and arithmetic/publication negative controls."""
from pathlib import Path
import tempfile
from session_seed_proofs import REPO_DIR, compile_witness, invoke

SOURCE = REPO_DIR / 'tests/esbmc/session_noise_checks.cpp'
COMMON = ['-DFORMAL_ESKF_PROOF_OPAQUE_MATH=1', '-fno-fast-math', '-ffp-contract=off']
HEADER = Path('include/formal_eskf/eskf/process_noise.hpp')
MUTATIONS = [
    ('sample-noise-period', '(noise.specific_force_variance(axis) * dt) * dt',
     'noise.specific_force_variance(axis) * dt', 'E-NOISE: every committed diagonal/zero entry'),
    ('premature-publication', 'linalg::Matrix<Linalg, 12U, 12U> candidate;',
     'linalg::Matrix<Linalg, 12U, 12U> candidate;\n    output = candidate;',
     'E-NOISE storage contract: output commits at most once'),
]


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-session-noise-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPT in ('-O0', '-O2'):
                for SESSION in (0, 1):
                    for STORAGE in (0, 1):
                        NAME = f'{COMPILER}-{OPT[1:]}-{SESSION}-{STORAGE}'
                        FLAGS = [*COMMON, f'-DFORMAL_ESKF_PROOF_SESSION={SESSION}',
                                 f'-DFORMAL_ESKF_PROOF_STORAGE_CONTRACT={STORAGE}']
                        BINARY = compile_witness(COMPILER, OPT, NAME, FLAGS, WORK, NAME, SOURCE=SOURCE)
                        CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.log', 30)
                        if CODE:
                            raise RuntimeError(f'{NAME}: {TEXT}')
        ORIGINAL = (REPO_DIR / HEADER).read_text()
        for NAME, BEFORE, AFTER, ASSERTION in MUTATIONS:
            if ORIGINAL.count(BEFORE) != 1:
                raise RuntimeError(f'{NAME}: source binding is not unique')
            OVERLAY = WORK / NAME
            TARGET = OVERLAY / HEADER
            TARGET.parent.mkdir(parents=True)
            TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
            FLAGS = [*COMMON, '-DFORMAL_ESKF_PROOF_SESSION=1', '-DFORMAL_ESKF_PROOF_STORAGE_CONTRACT=1']
            BINARY = compile_witness('g++-11', '-O2', NAME, FLAGS, WORK, NAME, OVERLAY, SOURCE)
            CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.log', 30)
            if CODE == 0 or ASSERTION not in TEXT:
                raise RuntimeError(f'{NAME}: intended assertion not reached: {TEXT}')
    print('Session noise native controls: pass (16 compiler/profile runs; two named mutations)')


if __name__ == '__main__':
    main()
