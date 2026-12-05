#!/usr/bin/env python3
"""Check correction publication with the exact session backend and aliases."""

from pathlib import Path
import tempfile

from session_seed_proofs import REPO_DIR, compile_witness, invoke

HEADER = 'include/formal_eskf/eskf/correction.hpp'
MUTATIONS = [
    ('transform-sign', 'covariance_type::identity() - K * H',
     'covariance_type::identity() + K * H', 'Guard apply sends the original prior'),
    ('early-error', 'auto const A = covariance_type::identity() - K * H;',
     'correction_output = delta_x; auto const A = covariance_type::identity() - K * H;',
     'Guard apply retains prior and both outputs'),
    ('skip-finite-error', 'if (!linalg::all_finite(delta_x) || !linalg::all_finite(A))',
     'if (!linalg::all_finite(A))', 'Guard apply checks finite error'),
    ('skip-finite-transform', 'if (!linalg::all_finite(delta_x) || !linalg::all_finite(A))',
     'if (!linalg::all_finite(delta_x))', 'Guard apply checks finite error'),
    ('ignore-finish-failure', 'if (!succeeded(covariance_status))', 'if (false)',
     'Guard apply checks finite error'),
    ('omit-error-publication', '    correction_output = delta_x;',
     '    (void)correction_output;', 'Guard apply publishes both complete outputs'),
    ('omit-covariance-publication', '    covariance_output = P_corrected;',
     '    (void)covariance_output;', 'Guard apply publishes both complete outputs'),
]


def run(WORK, NAME, ALIAS, COMPILER='g++-11', OPTIMIZATION='-O2', OVERLAY=None):
    BINARY = compile_witness(
        COMPILER, OPTIMIZATION, 'guard_apply',
        [f'-DFORMAL_ESKF_PROOF_GUARD_ALIAS={ALIAS}', '-fno-fast-math', '-ffp-contract=off'],
        WORK, NAME, OVERLAY)
    return invoke([str(BINARY)], WORK / f'{NAME}.run.log', 60)


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-guard-apply-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPTIMIZATION in ('-O0', '-O2'):
                for ALIAS in (0, 1):
                    NAME = f'{COMPILER}-{OPTIMIZATION[1:]}-alias{ALIAS}'
                    CODE, TEXT = run(WORK, NAME, ALIAS, COMPILER, OPTIMIZATION)
                    if CODE:
                        raise RuntimeError(f'{NAME}: {TEXT}')
        print('Guard correction native controls: pass (8 compiler/profile runs)', flush=True)

        ORIGINAL = (REPO_DIR / HEADER).read_text()
        for NAME, BEFORE, AFTER, PROPERTY in MUTATIONS:
            if ORIGINAL.count(BEFORE) != 1:
                raise RuntimeError(f'Nonunique correction mutation: {NAME}')
            OVERLAY = WORK / NAME
            TARGET = OVERLAY / HEADER
            TARGET.parent.mkdir(parents=True)
            TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
            CODE, TEXT = run(WORK, NAME, 1, OVERLAY=OVERLAY)
            if CODE == 0 or PROPERTY not in TEXT:
                raise RuntimeError(f'{NAME} did not reach its intended assertion: {TEXT}')
        print(f'Guard correction semantic controls: pass ({len(MUTATIONS)} mutations)', flush=True)


if __name__ == '__main__':
    main()
