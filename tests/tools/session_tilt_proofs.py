#!/usr/bin/env python3
"""Exact-session tilt witnesses and production-semantic controls."""

from pathlib import Path
import tempfile

from session_seed_proofs import compile_witness, invoke, REPO_DIR

HEADER = 'include/formal_eskf/runtime/session/tilt_alignment.hpp'
MUTATIONS = [
    ('tilt-product-order', 'R_nb * P_theta_b * linalg::transpose(R_nb)',
     'P_theta_b * R_nb * linalg::transpose(R_nb)', 'first covariance product'),
    ('tilt-transpose', 'R_nb * P_theta_b * linalg::transpose(R_nb)',
     'R_nb * P_theta_b * R_nb', 'right covariance factor'),
    ('tilt-down', 'P_theta_n(0U, 0U) + P_theta_n(1U, 1U);',
     'P_theta_n(0U, 0U) + P_theta_n(1U, 1U) + P_theta_n(2U, 2U);',
     'only N/E variance drives'),
    ('tilt-offdiagonal', '!linalg::all_finite(P_theta_n)',
     '!std::isfinite(P_theta_n(0U, 0U))', 'preserves exact failure priority'),
    ('tilt-threshold', 'm_variance < tilt_limit * tilt_limit',
     'm_variance <= tilt_limit * tilt_limit', 'strict three-degree alignment latch'),
    ('tilt-latch', 'm_aligned || m_variance < tilt_limit * tilt_limit',
     'm_variance < tilt_limit * tilt_limit', 'strict three-degree alignment latch'),
    ('tilt-failure-write', '        return Status::non_finite_input;',
     '        m_variance = 0;\n        return Status::non_finite_input;',
     'every alignment failure preserves'),
]


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-session-tilt-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPTIMIZATION in ('-O0', '-O2'):
                NAME = f'{COMPILER}-{OPTIMIZATION[1:]}'
                BINARY = compile_witness(COMPILER, OPTIMIZATION, 'tilt', [], WORK, NAME)
                CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 15)
                if CODE:
                    raise RuntimeError(f'native tilt witness failed: {NAME}\n{TEXT}')
        print('Session tilt native witnesses: pass (4 compiler/profile runs)', flush=True)

        ORIGINAL = (REPO_DIR / HEADER).read_text()
        for NAME, BEFORE, AFTER, PROPERTY in MUTATIONS:
            if ORIGINAL.count(BEFORE) != 1:
                raise RuntimeError(f'mutation no longer uniquely binds production: {NAME}')
            OVERLAY = WORK / NAME
            TARGET = OVERLAY / HEADER
            TARGET.parent.mkdir(parents=True)
            TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
            BINARY = compile_witness('g++-11', '-O2', 'tilt', [], WORK, NAME, OVERLAY)
            CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 15)
            if CODE == 0 or PROPERTY not in TEXT:
                raise RuntimeError(f'mutation did not fail its intended assertion: {NAME}\n{TEXT}')
            print(f'Session tilt semantic mutation: detected {NAME}', flush=True)
        print(f'Session tilt semantic controls: pass ({len(MUTATIONS)} mutations)', flush=True)


if __name__ == '__main__':
    main()
