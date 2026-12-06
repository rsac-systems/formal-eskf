#!/usr/bin/env python3
"""Native bindings and named semantic controls for session navigation producers."""
from pathlib import Path
import tempfile

from session_seed_proofs import REPO_DIR, compile_witness, invoke

NAVIGATION = REPO_DIR / 'tests/esbmc/session_navigation_checks.cpp'
REBASE = REPO_DIR / 'tests/esbmc/session_rebase_checks.cpp'
COMMON = ['-fno-fast-math', '-ffp-contract=off']
CASES = {}
for SIZE in (1, 3):
    SHAPE = ['-DFORMAL_ESKF_PROOF_SESSION_SOLVE=1', '-DFORMAL_ESKF_PROOF_STATE_SIZE=15',
             f'-DFORMAL_ESKF_PROOF_MEASUREMENT_SIZE={SIZE}',
             '-DFORMAL_ESKF_PROOF_FRAME_HEIGHT=1' if SIZE == 1 else '-DFORMAL_ESKF_PROOF_FRAME_VELOCITY=1']
    for KIND, BOUNDARY in [('diagnostics', 1), ('limit', 0), ('fusion', 2)]:
        CASES[f'{KIND}{SIZE}'] = (NAVIGATION, [*SHAPE, '-DTEST_SESSION_RECOVERY',
            f'-DFORMAL_ESKF_PROOF_RECOVERY_BOUNDARY={BOUNDARY}', '-DFORMAL_ESKF_PROOF_STEP_ALIAS=3'])
for MODEL in (0, 1, 2, 3):
    SHAPE = ['-DTEST_SESSION_RESET', '-DFORMAL_ESKF_PROOF_SESSION_SOLVE=1',
             '-DFORMAL_ESKF_PROOF_NAVIGATION_SOLVE_BACKEND=1', f'-DFORMAL_ESKF_PROOF_NAVIGATION_RESET={MODEL}']
    CASES[f'reset{MODEL}'] = (NAVIGATION, [*SHAPE, '-DFORMAL_ESKF_PROOF_NAVIGATION_CALLER=1',
                                        '-DFORMAL_ESKF_PROOF_ALIAS=3'])
    if MODEL != 2:
        CASES[f'validation{MODEL}'] = (NAVIGATION, SHAPE)
CASES['frame-reset'] = (NAVIGATION, ['-DTEST_SESSION_FRAME_RESET'])
CASES['rebase'] = (REBASE, ['-DTEST_SESSION_REBASE', '-DFORMAL_ESKF_PROOF_SESSION=1',
                           '-DFORMAL_ESKF_PROOF_REBASE_CALLER=1', '-DFORMAL_ESKF_PROOF_ALIAS=0'])
for BRANCH in range(4):
    CASES[f'rotation{BRANCH}'] = (REBASE, ['-DTEST_SESSION_REBASE', '-DFORMAL_ESKF_PROOF_SESSION=1',
                                          f'-DFORMAL_ESKF_PROOF_ROTATION_BRANCH={BRANCH}'])
for ROW in range(3):
    CASES[f'matrix-row{ROW}'] = (REBASE, ['-DTEST_SESSION_ROTATION', '-DFORMAL_ESKF_PROOF_SESSION=1',
                                        f'-DFORMAL_ESKF_PROOF_AXIS={ROW}'])
SHAPE = ['-DFORMAL_ESKF_PROOF_SESSION_SOLVE=1', '-DFORMAL_ESKF_PROOF_LINALG_BACKEND=1',
         '-DFORMAL_ESKF_PROOF_ROWS=3', '-DFORMAL_ESKF_PROOF_PRODUCT_COLUMNS=3']
CASES['reductions'] = (REBASE, [*SHAPE, '-DTEST_SESSION_REDUCTION'])
for COLUMNS in (1, 15):
    CASES[f'product3x3x{COLUMNS}'] = (REBASE, [*SHAPE, f'-DFORMAL_ESKF_PROOF_OTHER_COLUMNS={COLUMNS}'])
# The changed type binding must also preserve the original ordinary-backend paths.
for KIND in ('rebase', 'rotation1', 'matrix-row0'):
    SOURCE, FLAGS = CASES[KIND]
    CASES[f'legacy-{KIND}'] = (SOURCE, [FLAG for FLAG in FLAGS if FLAG != '-DFORMAL_ESKF_PROOF_SESSION=1'])
MUTATIONS = [
    ('covariance-mirror', 'rebase', 'runtime/frames/origin_rebase.hpp',
     'P(column, row) = mean;', 'P(column, row) = value_type{0};',
     'rebase: every covariance cell'),
    ('inverse-direction', 'frame-reset', 'runtime/fusion/frame_navigation.hpp',
     'inverse.rotation = linalg::transpose(working_to_observation.rotation);',
     'inverse.rotation = working_to_observation.rotation;',
     'Frame reset: backward rebase receives the reset scratch and exact inverse transform'),
    ('early-delta', 'frame-reset', 'runtime/fusion/frame_navigation.hpp',
     'linalg::Vector<Linalg, 3> delta;\n    switch (group)',
     'delta_observation(0) = 123;\n    linalg::Vector<Linalg, 3> delta;\n    switch (group)',
     'Frame reset: publish complete state, covariance and selected-axis delta only after success'),
    ('height-axis', 'frame-reset', 'runtime/fusion/frame_navigation.hpp',
     'reset_vertical_position(candidate, P, measurement(2), variances(2), candidate, P, delta(2))',
     'reset_vertical_position(candidate, P, measurement(0), variances(2), candidate, P, delta(2))',
     'Frame reset: height recovery consumes the declared Down measurement and variance'),
    ('velocity-translation', 'rebase', 'runtime/frames/origin_rebase.hpp',
     'candidate.v_n = A * state.v_n;', 'candidate.v_n = A * state.v_n + transform.translation;',
     'rebase: full state publication preserves body biases'),
]


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-session-navigation-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPT in ('-O0', '-O2'):
                for KIND, (SOURCE, FLAGS) in CASES.items():
                    NAME = f'{COMPILER}-{OPT[1:]}-{KIND}'
                    BINARY = compile_witness(COMPILER, OPT, KIND, [*COMMON, *FLAGS], WORK, NAME, SOURCE=SOURCE)
                    CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.log', 30)
                    if CODE:
                        raise RuntimeError(f'{NAME}: {TEXT}')
        for NAME, KIND, HEADER, BEFORE, AFTER, ASSERTION in MUTATIONS:
            SOURCE, FLAGS = CASES[KIND]
            RELATIVE = Path('include/formal_eskf') / HEADER
            ORIGINAL = (REPO_DIR / RELATIVE).read_text()
            if ORIGINAL.count(BEFORE) != 1:
                raise RuntimeError(f'{NAME} no longer uniquely binds production')
            OVERLAY = WORK / NAME
            TARGET = OVERLAY / RELATIVE
            TARGET.parent.mkdir(parents=True)
            TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
            BINARY = compile_witness('g++-11', '-O2', KIND, [*COMMON, *FLAGS], WORK, NAME, OVERLAY, SOURCE)
            CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.log', 30)
            if CODE == 0 or ASSERTION not in TEXT:
                raise RuntimeError(f'{NAME} did not reach its named assertion: {TEXT}')
        print(f'Session navigation native controls: pass ({4 * len(CASES)} compiler/profile runs; '
              f'{len(MUTATIONS)} named mutations)')


if __name__ == '__main__':
    main()
