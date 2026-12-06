#!/usr/bin/env python3
"""Independent feasibility and named frame-corruption controls for session leaves."""

from pathlib import Path
import tempfile

from session_seed_proofs import REPO_DIR, compile_witness, invoke

SOURCE = REPO_DIR / 'tests/esbmc/session_numerical_checks.cpp'
FLAGS = ['-fno-fast-math', '-ffp-contract=off']
INJECTION_FLAGS = ['-DFORMAL_ESKF_PROOF_SESSION=1', '-DFORMAL_ESKF_PROOF_INS=1',
                   '-DFORMAL_ESKF_PROOF_STEP_FRAME=1']
RESET_FLAGS = ['-DFORMAL_ESKF_PROOF_SESSION=1', '-DFORMAL_ESKF_PROOF_INS=1',
               '-DFORMAL_ESKF_PROOF_RESET_CONTRACT=1', '-DFORMAL_ESKF_PROOF_FINITE_CONTRACT=1']
CORRECTION_FLAGS = ['-DFORMAL_ESKF_PROOF_SESSION_SOLVE=1', '-DFORMAL_ESKF_PROOF_STATE_SIZE=15',
                    '-DFORMAL_ESKF_PROOF_BIAS_CONTROL=1', '-DFORMAL_ESKF_PROOF_STEP_CONTRACT=1']
CASES = [('numerical', SOURCE, [])]
for ALIAS in (0, 1):
    CASES.append((f'injection-{ALIAS}', REPO_DIR / 'tests/esbmc/session_injection_checks.cpp',
                  [*INJECTION_FLAGS, f'-DFORMAL_ESKF_PROOF_STEP_ALIAS={ALIAS}']))
    CASES.append((f'reset-{ALIAS}', REPO_DIR / 'tests/esbmc/session_reset_checks.cpp',
                  [*RESET_FLAGS, f'-DFORMAL_ESKF_PROOF_ALIAS={ALIAS}']))
for MODEL, SIZE in ((0, 3), (1, 2), (2, 1), (3, 2), (4, 3), (5, 3)):
    CASES.append((f'correction-{MODEL}', REPO_DIR / 'tests/esbmc/step_correction_checks.cpp',
                  [*CORRECTION_FLAGS, '-DFORMAL_ESKF_PROOF_STEP_ALIAS=3',
                   f'-DFORMAL_ESKF_PROOF_CORRECTION_MODEL={MODEL}',
                   f'-DFORMAL_ESKF_PROOF_MEASUREMENT_SIZE={SIZE}']))
# Retain the legacy backend bindings after explicit name-lookup qualification.
for ALIAS in (0, 1):
    for KIND, DEFINES in (('injection', INJECTION_FLAGS), ('reset', RESET_FLAGS)):
        ALIAS_FLAG = 'STEP_ALIAS' if KIND == 'injection' else 'ALIAS'
        LEGACY = [D.replace('FORMAL_ESKF_PROOF_SESSION=1', 'FORMAL_ESKF_PROOF_SESSION=0') for D in DEFINES]
        CASES.append((f'legacy-{KIND}-{ALIAS}', REPO_DIR / f'tests/esbmc/session_{KIND}_checks.cpp',
                      [*LEGACY, f'-DFORMAL_ESKF_PROOF_{ALIAS_FLAG}={ALIAS}']))

MUTATIONS = [
    ('constructor-input', 'so3/unit_quaternion.hpp',
     '    vector4_type normalized;',
     '    const_cast<vector4_type &>(coefficients)(3) = 123;\n    vector4_type normalized;',
     'Session constructor frame: every coefficient input is preserved'),
    ('exp-input', 'so3/rotation_vector.hpp',
     '    value_type const theta_squared = linalg::squared_norm(rotation_vector);',
     '    const_cast<linalg::Vector<Linalg, 3U> &>(rotation_vector)(2) = 123;\n'
     '    value_type const theta_squared = linalg::squared_norm(rotation_vector);',
     'Session Exp frame: every rotation-vector input is preserved'),
    ('jacobian-input', 'so3/right_jacobian.hpp',
     '    auto axis = phi;',
     '    const_cast<linalg::Vector<Linalg, 3U> &>(phi)(0) = 123;\n    auto axis = phi;',
     'Session Jacobian frame: every correction input is preserved'),
    ('constructor-failure', 'so3/unit_quaternion.hpp',
     '    if (!(minimum_norm > value_type{0}))\n    {\n        return Status::domain_error;',
     '    if (!(minimum_norm > value_type{0}))\n    {\n        output = identity();\n        return Status::domain_error;',
     'Session constructor frame: failed normalization preserves the complete output'),
    ('noise-input', 'eskf/process_noise.hpp',
     '    for (auto const * variances : variance_groups)',
     '    const_cast<vector3_type &>(noise.specific_force_variance)(2) = 123;\n'
     '    for (auto const * variances : variance_groups)',
     'Session noise frame: all four variance groups are preserved'),
]

TRANSACTION_MUTATIONS = [
    ('injection-partial', 'eskf/injection.hpp',
     '    candidate.b_g = state.b_g + error.delta_b_g;',
     '    candidate.b_g = state.b_g + error.delta_b_g;\n    output = candidate;',
     'Session injection frame: failure preserves all nominal coordinates',
     REPO_DIR / 'tests/esbmc/session_injection_checks.cpp', INJECTION_FLAGS),
    ('reset-partial', 'eskf/injection.hpp',
     '    static_assert(AttitudeOffset + 3U <= Size);',
     '    static_assert(AttitudeOffset + 3U <= Size);\n    output(Size - 1, Size - 1) = 0;',
     'E-RESET: every output coefficient is preserved on failure',
     REPO_DIR / 'tests/esbmc/session_reset_checks.cpp', RESET_FLAGS),
    ('bias-row', 'eskf/correction.hpp',
     '                K(9U + axis, column) = value_type{0};',
     '                K(12U + axis, column) = value_type{0};',
     'E-STEP-CORRECT: error/Joseph receives precisely the permitted gain rows and original inputs',
     REPO_DIR / 'tests/esbmc/step_correction_checks.cpp',
     [*CORRECTION_FLAGS, '-DFORMAL_ESKF_PROOF_MEASUREMENT_SIZE=3']),
]


def check_mutation(WORK, NAME, HEADER, BEFORE, AFTER, ASSERTION, INPUT, DEFINES):
    RELATIVE = Path('include/formal_eskf') / HEADER
    ORIGINAL = (REPO_DIR / RELATIVE).read_text()
    if ORIGINAL.count(BEFORE) != 1:
        raise RuntimeError(f'{NAME} no longer uniquely binds production')
    OVERLAY = WORK / NAME
    TARGET = OVERLAY / RELATIVE
    TARGET.parent.mkdir(parents=True)
    TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
    BINARY = compile_witness('g++-11', '-O2', 'numerical', [*FLAGS, *DEFINES], WORK, NAME, OVERLAY, INPUT)
    CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.log', 30)
    if CODE == 0 or ASSERTION not in TEXT:
        raise RuntimeError(f'{NAME} did not reach its named assertion: {TEXT}')


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-session-numerical-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPT in ('-O0', '-O2'):
                for KIND, INPUT, DEFINES in CASES:
                    NAME = f'{COMPILER}-{OPT[1:]}-{KIND}'
                    BINARY = compile_witness(COMPILER, OPT, KIND, [*FLAGS, *DEFINES], WORK, NAME, SOURCE=INPUT)
                    CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.log', 30)
                    if CODE:
                        raise RuntimeError(f'{NAME}: {TEXT}')
        for NAME, HEADER, BEFORE, AFTER, ASSERTION in MUTATIONS:
            check_mutation(WORK, NAME, HEADER, BEFORE, AFTER, ASSERTION, SOURCE, [])
        for MUTATION in TRANSACTION_MUTATIONS:
            check_mutation(WORK, *MUTATION)
        print(f'Session numerical native controls: pass ({4 * len(CASES)} compiler/profile runs; '
              f'{len(MUTATIONS) + len(TRANSACTION_MUTATIONS)} named mutations)')


if __name__ == '__main__':
    main()
