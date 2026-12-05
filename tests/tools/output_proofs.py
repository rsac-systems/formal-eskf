#!/usr/bin/env python3
"""Native correspondence and semantic controls for output feedback/reset source steps."""

import argparse
import importlib.util
from pathlib import Path
import subprocess
import tempfile

from session_seed_proofs import REPO_DIR, invoke

HEADER = Path('include/formal_eskf/runtime/session/output_predictor.hpp')
FEEDBACK_MUTATIONS = (
    ('epoch', 'correct', 'sample->start_time_us != m_fusion_time_us',
     'sample->start_time_us == m_fusion_time_us', 'Composed feedback retains status'),
    ('attitude-sign', 'correct', 'q_error.q0() < value_type{0}',
     'q_error.q0() > value_type{0}', 'Output complete owner frame: m_angular_rate_correction'),
    ('period', 'correct', 'static_cast<value_type>(sample->angular_period_us)',
     'static_cast<value_type>(sample->angular_period_us + 1)', 'Output complete owner frame: m_current.v_n'),
    ('bias', 'correct', 'm_accel_bias = state.b_a;',
     'm_accel_bias = state.b_g;', 'Output complete owner frame: m_accel_bias'),
    ('early-commit', 'correct', '    if (!linalg::all_finite(angular_rate_correction)',
     '    commit_history();\n    if (!linalg::all_finite(angular_rate_correction)',
     'Output complete owner frame: m_current.time_us'),
    ('staging-failure', 'stage_translation',
     'if (!linalg::all_finite(candidate.v_n) || !linalg::all_finite(candidate.p_n))\n        {\n            return false;',
     'if (!linalg::all_finite(candidate.v_n) || !linalg::all_finite(candidate.p_n))\n        {\n            return true;',
     'Composed translation stops at the same finite-value failure'),
    ('commit-traversal', 'commit_history', 'index = (index + 1) % m_history.get_length();',
     'index = index % m_history.get_length();', 'Output complete owner frame: m_current'),
    ('inactive-workspace', 'correct', '    m_rebase.prepared = false;',
     '    m_rebase.prepared = false;\n    m_staged[63].p_n(2) = value_type{0};',
     'Output complete staged frame: p_n.m_storage.values.tail.tail.head'),
    ('rebase-cancellation', 'correct', '    m_rebase.prepared = false;',
     '    m_rebase.prepared = true;', 'Output rebase staging flag and epoch frame'),
)


RESET_MUTATIONS = (
    ('validation', 'apply_reset', '!valid_quaternion(q_delta)', 'false',
     'Output complete tracking/fault frame'),
    ('identity', 'apply_reset', 'q_delta.coefficients()(0) == value_type{1}',
     'q_delta.coefficients()(0) == value_type{-1}',
     'Composed reset retains actual status and complete normalization call count'),
    ('product-order', 'reset_sample', 'q_delta * sample.q_nb', 'sample.q_nb * q_delta',
     'Output reset follows the declared left quaternion transform'),
    ('translation-sign', 'reset_sample', 'sample.p_n + position_delta', 'sample.p_n - position_delta',
     'Output reset applies the declared additive NED position delta'),
    ('ignored-failure', 'apply_reset',
     'if (!reset_sample(candidate, q_delta, velocity_delta_n, position_delta_n, identity))\n        {\n            return fail(Fault::numerical_failure);',
     'if (!reset_sample(candidate, q_delta, velocity_delta_n, position_delta_n, identity))\n        {\n            return true;',
     'Composed reset retains actual status and complete normalization call count'),
    ('partial-commit', 'apply_reset',
     'if (!reset_sample(candidate, q_delta, velocity_delta_n, position_delta_n, identity))\n        {\n            return fail(Fault::numerical_failure);',
     'if (!reset_sample(candidate, q_delta, velocity_delta_n, position_delta_n, identity))\n        {\n            if (!seed_only) { commit_history(); }\n            return fail(Fault::numerical_failure);',
     'Output complete owner frame: m_current'),
    ('seed-publication', 'apply_reset', 'm_current = m_staged[m_history.get_oldest_index()];',
     'm_current = Sample{};', 'Output complete owner frame: m_current.time_us'),
    ('seed-source', 'apply_reset', 'candidate = seed_only ? m_current : m_history[index];',
     'candidate = m_history[index];', 'Output complete owner frame: m_current.time_us'),
    ('cursor', 'apply_reset', 'index = (index + 1) % m_history.get_length();',
     'index = index % m_history.get_length();', 'Output complete owner frame: m_current'),
    ('epoch', 'apply_reset', 'candidate = seed_only ? m_current : m_history[index];',
     'candidate = seed_only ? m_current : m_history[index];\n        ++candidate.start_time_us;',
     'Output complete owner frame: m_current.start_time_us'),
    ('bias', 'apply_reset', '    return true;',
     '    m_accel_bias = vector3_type{};\n    return true;', 'Output complete owner frame: m_accel_bias'),
    ('inactive-workspace', 'apply_reset', '    m_rebase.prepared = false;',
     '    m_rebase.prepared = false;\n    m_staged[63].p_n(2) = value_type{0};',
     'Output complete staged frame: p_n.m_storage.values.tail.tail.head'),
    ('rebase-cancellation', 'apply_reset', '    m_rebase.prepared = false;',
     '    m_rebase.prepared = true;', 'Output rebase staging flag and epoch frame'),
)


def reset_support(WORK):
    # Quoted includes must all see the same native-only math binding. The frame
    # descriptions are copied unchanged; the source extractor still pins the
    # original symbolic backend independently.
    SUPPORT = WORK / 'native-support'
    DIRECTORY = SUPPORT / 'output'
    DIRECTORY.mkdir(parents=True)
    for NAME in ('support.hpp', 'frames.hpp', 'boundary.hpp'):
        TEXT = (REPO_DIR / 'formal/cpp/esbmc/output' / NAME).read_text()
        if NAME == 'support.hpp':
            BEFORE = 'using imu_proof::Backend;'
            if TEXT.count(BEFORE) != 1:
                raise RuntimeError('Reset native backend binding is no longer unique')
            TEXT = TEXT.replace(BEFORE,
                                'using Backend = formal_eskf::verification::FixedArrayLinalg<'
                                'contract_proof::Scalar, '
                                'formal_eskf::verification::NoNormObserver<contract_proof::Scalar>, '
                                'native_reset_math::Math>;')
        (DIRECTORY / NAME).write_text(TEXT)
    return SUPPORT


def extractor():
    SPEC = importlib.util.spec_from_file_location('output_steps', REPO_DIR / 'formal/cpp/esbmc/output_steps.py')
    MODULE = importlib.util.module_from_spec(SPEC)
    SPEC.loader.exec_module(MODULE)
    return MODULE


def compile_control(WORK, FRAGMENTS, NAME, COMPILER, OPTIMIZATION, SCALAR, KIND, SUPPORT, OVERLAY=None, SESSION=False):
    FLAGS = []
    if COMPILER.startswith('clang'):
        GCC_DIR = Path(subprocess.check_output(['g++-11', '-print-file-name=libstdc++.a'], text=True).strip()).parent
        FLAGS = [f'--gcc-install-dir={GCC_DIR}']
    COMMAND = [COMPILER, *FLAGS, '-std=c++20', OPTIMIZATION, '-Wall', '-Wextra', '-Werror',
               '-fno-fast-math', '-ffp-contract=off',
               '-DFORMAL_ESKF_TEST_NATIVE=1', f'-DFORMAL_ESKF_PROOF_BINARY64={SCALAR}', '-DESKF_CODEGEN=1']
    if SESSION:
        COMMAND += ['-DFORMAL_ESKF_PROOF_SESSION_OUTPUT=1']
    if OVERLAY:
        COMMAND += ['-I', str(OVERLAY / 'include')]
    if SUPPORT:
        COMMAND += ['-I', str(SUPPORT)]
    BINARY = WORK / f'{NAME}.bin'
    COMMAND += ['-I', str(REPO_DIR / 'include'), '-I', str(REPO_DIR / 'formal/cpp/esbmc'),
                '-I', str(REPO_DIR / 'formal/cpp/esbmc/output'), '-I', str(FRAGMENTS),
                str(REPO_DIR / f'tests/esbmc/output_{KIND}_correspondence.cpp'),
                '-o', str(BINARY)]
    CODE, TEXT = invoke(COMMAND, WORK / f'{NAME}.build.log', 90)
    if CODE:
        raise RuntimeError(f'Output {KIND} compile failed: {NAME}: {TEXT}')
    return invoke([str(BINARY)], WORK / f'{NAME}.run.log', 300)


def main():
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument('operation', choices=('feedback', 'reset'))
    PARSER.add_argument('--session', action='store_true', help='Use the direct-session binary64 feedback backend')
    ARGS = PARSER.parse_args()
    KIND = ARGS.operation
    if ARGS.session and KIND != 'feedback':
        PARSER.error('The complete reset native control uses its separately identified 64-call math recorder')
    FORMATS = (1,) if ARGS.session else (0, 1)
    MUTATIONS = FEEDBACK_MUTATIONS if KIND == 'feedback' else RESET_MUTATIONS
    MODULE = extractor()
    with tempfile.TemporaryDirectory(prefix=f'formal-eskf-output-{KIND}-') as TEMP:
        WORK = Path(TEMP)
        SUPPORT = reset_support(WORK) if KIND == 'reset' else None
        FRAGMENTS = WORK / 'fragments'
        MODULE.generate(FRAGMENTS)
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPTIMIZATION in ('-O0', '-O2'):
                for SCALAR in FORMATS:
                    NAME = f'{COMPILER}-{OPTIMIZATION[1:]}-{SCALAR}'
                    CODE, TEXT = compile_control(WORK, FRAGMENTS, NAME, COMPILER, OPTIMIZATION, SCALAR, KIND, SUPPORT,
                                                 SESSION=ARGS.session)
                    if CODE:
                        raise RuntimeError(f'Output {KIND} native correspondence failed: {NAME}: {TEXT}')
        print(f'Output {KIND} correspondence: pass ({4 * len(FORMATS)} compiler/scalar/optimization profiles)', flush=True)

        ORIGINAL = (REPO_DIR / HEADER).read_text()
        for NAME, METHOD, BEFORE, AFTER, PROPERTY in MUTATIONS:
            START, END = MODULE.body_range(ORIGINAL, f'OutputPredictor<Linalg, Capacity, Integrated>::{METHOD}(')
            BODY = ORIGINAL[START:END]
            if BODY.count(BEFORE) != 1:
                raise RuntimeError(f'Nonunique output {KIND} mutation: {NAME}')
            OVERLAY = WORK / NAME
            TARGET = OVERLAY / HEADER
            TARGET.parent.mkdir(parents=True)
            TARGET.write_text(ORIGINAL[:START] + BODY.replace(BEFORE, AFTER) + ORIGINAL[END:])
            for SCALAR in FORMATS:
                LABEL = f'{NAME}-{SCALAR}'
                CODE, TEXT = compile_control(WORK, FRAGMENTS, LABEL, 'g++-11', '-O2', SCALAR, KIND, SUPPORT, OVERLAY,
                                             SESSION=ARGS.session)
                if CODE == 0 or PROPERTY not in TEXT:
                    raise RuntimeError(f'Output {KIND} mutation missed {LABEL}: {TEXT}')
        print(f'Output {KIND} semantic controls: pass ({len(FORMATS) * len(MUTATIONS)} mutations)', flush=True)


if __name__ == '__main__':
    main()
