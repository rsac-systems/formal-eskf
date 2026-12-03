#!/usr/bin/env python3
"""Native correspondence and semantic controls for output feedback source steps."""

import importlib.util
from pathlib import Path
import subprocess
import tempfile

from session_seed_proofs import REPO_DIR, invoke

HEADER = Path('include/formal_eskf/runtime/session/output_predictor.hpp')
MUTATIONS = (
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


def extractor():
    SPEC = importlib.util.spec_from_file_location('output_steps', REPO_DIR / 'formal/cpp/esbmc/output_steps.py')
    MODULE = importlib.util.module_from_spec(SPEC)
    SPEC.loader.exec_module(MODULE)
    return MODULE


def compile_control(WORK, FRAGMENTS, NAME, COMPILER, OPTIMIZATION, SCALAR, OVERLAY=None):
    FLAGS = []
    if COMPILER.startswith('clang'):
        GCC_DIR = Path(subprocess.check_output(['g++-11', '-print-file-name=libstdc++.a'], text=True).strip()).parent
        FLAGS = [f'--gcc-install-dir={GCC_DIR}']
    COMMAND = [COMPILER, *FLAGS, '-std=c++20', OPTIMIZATION, '-Wall', '-Wextra', '-Werror',
               '-DFORMAL_ESKF_TEST_NATIVE=1', f'-DFORMAL_ESKF_PROOF_BINARY64={SCALAR}', '-DESKF_CODEGEN=1']
    if OVERLAY:
        COMMAND += ['-I', str(OVERLAY / 'include')]
    BINARY = WORK / f'{NAME}.bin'
    COMMAND += ['-I', str(REPO_DIR / 'include'), '-I', str(REPO_DIR / 'formal/cpp/esbmc'),
                '-I', str(FRAGMENTS), str(REPO_DIR / 'tests/esbmc/output_feedback_correspondence.cpp'),
                '-o', str(BINARY)]
    CODE, TEXT = invoke(COMMAND, WORK / f'{NAME}.build.log', 90)
    if CODE:
        raise RuntimeError(f'Output feedback compile failed: {NAME}: {TEXT}')
    return invoke([str(BINARY)], WORK / f'{NAME}.run.log', 90)


def main():
    MODULE = extractor()
    with tempfile.TemporaryDirectory(prefix='formal-eskf-output-feedback-') as TEMP:
        WORK = Path(TEMP)
        FRAGMENTS = WORK / 'fragments'
        MODULE.generate(FRAGMENTS)
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPTIMIZATION in ('-O0', '-O2'):
                for SCALAR in (0, 1):
                    NAME = f'{COMPILER}-{OPTIMIZATION[1:]}-{SCALAR}'
                    CODE, TEXT = compile_control(WORK, FRAGMENTS, NAME, COMPILER, OPTIMIZATION, SCALAR)
                    if CODE:
                        raise RuntimeError(f'Output feedback native correspondence failed: {NAME}: {TEXT}')
        print('Output feedback correspondence: pass (8 compiler/scalar/optimization profiles)', flush=True)

        ORIGINAL = (REPO_DIR / HEADER).read_text()
        for NAME, METHOD, BEFORE, AFTER, PROPERTY in MUTATIONS:
            START, END = MODULE.body_range(ORIGINAL, f'OutputPredictor<Linalg, Capacity, Integrated>::{METHOD}(')
            BODY = ORIGINAL[START:END]
            if BODY.count(BEFORE) != 1:
                raise RuntimeError(f'Nonunique output feedback mutation: {NAME}')
            OVERLAY = WORK / NAME
            TARGET = OVERLAY / HEADER
            TARGET.parent.mkdir(parents=True)
            TARGET.write_text(ORIGINAL[:START] + BODY.replace(BEFORE, AFTER) + ORIGINAL[END:])
            for SCALAR in (0, 1):
                LABEL = f'{NAME}-{SCALAR}'
                CODE, TEXT = compile_control(WORK, FRAGMENTS, LABEL, 'g++-11', '-O2', SCALAR, OVERLAY)
                if CODE == 0 or PROPERTY not in TEXT:
                    raise RuntimeError(f'Output feedback mutation missed {LABEL}: {TEXT}')
        print(f'Output feedback semantic controls: pass ({2 * len(MUTATIONS)} mutations)', flush=True)


if __name__ == '__main__':
    main()
