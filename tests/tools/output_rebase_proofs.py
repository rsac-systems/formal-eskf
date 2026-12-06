#!/usr/bin/env python3
"""Native source contracts and semantic controls for output rebase staging."""

import importlib.util
from pathlib import Path
import tempfile

from session_seed_proofs import REPO_DIR, compile_witness, invoke
from output_proofs import reset_support, compile_control

HEADER = Path('include/formal_eskf/runtime/session/output_predictor.hpp')
SOURCE = REPO_DIR / 'tests/esbmc/output_rebase_checks.cpp'
CASES = {'sample': (3, 0, 0, 0), 'plan': (0, 0, 0, 0), 'step-first': (1, 0, 0, 0), 'step-last': (1, 0, 0, 63),
         'finish': (1, 1, 0, 0), 'commit': (2, 0, 0, 0),
         'commit-frame-first': (2, 0, 1, 0), 'commit-frame-last': (2, 0, 1, 63)}
MUTATIONS = (
    ('cancel', 'plan', 'prepare_rebase', 'm_rebase.prepared = false;', 'm_rebase.prepared = true;',
     'Output rebase staging flag'),
    ('admission', 'plan', 'prepare_rebase', 'm_current.time_us == 0', 'false',
     'Output rebase plans every history record'),
    ('tracking-basis', 'plan', 'prepare_rebase', 'A * m_error.velocity_n', 'A * m_error.position_n',
     'Output rebase vector frame'),
    ('position-sign', 'sample', 'rebase_sample', 'rotation * sample.p_n + translation',
     'rotation * sample.p_n - translation', 'Rebase sample preserves metadata'),
    ('quaternion-order', 'sample', 'rebase_sample', 'q_new_old, sample.q_nb,',
     'sample.q_nb, q_new_old,', 'Rebase sample normalizes'),
    ('finite', 'sample', 'rebase_sample', 'linalg::all_finite(sample.p_n)', 'true',
     'Rebase sample rejects non-finite'),
    ('sample-time', 'sample', 'rebase_sample', 'sample.p_n =', '++sample.time_us;\n    sample.p_n =',
     'Rebase sample preserves all metadata'),
    ('sample-threshold', 'sample', 'rebase_sample', 'static_cast<value_type>(m_parameters.minimum_quaternion_norm)',
     'static_cast<value_type>(m_parameters.minimum_quaternion_norm) * value_type{2}',
     'Rebase sample normalizes'),
    ('sample-input', 'step-first', 'prepare_rebase', 'rebase_sample(m_staged[index], q_new_old, A, translation)',
     'rebase_sample(m_staged[index], q_new_old, A, translation + m_current.p_n)',
     'Output rebase transforms exactly the copied record'),
    ('sample-copy', 'step-first', 'prepare_rebase', 'm_staged[index] = m_history[index];',
     'm_staged[index] = m_current;', 'Output rebase transforms exactly the copied record'),
    ('cursor', 'step-last', 'prepare_rebase', 'index = (index + 1) % m_history.get_length();',
     'index = index % m_history.get_length();', 'Output rebase advances the physical cursor'),
    ('finish', 'finish', 'prepare_rebase', 'm_rebase.prepared = true;', 'm_rebase.prepared = false;',
     'Output rebase staging flag'),
    ('commit-guard', 'commit', 'commit_rebase', 'if (!m_rebase.prepared)', 'if (false)',
     'Output complete owner frame: m_current.time_us'),
    ('commit-integral', 'commit', 'commit_rebase', 'm_velocity_error_sum = m_rebase.velocity_sum;',
     'm_velocity_error_sum = m_rebase.position_sum;', 'Output complete owner frame: m_velocity_error_sum'),
)


def extractor():
    SPEC = importlib.util.spec_from_file_location('output_steps', REPO_DIR / 'formal/cpp/esbmc/output_steps.py')
    MODULE = importlib.util.module_from_spec(SPEC)
    SPEC.loader.exec_module(MODULE)
    return MODULE


def compile_case(WORK, FRAGMENTS, NAME, CASE, COMPILER='g++-11', OPTIMIZATION='-O2', OVERLAY=None):
    KIND, FINISH, FRAME, SLOT = CASES[CASE]
    DEFINES = ['-DFORMAL_ESKF_PROOF_SESSION_OUTPUT=1', f'-DFORMAL_ESKF_PROOF_REBASE_CHECK={KIND}',
               f'-DFORMAL_ESKF_PROOF_REBASE_FINISH={FINISH}', f'-DFORMAL_ESKF_PROOF_REBASE_FRAME={FRAME}',
               f'-DFORMAL_ESKF_PROOF_SLOT={SLOT}', '-fno-fast-math', '-ffp-contract=off',
               '-I', str(REPO_DIR / 'formal/cpp/esbmc'), '-I', str(FRAGMENTS)]
    return compile_witness(COMPILER, OPTIMIZATION, '', DEFINES, WORK, NAME, OVERLAY, SOURCE)


def main():
    MODULE = extractor()
    with tempfile.TemporaryDirectory(prefix='formal-eskf-output-rebase-') as TEMP:
        WORK = Path(TEMP)
        FRAGMENTS = WORK / 'source'
        MODULE.generate(FRAGMENTS)
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPTIMIZATION in ('-O0', '-O2'):
                for CASE in CASES:
                    NAME = f'{COMPILER}-{OPTIMIZATION[1:]}-{CASE}'
                    BINARY = compile_case(WORK, FRAGMENTS, NAME, CASE, COMPILER, OPTIMIZATION)
                    CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 45)
                    if CODE:
                        raise RuntimeError(f'rebase source witness failed: {NAME}\n{TEXT}')
        SUPPORT = reset_support(WORK)
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPTIMIZATION in ('-O0', '-O2'):
                NAME = f'correspondence-{COMPILER}-{OPTIMIZATION[1:]}'
                CODE, TEXT = compile_control(WORK, FRAGMENTS, NAME, COMPILER, OPTIMIZATION, 1, 'rebase', SUPPORT)
                if CODE:
                    raise RuntimeError(f'rebase complete-loop correspondence failed: {NAME}\n{TEXT}')
        print(f'Output rebase native contracts: pass ({4 * len(CASES)} source profiles, 4 complete-loop controls)', flush=True)

        ORIGINAL = (REPO_DIR / HEADER).read_text()
        for NAME, CASE, METHOD, BEFORE, AFTER, PROPERTY in MUTATIONS:
            PREFIX = 'void' if METHOD == 'commit_rebase' else 'bool'
            START, END = MODULE.body_range(ORIGINAL, f'{PREFIX} OutputPredictor<Linalg, Capacity, Integrated>::{METHOD}(')
            BODY = MODULE.replace_once(ORIGINAL[START:END], BEFORE, AFTER)
            MUTANT = ORIGINAL[:START] + BODY + ORIGINAL[END:]
            OVERLAY = WORK / NAME
            TARGET = OVERLAY / HEADER
            TARGET.parent.mkdir(parents=True)
            TARGET.write_text(MUTANT)
            # Negative controls deliberately change source and its extraction together;
            # the independent assertions, not a stale pin or compile failure, must reject it.
            (OVERLAY / 'rebase_steps.hpp').write_text(MODULE.generate_rebase(MUTANT)[0])
            BINARY = compile_case(WORK, OVERLAY, NAME, CASE, OVERLAY=OVERLAY)
            CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 45)
            if CODE == 0 or PROPERTY not in TEXT:
                raise RuntimeError(f'rebase mutation missed its intended assertion: {NAME}\n{TEXT}')
            print(f'Output rebase semantic control: detected {NAME}', flush=True)


if __name__ == '__main__':
    main()
