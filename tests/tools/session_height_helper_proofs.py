#!/usr/bin/env python3
"""Native compilation and contract witnesses for typed height helper producers."""
from pathlib import Path
import tempfile
from session_seed_proofs import REPO_DIR, compile_witness, invoke

SOURCE = REPO_DIR / 'tests/esbmc/session_height_helper_checks.cpp'
COMMON = ['-DFORMAL_ESKF_PROOF_SESSION_SOLVE=1', '-DFORMAL_ESKF_PROOF_BINARY64=1',
          '-DFORMAL_ESKF_PROOF_STATE_SIZE=15', '-DFORMAL_ESKF_PROOF_MEASUREMENT_SIZE=1',
          '-DFORMAL_ESKF_PROOF_HEIGHT_LIBRARY=1', '-fno-fast-math', '-ffp-contract=off']
CASES = {}
for KIND, FILE in [('admission', 'height_admission'), ('filter', 'height_filter'),
                   ('preparation', 'height_preparation'), ('reset', 'height_reset')]:
    for SOURCE_ID in ((0, 1) if KIND in ('admission', 'reset') else (0,)):
        CASES[f'{KIND}{SOURCE_ID}'] = [f'-DFORMAL_ESKF_TEST_HEIGHT_{KIND.upper()}=1',
            f'-DFORMAL_ESKF_TEST_HEIGHT_HELPER="{REPO_DIR}/formal/cpp/esbmc/{FILE}.cpp"',
            f'-DFORMAL_ESKF_PROOF_HEIGHT_SOURCE={SOURCE_ID}']
for COLUMNS in (1, 15):
    CASES[f'product{COLUMNS}'] = ['-DFORMAL_ESKF_TEST_HEIGHT_PRODUCT=1',
        f'-DFORMAL_ESKF_TEST_HEIGHT_HELPER="{REPO_DIR}/formal/cpp/esbmc/linalg.cpp"',
        '-DFORMAL_ESKF_PROOF_LINALG_BACKEND=1', '-DFORMAL_ESKF_PROOF_ROWS=1',
        '-DFORMAL_ESKF_PROOF_PRODUCT_COLUMNS=15', f'-DFORMAL_ESKF_PROOF_OTHER_COLUMNS={COLUMNS}']


HEADER = 'include/formal_eskf/runtime/sensors/height/height_aiding.hpp'
MUTATIONS = [
    ('initialization-time', 'm_started = now_us;', 'm_started = now_us + 1;',
     'R-HEIGHT-FUSION: initialize establishes the public owner induction domain'),
    ('warmup-count', 'm_parameters.barometer_warmup_samples = count;',
     'm_parameters.barometer_warmup_samples = count + 1;',
     'Height configuration: derive warmup from actual deployment timing'),
    ('query-progress', 'return m_last_height_progress; }', 'return m_last_height_progress + 1; }',
     'R-HEIGHT-FUSION: exact timeout/health query'),
]


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-height-helper-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPT in ('-O0', '-O2'):
                for KIND, FLAGS in CASES.items():
                    NAME = f'{COMPILER}-{OPT[1:]}-{KIND}'
                    BINARY = compile_witness(COMPILER, OPT, KIND, [*COMMON, *FLAGS], WORK, NAME, SOURCE=SOURCE)
                    CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.log', 30)
                    if CODE:
                        raise RuntimeError(f'{NAME}: {TEXT}')
        ORIGINAL = (REPO_DIR / HEADER).read_text()
        for NAME, BEFORE, AFTER, ASSERTION in MUTATIONS:
            if ORIGINAL.count(BEFORE) != 1:
                raise RuntimeError(f'{NAME} no longer uniquely binds production')
            TARGET = WORK / NAME / HEADER
            TARGET.parent.mkdir(parents=True)
            TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
            FLAGS = [*COMMON, *CASES['admission0'], f'-DFORMAL_ESKF_PROOF_HEIGHT_HEADER="{TARGET}"']
            BINARY = compile_witness('g++-11', '-O2', 'admission0', FLAGS, WORK, NAME, SOURCE=SOURCE)
            CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.log', 30)
            if CODE == 0 or ASSERTION not in TEXT:
                raise RuntimeError(f'{NAME} did not reach its named assertion: {TEXT}')
        print(f'Session height helper controls: pass ({4 * len(CASES)} compiler/profile runs; '
              f'{len(MUTATIONS)} named mutations)')


if __name__ == '__main__':
    main()
