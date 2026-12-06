#!/usr/bin/env python3
"""Session and legacy controls for full height-source processing and projection."""
from pathlib import Path
import tempfile
from session_seed_proofs import REPO_DIR, compile_witness, invoke

SOURCE = REPO_DIR / 'tests/esbmc/session_height_process_checks.cpp'
COMMON = ['-DFORMAL_ESKF_PROOF_STATE_SIZE=15', '-DFORMAL_ESKF_PROOF_MEASUREMENT_SIZE=1',
          '-DFORMAL_ESKF_PROOF_HEIGHT_LIBRARY=1', '-fno-fast-math', '-ffp-contract=off']
CASES = {}
for GEOGRAPHIC in (0, 1):
    for SOURCE_ID in (0, 1):
        CASES[f'geo{GEOGRAPHIC}-source{SOURCE_ID}'] = [
            '-DFORMAL_ESKF_PROOF_SESSION_SOLVE=1', f'-DFORMAL_ESKF_PROOF_HEIGHT_SOURCE={SOURCE_ID}',
            f'-DFORMAL_ESKF_PROOF_HEIGHT_GEOGRAPHIC={GEOGRAPHIC}']
for BINARY64 in (0, 1):
    for SOURCE_ID in (0, 1):
        CASES[f'legacy{BINARY64}-source{SOURCE_ID}'] = [
            f'-DFORMAL_ESKF_PROOF_BINARY64={BINARY64}', f'-DFORMAL_ESKF_PROOF_HEIGHT_SOURCE={SOURCE_ID}']
HEADER = 'include/formal_eskf/runtime/sensors/height/height_aiding.hpp'
MUTATIONS = [
    ('projection-prior', 'geo1-source0', 'prediction.H * covariance * linalg::transpose(prediction.H)',
     'prediction.H * covariance_type::identity() * linalg::transpose(prediction.H)',
     'Height projection: first product uses the complete predicted H and original covariance'),
    ('projection-variance', 'geo1-source1', 'variance + height_variance, variance, m_parameters.bias',
     'variance + covariance(2, 2), variance, m_parameters.bias',
     'Height process: only an active nonreference learns bias, with admitted positive sensor variance'),
    ('observation-prior-bias', 'geo1-source0', 'prediction, sample.altitude, aid.bias.value, observation',
     'prediction, sample.altitude, value_type{0}, observation',
     'Height process: observation preparation receives PRIOR bias and the declared height and allowance'),
    ('recovery-geometry', 'geo1-source1', '            geometry);', '            nullptr);',
     'Height process: recovery retains the declared geometry'),
]


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-session-height-process-') as DIRECTORY:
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
        for NAME, KIND, BEFORE, AFTER, ASSERTION in MUTATIONS:
            if ORIGINAL.count(BEFORE) != 1:
                raise RuntimeError(f'{NAME} no longer uniquely binds production')
            TARGET = WORK / NAME / HEADER
            TARGET.parent.mkdir(parents=True)
            TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
            FLAGS = [*COMMON, *CASES[KIND], f'-DFORMAL_ESKF_PROOF_HEIGHT_HEADER="{TARGET}"']
            BINARY = compile_witness('g++-11', '-O2', KIND, FLAGS, WORK, NAME, SOURCE=SOURCE)
            CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.log', 30)
            if CODE == 0 or ASSERTION not in TEXT:
                raise RuntimeError(f'{NAME} did not reach its named assertion: {TEXT}')
        print(f'Session height process native controls: pass ({4 * len(CASES)} compiler/profile runs; '
              f'{len(MUTATIONS)} named mutations)')


if __name__ == '__main__':
    main()
