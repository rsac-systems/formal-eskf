#!/usr/bin/env python3
"""Native controls for session-type height dispatch and geographic reset."""
from pathlib import Path
import tempfile

from session_seed_proofs import REPO_DIR, compile_witness, invoke

SOURCE = REPO_DIR / 'tests/esbmc/session_height_checks.cpp'
COMMON = ['-DFORMAL_ESKF_PROOF_SESSION_SOLVE=1', '-DFORMAL_ESKF_PROOF_STATE_SIZE=15',
          '-DFORMAL_ESKF_PROOF_MEASUREMENT_SIZE=1', '-DFORMAL_ESKF_PROOF_HEIGHT_LIBRARY=1', '-fno-fast-math', '-ffp-contract=off']
CASES = {'dispatch': ['-DTEST_HEIGHT_DISPATCH'], 'geometry': ['-DTEST_HEIGHT_GEOMETRY']}
for SOURCE_ID in (0, 1):
    for STAGE in range(4):
        CASES[f'reset{SOURCE_ID}-stage{STAGE}'] = [f'-DFORMAL_ESKF_PROOF_HEIGHT_SOURCE={SOURCE_ID}',
                                               f'-DFORMAL_ESKF_PROOF_HEIGHT_STAGE={STAGE}']
HEADER = 'include/formal_eskf/runtime/sensors/height/height_aiding.hpp'
MUTATIONS = [
    ('datum-precedence', 'dispatch', 'if (geometry->datum.initialized())', 'if (!geometry->datum.initialized())',
     'Height dispatch: exactly the selected height producer receives the original position'),
    ('height-frame-direction', 'geometry', 'status = geometry.frame.transform_to(at_estimate, geographic_transform);',
     'status = at_estimate.transform_to(geometry.frame, geographic_transform);',
     'Height geometry: transform from working axes to the newly prepared estimated-point frame'),
    ('height-reset-sign', 'reset0-stage3', 'local_height(prediction.altitude - altitude, delta)',
     'local_height(altitude - prediction.altitude, delta)',
     'Geographic height reset: predicted-minus-measured Down and only the supplied vertical variance'),
    ('height-reset-bias', 'reset1-stage3', 'aid.bias.value += delta; // Preserve each corrected altitude relative to the reset state.',
     'aid.bias.value -= delta; // Intentional negative control.', 'Height frame: bias value'),
]


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-session-height-') as DIRECTORY:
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
            OVERLAY = WORK / NAME
            TARGET = OVERLAY / HEADER
            TARGET.parent.mkdir(parents=True)
            TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
            FLAGS = [*COMMON, *CASES[KIND], f'-DFORMAL_ESKF_PROOF_HEIGHT_HEADER="{TARGET}"']
            BINARY = compile_witness('g++-11', '-O2', KIND, FLAGS, WORK, NAME, OVERLAY, SOURCE)
            CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.log', 30)
            if CODE == 0 or ASSERTION not in TEXT:
                raise RuntimeError(f'{NAME} did not reach its named assertion: {TEXT}')
        print(f'Session height native controls: pass ({4 * len(CASES)} compiler/profile runs; '
              f'{len(MUTATIONS)} named mutations)')


if __name__ == '__main__':
    main()
