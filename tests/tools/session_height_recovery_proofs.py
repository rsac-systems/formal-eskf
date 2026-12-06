#!/usr/bin/env python3
"""Current geographic recovery source contracts and named native controls."""
from pathlib import Path
import tempfile
from session_seed_proofs import REPO_DIR, compile_witness, invoke

SOURCE = REPO_DIR / 'tests/esbmc/session_height_recovery_checks.cpp'
COMMON = ['-DFORMAL_ESKF_PROOF_SESSION_SOLVE=1', '-DFORMAL_ESKF_PROOF_BINARY64=1',
          '-DFORMAL_ESKF_PROOF_STATE_SIZE=15', '-DFORMAL_ESKF_PROOF_MEASUREMENT_SIZE=1',
          '-DFORMAL_ESKF_PROOF_HEIGHT_LIBRARY=1', '-fno-fast-math', '-ffp-contract=off']
HEADER = 'include/formal_eskf/runtime/sensors/height/height_aiding.hpp'
MUTATIONS = [
    ('reference-authority', 1, 'if (m_reference == source && reset_required(now_us, acceleration.times))',
     'if (reset_required(now_us, acceleration.times))', 'Height recovery: exact source authority'),
    ('velocity-authority', 0, 'if (barometer && !vertical_velocity_aiding && m_parameters.zero_velocity_on_barometer_reset)',
     'if (barometer && vertical_velocity_aiding && m_parameters.zero_velocity_on_barometer_reset)', 'Height recovery: exact source authority'),
    ('recovered-bias-sign', 0, 'local_height((barometer ? m_barometer_lpf : sample.altitude) - prediction.altitude, aid.bias.value)',
     'local_height(prediction.altitude - (barometer ? m_barometer_lpf : sample.altitude), aid.bias.value)', 'Height frame: bias value'),
]


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-geographic-recovery-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPT in ('-O0', '-O2'):
                for SOURCE_ID in (0, 1):
                    NAME = f'{COMPILER}-{OPT[1:]}-{SOURCE_ID}'
                    FLAGS = [*COMMON, f'-DFORMAL_ESKF_PROOF_HEIGHT_SOURCE={SOURCE_ID}']
                    BINARY = compile_witness(COMPILER, OPT, 'recovery', FLAGS, WORK, NAME, SOURCE=SOURCE)
                    CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.log', 30)
                    if CODE:
                        raise RuntimeError(f'{NAME}: {TEXT}')
        ORIGINAL = (REPO_DIR / HEADER).read_text()
        for NAME, SOURCE_ID, BEFORE, AFTER, ASSERTION in MUTATIONS:
            if ORIGINAL.count(BEFORE) != 1:
                raise RuntimeError(f'{NAME} no longer uniquely binds production')
            TARGET = WORK / NAME / HEADER
            TARGET.parent.mkdir(parents=True)
            TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
            FLAGS = [*COMMON, f'-DFORMAL_ESKF_PROOF_HEIGHT_SOURCE={SOURCE_ID}',
                     f'-DFORMAL_ESKF_PROOF_HEIGHT_HEADER="{TARGET}"']
            BINARY = compile_witness('g++-11', '-O2', 'recovery', FLAGS, WORK, NAME, SOURCE=SOURCE)
            CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.log', 30)
            if CODE == 0 or ASSERTION not in TEXT:
                raise RuntimeError(f'{NAME} did not reach its named assertion: {TEXT}')
        print('Session geographic recovery native controls: pass (8 compiler/profile runs; 3 named mutations)')


if __name__ == '__main__':
    main()
