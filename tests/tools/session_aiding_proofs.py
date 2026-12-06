#!/usr/bin/env python3
"""Native source bindings and named semantic controls for session aiding producers."""
from pathlib import Path
import tempfile

from session_seed_proofs import REPO_DIR, compile_witness, invoke

SOURCE = REPO_DIR / 'tests/esbmc/session_aiding_checks.cpp'
COMMON = ['-DFORMAL_ESKF_PROOF_SESSION_SOLVE=1', '-DFORMAL_ESKF_PROOF_STATE_SIZE=15',
          '-DESKF_MAG_TILT=1', '-fno-fast-math', '-ffp-contract=off']
CASES = {}
for SIZE in (1, 2, 3):
    SHAPE = [f'-DFORMAL_ESKF_PROOF_MEASUREMENT_SIZE={SIZE}', f'-DFORMAL_ESKF_PROOF_SIZE={SIZE}']
    CASES[f'innovation{SIZE}'] = [*SHAPE, '-DTEST_SESSION_INNOVATION', '-DFORMAL_ESKF_PROOF_ALIAS=0']
    CASES[f'measurement{SIZE}'] = [*SHAPE, '-DTEST_SESSION_MEASUREMENT', '-DFORMAL_ESKF_PROOF_STEP_ALIAS=3']
SHAPE = ['-DFORMAL_ESKF_PROOF_MEASUREMENT_SIZE=3', '-DFORMAL_ESKF_PROOF_SIZE=3']
CASES['body-check'] = [*SHAPE, '-DTEST_SESSION_MEASUREMENT', '-DFORMAL_ESKF_PROOF_STEP_ALIAS=0',
                       '-DFORMAL_ESKF_PROOF_FUSION_MODEL=5']
CASES['accel-model'] = [*SHAPE, '-DTEST_SESSION_ACCEL_MODEL', '-DFORMAL_ESKF_PROOF_OBSERVATION=7',
                       '-DFORMAL_ESKF_PROOF_OBSERVATION_ROTATION=1']
CASES['accel-correction'] = [*SHAPE, '-DTEST_SESSION_ACCEL_CORRECTION', '-DFORMAL_ESKF_PROOF_OBSERVATION=7',
                            '-DFORMAL_ESKF_PROOF_OBSERVATION_ROTATION=1', '-DFORMAL_ESKF_PROOF_OBSERVATION_CONTRACT=1',
                            '-DFORMAL_ESKF_PROOF_BIAS_CONTROL=1', '-DFORMAL_ESKF_PROOF_ALIAS=3']
CASES['mag-geometry'] = [*SHAPE, '-DTEST_SESSION_MAG_GEOMETRY']
CASES['mag-correction'] = [*SHAPE, '-DTEST_SESSION_MAG_CORRECTION', '-DFORMAL_ESKF_PROOF_STEP_ALIAS=3']
CASES['accel-fusion'] = [*SHAPE, '-DTEST_SESSION_ACCEL_FUSION', '-DFORMAL_ESKF_PROOF_STEP_ALIAS=3']
CASES['mag-fusion'] = [*SHAPE, '-DTEST_SESSION_MAG_FUSION', '-DFORMAL_ESKF_PROOF_STEP_ALIAS=3']
MUTATIONS = [
    ('gate-rejection', 'innovation3', 'eskf/innovation.hpp',
     'candidate.rejected = candidate.rejected || ratio > value_type{1};', 'candidate.rejected = false;',
     'E-INNOV: publish every ordered ratio and reject iff any ratio exceeds one'),
    ('gate-variance', 'body-check', 'runtime/fusion/measurement_fusion.hpp',
     'auto const variance = linalg::diagonal(S);', 'auto const variance = linalg::diagonal(V);',
     'R-MEASUREMENT-FUSION: gate uses diag(S), never measurement covariance diag(V)'),
    ('gravity-sign', 'accel-model', 'eskf/accelerometer.hpp',
     'auto const h = -so3::inverse_rotate(state.q_nb, gravity_n);\n    linalg::Matrix<Linalg, 3U, 15U> H;',
     'auto const h = so3::inverse_rotate(state.q_nb, gravity_n);\n    linalg::Matrix<Linalg, 3U, 15U> H;',
     'E-OBS: unchecked Jacobian matches ordered IEEE model equations, including non-finite inputs'),
    ('magnetic-residual', 'mag-geometry', 'eskf/magnetometer.hpp',
     'result.r = m_b - result.h_m_b;', 'result.r = result.h_m_b - m_b;',
     'E-MAG-TILT: prepared prediction and residual retain transpose, units and IEEE order'),
    ('magnetic-publication', 'mag-correction', 'eskf/magnetometer.hpp',
     'Status const tilt_status = detail::project_magnetic_gain<6U>(projector, K);',
     'state_output.p_n(2) = 123;\n    Status const tilt_status = detail::project_magnetic_gain<6U>(projector, K);',
     'E-MAG-TILT: public outputs remain unpublished until final reset succeeds'),
    ('clipping', 'accel-fusion', 'runtime/sensors/gravity/accelerometer.hpp',
     'result.active && !(conditions.clipped[0U] || conditions.clipped[1U] || conditions.clipped[2U]);',
     'result.active && !(conditions.clipped[0U] || conditions.clipped[1U]);',
     'R-ACCELEROMETER-FUSION: every prerequisite, status and decision is distinct from actual correction success'),
    ('magnetic-raw-field', 'mag-fusion', 'runtime/sensors/magnetic/magnetometer.hpp',
     'correct_magnetometer(state, covariance, m_b, m_n, V, minimum_quaternion_norm, state_output,\n                                                covariance_output, bias_update);',
     'correct_magnetometer(state, covariance, m_n, m_b, V, minimum_quaternion_norm, state_output,\n                                                covariance_output, bias_update);',
     'R-MAGNETOMETER-FUSION: correction uses unchanged raw fields/prior/noise and original output aliases'),
]


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-session-aiding-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPT in ('-O0', '-O2'):
                for KIND, DEFINES in CASES.items():
                    NAME = f'{COMPILER}-{OPT[1:]}-{KIND}'
                    BINARY = compile_witness(COMPILER, OPT, KIND, [*COMMON, *DEFINES], WORK, NAME, SOURCE=SOURCE)
                    CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.log', 30)
                    if CODE:
                        raise RuntimeError(f'{NAME}: {TEXT}')
        for NAME, KIND, HEADER, BEFORE, AFTER, ASSERTION in MUTATIONS:
            RELATIVE = Path('include/formal_eskf') / HEADER
            ORIGINAL = (REPO_DIR / RELATIVE).read_text()
            if ORIGINAL.count(BEFORE) != 1:
                raise RuntimeError(f'{NAME} no longer uniquely binds production')
            OVERLAY = WORK / NAME
            TARGET = OVERLAY / RELATIVE
            TARGET.parent.mkdir(parents=True)
            TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
            BINARY = compile_witness('g++-11', '-O2', KIND, [*COMMON, *CASES[KIND]], WORK, NAME, OVERLAY, SOURCE)
            CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.log', 30)
            if CODE == 0 or ASSERTION not in TEXT:
                raise RuntimeError(f'{NAME} did not reach its named assertion: {TEXT}')
        print(f'Session aiding native controls: pass ({4 * len(CASES)} compiler/profile runs; '
              f'{len(MUTATIONS)} named mutations)')


if __name__ == '__main__':
    main()
