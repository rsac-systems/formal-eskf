#!/usr/bin/env python3
"""Native and named semantic controls for coordinate-event participants."""

from pathlib import Path
import tempfile

from session_seed_proofs import REPO_DIR, compile_witness, invoke

CASES = (
    ('coordinate_tilt', ['-DFORMAL_ESKF_PROOF_COORDINATE_PARTICIPANT=0']),
    ('coordinate_heading', ['-DFORMAL_ESKF_PROOF_COORDINATE_PARTICIPANT=1']),
)
TILT = 'include/formal_eskf/runtime/session/tilt_alignment.hpp'
HEADING = 'include/formal_eskf/runtime/sensors/magnetic/magnetometer.hpp'
MUTATIONS = (
    ('tilt-acquire', 'coordinate_tilt', TILT, '    return update_variance(q_nb, P_theta_b);',
     '    m_aligned = true;\n    return update_variance(q_nb, P_theta_b);',
     'Coordinate tilt neither acquires nor clears'),
    ('tilt-clear', 'coordinate_tilt', TILT, '    return update_variance(q_nb, P_theta_b);',
     '    m_aligned = false;\n    return update_variance(q_nb, P_theta_b);',
     'Coordinate tilt neither acquires nor clears'),
    ('tilt-failed-variance', 'coordinate_tilt', TILT, '    return update_variance(q_nb, P_theta_b);',
     '    m_variance = 0.;\n    return update_variance(q_nb, P_theta_b);',
     'Coordinate tilt publishes variance only'),
    ('heading-consistency', 'coordinate_heading', HEADING,
     '    m_acceleration = candidate;\n    m_state.horizontal_acceleration = magnitude;',
     '    m_state.consistent = true;\n    m_acceleration = candidate;\n    m_state.horizontal_acceleration = magnitude;',
     'Coordinate heading stages retained force'),
    ('heading-missing-history-reset', 'coordinate_heading', HEADING,
     '    m_state.filtered_innovation = value_type{0};\n    m_heading_seed_pending = true;\n    return Status::success;',
     '    m_state.filtered_innovation = value_type{0};\n    return Status::success;',
     'Coordinate heading stages retained force'),
    ('heading-wrong-axes', 'coordinate_heading', HEADING,
     'auto const candidate = so3::rotate(q_new_old, m_acceleration);\n    auto const horizontal = candidate.template segment<0U, 2U>();',
     'auto const candidate = so3::rotate(q_new_old, m_acceleration);\n    auto const horizontal = candidate.template segment<1U, 2U>();',
     'Coordinate heading norm uses only transformed North and East'),

)


def run(WORK, NAME, KIND, COMPILER='g++-11', OPTIMIZATION='-O2', OVERLAY=None):
    DEFINES = dict(CASES)[KIND]
    BINARY = compile_witness(COMPILER, OPTIMIZATION, KIND,
                             ['-fno-fast-math', '-ffp-contract=off', *DEFINES], WORK, NAME, OVERLAY)
    return invoke([str(BINARY)], WORK / f'{NAME}.run.log', 30)


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-coordinate-proofs-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPTIMIZATION in ('-O0', '-O2'):
                for KIND, _ in CASES:
                    NAME = f'{COMPILER}-{OPTIMIZATION[1:]}-{KIND}'
                    CODE, TEXT = run(WORK, NAME, KIND, COMPILER, OPTIMIZATION)
                    if CODE:
                        raise RuntimeError(f'{NAME}: {TEXT}')
        print('Coordinate participant controls: pass (8 compiler/profile runs)', flush=True)
        for NAME, KIND, FILE, BEFORE, AFTER, PROPERTY in MUTATIONS:
            ORIGINAL = (REPO_DIR / FILE).read_text()
            if ORIGINAL.count(BEFORE) != 1:
                raise RuntimeError(f'Nonunique coordinate mutation: {NAME}')
            OVERLAY = WORK / NAME
            TARGET = OVERLAY / FILE
            TARGET.parent.mkdir(parents=True)
            TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
            CODE, TEXT = run(WORK, NAME, KIND, OVERLAY=OVERLAY)
            if CODE == 0 or PROPERTY not in TEXT:
                raise RuntimeError(f'{NAME} did not reach its intended assertion: {TEXT}')
            print(f'Coordinate participant control: detected {NAME}', flush=True)
        print(f'Coordinate participant semantic controls: pass ({len(MUTATIONS)} mutations)', flush=True)


if __name__ == '__main__':
    main()
