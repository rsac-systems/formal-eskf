#!/usr/bin/env python3
"""Native and named semantic controls for coordinate-event participants."""

from pathlib import Path
import tempfile

from session_seed_proofs import REPO_DIR, compile_witness, invoke

CASES = (
    ('coordinate_tilt', ['-DFORMAL_ESKF_PROOF_COORDINATE_PARTICIPANT=0']),
    ('coordinate_heading', ['-DFORMAL_ESKF_PROOF_COORDINATE_PARTICIPANT=1']),
    ('origin_candidate', []),
    ('height_reference', []),
)
TILT = 'include/formal_eskf/runtime/session/tilt_alignment.hpp'
HEADING = 'include/formal_eskf/runtime/sensors/magnetic/magnetometer.hpp'
CANDIDATE = 'include/formal_eskf/runtime/frames/origin_rebase.hpp'
MUTATIONS = (
    ('height-reference-sign', 'height_reference', 'include/formal_eskf/runtime/sensors/height/height_observation.hpp', 'offset_old - (height_new - height_old)', 'offset_old + (height_new - height_old)', 'Height reference transports only initialized offsets'),
    ('height-reference-empty-validation', 'height_reference', 'include/formal_eskf/runtime/sensors/height/height_aiding.hpp', 'transport_height_offset<typename Geography::scalar_math_type>(height_old, height_new, 0, shift)', '(static_cast<void>(shift), Status::success)', 'Height reference preserves admission'),
    ('height-reference-early-publication', 'height_reference', 'include/formal_eskf/runtime/sensors/height/height_aiding.hpp', 'status = local_height(offset, aid.bias.value);', 'status = local_height(offset, aid.bias.value);\n                m_sessions = sessions;', 'Height reference transports only initialized offsets'),
    ('height-reference-variance', 'height_reference', 'include/formal_eskf/runtime/sensors/height/height_aiding.hpp', 'm_origin_altitude = new_origin_altitude;', 'm_origin_altitude = new_origin_altitude;\n        m_sessions[0].bias.variance = 999.;', 'Height reference transports only initialized offsets'),
    ('height-reference-inactive-source', 'height_reference', 'include/formal_eskf/runtime/sensors/height/height_aiding.hpp', 'if (aid.sample_time == 0)\n            {\n                continue;', 'if (false)\n            {\n                continue;', 'Height reference'),
    ('height-reference-origin', 'height_reference', 'include/formal_eskf/runtime/sensors/height/height_aiding.hpp', 'm_origin_altitude = new_origin_altitude;', 'm_origin_altitude = new_origin_altitude + 1.;', 'Height reference transports only initialized offsets'),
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
    ('candidate-transform-direction', 'origin_candidate', CANDIDATE,
     'status = working.transform_to(frame, geographic);',
     'status = frame.transform_to(working, geographic);',
     'Origin candidate requests the old-working to new-working transform'),
    ('candidate-norm', 'origin_candidate', CANDIDATE,
     'status = rebase_origin(prior, P, transform, minimum_norm, state, covariance);',
     'status = rebase_origin(prior, P, transform, minimum_norm + 1., state, covariance);',
     'Origin candidate transforms the borrowed main state'),
    ('candidate-failed-scratch', 'origin_candidate', CANDIDATE,
     '        linalg::Vector<Geography, 3> ecef;',
     '        covariance(0, 0) = 919.;\n        linalg::Vector<Geography, 3> ecef;',
     'Origin candidate retains earlier successful scratch stages'),
    ('candidate-borrowed-state', 'origin_candidate', CANDIDATE,
     '        linalg::Vector<Geography, 3> ecef;',
     '        const_cast<state_type &>(prior).p_n(0) = 919.;\n        linalg::Vector<Geography, 3> ecef;',
     'Origin candidate never publishes into borrowed frame'),
    ('candidate-borrowed-precision', 'origin_candidate', CANDIDATE,
     '        linalg::Vector<Geography, 3> ecef;',
     '        const_cast<GeographicPrecision &>(precision).rotation = 919.;\n        linalg::Vector<Geography, 3> ecef;',
     'Origin candidate never publishes into borrowed frame'),
    ('candidate-skip-final-producer', 'origin_candidate', CANDIDATE,
     '        return frame_rotation(transform.rotation, rotation);',
     '        return Status::success;',
     'Origin candidate retains earlier successful scratch stages'),
)


def run(WORK, NAME, KIND, COMPILER='g++-11', OPTIMIZATION='-O2', OVERLAY=None):
    DEFINES = list(dict(CASES)[KIND])
    if KIND == 'height_reference' and OVERLAY:
        HEADER = OVERLAY / 'include/formal_eskf/runtime/sensors/height/height_aiding.hpp'
        if HEADER.exists():
            DEFINES.append(f'-DFORMAL_ESKF_PROOF_HEIGHT_HEADER="{HEADER}"')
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
        print(f'Coordinate participant controls: pass ({4 * len(CASES)} compiler/profile runs)', flush=True)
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
