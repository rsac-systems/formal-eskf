#!/usr/bin/env python3
"""Native witnesses and semantic controls for geographic frame-owner contracts."""

from pathlib import Path
import tempfile

from session_seed_proofs import REPO_DIR, compile_witness, invoke

HEADER = 'include/formal_eskf/runtime/frames/navigation_frame.hpp'
CASES = ('navigation_initialize', 'navigation_commit', 'navigation_prepare',
         'navigation_geometry', 'navigation_attachment', 'geographic_construction', 'height_datum_update', 'gnss_frame', 'frame_admission', 'frame_angle')
HEADERS = {KIND: HEADER for KIND in CASES}
HEADERS.update({KIND: 'include/formal_eskf/runtime/session/ins_session_frames.hpp'
                for KIND in ('geographic_construction', 'height_datum_update', 'gnss_frame', 'frame_admission', 'frame_angle')})
CASES = {KIND: (KIND, []) for KIND in CASES}
for MODE in range(2):
    CASES[f'navigation_variance_{MODE}'] = ('navigation_variance', [f'-DFORMAL_ESKF_PROOF_VARIANCE_FRAME={MODE}'])
for MODE in range(3):
    CASES[f'frame_lookup_{MODE}'] = ('frame_lookup', [f'-DFORMAL_ESKF_PROOF_FRAME_LOOKUP={MODE}'])
for KIND in ('body_geometry', 'geographic_output'):
    CASES[KIND] = (KIND, [])
for MODE in range(3):
    CASES[f'frame_publication_{MODE}'] = ('frame_publication', [f'-DFORMAL_ESKF_PROOF_FRAME_PUBLICATION={MODE}'])
for KIND in CASES:
    HEADERS.setdefault(KIND, 'include/formal_eskf/runtime/session/ins_session_frames.hpp')

# Each mutation must reach its named oracle, not merely fail compilation.
MUTATIONS = (
    ('geographic-correlated-datum-write', 'geographic_output', '    return body;\n}\n\ntemplate <typename Linalg, typename Layout> bool InsSession<Linalg, Layout>::output_healthy', '    const_cast<height_datum_type &>(datum).m_separation = 17.;\n    const_cast<InsSession *>(this)->m_height_datum.m_separation = 17.;\n    return body;\n}\n\ntemplate <typename Linalg, typename Layout> bool InsSession<Linalg, Layout>::output_healthy', 'Geographic output preserves both live and independent frame/datum/reference inputs'),
    ('geographic-lever-arm-write', 'geographic_output', '    return body;\n}\n\ntemplate <typename Linalg, typename Layout> bool InsSession<Linalg, Layout>::output_healthy', '    const_cast<InsSession *>(this)->m_sensor_positions.imu_b(0) = 17.;\n    return body;\n}\n\ntemplate <typename Linalg, typename Layout> bool InsSession<Linalg, Layout>::output_healthy', 'Geographic output retains the lever arm and normalization setting'),
    ('geographic-normalization-setting-write', 'geographic_output', '    return body;\n}\n\ntemplate <typename Linalg, typename Layout> bool InsSession<Linalg, Layout>::output_healthy', '    const_cast<InsSession *>(this)->m_parameters.minimum_quaternion_norm = 17.;\n    return body;\n}\n\ntemplate <typename Linalg, typename Layout> bool InsSession<Linalg, Layout>::output_healthy', 'Geographic output retains the lever arm and normalization setting'),
    ('body-input-preservation', 'body_geometry',
     'body.velocity_n = body.rotation * (velocity - velocity_offset_n);\n    return body;',
     'body.velocity_n = body.rotation * (velocity - velocity_offset_n);\n    const_cast<vector3_type &>(position)(0) = 7.;\n    return body;',
     'Body geometry retains every supplied kinematic input'),
    ('geographic-input-preservation', 'geographic_output',
     '    return body;\n}\n\ntemplate <typename Linalg, typename Layout> bool InsSession<Linalg, Layout>::output_healthy',
     '    const_cast<vector3_type &>(position)(0) = 7.;\n    return body;\n}\n\ntemplate <typename Linalg, typename Layout> bool InsSession<Linalg, Layout>::output_healthy',
     'Geographic output retains every supplied kinematic input'),
    ('body-local-offset', 'body_geometry',
     'body.position_n = position - position_offset_n;',
     'body.position_n = position + position_offset_n;',
     'Body geometry preserves local, geographic and attitude-only fallback fields'),
    ('body-fallback-availability', 'body_geometry',
     '    body = {};\n    body.rotation = m_origin_control.output_axes;',
     '    body = {};\n    body.geographic_available = true;\n    body.rotation = m_origin_control.output_axes;',
     'Body geometry preserves local, geographic and attitude-only fallback fields'),
    ('geographic-down-datum', 'geographic_output',
     'body.msl_available ? origin.altitude_msl_m - body.altitude_msl_m',
     'body.msl_available ? origin.height_ellipsoid_m - body.altitude_msl_m',
     'Geographic output keeps projection, ellipsoid/MSL selection'),
    ('geographic-body-point', 'geographic_output',
     'geographic_frame(position - position_offset_n, working)',
     'geographic_frame(position + position_offset_n, working)',
     'Geographic output converts the lever-arm-corrected body point'),
    ('publication-output-epoch', 'frame_publication_0',
     'body.epoch = {m_session_id, m_seed_time_us, m_frame_epoch, m_origin.time_us, output.time_us};',
     'body.epoch = {m_session_id, m_seed_time_us, m_frame_epoch, m_origin.time_us, m_time_us};',
     'Body publication stamps current sample provenance'),
    ('publication-covariance-block', 'frame_publication_1',
     'navigation_variance(3, axes)', 'navigation_variance(0, axes)',
     'Covariance publication projects position, velocity and attitude'),
    ('publication-single-block', 'frame_publication_2',
     'return navigation_variance(start, delayed_output_axes());',
     'return navigation_variance(start + 1, delayed_output_axes());',
     'Covariance publication projects position, velocity and attitude'),
    ('variance-cross-term', 'navigation_variance_0',
     'P(i, j) = m_covariance(start + i, start + j);',
     'P(i, j) = m_covariance(start + i, start + i);',
     'Navigation variance preserves every covariance cross term'),
    ('variance-attitude-basis', 'navigation_variance_0',
     'start == 6 ? rotation * formal_eskf::so3::to_rotation_matrix(m_state.q_nb) : rotation',
     'start == 3 ? rotation * formal_eskf::so3::to_rotation_matrix(m_state.q_nb) : rotation',
     'Navigation attitude variance changes the body tangent basis'),
    ('variance-unavailable', 'navigation_variance_1',
     'return succeeded(frame.status) ? navigation_variance(start, frame.rotation) : vector3(NAN, NAN, NAN);',
     'return navigation_variance(start, frame.rotation);',
     'Navigation variance returns all projected diagonals'),
    ('variance-diagonal', 'navigation_variance_0',
     'return vector3(rotated(0, 0), rotated(1, 1), rotated(2, 2));',
     'return vector3(rotated(0, 0), rotated(1, 1), rotated(1, 2));',
     'Navigation variance returns all projected diagonals'),
    ('lookup-delayed-offset', 'frame_lookup_0',
     'return geographic_frame(m_state.p_n - formal_eskf::so3::rotate(m_state.q_nb, m_sensor_positions.imu_b));',
     'return geographic_frame(m_state.p_n + formal_eskf::so3::rotate(m_state.q_nb, m_sensor_positions.imu_b));',
     'Delayed frame looks up the body point'),
    ('lookup-held-axes', 'frame_lookup_1',
     'return supported ? frame.rotation : m_origin_control.output_axes;',
     'return supported ? m_origin_control.output_axes : frame.rotation;',
     'Delayed output axes use identity before attachment'),
    ('magnetic-fixed-direction', 'frame_lookup_2',
     'return formal_eskf::linalg::transpose(m_navigation_frame.to_reference().rotation) * fixed;',
     'return m_navigation_frame.to_reference().rotation * fixed;',
     'Magnetic reference rotates fixed axes back'),
    ('angle-trace', 'frame_angle',
     'A(0, 0) + A(1, 1) + A(2, 2) - value_type{1}',
     'A(0, 0) + A(1, 1) + A(2, 2) + value_type{1}',
     'Frame angle passes the complete skew norm'),
    ('angle-missing-skew', 'frame_angle',
     'x * x + y * y + z * z', 'x * x + y * y - z * z',
     'Frame angle passes the complete skew norm'),
    ('supported-angle-equality', 'frame_angle',
     'frame_angle(rotation) <= m_settings.origin.maximum_angle_rad',
     'frame_angle(rotation) < m_settings.origin.maximum_angle_rad',
     'Output frame support requires admitted'),

    ('gnss-origin-height', 'gnss_frame',
     'frame.set_origin({gps.latitude_deg, gps.longitude_deg, gps.altitude_ellipsoid_m})',
     'frame.set_origin({gps.latitude_deg, gps.longitude_deg, gps.altitude_msl_m})',
     'GNSS frame constructs receiver axes'),
    ('gnss-reference-owner', 'gnss_frame',
     'status = m_navigation_frame.working().transform_to(frame, geographic);',
     'status = m_navigation_frame.reference().transform_to(frame, geographic);',
     'GNSS frame transforms from the working origin'),
    ('gnss-translation-clear', 'gnss_frame',
     '            transform = {};', '            (void)transform;',
     'GNSS frame requests directions only'),
    ('frame-maximum-equality', 'frame_admission',
     'distance <= m_settings.origin.maximum_distance_m && angle <= m_settings.origin.maximum_angle_rad',
     'distance < m_settings.origin.maximum_distance_m && angle <= m_settings.origin.maximum_angle_rad',
     'Frame admission keeps domain'),
    ('frame-trigger-equality', 'frame_admission',
     'distance >= m_settings.origin.trigger_distance_m || angle >= m_settings.origin.trigger_angle_rad',
     'distance > m_settings.origin.trigger_distance_m || angle > m_settings.origin.trigger_angle_rad',
     'Frame admission keeps domain'),
    ('frame-datum-age-equality', 'frame_admission',
     'output_time_us - datum_time <= m_settings.origin.datum_maximum_age_us',
     'output_time_us - datum_time < m_settings.origin.datum_maximum_age_us',
     'Frame admission keeps domain'),
    ('frame-datum-anchor', 'frame_admission',
     'm_origin_control.datum_frame.ecef_to_ned(result.frame.ecef, datum_offset)',
     'm_navigation_frame.reference().ecef_to_ned(result.frame.ecef, datum_offset)',
     'Frame admission checks datum distance'),

    ('initialization-reference', 'navigation_initialize',
     'm_reference = m_working;', '(void)m_working;',
     'Navigation initialization publishes only'),
    ('axes-owner', 'navigation_initialize',
     'return axes_known() ? Status::domain_error : m_reference.set_origin(point);',
     'return axes_known() ? Status::domain_error : m_working.set_origin(point);',
     'Navigation initialization selects the intended owner'),
    ('prepare-generation', 'navigation_prepare',
     'if (m_generation == std::numeric_limits<std::uint64_t>::max())',
     'if (m_generation == 0)',
     'Navigation preparation stops at exhaustion'),
    ('prepare-stale-admission', 'navigation_prepare',
     '        m_prepared = false;\n        if (m_generation',
     '        if (m_generation',
     'Navigation preparation retains every live frame'),
    ('prepare-transform-direction', 'navigation_prepare',
     'auto status = m_candidate.prepare(m_working, state, covariance, minimum_norm, precision);\n        if (succeeded(status))\n        {\n            geodesy::NedTransform<geographic_backend_type> geographic;\n            status = m_candidate.frame.transform_to(m_reference, geographic);',
     'auto status = m_candidate.prepare(m_working, state, covariance, minimum_norm, precision);\n        if (succeeded(status))\n        {\n            geodesy::NedTransform<geographic_backend_type> geographic;\n            status = m_reference.transform_to(m_candidate.frame, geographic);',
     'Navigation preparation transforms from the prepared working frame'),
    ('commit-covariance', 'navigation_commit',
     'covariance = m_candidate.covariance;', '(void)covariance;',
     'Navigation commit publishes both prepared numerical owners'),
    ('commit-prepared', 'navigation_commit',
     'm_to_reference = m_next_reference;\n        m_prepared = false;',
     'm_to_reference = m_next_reference;',
     'Navigation commit preserves fixed reference'),
    ('commit-fixed-reference', 'navigation_commit',
     'm_working = m_candidate.frame;', 'm_working = m_reference = m_candidate.frame;',
     'Navigation commit preserves fixed reference'),
    ('attachment-offset-sign', 'navigation_attachment',
     'm_candidate.transform.translation = -(m_candidate.transform.rotation * local_anchor);',
     'm_candidate.transform.translation = m_candidate.transform.rotation * local_anchor;',
     'Navigation attachment rebases borrowed state'),
    ('attachment-directions-only', 'navigation_attachment',
     '        m_candidate.transform = {};', '        (void)m_candidate.transform;',
     'Navigation attachment rebases borrowed state'),
    ('attachment-stale-admission', 'navigation_attachment',
     '        m_prepared = false;\n        if (initialized())',
     '        if (initialized())',
     'Navigation attachment retains live frames'),
    ('directions-transpose', 'navigation_geometry',
     'to * linalg::transpose(from)', 'from * linalg::transpose(to)',
     'Navigation directions convert destination axes'),
    ('directions-fallback', 'navigation_geometry',
     '(initialized() ? m_working : m_reference).rotation_from_ecef(from)',
     'm_working.rotation_from_ecef(from)',
     'Navigation directions use the working frame'),
    ('geographic-working-owner', 'navigation_geometry',
     'm_working.ned_to_ecef(geographic_matrix<geographic_backend_type>(position), ecef)',
     'm_reference.ned_to_ecef(geographic_matrix<geographic_backend_type>(position), ecef)',
     'Navigation geographic lookup widens the complete local position'),

    ('geographic-transform-direction', 'geographic_construction',
     'result.status = working.transform_to(frame, transform);',
     'result.status = frame.transform_to(working, transform);',
     'Geographic construction transforms from working axes'),
    ('geographic-working-owner', 'geographic_construction',
     'return geographic_frame(position, m_navigation_frame.working());',
     'return geographic_frame(position, m_navigation_frame.reference());',
     'Geographic construction converts the complete local position'),
    ('geographic-precision-unit', 'geographic_construction',
     'convert_matrix(transform.rotation, m_geographic_precision.rotation, result.rotation)',
     'convert_matrix(transform.rotation, m_geographic_precision.position_m, result.rotation)',
     'Geographic construction narrows only rotation'),
    ('geographic-inverse-point', 'geographic_construction',
     'result.status = frame.set_origin(result.point);',
     'result.status = frame.set_origin({});',
     'Geographic construction initializes a distinct local tangent frame'),
    ('datum-missing-publication', 'height_datum_update',
     '    m_height_datum = datum;\n    m_origin_control.datum_frame = frame;',
     '    m_origin_control.datum_frame = frame;',
     'Datum and geographic anchor publish together'),
    ('datum-offset-sign', 'height_datum_update',
     'convert_scalar(datum.separation_m() - previous, m_geographic_precision.position_m, local_change)',
     'convert_scalar(previous - datum.separation_m(), m_geographic_precision.position_m, local_change)',
     'Datum update checks the local separation change'),
    ('datum-origin-point', 'height_datum_update',
     '!formal_eskf::succeeded(frame.set_origin(position))',
     '!formal_eskf::succeeded(frame.set_origin({}))',
     'Datum update prepares a separate geographic anchor'),
    ('datum-initial-separation', 'height_datum_update',
     'm_height_datum.initialized() ? m_height_datum.separation_m() : 0.',
     'm_height_datum.separation_m()',
     'Datum update checks the local separation change'),

)


def native_controls(WORK):
    for COMPILER in ('g++-11', 'clang++-18'):
        for OPTIMIZATION in ('-O0', '-O2'):
            for KIND in CASES:
                NAME = f'{COMPILER}-{OPTIMIZATION[1:]}-{KIND}'
                SOURCE, DEFINES = CASES[KIND]
                BINARY = compile_witness(COMPILER, OPTIMIZATION, SOURCE, [*DEFINES, '-fno-fast-math', '-ffp-contract=off'], WORK, NAME)
                CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 30)
                if CODE:
                    raise RuntimeError(f'frame native control failed: {NAME}\n{TEXT}')
    print(f'Navigation frame native controls: pass ({4 * len(CASES)} compiler/profile runs)', flush=True)


def semantic_controls(WORK):
    for NAME, KIND, BEFORE, AFTER, PROPERTY in MUTATIONS:
        HEADER = HEADERS[KIND]
        ORIGINAL = (REPO_DIR / HEADER).read_text()
        if ORIGINAL.count(BEFORE) != 1:
            raise RuntimeError(f'mutation does not uniquely bind production: {NAME}')
        OVERLAY = WORK / NAME
        TARGET = OVERLAY / HEADER
        TARGET.parent.mkdir(parents=True)
        TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
        SOURCE, DEFINES = CASES[KIND]
        BINARY = compile_witness('g++-11', '-O2', SOURCE, [*DEFINES, '-fno-fast-math', '-ffp-contract=off'], WORK, NAME, OVERLAY)
        CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 30)
        if CODE == 0 or PROPERTY not in TEXT:
            raise RuntimeError(f'frame mutation did not reach intended assertion: {NAME}\n{TEXT}')
        print(f'Navigation frame semantic control: detected {NAME}', flush=True)
    print(f'Navigation frame semantic controls: pass ({len(MUTATIONS)} mutations)', flush=True)


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-navigation-frame-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        native_controls(WORK)
        semantic_controls(WORK)


if __name__ == '__main__':
    main()
