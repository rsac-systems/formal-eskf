#!/usr/bin/env python3
"""Native controls for session reset, capability and bias-permission contracts."""

from pathlib import Path
import shutil
import tempfile

from session_seed_proofs import REPO_DIR, compile_witness, invoke

NAVIGATION = 'include/formal_eskf/runtime/session/ins_session_navigation.hpp'
CONTINUITY = 'include/formal_eskf/runtime/session/ins_session_continuity.hpp'
CONTINUITY_OWNER = 'include/formal_eskf/runtime/session/ins_continuity.hpp'
STEPS = 'include/formal_eskf/runtime/session/ins_session_steps.hpp'
ATTITUDE = 'include/formal_eskf/runtime/session/ins_session_attitude.hpp'
CAPABILITIES = 'include/formal_eskf/runtime/session/ins_session_capabilities.hpp'
RESET_GROUPS = ('attitude', 'position', 'velocity', 'height', 'vertical-velocity')
CASES = {
    f'reset-{GROUP}': ('reset_report', [f'-DFORMAL_ESKF_PROOF_RESET_GROUP={INDEX}'])
    for INDEX, GROUP in enumerate(RESET_GROUPS)
}
CASES.update({
    NAME: (NAME, [])
    for NAME in ('bias_permissions', 'reset_output', 'capabilities', 'output_report', 'limit_velocity', 'continuity_protocol', 'continuity_heading', 'heading_reset', 'continuity_translation', 'continuity_subspace', 'continuity_transform')
})
CASES.update({
    f'continuity-recovery-{MODE}': ('continuity_recovery', [f'-DFORMAL_ESKF_PROOF_CONTINUITY_RECOVERY={MODE}'])
    for MODE in range(4)
})
CASES.update({
    f'heading-admission-{MODE}': ('heading_admission', [f'-DFORMAL_ESKF_PROOF_HEADING_ADMISSION={MODE}'])
    for MODE in range(3)
})
CASES.update({
    f'continuity-mask-{MASK}-stop-{STOP}': ('continuity_recovery', [
        '-DFORMAL_ESKF_PROOF_CONTINUITY_RECOVERY=3', f'-DFORMAL_ESKF_PROOF_RECOVERY_MASK={MASK}',
        f'-DFORMAL_ESKF_PROOF_RECOVERY_STOP={STOP}'])
    for MASK in range(8) for STOP in range(2 * MASK.bit_count() + 1)
})
CASES['heading-storage'] = ('heading_reset', ['-DFORMAL_ESKF_PROOF_STARTUP_ARRAY=1'])
CASES.update({
    f'subspace-rank-{RANK}': ('continuity_subspace', [f'-DFORMAL_ESKF_PROOF_SUBSPACE_RANK={RANK}'])
    for RANK in range(4)
})
CASES['continuity-norm'] = ('continuity_norm', [])
CASES['covariance-witness'] = ('covariance_observer', ['-DFORMAL_ESKF_PROOF_COVARIANCE_WITNESS=1'])
CASES['translation-witness'] = ('continuity_translation', [
    '-DFORMAL_ESKF_PROOF_TRANSLATION_WITNESS=1', '-DFORMAL_ESKF_PROOF_COVARIANCE_WITNESS=1'])
MUTATIONS = [
    ('capability-correlated-epoch-write', CAPABILITIES, 'capabilities', '    result.session_epoch_us = m_seed_time_us;', '    ++const_cast<InsSession *>(this)->m_seed_time_us;\n    result.session_epoch_us = m_seed_time_us;', 'Capability identity and provenance retain separate output, covariance and source epochs'),
    ('capability-late-epoch-write', CAPABILITIES, 'capabilities', '    return result;\n}\n\n} // namespace formal_eskf::runtime', '    ++const_cast<InsSession *>(this)->m_seed_time_us;\n    return result;\n}\n\n} // namespace formal_eskf::runtime', 'Capability evaluation retains original identity and provenance inputs'),
    ('heading-history-access', ATTITUDE, 'heading-storage',
     '    bool const local_reference = !m_navigation_frame.axes_known();',
     '    (void)m_output.m_staged[0];\n    bool const local_reference = !m_navigation_frame.axes_known();',
     'Startup caller must not access history payload storage'),
    ('heading-admission-provenance', ATTITUDE, 'heading-admission-1',
     'return !m_continuity.state().heading && magnetic_heading_aiding()',
     'return magnetic_heading_aiding()',
     'Heading admission requires genuine qualified reference'),
    ('heading-admission-age-equality', ATTITUDE, 'heading-admission-1',
     'm_settings.magnetic.maximum_heading_age_us) &&',
     'm_settings.magnetic.maximum_heading_age_us - 1) &&',
     'Heading admission requires genuine qualified reference'),
    ('heading-admission-variance-equality', ATTITUDE, 'heading-admission-1',
     'rotation_variance_n()(2) < m_settings.magnetic.maximum_heading_variance;\n}\n\ntemplate <typename Linalg, typename Layout>\ntypename',
     'rotation_variance_n()(2) <= m_settings.magnetic.maximum_heading_variance;\n}\n\ntemplate <typename Linalg, typename Layout>\ntypename',
     'Heading admission requires genuine qualified reference'),

    ('subspace-intersection-equality', CONTINUITY_OWNER, 'continuity_subspace',
     'std::abs(projection) > resolution', 'std::abs(projection) >= resolution',
     'Subspace intersection uses every active direction'),
    ('subspace-two-passes', CONTINUITY_OWNER, 'continuity_subspace',
     'pass < 2; ++pass', 'pass < 1; ++pass',
     'Subspace insertion requests one norm'),
    ('subspace-rank-equality', CONTINUITY_OWNER, 'continuity_subspace',
     'if (norm > resolution)', 'if (norm >= resolution)',
     'Subspace insertion preserves failed or unresolved directions'),
    ('subspace-full-basis', CONTINUITY_OWNER, 'continuity_subspace',
     'm_axes = matrix_type::identity();', 'm_axes = matrix_type{};',
     'Subspace insertion preserves failed or unresolved directions'),
    ('subspace-transform-axis', CONTINUITY_OWNER, 'continuity_transform',
     'direction(j) = m_axes(j, i);', 'direction(j) = m_axes(i, j);',
     'Subspace transform supplies the ordered matrix product'),
    ('subspace-transform-partial', CONTINUITY_OWNER, 'continuity_transform',
     'auto const status = candidate.include(transform * direction);',
     'auto const status = candidate.include(transform * direction); *this = candidate;',
     'Subspace transformation commits all successful insertions'),
    ('translation-sweep-count', CONTINUITY_OWNER, 'continuity_translation',
     'for (std::size_t axis = 0; axis < 6; ++axis)', 'for (std::size_t axis = 0; axis < 5; ++axis)',
     'Translation stops at the first guard'),
    ('translation-variance-bound', CONTINUITY_OWNER, 'continuity_translation',
     'axis < 3 ? m_parameters.position_variance_limit : m_parameters.velocity_variance_limit, candidate);',
     'axis < 3 ? m_parameters.velocity_variance_limit : m_parameters.position_variance_limit, candidate);',
     'Translation visits each of six'),
    ('translation-main-before-provenance', CONTINUITY_OWNER, 'continuity_translation',
     '            if (result.applied)\n            {',
     '            if (result.applied)\n            {\n                covariance = candidate;',
     'Translation retains complete previous publications'),
    ('translation-provenance-owner', CONTINUITY_OWNER, 'continuity_translation',
     '(i < 3 ? position : velocity).include(direction(basis, i % 3))',
     '(i < 3 ? velocity : position).include(direction(basis, i % 3))',
     'Translation records affected basis rows'),
    ('translation-attempt-clock', CONTINUITY_OWNER, 'continuity_translation',
     '        m_state.translation_attempt_us = m_state.epoch_us;',
     '        m_state.translation_attempt_us = m_state.epoch_us + 1;',
     'Translation retains complete previous publications'),
    ('heading-reset-original-covariance', ATTITUDE, 'heading_reset',
     'status = rebase_origin(m_state, m_covariance, transform,',
     'status = rebase_origin(candidate_state, m_covariance, transform,',
     'Local heading reset rotates the original state'),
    ('heading-reset-early-state', ATTITUDE, 'heading_reset',
     '    bool const local_reference = !m_navigation_frame.axes_known();',
     '    m_state = candidate_state;\n    bool const local_reference = !m_navigation_frame.axes_known();',
     'Heading reset prepares distinct candidates'),
    ('heading-reset-history-rotation', ATTITUDE, 'heading_reset',
     'status = heading.rebase(delta);', 'status = heading.rebase({});',
     'Local reset prepares heading history'),
    ('heading-reset-tilt-block', ATTITUDE, 'heading_reset',
     'status = tilt.rebase(candidate_state.q_nb, candidate_covariance.template block<6, 6, 3, 3>());',
     'status = tilt.rebase(candidate_state.q_nb, candidate_covariance.template block<3, 3, 3, 3>());',
     'Local reset refreshes tilt'),
    ('heading-reset-public-continuity', ATTITUDE, 'heading_reset',
     '            m_continuity = continuity;', '            (void)continuity;',
     'Local reset reports exact body deltas'),
    ('heading-reset-reference-id', ATTITUDE, 'heading_reset',
     'm_heading_reference_id = m_magnetic_model.reference_id();',
     'm_heading_reference_id = m_magnetic_model.reference_id() + 1;',
     'Only a committed real heading reset'),
    ('heading-reset-event-epoch', ATTITUDE, 'heading_reset',
     'ratio.record_reset(sample_time_us);', 'ratio.record_reset(sample_time_us + 1);',
     'Magnetic reset marks each axis'),
    ('continuity-rebase-epoch', CONTINUITY_OWNER, 'continuity-recovery-0',
     'candidate.frame_epoch = frame_epoch;', 'candidate.frame_epoch = frame_epoch + 1;',
     'Continuity recovery publishes only its successful selected transaction'),
    ('continuity-rebase-partial', CONTINUITY_OWNER, 'continuity-recovery-0',
     'status = candidate.velocity.transform(rotation);',
     'status = candidate.velocity.transform(rotation); m_state.position = candidate.position;',
     'Continuity recovery publishes only its successful selected transaction'),
    ('continuity-recovery-subspace', CONTINUITY_OWNER, 'continuity-recovery-1',
     'return m_state.position.transform(unobserved_projection(basis, observed));',
     'return m_state.velocity.transform(unobserved_projection(basis, observed));',
     'Continuity recovery sends the original subspace and exact transform'),
    ('continuity-recovery-basis', CONTINUITY_OWNER, 'continuity-recovery-2',
     'result(i, j) -= basis(axis, i) * basis(axis, j);',
     'result(i, j) -= basis(i, axis) * basis(j, axis);',
     'Continuity recovery sends the original subspace and exact transform'),
    ('continuity-limit-empty', CONTINUITY_OWNER, 'continuity-recovery-3',
     'candidate.velocity_limits += changed;', 'candidate.velocity_limits += changed ? 1 : 1;',
     'Continuity recovery publishes only its successful selected transaction'),
    ('continuity-limit-order', CONTINUITY_OWNER, 'continuity-recovery-3',
     'auto status = candidate.position.include(direction(basis, i));',
     'auto status = candidate.velocity.include(direction(basis, i));',
     'Velocity provenance modifies distinct staged owners'),
    ('continuity-epoch-equality', CONTINUITY_OWNER, 'continuity_heading',
     'time_us <= m_state.epoch_us', 'time_us < m_state.epoch_us',
     'Continuity begins only a strictly newer seeded epoch'),
    ('heading-interval-equality', CONTINUITY_OWNER, 'continuity_heading',
     'm_state.epoch_us - previous <= m_parameters.heading_interval_us',
     'm_state.epoch_us - previous < m_parameters.heading_interval_us',
     'Heading guard requires tilt'),
    ('heading-attempt-clock', CONTINUITY_OWNER, 'continuity_heading',
     'm_state.heading_attempt_us = m_state.epoch_us;',
     'm_state.translation_attempt_us = m_state.epoch_us;',
     'Heading guard receives the original covariance and attitude'),
    ('heading-intervention-provenance', CONTINUITY_OWNER, 'continuity_heading',
     'm_state.heading = true;', 'm_state.heading = false;',
     'Heading guard records attempts separately'),
    ('continuity-height-availability', CONTINUITY, 'continuity_protocol',
     '!support.vertical_position.available || limited[2]',
     '!support.horizontal_position.available || limited[2]',
     'Continuity translation excludes every direction'),
    ('continuity-gnss-rows', CONTINUITY, 'continuity_protocol',
     'separate(frame.rotation, 0, 2, 0);', 'separate(frame.rotation, 0, 1, 0);',
     'Continuity translation excludes every direction'),
    ('continuity-missing-frame', CONTINUITY, 'continuity_protocol',
     'unavailable.fill(false);', 'unavailable.fill(true);',
     'Continuity translation excludes every direction'),
    ('continuity-zupt-time', CONTINUITY, 'continuity_protocol',
     'm_zero_velocity.state().fused && m_zero_velocity.state().sample.time_us == m_time_us',
     'm_zero_velocity.state().fused',
     'Continuity translation excludes every direction'),
    ('continuity-heading-clock', CONTINUITY, 'continuity_protocol',
     'std::max(heading.last_fuse_time_us, heading.last_reset_time_us)',
     'std::min(heading.last_fuse_time_us, heading.last_reset_time_us)',
     'Continuity heading follows translation'),
    ('continuity-output-direction', CONTINUITY, 'continuity_protocol',
     'linalg::transpose(B) * bounded_velocity', 'B * bounded_velocity',
     'Continuity reaches terminal velocity limiting'),
    ('limit-copy', CONTINUITY, 'limit_velocity',
     'auto continuity = m_continuity;', 'auto & continuity = m_continuity;',
     'Velocity limiting prepares a distinct complete continuity copy'),
    ('limit-main-publication', CONTINUITY, 'limit_velocity',
     '    auto const before = body_output();',
     '    m_state.v_n = velocity;\n    auto const before = body_output();',
     'Velocity limiting publishes neither main velocity nor continuity'),
    ('limit-continuity-publication', CONTINUITY, 'limit_velocity',
     '    m_continuity = continuity;', '    (void)continuity;',
     'Velocity-limit reporting follows both main commits'),
    ('limit-delta-direction', CONTINUITY, 'limit_velocity',
     'auto const delta = velocity - m_state.v_n;', 'auto const delta = velocity + m_state.v_n;',
     'Velocity limiting prepares current output with the main-state velocity delta'),
    ('limit-vertical-request', CONTINUITY, 'limit_velocity',
     '.vertical_velocity = limited[2]', '.vertical_velocity = false',
     'Velocity-limit reporting follows both main commits'),
    ('report-identical', STEPS, 'output_report',
     'so3::same_coefficients(after.q_nb, before.q_nb)', 'false',
     'Output report selects the requested'),
    ('report-antipodal', STEPS, 'output_report',
     'so3::same_coefficients(after.q_nb, -before.q_nb)', 'false',
     'Output report selects the requested'),
    ('report-lever-arm', STEPS, 'output_report',
     'linalg::squared_norm(m_sensor_positions.imu_b) > 0.',
     'linalg::squared_norm(m_sensor_positions.imu_b) >= 0.',
     'Output report selects the requested'),
    ('report-position-resolution', STEPS, 'output_report',
     'math_type::hypot(position(0), position(1)) > m_settings.output.position_reset_resolution_m',
     'math_type::hypot(position(0), position(1)) >= m_settings.output.position_reset_resolution_m',
     'Output report selects the requested'),
    ('report-height-count', STEPS, 'output_report',
     'std::max<std::uint8_t>(request.height_count, 1)',
     'std::max<std::uint8_t>(request.height_count, 2)',
     'Output report selects the requested'),
    ('report-odometry-count', STEPS, 'output_report',
     'std::max<unsigned>(1, request.height_count + request.vertical_velocity)',
     'std::max<unsigned>(1, request.height_count)',
     'Output report selects the requested'),
    ('capability-output-epoch', CAPABILITIES, 'capabilities',
     'result.output_time_us = m_output.current().time_us;',
     'result.output_time_us = m_covariance_time_us;',
     'Capability frame admission uses the current output epoch'),
    ('capability-source-generation', CAPABILITIES, 'capabilities',
     'result.gnss_generation == m_gnss.generation',
     'result.gnss_generation != m_gnss.generation',
     'Capabilities require their own source'),
    ('capability-age-equality', CAPABILITIES, 'capabilities',
     'm_time_us - time < limit',
     'm_time_us - time <= limit',
     'Capabilities require their own source'),
    ('capability-numerical-provenance', CAPABILITIES, 'capabilities',
     'capability.reasons |= InsCapabilities::regularized;',
     'capability.reasons |= InsCapabilities::none;',
     'Capabilities require their own source'),
    ('capability-current-frame', CAPABILITIES, 'capabilities',
     'delayed.within_domain && delayed.within_frame && current.within_domain && current.within_frame',
     'delayed.within_domain && delayed.within_frame && current.within_domain',
     'Capabilities require their own source'),
    ('capability-skip-current-datum', CAPABILITIES, 'capabilities',
     'delayed.datum_usable && current.datum_usable', 'delayed.datum_usable',
     'MSL requires vertical support'),
    ('capability-skip-delayed-datum', CAPABILITIES, 'capabilities',
     'delayed.datum_usable && current.datum_usable', 'current.datum_usable',
     'MSL requires vertical support'),
    ('capability-heading-variance', CAPABILITIES, 'capabilities',
     'navigation_variance(6)(2) < m_settings.magnetic.maximum_heading_variance',
     'navigation_variance(6)(2) <= m_settings.magnetic.maximum_heading_variance',
     'Capabilities require their own source'),
    ('output-history-on-failure', STEPS, 'reset_output',
     'if (!check(before.status) || !check(after.status) ||',
     'if ((!check(before.status) && false) || !check(after.status) ||',
     'Output reset preserves first-failure precedence'),
    ('output-delta-direction', STEPS, 'reset_output',
     'current.p_n + delta_p, current.v_n + delta_v, attitude',
     'current.p_n - delta_p, current.v_n + delta_v, attitude',
     'Body preparation uses the correct epoch'),
    ('output-reset-request', STEPS, 'reset_output',
     'record_output_reset(before, after, request, seeded);',
     'record_output_reset(before, after, request, !seeded);',
     'Reset reporting receives both exact body candidates'),
    ('output-identity-bypass', STEPS, 'reset_output',
     'if (!identity &&\n            !check(so3::compose_normalized',
     'if (identity &&\n            !check(so3::compose_normalized',
     'Output reset preserves first-failure precedence'),
    ('attitude-order', NAVIGATION, 'reset-attitude',
     '? delta * attitude_delta : delta;',
     '? attitude_delta * delta : delta;',
     'Reset report keeps exact epoch accumulation'),
    ('position-epoch', NAVIGATION, 'reset-position',
     'position_time_us == time_us ? position_delta + delta : delta',
     'position_time_us != time_us ? position_delta + delta : delta',
     'Reset report keeps exact epoch accumulation'),
    ('height-count', NAVIGATION, 'reset-height',
     'static_cast<std::uint8_t>(height_count + count)',
     'static_cast<std::uint8_t>(height_count + count + 1U)',
     'Reset report keeps exact epoch accumulation'),
    ('height-frame', NAVIGATION, 'reset-height',
     '    height_delta = height_time_us == time_us',
     '    ++attitude_count;\n    height_delta = height_time_us == time_us',
     'Reset report keeps exact epoch accumulation'),
    ('restore-permission', CONTINUITY, 'bias_permissions',
     'm_bias_learning_result.bias_update.accelerometer[i] &=',
     'm_bias_learning_result.bias_update.accelerometer[i] =',
     'Restriction can only clear acceleration permissions'),
    ('gyro-permission', CONTINUITY, 'bias_permissions',
     'm_bias_learning_result.bias_update.accelerometer[i] &=',
     'm_bias_learning_result.bias_update.gyroscope[i] &=',
     'Restriction can only clear acceleration permissions'),
    ('direction-equality', CONTINUITY, 'bias_permissions',
     'std::abs(R(2, i)) > m_continuity.parameters().bias_direction_cosine',
     'std::abs(R(2, i)) >= m_continuity.parameters().bias_direction_cosine',
     'Restriction can only clear acceleration permissions'),
    ('direction-row', CONTINUITY, 'bias_permissions',
     'std::abs(R(2, i)) >',
     'std::abs(R(0, i)) >',
     'Restriction can only clear acceleration permissions'),
    ('unknown-rest', CONTINUITY, 'bias_permissions',
     'm_fault || (m_imu_context.land.known && m_imu_context.land.at_rest)',
     'm_fault || m_imu_context.land.at_rest',
     'Fault and known rest preserve permissions'),
]


def run(WORK, NAME, CASE, COMPILER='g++-11', OPTIMIZATION='-O2', OVERLAY=None, SOURCE=None):
    KIND, DEFINES = CASES[CASE]
    if SOURCE is None:
        SOURCE = REPO_DIR / f'tests/esbmc/session_{KIND}_checks.cpp'
    BINARY = compile_witness(
        COMPILER, OPTIMIZATION, KIND, [*DEFINES, '-fno-fast-math', '-ffp-contract=off'],
        WORK, NAME, OVERLAY, SOURCE)
    return invoke([str(BINARY)], WORK / f'{NAME}.run.log', 30)



# Model/oracle mutations must shadow their relative proof includes, not only
# the production include directory used by the source-semantic controls above.
PROOF_MUTATIONS = [
    ('norm-dispatch', 'formal/cpp/esbmc/support.hpp', 'continuity-norm',
     'scalar_math_type::sqrt(squared_norm(vector))', 'scalar_math_type::sqrt(value_type{0})',
     'Continuity norm dispatches'),
    ('norm-result', 'formal/cpp/esbmc/support.hpp', 'continuity-norm',
     'Observer::result(result);\n        return result;', 'Observer::result(result);\n        return value_type{0};',
     'Continuity norm returns'),
    ('translation-reply-field', 'formal/cpp/esbmc/session/continuity_translation.cpp', 'continuity_translation',
     'arbitrary_cells(cells.c14);', 'arbitrary_cells(cells.c13);',
     'Complete independent reply field sequence'),
    ('translation-selector-equality', 'formal/cpp/esbmc/session/continuity_translation.cpp', 'continuity_translation',
     'begin <= index && affected[index]', 'begin < index && affected[index]',
     'Translation observer selects the first affected direction'),
    ('translation-stale-observer', 'formal/cpp/esbmc/session/continuity_translation.cpp', 'translation-witness',
     'expected_covariance = candidate_covariance;', '(void)candidate_covariance;',
     'Translation retains complete previous publications'),
    ('covariance-observer-row', 'formal/cpp/esbmc/session/frame_relation.hpp', 'covariance-witness',
     'row == 0    ? rows.c0', 'row == 0    ? rows.c1',
     'Selected-row witness preserves every arbitrary IEEE coefficient'),
]


def proof_controls(WORK):
    for NAME, HEADER, CASE, BEFORE, AFTER, PROPERTY in PROOF_MUTATIONS:
        ORIGINAL = (REPO_DIR / HEADER).read_text()
        if ORIGINAL.count(BEFORE) != 1:
            raise RuntimeError(f'Nonunique proof-control mutation: {NAME}')
        OVERLAY = WORK / NAME
        shutil.copytree(REPO_DIR / 'formal/cpp/esbmc', OVERLAY / 'formal/cpp/esbmc',
                        ignore=shutil.ignore_patterns('__pycache__'))
        KIND, _ = CASES[CASE]
        RELATIVE_SOURCE = Path(f'tests/esbmc/session_{KIND}_checks.cpp')
        SOURCE = OVERLAY / RELATIVE_SOURCE
        SOURCE.parent.mkdir(parents=True)
        shutil.copy2(REPO_DIR / RELATIVE_SOURCE, SOURCE)
        CONFIG = OVERLAY / 'apps/px4/module'
        CONFIG.mkdir(parents=True)
        for FILE in ('DeploymentProfile.hpp', 'DeploymentConfig.hpp'):
            shutil.copy2(REPO_DIR / 'apps/px4/module' / FILE, CONFIG / FILE)
        (OVERLAY / HEADER).write_text(ORIGINAL.replace(BEFORE, AFTER))
        CODE, TEXT = run(WORK, NAME, CASE, SOURCE=SOURCE)
        if CODE == 0 or PROPERTY not in TEXT:
            raise RuntimeError(f'{NAME} did not reach its intended assertion: {TEXT}')
    print(f'Session feedback proof controls: pass ({len(PROOF_MUTATIONS)} mutations)', flush=True)


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-session-feedback-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        COUNT = 0
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPTIMIZATION in ('-O0', '-O2'):
                for CASE in CASES:
                    NAME = f'{COMPILER}-{OPTIMIZATION[1:]}-{CASE}'
                    CODE, TEXT = run(WORK, NAME, CASE, COMPILER, OPTIMIZATION)
                    if CODE:
                        raise RuntimeError(f'{NAME}: {TEXT}')
                    COUNT += 1
        print(f'Session feedback controls: pass ({COUNT} compiler/profile runs)', flush=True)

        for NAME, HEADER, CASE, BEFORE, AFTER, PROPERTY in MUTATIONS:
            ORIGINAL = (REPO_DIR / HEADER).read_text()
            if ORIGINAL.count(BEFORE) != 1:
                raise RuntimeError(f'Nonunique session feedback mutation: {NAME}')
            OVERLAY = WORK / NAME
            TARGET = OVERLAY / HEADER
            TARGET.parent.mkdir(parents=True)
            TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
            CODE, TEXT = run(WORK, NAME, CASE, OVERLAY=OVERLAY)
            if CODE == 0 or PROPERTY not in TEXT:
                raise RuntimeError(f'{NAME} did not reach its intended assertion: {TEXT}')
            print(f'Session feedback control: detected {NAME}', flush=True)
        print(f'Session feedback semantic controls: pass ({len(MUTATIONS)} mutations)', flush=True)
        proof_controls(WORK)


if __name__ == '__main__':
    main()
