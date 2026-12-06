#!/usr/bin/env python3
"""Native and semantic controls for session faults and configuration boundaries."""

from pathlib import Path
import tempfile

from session_seed_proofs import compile_witness, invoke, REPO_DIR

PREFIX = 'include/formal_eskf/runtime/session/'
MUTATIONS = [
    ('fault-count', 'ins_session_steps.hpp', 'control', [],
     '        ++m_statistics.errors;\n        ++m_fault_count;\n        m_failure_operation = m_operation;',
     '        ++m_statistics.errors;\n        m_failure_operation = m_operation;', 'A second status latches only a new failure'),
    ('fault-latch', 'ins_session_steps.hpp', 'control', [],
     '    if (!m_fault)\n    {\n        ++m_statistics.errors;',
     '    if (true)\n    {\n        ++m_statistics.errors;', 'A second status latches only a new failure'),
    ('fault-provenance', 'ins_session_steps.hpp', 'control', [],
     '        m_failure_status = status;', '        m_failure_status = status_type::success;',
     'A second status latches only a new failure'),
    ('timing-status', 'ins_session_steps.hpp', 'control', [],
     '        m_failure_status = status_type::out_of_range;', '        m_failure_status = status_type::domain_error;',
     'A first timing fault records'),
    ('freshness-boundary', 'ins_session_steps.hpp', 'control', [],
     'sample <= m_time_us && m_time_us - sample <= max_age',
     'sample <= m_time_us && m_time_us - sample < max_age', 'Freshness excludes zero/future'),
    ('gravity-freeze', 'ins_session_configuration.hpp', 'control', [],
     '    if (m_time_us != 0 || m_fault)\n    {\n        return reject_configuration("gravity setting',
     '    if (m_fault)\n    {\n        return reject_configuration("gravity setting',
     'Gravity configuration is copied only'),
    ('gravity-copy', 'ins_session_configuration.hpp', 'control', [],
     '    m_gravity_enabled = enabled;', '    m_gravity_enabled = !enabled;',
     'Gravity configuration is copied only'),
    ('declination-bound', 'ins_session_configuration.hpp', 'control', [],
     'std::abs(settings.saved_declination) > math_type::pi()',
     'std::abs(settings.saved_declination) >= math_type::pi()', 'Magnetic configuration requires finite inclusive'),
    ('position-copy', 'ins_session_configuration.hpp', 'control', [],
     '    m_sensor_positions = positions;', '    m_sensor_positions = positions;\n    m_sensor_positions.gnss_b(2) = 0;',
     'Installation configuration copies all six'),
    ('gnss-change', 'ins_session_configuration.hpp', 'control', [],
     '    if (controls == gnss_controls())', '    if (false)',
     'Configuration records only accepted changes'),
    ('gnss-epoch', 'ins_session_configuration.hpp', 'control', [],
     '    m_configuration.controls_after_fusion_us = m_completed_fusion_us;',
     '    m_configuration.controls_after_fusion_us = m_time_us;',
     'Configuration records only accepted changes'),
    ('gnss-checks', 'ins_session_configuration.hpp', 'control', [],
     '    m_gnss.quality_parameters.enabled_checks = controls.checks;',
     '    (void)controls.checks;', 'Live GNSS controls copy every fusion/check bit'),
    ('gnss-phase', 'ins_session.hpp', 'control', [],
     'return m_parameters_valid && !m_fault && m_phase == Phase::idle;',
     'return m_parameters_valid && !m_fault;', 'GNSS control readiness uses'),
    ('timing-preflight', 'ins_session_configuration.hpp', 'timing', ['-DFORMAL_ESKF_TEST_TIMING_PRODUCER=0'],
     '    if (!m_output.can_configure(timing))', '    if (false)',
     'Timing preflight visits each actual participant'),
    ('fusion-begin-guard', 'ins_session_steps.hpp', 'control', [],
     '    if (m_fault || !check_timing(m_phase == Phase::idle))', '    if (m_fault)',
     'Rejected fusion begin cannot inquire delayed IMU history'),
    ('fusion-completion-guard', 'ins_session_steps.hpp', 'control', [],
     '    if (!check_timing(m_phase == Phase::magnetic_model || m_phase == Phase::fusion_completion))',
     '    if (false)', 'Rejected fusion completion cannot enter magnetic processing'),

    ('imu-commit', 'history/imu_history.hpp', 'timing', ['-DFORMAL_ESKF_TEST_TIMING_PRODUCER=1'],
     '    m_configuration = candidate;\n    m_timing = timing;',
     '    return false;\n    m_configuration = candidate;\n    m_timing = timing;',
     'Successful IMU preflight guarantees'),
    ('observation-commit', 'history/observation_history.hpp', 'timing', ['-DFORMAL_ESKF_TEST_TIMING_PRODUCER=1'],
     '    m_configuration = candidate;\n    m_configured = true;',
     '    return false;\n    m_configuration = candidate;\n    m_configured = true;',
     'Successful observation preflight guarantees'),
    ('output-commit', 'session/output_predictor.hpp', 'timing', ['-DFORMAL_ESKF_TEST_TIMING_PRODUCER=1'],
     '    m_configuration = candidate;\n    return true;',
     '    m_configuration = candidate;\n    return false;', 'Successful output preflight guarantees'),
    ('height-commit', 'sensors/height/height_aiding.hpp', 'timing', ['-DFORMAL_ESKF_TEST_TIMING_PRODUCER=1'],
     '    m_parameters.barometer_warmup_samples = count;\n    return true;',
     '    m_parameters.barometer_warmup_samples = count;\n    return false;', 'Successful height preflight guarantees'),
    ('cold-epoch', 'ins_session_configuration.hpp', 'timing', ['-DFORMAL_ESKF_TEST_TIMING_PRODUCER=2'],
     '    // Preflight every owner before replacing any configuration.',
     '    m_seed_time_us = 0;\n    // Preflight every owner before replacing any configuration.',
     'Actual timing configuration preserves every declared startup premise'),
    ('cold-context', 'history/observation_history.hpp', 'timing', ['-DFORMAL_ESKF_TEST_TIMING_PRODUCER=2'],
     '    m_configuration = candidate;\n    m_configured = true;',
     '    m_configuration = candidate;\n    m_configured = true;\n    m_context.m_count = 0;',
     'Actual timing configuration preserves every declared startup premise'),
    ('cold-imu', 'history/imu_history.hpp', 'timing', ['-DFORMAL_ESKF_TEST_TIMING_PRODUCER=2'],
     '    m_configuration = candidate;\n    m_timing = timing;',
     '    m_configuration = candidate;\n    m_timing = timing;\n    m_previous.time_us = 1;',
     'Actual timing configuration preserves every declared startup premise'),
    ('cold-output', 'session/output_predictor.hpp', 'timing', ['-DFORMAL_ESKF_TEST_TIMING_PRODUCER=2'],
     '    m_configuration = candidate;\n    return true;',
     '    m_configuration = candidate;\n    m_current.time_us = 1;\n    return true;',
     'Actual timing configuration preserves every declared startup premise'),
]


# Each real setter is observed on accepted and rejected paths. The writes below
# deliberately violate a retained field, independently of the requested setting.
for NAME, GUARD, WRITE, PROPERTY in (
    ('configuration-position-frame', '    m_gravity_enabled = enabled;',
     'm_state.p_n(0) = 0.;', 'Session configuration preserves every nominal-state'),
    ('configuration-zero-frame', '    m_gravity_enabled = enabled;',
     'm_state.v_n(2) = 0.;', 'Session configuration preserves every nominal-state'),
    ('configuration-nan-frame', '    m_gravity_enabled = enabled;',
     'm_covariance(0, 14) = 0.;', 'Session configuration preserves every nominal-state'),
    ('configuration-covariance-frame', '    m_sensor_positions = positions;',
     'm_covariance(14, 14) = 0.;', 'Session configuration preserves every nominal-state'),
    ('configuration-rejected-frame', '    if (m_time_us != 0 || m_fault)\n    {\n        return reject_configuration("gravity setting',
     'if (m_time_us != 0 || m_fault) { m_state.b_g(2) = 0.; }',
     'Session configuration preserves every nominal-state'),
    ('configuration-estimator-frame', '    m_magnetic_settings = settings;',
     'm_parameters.gravity_n(1) = 0.;', 'Session configuration preserves estimator, deployment'),
    ('configuration-settings-frame', '    m_magnetic_settings = settings;',
     'm_settings.origin.maximum_speed_m_s = 0.;', 'Session configuration preserves estimator, deployment'),
    ('configuration-timing-frame', '    m_sensor_positions = positions;',
     'm_imu_timing.maximum_lag_us = 0;', 'Session configuration preserves estimator, deployment'),
    ('configuration-quality-limit', '    m_gnss.quality_parameters.enabled_checks = controls.checks;',
     'm_gnss.quality_parameters.maximum_pdop = 0.;', 'Session configuration preserves all GNSS quality limits'),
    ('configuration-quality-time', '    m_gnss.quality_parameters.enabled_checks = controls.checks;',
     'm_gnss.quality_parameters.minimum_health_time_us = 0;', 'Session configuration preserves all GNSS quality limits'),
    ('configuration-heading-frame', '    m_gravity_enabled = enabled;',
     'm_heading_aligned = false;', 'Session configuration preserves all scalar protocol fields'),
    ('configuration-phase-epoch', '    m_gnss.quality_parameters.enabled_checks = controls.checks;',
     'm_frame_epoch = 0;', 'Session configuration preserves all scalar protocol fields'),
    ('configuration-failure-status', '    m_magnetic_settings = settings;',
     'm_failure_status = status_type::success;', 'Session configuration preserves all scalar protocol fields'),
    ('configuration-statistics-frame', '    m_sensor_positions = positions;',
     'm_statistics.retired_observations = 0;', 'Session configuration preserves all scalar protocol fields'),
):
    MUTATIONS.append((NAME, 'ins_session_configuration.hpp', 'control', [], GUARD,
                      '    ' + WRITE + '\n' + GUARD, PROPERTY))


# Independent timing-domain and complete-output checks bind the actual helper.
for NAME, BEFORE, AFTER, PROPERTY in (
    ('timing-endpoint', 'static_cast<std::size_t>(intervals) + 1',
     'static_cast<std::size_t>(intervals)', 'Timing configuration publishes every derived field'),
    ('timing-capacity-equality', 'intervals >= capacity', 'intervals > capacity',
     'Timing configuration admits exactly'),
    ('timing-ceiling', '(candidate.minimum_lag_us % timing.minimum_period_us != 0)', '0',
     'Timing configuration admits exactly'),
    ('timing-half-period', 'latest_arrival + timing.maximum_period_us / 2', 'latest_arrival',
     'Timing configuration admits exactly'),
    ('timing-arrival-equality', 'candidate.minimum_lag_us < latest_arrival',
     'candidate.minimum_lag_us <= latest_arrival', 'Timing configuration admits exactly'),
    ('timing-retention', 'intervals * timing.maximum_period_us > timing.maximum_lag_us', 'false',
     'Timing configuration admits exactly'),
    ('timing-unit', 'static_cast<std::uint64_t>(parameters.gnss_delay_ms) * 1000',
     'static_cast<std::uint64_t>(parameters.gnss_delay_ms) * 100',
     'Timing configuration publishes every derived field'),
    ('timing-failure-frame', '    if (!valid_imu_timing(timing) || capacity < 2 ||',
     '    output.imu_length = 0;\n    if (!valid_imu_timing(timing) || capacity < 2 ||',
     'Rejected timing configuration preserves the complete output'),
):
    MUTATIONS.append((NAME, 'history/timing.hpp', 'timing_formulas', [], BEFORE, AFTER, PROPERTY))


for NAME, BEFORE, AFTER, PROPERTY in (
    ('warmup-rounding', '(3 * delay + period) / (2 * period)',
     '(3 * delay + period - 1) / (2 * period)', 'Height warmup computes'),
    ('warmup-minimum', 'std::max<std::uint64_t>(2, (delay + period - 1) / period)',
     'std::max<std::uint64_t>(1, (delay + period - 1) / period)', 'Height warmup computes'),
    ('warmup-cap', 'std::min(imu_count, observation_count)', 'std::max(imu_count, observation_count)',
     'Height warmup computes'),
    ('warmup-reserved-count', 'count >= std::numeric_limits<unsigned>::max() - 1U',
     'count > std::numeric_limits<unsigned>::max() - 1U', 'Height warmup computes'),
    ('warmup-zero', 'count == 0 || count >=', 'count >=', 'Height warmup computes'),
    ('height-timing-started', '    if (m_started != 0 || !warmup_count(timing, count))',
     '    if (!warmup_count(timing, count))', 'Height timing accepts exactly'),
    ('height-timing-failure', '    if (m_started != 0 || !warmup_count(timing, count))',
     '    m_parameters.barometer_warmup_samples = 0;\n    if (m_started != 0 || !warmup_count(timing, count))',
     'Height timing changes only'),
    ('height-timing-bias-frame', '    m_parameters.barometer_warmup_samples = count;',
     '    m_parameters.barometer_warmup_samples = count;\n    m_sessions[1].bias.variance = 0;',
     'Height timing changes only'),
):
    MUTATIONS.append((NAME, 'sensors/height/height_aiding.hpp', 'height_timing', [], BEFORE, AFTER, PROPERTY))


for NAME, BEFORE, AFTER in (
    ('observation-source-reserved',
     'GnssCapacity >= (retention_us + m_timing.gnss_spacing_us - 1) / m_timing.gnss_spacing_us + 2',
     'GnssCapacity >= (retention_us + m_timing.gnss_spacing_us - 1) / m_timing.gnss_spacing_us + 1'),
    ('observation-source-equality', 'return GnssCapacity >=', 'return GnssCapacity >'),
    ('observation-context-reserved', 'ContextCapacity - 1 >=', 'ContextCapacity >='),
    ('observation-context-period',
     '(context_retention_us + m_timing.imu.minimum_period_us - 1) / m_timing.imu.minimum_period_us',
     '(context_retention_us + m_filter_timing.minimum_period_us - 1) / m_filter_timing.minimum_period_us'),
    ('observation-weights',
     'm_timing.interval_history_weight + m_timing.interval_sample_weight != 1.', 'false'),
    ('observation-retention-widening',
     'std::uint64_t const retention_us = static_cast<std::uint64_t>(m_filter_timing.maximum_lag_us) +',
     'std::uint64_t const retention_us = m_filter_timing.maximum_lag_us +'),
    ('observation-filter-lag',
     'std::uint64_t const retention_us = static_cast<std::uint64_t>(m_filter_timing.maximum_lag_us) +',
     'std::uint64_t const retention_us = static_cast<std::uint64_t>(m_timing.imu.maximum_lag_us) +'),
    ('observation-source-spacing',
     'GnssCapacity >= (retention_us + m_timing.gnss_spacing_us - 1) / m_timing.gnss_spacing_us + 2',
     'GnssCapacity >= (retention_us + m_timing.magnetic_spacing_us - 1) / m_timing.magnetic_spacing_us + 2'),
):
    MUTATIONS.append((NAME, 'history/observation_history.hpp', 'observation_timing', [], BEFORE, AFTER,
                      'Observation timing accepts exactly'))


for NAME, BEFORE, AFTER, PROPERTY in (
    ('observation-configure-seed', 'if (m_seed_time_us != 0 || !valid_timing() ||',
     'if (!valid_timing() ||', 'Observation configure admits exactly'),
    ('observation-configure-filter',
     '!configure_timing(parameters, m_filter_timing, imu_capacity, candidate)',
     '!configure_timing(parameters, m_timing.imu, imu_capacity, candidate)',
     'Observation configure admits exactly'),
    ('observation-configure-copy', '    m_configuration = candidate;\n    m_configured = true;',
     '    m_configured = true;', 'Observation configure publishes the complete'),
    ('observation-configure-flag', '    m_configuration = candidate;\n    m_configured = true;',
     '    m_configuration = candidate;', 'Observation configure publishes the complete'),
    ('observation-configure-rejection', '    if (m_seed_time_us != 0 || !valid_timing() ||',
     '    m_configured = false;\n    if (m_seed_time_us != 0 || !valid_timing() ||',
     'Rejected observation configure preserves'),
    ('observation-configure-identity', '    m_configuration = candidate;\n    m_configured = true;',
     '    m_configuration = candidate;\n    m_configured = true;\n    m_gnss_time.source.logical_stream_id = 0;',
     'Observation configure retains all profiles'),
    ('observation-configure-gnss', '    m_configuration = candidate;\n    m_configured = true;',
     '    m_configuration = candidate;\n    m_configured = true;\n    m_gnss.m_samples[GnssCapacity - 1].sample.velocity_n(2) = 0.;',
     'Observation configure retains every typed field'),
    ('observation-configure-magnetic', '    m_configuration = candidate;\n    m_configured = true;',
     '    m_configuration = candidate;\n    m_configured = true;\n    m_magnetic.m_samples[MagneticCapacity - 1].sample.field_b(1) = 0.;',
     'Observation configure retains every typed field'),
    ('observation-configure-barometer', '    m_configuration = candidate;\n    m_configured = true;',
     '    m_configuration = candidate;\n    m_configured = true;\n    m_barometer.m_samples[BarometerCapacity - 1].sample.altitude_m = 0.;',
     'Observation configure retains every typed field'),
    ('observation-configure-context', '    m_configuration = candidate;\n    m_configured = true;',
     '    m_configuration = candidate;\n    m_configured = true;\n    m_context.m_samples[ContextCapacity - 1].fixed_wing = false;',
     'Observation configure retains every typed field'),
    ('observation-configure-cursor', '    m_configuration = candidate;\n    m_configured = true;',
     '    m_configuration = candidate;\n    m_configured = true;\n    m_context.m_count = 0;',
     'Observation configure retains every ring cursor'),
):
    DEFINES = ['-DFORMAL_ESKF_PROOF_OBSERVATION_FRAME=1'] if PROPERTY.startswith('Observation configure retains') else ['-DFORMAL_ESKF_PROOF_OBSERVATION_FRAME=0']
    MUTATIONS.append((NAME, 'history/observation_history.hpp', 'observation_configuration', DEFINES, BEFORE, AFTER, PROPERTY))


IMU_PUBLISH = '    m_configuration = candidate;\n    m_timing = timing;'
IMU_GUARD = '    if (m_previous.time_us != 0 || m_fault != Fault::none ||\n        !configure_timing'
for NAME, BEFORE, AFTER, PROPERTY in (
    ('imu-configure-fault', IMU_GUARD,
     '    if (m_previous.time_us != 0 ||\n        !configure_timing', 'IMU configure admits exactly'),
    ('imu-configure-started', IMU_GUARD,
     '    if (m_fault != Fault::none ||\n        !configure_timing', 'IMU configure admits exactly'),
    ('imu-configure-copy', IMU_PUBLISH,
     '    m_timing = timing;', 'IMU configure publishes all timing fields'),
    ('imu-configure-timing', IMU_PUBLISH,
     IMU_PUBLISH + '\n    m_timing.maximum_age_us = timing.minimum_period_us;',
     'IMU configure publishes all timing fields'),
    ('imu-configure-rejection', IMU_GUARD,
     '    m_timing.maximum_age_us = 0;\n' + IMU_GUARD, 'Rejected IMU configure preserves'),
    ('imu-configure-length', IMU_PUBLISH,
     IMU_PUBLISH + '\n    ++m_samples.m_length;', 'IMU configure publishes all timing fields'),
    ('imu-configure-field', IMU_PUBLISH,
     IMU_PUBLISH + '\n    m_configuration.minimum_lag_us = 0;', 'IMU configure publishes all timing fields'),
):
    MUTATIONS.append((NAME, 'history/imu_history.hpp', 'imu_configuration', [], BEFORE, AFTER, PROPERTY))


OUTPUT_CONFIGURATION = 'bool OutputPredictor<Linalg, Capacity, Integrated>::configure(TimingParameters const & parameters)\n{'
OUTPUT_GUARD = '    if (m_current.time_us != 0 || m_fault != Fault::none || !valid_parameters() ||'
OUTPUT_PUBLISH = '    m_configuration = candidate;\n    return true;'
for NAME, BEFORE, AFTER, PROPERTY in (
    ('output-parameter-positive', 'return value > 0. && value <= std::numeric_limits<value_type>::max() &&\n               static_cast<value_type>(value) > value_type{0};',
     'return value >= 0. && value <= std::numeric_limits<value_type>::max();',
     'Output parameters admit exactly'),
    ('output-parameter-finite', 'value <= std::numeric_limits<value_type>::max()', 'true',
     'Output parameters admit exactly'),
    ('output-parameter-gain', 'nonnegative(m_parameters.attitude_tracking_gain)', 'true',
     'Output parameters admit exactly'),
    ('output-parameter-period', 'm_parameters.minimum_interval_s <= m_parameters.nominal_interval_s', 'true',
     'Output parameters admit exactly'),
    ('output-parameter-weight', 'm_parameters.interval_history_weight + m_parameters.interval_sample_weight == 1.', 'true',
     'Output parameters admit exactly'),
    ('output-parameter-timing', 'valid_imu_timing(m_parameters.timing) &&', 'true &&',
     'Output parameters admit exactly'),
    ('output-configure-cancel', OUTPUT_CONFIGURATION + '\n    m_rebase.prepared = false;',
     OUTPUT_CONFIGURATION, 'Every output configure attempt cancels'),
    ('output-configure-started', OUTPUT_GUARD,
     '    if (m_fault != Fault::none || !valid_parameters() ||', 'Output configure admits exactly'),
    ('output-configure-fault', OUTPUT_GUARD,
     '    if (m_current.time_us != 0 || !valid_parameters() ||', 'Output configure admits exactly'),
    ('output-configure-validation', OUTPUT_GUARD,
     '    if (m_current.time_us != 0 || m_fault != Fault::none ||', 'Output configure admits exactly'),
    ('output-configure-retention',
     '!configure_timing(parameters, m_retention, Capacity, candidate) || !m_history.allocate',
     '!configure_timing(parameters, m_parameters.timing, Capacity, candidate) || !m_history.allocate',
     'Output configure admits exactly'),
    ('output-configure-copy', OUTPUT_PUBLISH, '    return true;', 'Output configure publishes every'),
    ('output-configure-rejection', OUTPUT_GUARD, '    m_configuration.gnss_delay_us = 0;\n' + OUTPUT_GUARD,
     'Rejected output configure retains'),
    ('output-configure-length', OUTPUT_PUBLISH,
     '    ++m_history.m_length;\n' + OUTPUT_PUBLISH, 'Output configure publishes every'),
):
    MUTATIONS.append((NAME, 'output_predictor.hpp', 'output_configuration', [], BEFORE, AFTER, PROPERTY))


for NAME, WRITE in (
    ('imu-frame-input', 'm_previous.delta_velocity_b(2) = 0.;'),
    ('imu-frame-source', 'm_previous.source.accelerometer_calibration = 0;'),
    ('imu-frame-clipping', 'm_previous.accelerometer_clipping_available = true;'),
    ('imu-frame-fusion', 'm_fusion_time_us = 0;'),
):
    MUTATIONS.append((NAME, 'history/imu_history.hpp', 'imu_configuration',
                      ['-DFORMAL_ESKF_PROOF_CONFIGURATION_FRAME=1'], IMU_PUBLISH,
                      IMU_PUBLISH + '\n    ' + WRITE, 'IMU configuration retains the complete'))
MUTATIONS.append(('imu-frame-fault', 'history/imu_history.hpp', 'imu_configuration',
                  ['-DFORMAL_ESKF_PROOF_CONFIGURATION_FRAME=1'], IMU_GUARD,
                  '    m_fault = Fault::none;\n' + IMU_GUARD, 'IMU configuration retains the complete'))
for MODE, CONDITION in (('changed', ' == 0'), ('unchanged', ' != 0')):
    MUTATIONS.append(('imu-frame-' + MODE, 'history/imu_history.hpp', 'imu_configuration',
                      ['-DFORMAL_ESKF_PROOF_CONFIGURATION_FRAME=1'], IMU_PUBLISH,
                      IMU_PUBLISH.replace('    m_configuration = candidate;',
                                          '    if (m_samples.m_count' + CONDITION + ') { ++m_samples.m_write; }\n    m_configuration = candidate;'),
                      ('Changed ' if MODE == 'changed' else 'Rejected or unchanged ') + 'IMU allocation'))



for NAME, WRITE in (
    ('output-frame-parameters', 'm_parameters.gravity_m_s2 = 0.;'),
    ('output-frame-retention', 'm_retention.maximum_age_us = 0;'),
    ('output-frame-current', 'm_current.p_n(2) = 0.;'),
    ('output-frame-attitude', 'm_current.q_nb = quaternion_type::identity();'),
    ('output-frame-bias', 'm_gyro_bias(1) = 0.;'),
    ('output-frame-tracking', 'm_velocity_error_sum(2) = 0.;'),
    ('output-frame-error', 'm_error.attitude_b(1) = 0.;'),
    ('output-frame-rebase', 'm_rebase.current.time_us = 0;'),
    ('output-frame-fusion', 'm_fusion_time_us = 0;'),
    ('output-frame-workspace', 'm_staged[63].p_n(2) = 0.;'),
):
    PROPERTY = 'Output configuration retains every physical' if NAME.endswith('workspace') else 'Output configuration retains parameters, output'
    MUTATIONS.append((NAME, 'output_predictor.hpp', 'output_configuration',
                      ['-DFORMAL_ESKF_PROOF_CONFIGURATION_FRAME=1'], OUTPUT_PUBLISH,
                      OUTPUT_PUBLISH.replace('    return true;', '    ' + WRITE + '\n    return true;'), PROPERTY))
for MODE, CONDITION in (('changed', ' == 0'), ('unchanged', ' != 0')):
    MUTATIONS.append(('output-frame-' + MODE, 'output_predictor.hpp', 'output_configuration',
                      ['-DFORMAL_ESKF_PROOF_CONFIGURATION_FRAME=1'], OUTPUT_PUBLISH,
                      OUTPUT_PUBLISH.replace('    m_configuration = candidate;',
                                          '    if (m_history.m_count' + CONDITION + ') { ++m_history.m_write; }\n    m_configuration = candidate;'),
                      ('Changed ' if MODE == 'changed' else 'Rejected or unchanged ') + 'output allocation'))


RESET_FILL = '    m_samples.fill(Sample{});'
RESET_METADATA = RESET_FILL + '\n    m_oldest = 0;\n    m_write = 0;\n    m_count = 0;'
for NAME, BEFORE, AFTER, PROPERTY in (
    ('reset-storage', RESET_FILL, '    (void)m_samples;', 'Typed reset initializes every field'),
    ('reset-last-slot', RESET_FILL,
     '    for (std::size_t slot = 0; slot + 1 < Capacity; ++slot) { m_samples[slot] = Sample{}; }',
     'Typed reset initializes every field'),
    ('reset-length', RESET_METADATA, RESET_METADATA + '\n    m_length = 0;',
     'Typed reset retains length'),
    ('reset-oldest', RESET_METADATA, RESET_METADATA.replace('m_oldest = 0', 'm_oldest = 1'),
     'Typed reset retains length'),
    ('reset-write', RESET_METADATA, RESET_METADATA.replace('m_write = 0', 'm_write = 1'),
     'Typed reset retains length'),
    ('reset-count', RESET_METADATA, RESET_METADATA.replace('m_count = 0', 'm_count = 1'),
     'Typed reset retains length'),
    ('reset-output-epoch', RESET_FILL,
     RESET_FILL + '\n    if constexpr (requires { m_samples[0].angular_period_us; }) { m_samples[Capacity - 1].angular_period_us = 1; }',
     'Typed reset initializes every field'),
    ('reset-signed-zero', RESET_FILL,
     RESET_FILL + '\n    if constexpr (requires { m_samples[0].held_rate; }) { m_samples[Capacity - 1].held_rate.angular_rate_b(2) = -0.; }',
     'Typed reset initializes every field'),
):
    MUTATIONS.append((NAME, 'history/ring_buffer.hpp', 'configuration_storage', [], BEFORE, AFTER, PROPERTY))
for NAME, BEFORE, AFTER in (
    ('reset-imu-clipping', 'bool accelerometer_clipping_available = true;',
     'bool accelerometer_clipping_available = false;'),
    ('reset-imu-source', 'std::uint8_t gyroscope_calibration{};',
     'std::uint8_t gyroscope_calibration{1};'),
):
    MUTATIONS.append((NAME, 'history/imu_input.hpp', 'configuration_storage', [], BEFORE, AFTER,
                      'Typed reset initializes every field'))


# The clear-only array boundary rejects individual access rather than pretending
# to model it. The other mutations discriminate wrong whole-array effects.
for KIND in ('imu_configuration', 'output_configuration'):
    OWNER = 'IMU' if KIND.startswith('imu') else 'Output'
    for NAME, BEFORE, AFTER, PROPERTY in (
        ('missing-fill', RESET_FILL, '    (void)m_samples;', OWNER + ' configuration fills'),
        ('repeated-fill', RESET_FILL, RESET_FILL + '\n' + RESET_FILL, OWNER + ' configuration fills'),
        ('wrong-fill', RESET_FILL,
         '    Sample value{}; value.time_us = 1; m_samples.fill(value);', OWNER + ' whole-array fill'),
        ('same-length-fill', '    if (length != m_length)', '    if (true)', OWNER + ' configuration fills'),
        ('individual-write', RESET_FILL, RESET_FILL + '\n    m_samples[Capacity - 1].time_us = 1;',
         'Configuration must not inspect or mutate individual payload cells'),
        ('individual-read', RESET_FILL,
         RESET_FILL + '\n    (void)static_cast<decltype(m_samples) const &>(m_samples)[0].time_us;',
         'Configuration must not inspect or mutate individual payload cells'),
    ):
        MUTATIONS.append((KIND + '-' + NAME, 'history/ring_buffer.hpp', KIND,
                          ['-DFORMAL_ESKF_PROOF_HISTORY_FRAME=1'], BEFORE, AFTER, PROPERTY))
for KIND, HEADER, GUARD, RING in (
    ('imu_configuration', 'history/imu_history.hpp', IMU_GUARD, 'm_samples'),
    ('output_configuration', 'output_predictor.hpp', OUTPUT_GUARD, 'm_history'),
):
    MUTATIONS.append((KIND + '-premature-clear', HEADER, KIND, ['-DFORMAL_ESKF_PROOF_HISTORY_FRAME=1'],
                      GUARD, '    ' + RING + '.reset();\n' + GUARD,
                      ('IMU' if KIND.startswith('imu') else 'Output') + ' configuration fills'))



# Actual storage witnesses and the no-access operation observer must both reject
# corrupting calls. Observer cases deliberately fail at the access itself.
for NAME, WRITE, PROPERTY, ACCESS in (
    ('settings-imu-cursor', 'm_imu_history.m_samples.m_oldest = 0;',
     'Session settings preserve complete IMU history metadata', False),
    ('settings-imu-prior', 'm_imu_history.m_previous.source.gyroscope_id = 0;',
     'Session settings preserve complete IMU history metadata', False),
    ('settings-imu-clipping', 'm_imu_history.m_samples.m_samples[63].sample.accelerometer_clipping_available = true;',
     'Session settings preserve every typed field in all physical IMU', True),
    ('settings-imu-tail-zero', 'm_imu_history.m_samples.m_samples[63].sample.delta_velocity_b(2) = 0.;',
     'Session settings preserve every typed field in all physical IMU', True),
    ('settings-output-rebase', 'm_output.m_rebase.prepared = false;',
     'Session settings preserve complete output metadata', False),
    ('settings-output-tracking', 'm_output.m_velocity_error_sum(1) = 0.;',
     'Session settings preserve complete output metadata', False),
    ('settings-output-tail', 'm_output.m_history.m_samples[63].p_n(2) = 0.;',
     'Session settings preserve all physical output history slots', True),
    ('settings-workspace-tail', 'm_output.m_staged[63].p_n(0) = 0.;',
     'Session settings preserve all physical output workspace slots', False),
    ('settings-observation-source', 'm_observations.m_gnss_time.source.logical_stream_id = 0;',
     'Session settings preserve complete observation timing', False),
    ('settings-observation-time', 'm_observations.m_barometer_push_time_us = 0;',
     'Session settings preserve complete observation timing', False),
    ('settings-gnss-tail', 'm_observations.m_gnss.m_samples[15].sample.spoofed = false;',
     'Session settings preserve all physical GNSS', True),
    ('settings-magnetic-tail', 'm_observations.m_magnetic.m_samples[63].sample.field_b(1) = 0.;',
     'Session settings preserve all physical GNSS', True),
    ('settings-barometer-tail', 'm_observations.m_barometer.m_samples[127].sample.altitude_m = 0.;',
     'Session settings preserve all physical GNSS', True),
    ('settings-context-tail', 'm_observations.m_context.m_samples[127].in_ground_effect = false;',
     'Session settings preserve all physical GNSS', True),
):
    GUARD = '    m_gravity_enabled = enabled;'
    for MODE in (0, 1):
        EXPECTED = ('Configuration must not inspect or mutate individual payload cells'
                    if MODE and ACCESS else PROPERTY)
        MUTATIONS.append((NAME + f'-array{MODE}', 'ins_session_configuration.hpp', 'settings_history',
                          [f'-DFORMAL_ESKF_PROOF_SETTINGS_ARRAY={MODE}'], GUARD,
                          GUARD + '\n    ' + WRITE, EXPECTED))

for NAME, RING in (('imu', 'm_imu_history.m_samples'), ('output', 'm_output.m_history'),
                   ('gnss', 'm_observations.m_gnss'), ('magnetic', 'm_observations.m_magnetic'),
                   ('barometer', 'm_observations.m_barometer'), ('context', 'm_observations.m_context')):
    GUARD = '    m_gravity_enabled = enabled;'
    MUTATIONS.append(('settings-fill-' + NAME, 'ins_session_configuration.hpp', 'settings_history',
                      ['-DFORMAL_ESKF_PROOF_SETTINGS_ARRAY=1'], GUARD,
                      GUARD + '\n    ' + RING + '.m_samples.fill({});', 'Session settings never fill'))


for NAME, READ in (
    ('mutable-read', 'auto value = m_imu_history.m_samples.m_samples[0].time_us; (void)value;'),
    ('const-read', 'auto const & ring = m_observations.m_context; auto value = ring.m_samples[0].land_known; (void)value;'),
):
    GUARD = '    m_gravity_enabled = enabled;'
    MUTATIONS.append(('settings-' + NAME, 'ins_session_configuration.hpp', 'settings_history',
                      ['-DFORMAL_ESKF_PROOF_SETTINGS_ARRAY=1'], GUARD,
                      GUARD + '\n    ' + READ, 'Configuration must not inspect or mutate individual payload cells'))


# Perturb each nested owner independently; use the corresponding full-frame oracle.
for NAME, GROUP, WRITE in (
    ('settings-owner-startup', 'navigation', 'm_startup.m_ready = false;'),
    ('settings-owner-continuity', 'navigation', 'm_continuity.m_state.velocity_limits = 0;'),
    ('settings-owner-origin', 'navigation', 'm_origin.height_ellipsoid_m = 0.;'),
    ('settings-owner-navigation-frame', 'navigation', 'm_navigation_frame.m_candidate.covariance(14, 14) = 0.;'),
    ('settings-owner-height-datum', 'navigation', 'm_height_datum.m_time_us = 0;'),
    ('settings-owner-origin-control', 'navigation', 'm_origin_control.output_axes(2, 1) = 0.;'),
    ('settings-owner-tilt-alignment', 'inertial', 'm_tilt_alignment.m_variance = 0.;'),
    ('settings-owner-gravity', 'inertial', 'm_gravity.sampler.m_delta_velocity(2) = 0.;'),
    ('settings-owner-bias-learning', 'inertial', 'm_bias_learning.m_angular_rate_peak = 0.;'),
    ('settings-owner-accelerometer-stability', 'inertial', 'm_accelerometer_stability.m_state.anchor(2) = 0.;'),
    ('settings-owner-gyroscope-stability', 'inertial', 'm_gyroscope_stability.m_state.anchor(2) = 0.;'),
    ('settings-owner-zero-velocity', 'inertial', 'm_zero_velocity.m_previous_rest = false;'),
    ('settings-owner-bias-learning-result', 'inertial', 'm_bias_learning_result.bias_update.gyroscope[2] = false;'),
    ('settings-owner-vertical-health', 'inertial', 'm_vertical_health.m_state.last_update_time_us = 0;'),
    ('settings-owner-imu-context', 'aiding', 'm_imu_context.time_us = 0;'),
    ('settings-owner-barometer', 'aiding', 'm_barometer.sample.altitude_m = 0.;'),
    ('settings-owner-height-aiding', 'aiding', 'm_height_aiding.m_sessions[1].bias.value = 0.;'),
    ('settings-owner-barometric', 'aiding', 'm_barometric.m_maximum_altitude_m = 0.;'),
    ('settings-owner-ground-effect', 'aiding', 'm_ground_effect.m_history.m_samples[0].time_us = 0;'),
    ('settings-owner-magnetic', 'aiding', 'm_magnetic.corrections = 0;'),
    ('settings-owner-magnetic-model', 'aiding', 'm_magnetic_model.m_lookup_count = 0;'),
    ('settings-owner-gnss', 'aiding', 'm_gnss.velocity_test_ratios(2) = 0.;'),
    ('settings-owner-resets', 'diagnostics', 'm_resets.odometry_count = 0;'),
    ('settings-owner-innovations', 'diagnostics', 'm_innovations.clear_height = false;'),
    ('settings-owner-context', 'diagnostics', 'm_context.land.time_us = 0;'),
    ('settings-owner-model-request', 'diagnostics', 'm_model_request.origin_longitude_deg = 0.;'),
    ('settings-owner-diagnostic-imu-source', 'diagnostics', 'm_diagnostic_imu_source.gyroscope_calibration = 0;'),
    ('settings-owner-gravity-source', 'diagnostics', 'm_gravity_source.gyroscope_calibration = 0;'),
    ('settings-owner-reports-tail', 'diagnostics', 'm_reports[5].counts.reset_failures = 0;'),
    ('settings-owner-admissions-tail', 'diagnostics', 'm_admissions[2].overflow = false;'),
    ('settings-owner-gnss-quality-epoch', 'diagnostics', 'm_gnss_quality_epoch.calibration_count = 0;'),
    ('settings-owner-magnetic-quality-epoch', 'diagnostics', 'm_magnetic_quality_epoch.calibration_count = 0;'),
    ('settings-owner-diagnostic-magnetic-quality', 'diagnostics', 'm_diagnostic_magnetic_quality.heading_error = 0.;'),
    ('settings-owner-diagnostic-gnss-quality', 'diagnostics', 'm_diagnostic_gnss_quality.last_pass_us = 0;'),
    ('settings-owner-gnss-quality-motion', 'diagnostics', 'm_gnss_quality_motion.in_air = false;'),
    ('settings-owner-gravity-conditions', 'diagnostics', 'm_gravity_conditions.sample_eligible = false;'),
    ('settings-owner-filtered-imu-source', 'diagnostics', 'm_filtered_imu_source.gyroscope_calibration = 0;'),
    ('settings-owner-imu-source-changes', 'diagnostics', 'm_imu_source_changes.gyroscope_time_us = 0;'),
    ('settings-owner-pending-magnetic', 'diagnostics', 'm_pending_magnetic.field_b(2) = 0.;'),
    ('settings-owner-pending-conditions', 'diagnostics', 'm_pending_conditions.heading_aligned = false;'),
    ('settings-owner-datum-signed-zero', 'navigation', 'm_height_datum.m_separation = 0.;'),
    ('settings-owner-bias-nan', 'inertial', 'm_bias_learning.m_specific_force_peak = 0.;'),
    ('settings-owner-gnss-signed-zero', 'aiding', 'm_gnss.input.sample.velocity_n(2) = 0.;'),
    ('settings-owner-report-nan', 'diagnostics', 'm_reports[5].test_ratio[2] = 0.;'),
):
    GUARD = '    m_gravity_enabled = enabled;'
    MUTATIONS.append((NAME, 'ins_session_configuration.hpp', 'settings_owners', [], GUARD,
                      '    ' + WRITE + '\n' + GUARD,
                      f'Session settings preserve complete {GROUP} owners'))


# Timing's four participating owners retain their separate producer contracts.
# These writes violate the surrounding session frame, including rejection paths.
for NAME, WRITE, PROPERTY in (
    ('timing-state-zero', 'm_state.p_n(2) = 0.;', 'Session configuration preserves every nominal-state'),
    ('timing-bias', 'm_state.b_a(1) = 0.;', 'Session configuration preserves every nominal-state'),
    ('timing-covariance', 'm_covariance(14, 14) = 0.;', 'Session configuration preserves every nominal-state'),
    ('timing-estimator-profile', 'm_parameters.gravity_n(1) = 0.;', 'Session configuration preserves estimator'),
    ('timing-session-profile', 'm_settings.origin.maximum_speed_m_s = 0.;', 'Session configuration preserves estimator'),
    ('timing-precision', 'm_geographic_precision.rotation = 0.;', 'Session configuration preserves estimator'),
    ('timing-statistics', 'm_statistics.rejections = 0;', 'Session configuration preserves all scalar protocol'),
    ('timing-epoch', 'm_frame_epoch = 0;', 'Session configuration preserves all scalar protocol'),
    ('timing-heading', 'm_heading_aligned = false;', 'Session configuration preserves all scalar protocol'),
    ('timing-installation', 'm_sensor_positions.imu_b(2) = 0.;', 'Timing preserves all other startup settings'),
    ('timing-gravity-selection', 'm_gravity_enabled = false;', 'Timing preserves all other startup settings'),
    ('timing-config-id', 'm_configuration.id = 0;', 'Timing preserves configuration identity'),
    ('timing-live-revision', 'm_configuration.controls_revision = 0;', 'Timing preserves configuration identity'),
    ('timing-navigation-frame', 'm_origin_control.output_axes(2, 1) = 0.;', 'Timing preserves complete unrelated navigation'),
    ('timing-gravity-state', 'm_gravity.sampler.m_delta_velocity(2) = 0.;', 'Timing preserves complete unrelated inertial'),
    ('timing-height-bias', 'm_height_aiding.m_sessions[1].bias.value = 0.;', 'Timing preserves complete unrelated aiding'),
    ('timing-diagnostic', 'm_reports[5].test_ratio[2] = 0.;', 'Timing preserves complete unrelated diagnostics'),
):
    GUARD = '    // Preflight every owner before replacing any configuration.'
    MUTATIONS.append((NAME, 'ins_session_configuration.hpp', 'timing_owners', [], GUARD,
                      '    ' + WRITE + '\n' + GUARD, PROPERTY))

# Exact producer addresses, common epoch, ordering and acknowledgement are
# protocol obligations; native callbacks retain independent failure outcomes.
for NAME, BEFORE, AFTER, PROPERTY in (
    ('missing-prediction', '    predict_and_fuse(*interval);', '    (void)interval;',
     'Valid fusion begin predicts exactly when a delayed interval exists'),
    ('selected-interval-copy', '    predict_and_fuse(*interval);',
     '    auto copied = *interval;\n    predict_and_fuse(copied);',
     'Fusion begin passes the exact selected interval once'),
    ('feedback-epoch', 'm_output.correct(m_time_us, m_state)',
     'm_output.correct(m_time_us + 1, m_state)', 'Output feedback uses the final fused estimate'),
    ('acknowledgement-epoch', 'm_imu_history.complete(m_time_us)',
     'm_imu_history.complete(m_time_us + 1)', 'IMU completion acknowledges exactly the epoch'),
    ('premature-completion', '    complete_magnetic(model);',
     '    m_completed_fusion_us = m_time_us;\n    complete_magnetic(model);',
     'Fusion completion is not published before output'),
    ('missing-request-clear',
     '    m_phase = Phase::idle;\n    m_model_request = {};\n    m_operation = InsOperation::output_feedback;',
     '    m_phase = Phase::idle;\n    m_operation = InsOperation::output_feedback;',
     'Completion clears every consumed model request field'),
    ('missing-acknowledgement', 'm_output.correct(m_time_us, m_state) && m_imu_history.complete(m_time_us)',
     'm_output.correct(m_time_us, m_state)', 'Navigation attachment follows successful completion'),
    ('stationary-context', 'sample.context_time_us = m_imu_context.land.time_us;',
     'sample.context_time_us = m_imu_context.time_us;', 'Stationary correction uses the complete current fusion context'),
    ('gyro-monitoring-pause', '        m_gyroscope_stability.pause();\n    }\n    m_completed_fusion_us',
     '    }\n    m_completed_fusion_us', 'Skipped bias monitoring pauses both qualifications'),
    ('pause-anchor', '        m_accelerometer_stability.pause();',
     '        m_accelerometer_stability.pause();\n        m_accelerometer_stability.m_state.anchor(0) = 0.;',
     'Skipped bias monitoring retains anchors, duration, stable, source identity and consumed epochs'),
    ('pause-duration', '        m_gyroscope_stability.pause();',
     '        m_gyroscope_stability.pause();\n        m_gyroscope_stability.m_state.eligible_us = 0;',
     'Skipped bias monitoring retains anchors, duration, stable, source identity and consumed epochs'),
):
    MUTATIONS.append(('fusion-' + NAME, 'ins_session_steps.hpp', 'fusion_protocol', ['-DESKF_ZUPT=1'],
                      BEFORE, AFTER, PROPERTY))


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-session-control-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        CASES = [('fusion_protocol', ['-DESKF_ZUPT=0']), ('fusion_protocol', ['-DESKF_ZUPT=1']),
                 ('timing_owners', []), ('settings_owners', []), ('control', []), ('configuration_storage', []),
                 ('settings_history', ['-DFORMAL_ESKF_PROOF_SETTINGS_ARRAY=0']),
                 ('settings_history', ['-DFORMAL_ESKF_PROOF_SETTINGS_ARRAY=1']),
                 ('imu_configuration', ['-DFORMAL_ESKF_PROOF_HISTORY_FRAME=1']),
                 ('output_configuration', ['-DFORMAL_ESKF_PROOF_HISTORY_FRAME=1']), ('timing', ['-DFORMAL_ESKF_TEST_TIMING_PRODUCER=0']),
                 ('timing', ['-DFORMAL_ESKF_TEST_TIMING_PRODUCER=1']),
                 ('timing', ['-DFORMAL_ESKF_TEST_TIMING_PRODUCER=2']), ('timing_formulas', []),
                 ('height_timing', []), ('observation_timing', []),
                 ('observation_configuration', ['-DFORMAL_ESKF_PROOF_OBSERVATION_FRAME=0']),
                 ('observation_configuration', ['-DFORMAL_ESKF_PROOF_OBSERVATION_FRAME=1']),
                 ('imu_configuration', []), ('output_configuration', []),
                 ('imu_configuration', ['-DFORMAL_ESKF_PROOF_CONFIGURATION_FRAME=1']),
                 ('output_configuration', ['-DFORMAL_ESKF_PROOF_CONFIGURATION_FRAME=1'])]
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPTIMIZATION in ('-O0', '-O2'):
                for INDEX, (KIND, DEFINES) in enumerate(CASES):
                    NAME = f'{COMPILER}-{OPTIMIZATION[1:]}-{INDEX}'
                    BINARY = compile_witness(COMPILER, OPTIMIZATION, KIND, DEFINES, WORK, NAME)
                    CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 15)
                    if CODE:
                        raise RuntimeError(f'native control failed: {NAME}\n{TEXT}')
        print(f'Session control native witnesses: pass ({4 * len(CASES)} compiler/profile runs)', flush=True)

        for NAME, HEADER, KIND, DEFINES, BEFORE, AFTER, PROPERTY in MUTATIONS:
            HEADER = ('include/formal_eskf/runtime/' + HEADER) if '/' in HEADER else PREFIX + HEADER
            ORIGINAL = (REPO_DIR / HEADER).read_text()
            if ORIGINAL.count(BEFORE) != 1:
                raise RuntimeError(f'mutation no longer uniquely binds production: {NAME}')
            OVERLAY = WORK / NAME
            TARGET = OVERLAY / HEADER
            TARGET.parent.mkdir(parents=True)
            TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
            BINARY = compile_witness('g++-11', '-O2', KIND, DEFINES, WORK, NAME, OVERLAY)
            CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 15)
            if CODE == 0 or PROPERTY not in TEXT:
                raise RuntimeError(f'mutation did not fail its intended assertion: {NAME}\n{TEXT}')
            print(f'Session control semantic mutation: detected {NAME}', flush=True)
        print(f'Session control semantic controls: pass ({len(MUTATIONS)} mutations)', flush=True)


if __name__ == '__main__':
    main()
