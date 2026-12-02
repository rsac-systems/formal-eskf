// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_SETTINGS_ARRAY
#include "configuration_array.hpp"
#endif
#include "observation_frame.hpp"
#include "output_frame.hpp"
#include "timing_oracle.hpp"

namespace settings_history_proof
{
using configuration_frame_proof::same_error;
using configuration_frame_proof::same_sample;
using geographic_frame_proof::same;
using geographic_frame_proof::same_matrix;
using observation_configuration_proof::RingMetadata;
using session_proof::Layout;
using session_proof::Session;

enum class Setting
{
    gravity,
    magnetic,
    positions,
    gnss,
    view
};

struct Request
{
    Setting setting;
    bool gravity;
    Session::magnetic_model_type::Settings magnetic;
    Session::SensorPositions positions;
    formal_eskf::runtime::GnssControls gnss;
};

// Same unrestricted, value-separated requests as configuration.cpp. This
// observer checks only history frames; admission/results are checked there.
void apply(Session & owner, Request const & request)
{
    switch (request.setting)
    {
    case Setting::gravity:
        (void)owner.configure_gravity(request.gravity);
        break;
    case Setting::magnetic:
        (void)owner.configure_magnetic(request.magnetic);
        break;
    case Setting::positions:
        (void)owner.configure_sensor_positions(request.positions);
        break;
    case Setting::gnss:
        (void)owner.configure_gnss(request.gnss);
        break;
    case Setting::view:
        (void)owner.configuration();
        break;
    }
}

unsigned same_interval(Session::imu_history_type::interval_type const & a,
                       Session::imu_history_type::interval_type const & b)
{
    auto const & x = a.sample;
    auto const & y = b.sample;
    return (a.time_us == b.time_us) & (a.start_time_us == b.start_time_us) & (a.arrival_time_us == b.arrival_time_us) &
           (a.hold_period_us == b.hold_period_us) & (x.time_us == y.time_us) &
           (x.angular_period_us == y.angular_period_us) & (x.acceleration_period_us == y.acceleration_period_us) &
           (x.accelerometer_clipping == y.accelerometer_clipping) & (x.gyroscope_clipping == y.gyroscope_clipping) &
           (x.accelerometer_clipping_available == y.accelerometer_clipping_available) &
           (x.source.accelerometer_id == y.source.accelerometer_id) & (x.source.gyroscope_id == y.source.gyroscope_id) &
           (x.source.accelerometer_calibration == y.source.accelerometer_calibration) &
           (x.source.gyroscope_calibration == y.source.gyroscope_calibration) &
           same_matrix(x.delta_angle_b, y.delta_angle_b) & same_matrix(x.delta_velocity_b, y.delta_velocity_b) &
           same_matrix(a.held_rate.specific_force_b, b.held_rate.specific_force_b) &
           same_matrix(a.held_rate.angular_rate_b, b.held_rate.angular_rate_b);
}

void check_imu(Session & session, Request const & request)
{
    auto & owner = session.m_imu_history;
    RingMetadata const ring(owner.m_samples);
#if FORMAL_ESKF_PROOF_SETTINGS_ARRAY
    static_assert(std::is_same_v<
                  decltype(owner.m_samples.m_samples),
                  std::FormalEskfConfigurationArray<Session::imu_history_type::interval_type, Layout::imu_capacity>>);
    owner.m_samples.m_samples.fill_calls = 0;
#else
    Session::imu_history_type::interval_type intervals[Layout::imu_capacity];
    for (unsigned slot = 0; slot < Layout::imu_capacity; ++slot)
    {
        intervals[slot] = owner.m_samples.m_samples[slot];
    }
#endif
    auto const configuration = owner.m_configuration;
    auto const timing = owner.m_timing;
    auto const previous = owner.m_previous;
    auto const fusion = owner.m_fusion_time_us;
    auto const fault = owner.m_fault;

    apply(session, request);

    __ESBMC_assert(ring.unchanged(owner.m_samples) && timing_proof::same(owner.m_configuration, configuration) &&
                       imu_proof::same_timing(owner.m_timing, timing) &&
                       session_proof::same_input(owner.m_previous, previous) && owner.m_fusion_time_us == fusion &&
                       owner.m_fault == fault,
                   "Session settings preserve complete IMU history metadata and prior input");
#if FORMAL_ESKF_PROOF_SETTINGS_ARRAY
    __ESBMC_assert(owner.m_samples.m_samples.fill_calls == 0, "Session settings never fill IMU history payloads");
#else
    unsigned retained = 1;
    for (unsigned slot = 0; slot < Layout::imu_capacity; ++slot)
    {
        retained &= same_interval(owner.m_samples.m_samples[slot], intervals[slot]);
    }
    __ESBMC_assert(retained, "Session settings preserve every typed field in all physical IMU history slots");
#endif
}

void check_output(Session & session, Request const & request)
{
    auto & owner = session.m_output;
    RingMetadata const ring(owner.m_history);
    Session::output_predictor_type::Sample staged[Layout::imu_capacity];
#if FORMAL_ESKF_PROOF_SETTINGS_ARRAY
    static_assert(std::is_same_v<
                  decltype(owner.m_history.m_samples),
                  std::FormalEskfConfigurationArray<Session::output_predictor_type::Sample, Layout::imu_capacity>>);
    owner.m_history.m_samples.fill_calls = 0;
#else
    Session::output_predictor_type::Sample history[Layout::imu_capacity];
    for (unsigned slot = 0; slot < Layout::imu_capacity; ++slot)
    {
        history[slot] = owner.m_history.m_samples[slot];
    }
#endif
    for (unsigned slot = 0; slot < Layout::imu_capacity; ++slot)
    {
        staged[slot] = owner.m_staged[slot];
    }
    auto const parameters = owner.m_parameters;
    auto const retention = owner.m_retention;
    auto const configuration = owner.m_configuration;
    auto const current = owner.m_current;
    auto const rebase = owner.m_rebase;
    auto const accel = owner.m_accel_bias;
    auto const gyro = owner.m_gyro_bias;
    auto const correction = owner.m_angular_rate_correction;
    auto const rate = owner.m_output_angular_rate_b;
    auto const velocity_sum = owner.m_velocity_error_sum;
    auto const position_sum = owner.m_position_error_sum;
    auto const error = owner.m_error;
    auto const interval = owner.m_filter_interval_s;
    auto const fusion = owner.m_fusion_time_us;
    auto const tracking = owner.m_tracking;
    auto const fault = owner.m_fault;

    apply(session, request);

    __ESBMC_assert(
        ring.unchanged(owner.m_history) && construction_proof::same_output(owner.m_parameters, parameters) &&
            imu_proof::same_timing(owner.m_retention, retention) &&
            timing_proof::same(owner.m_configuration, configuration) && same_sample(owner.m_current, current) &&
            same_sample(owner.m_rebase.current, rebase.current) && same_error(owner.m_rebase.error, rebase.error) &&
            same_matrix(owner.m_rebase.velocity_sum, rebase.velocity_sum) &&
            same_matrix(owner.m_rebase.position_sum, rebase.position_sum) &&
            owner.m_rebase.prepared == rebase.prepared && same_matrix(owner.m_accel_bias, accel) &&
            same_matrix(owner.m_gyro_bias, gyro) && same_matrix(owner.m_angular_rate_correction, correction) &&
            same_matrix(owner.m_output_angular_rate_b, rate) && same_matrix(owner.m_velocity_error_sum, velocity_sum) &&
            same_matrix(owner.m_position_error_sum, position_sum) && same_error(owner.m_error, error) &&
            same(owner.m_filter_interval_s, interval) && owner.m_fusion_time_us == fusion &&
            owner.m_tracking == tracking && owner.m_fault == fault,
        "Session settings preserve complete output metadata, parameters, tracking and rebase state");
    unsigned workspace_retained = 1;
#if !FORMAL_ESKF_PROOF_SETTINGS_ARRAY
    unsigned history_retained = 1;
#endif
    for (unsigned slot = 0; slot < Layout::imu_capacity; ++slot)
    {
        workspace_retained &= same_sample(owner.m_staged[slot], staged[slot]);
#if !FORMAL_ESKF_PROOF_SETTINGS_ARRAY
        history_retained &= same_sample(owner.m_history.m_samples[slot], history[slot]);
#endif
    }
    __ESBMC_assert(workspace_retained, "Session settings preserve all physical output workspace slots");
#if FORMAL_ESKF_PROOF_SETTINGS_ARRAY
    __ESBMC_assert(owner.m_history.m_samples.fill_calls == 0, "Session settings never fill output history payloads");
#else
    __ESBMC_assert(history_retained, "Session settings preserve all physical output history slots");
#endif
}

void check_observations(Session & session, Request const & request)
{
    using namespace observation_configuration_proof;
    auto & owner = session.m_observations;
    RingMetadata const gnss_ring(owner.m_gnss), magnetic_ring(owner.m_magnetic), barometer_ring(owner.m_barometer),
        context_ring(owner.m_context);
#if FORMAL_ESKF_PROOF_SETTINGS_ARRAY
    static_assert(
        std::is_same_v<
            decltype(owner.m_gnss.m_samples),
            std::FormalEskfConfigurationArray<session_proof::Observations::GnssObservation, Layout::gnss_capacity>>);
    static_assert(std::is_same_v<decltype(owner.m_magnetic.m_samples),
                                 std::FormalEskfConfigurationArray<session_proof::Observations::MagneticObservation,
                                                                   Layout::magnetic_capacity>>);
    static_assert(std::is_same_v<decltype(owner.m_barometer.m_samples),
                                 std::FormalEskfConfigurationArray<session_proof::Observations::BarometerObservation,
                                                                   Layout::barometer_capacity>>);
    static_assert(
        std::is_same_v<
            decltype(owner.m_context.m_samples),
            std::FormalEskfConfigurationArray<session_proof::Observations::ContextRecord, Layout::context_capacity>>);
    owner.m_gnss.m_samples.fill_calls = owner.m_magnetic.m_samples.fill_calls = owner.m_barometer.m_samples.fill_calls =
        owner.m_context.m_samples.fill_calls = 0;
#else
    session_proof::Observations::GnssObservation gnss[Layout::gnss_capacity];
    session_proof::Observations::MagneticObservation magnetic[Layout::magnetic_capacity];
    session_proof::Observations::BarometerObservation barometer[Layout::barometer_capacity];
    session_proof::Observations::ContextRecord context[Layout::context_capacity];
    for (unsigned slot = 0; slot < Layout::gnss_capacity; ++slot)
    {
        gnss[slot] = owner.m_gnss.m_samples[slot];
    }
    for (unsigned slot = 0; slot < Layout::magnetic_capacity; ++slot)
    {
        magnetic[slot] = owner.m_magnetic.m_samples[slot];
    }
    for (unsigned slot = 0; slot < Layout::barometer_capacity; ++slot)
    {
        barometer[slot] = owner.m_barometer.m_samples[slot];
    }
    for (unsigned slot = 0; slot < Layout::context_capacity; ++slot)
    {
        context[slot] = owner.m_context.m_samples[slot];
    }
#endif
    auto const timing = owner.m_timing;
    auto const filter = owner.m_filter_timing;
    auto const gnss_time = owner.m_gnss_time;
    auto const magnetic_time = owner.m_magnetic_time;
    auto const barometer_time = owner.m_barometer_time;
    auto const barometer_push = owner.m_barometer_push_time_us;
    auto const configuration = owner.m_configuration;
    auto const seed = owner.m_seed_time_us;
    auto const latest = owner.m_latest_time_us;
    auto const fusion = owner.m_fusion_time_us;
    auto const advanced = owner.m_advanced_at_us;
    auto const average = owner.m_average_period_us;
    auto const configured = owner.m_configured;

    apply(session, request);

    __ESBMC_assert(
        gnss_ring.unchanged(owner.m_gnss) && magnetic_ring.unchanged(owner.m_magnetic) &&
            barometer_ring.unchanged(owner.m_barometer) && context_ring.unchanged(owner.m_context) &&
            construction_proof::same_observation_timing(owner.m_timing, timing) &&
            imu_proof::same_timing(owner.m_filter_timing, filter) && same_timeline(owner.m_gnss_time, gnss_time) &&
            same_timeline(owner.m_magnetic_time, magnetic_time) &&
            same_timeline(owner.m_barometer_time, barometer_time) && owner.m_barometer_push_time_us == barometer_push &&
            timing_proof::same(owner.m_configuration, configuration) && owner.m_seed_time_us == seed &&
            owner.m_latest_time_us == latest && owner.m_fusion_time_us == fusion &&
            owner.m_advanced_at_us == advanced && same(owner.m_average_period_us, average) &&
            owner.m_configured == configured,
        "Session settings preserve complete observation timing, sources, watermarks and ring metadata");
#if FORMAL_ESKF_PROOF_SETTINGS_ARRAY
    __ESBMC_assert(owner.m_gnss.m_samples.fill_calls == 0 && owner.m_magnetic.m_samples.fill_calls == 0 &&
                       owner.m_barometer.m_samples.fill_calls == 0 && owner.m_context.m_samples.fill_calls == 0,
                   "Session settings never fill GNSS, magnetic, barometer or context history payloads");
#else
    unsigned retained = 1;
    for (unsigned slot = 0; slot < Layout::gnss_capacity; ++slot)
    {
        retained &= same_gnss(owner.m_gnss.m_samples[slot], gnss[slot]);
    }
    for (unsigned slot = 0; slot < Layout::magnetic_capacity; ++slot)
    {
        auto const & actual = owner.m_magnetic.m_samples[slot];
        retained &=
            same_stamp(actual, magnetic[slot]) & same_matrix(actual.sample.field_b, magnetic[slot].sample.field_b);
    }
    for (unsigned slot = 0; slot < Layout::barometer_capacity; ++slot)
    {
        auto const & actual = owner.m_barometer.m_samples[slot];
        retained &=
            same_stamp(actual, barometer[slot]) & same(actual.sample.altitude_m, barometer[slot].sample.altitude_m);
    }
    for (unsigned slot = 0; slot < Layout::context_capacity; ++slot)
    {
        retained &= same_context(owner.m_context.m_samples[slot], context[slot]);
    }
    __ESBMC_assert(retained,
                   "Session settings preserve all physical GNSS, magnetic, barometer and context payload slots");
#endif
}

} // namespace settings_history_proof

void verify_session_settings_imu_history(session_proof::Session owner, settings_history_proof::Request request)
{
    settings_history_proof::check_imu(owner, request);
}

void verify_session_settings_output_history(session_proof::Session owner, settings_history_proof::Request request)
{
    settings_history_proof::check_output(owner, request);
}

void verify_session_settings_observation_history(session_proof::Session owner, settings_history_proof::Request request)
{
    settings_history_proof::check_observations(owner, request);
}
