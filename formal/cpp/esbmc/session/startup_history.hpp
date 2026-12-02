// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "observation_frame.hpp"
#include "output_frame.hpp"
#include "timing_oracle.hpp"

// Metadata checkpoints separate caller writes from the independently proved
// participant footprints. Symbolic callers use the no-access array boundary;
// native controls additionally compare first/last actual payload positions.
#if FORMAL_ESKF_TEST_NATIVE
#ifndef FORMAL_ESKF_TEST_HISTORY_SLOT
#define FORMAL_ESKF_TEST_HISTORY_SLOT 127
#endif
unsigned startup_history_native_slot = FORMAL_ESKF_TEST_HISTORY_SLOT;

unsigned nondet_session_history_slot() { return startup_history_native_slot; }
#else
unsigned nondet_session_history_slot();
#endif

namespace startup_history_proof
{
using configuration_frame_proof::same_error;
using configuration_frame_proof::same_sample;
using geographic_frame_proof::same;
using geographic_frame_proof::same_matrix;
using session_proof::Layout;
using session_proof::Session;
using namespace observation_configuration_proof;

#if !FORMAL_ESKF_TEST_NATIVE
using ImuOwner = Session::imu_history_type;
using OutputOwner = Session::output_predictor_type;
using ObservationOwner = Session::observation_history_type;
static_assert(std::is_same_v<decltype(std::declval<Session>().m_imu_history.m_samples.m_samples),
                             std::FormalEskfStartupArray<ImuOwner::interval_type, Layout::imu_capacity>>);
static_assert(std::is_same_v<decltype(std::declval<Session>().m_output.m_history.m_samples),
                             std::FormalEskfStartupArray<OutputOwner::Sample, Layout::imu_capacity>>);
static_assert(std::is_same_v<decltype(std::declval<Session>().m_output.m_staged),
                             std::FormalEskfStartupArray<OutputOwner::Sample, Layout::imu_capacity>>);
static_assert(std::is_same_v<decltype(std::declval<Session>().m_observations.m_gnss.m_samples),
                             std::FormalEskfStartupArray<ObservationOwner::GnssObservation, Layout::gnss_capacity>>);
static_assert(
    std::is_same_v<decltype(std::declval<Session>().m_observations.m_magnetic.m_samples),
                   std::FormalEskfStartupArray<ObservationOwner::MagneticObservation, Layout::magnetic_capacity>>);
static_assert(
    std::is_same_v<decltype(std::declval<Session>().m_observations.m_barometer.m_samples),
                   std::FormalEskfStartupArray<ObservationOwner::BarometerObservation, Layout::barometer_capacity>>);
static_assert(std::is_same_v<decltype(std::declval<Session>().m_observations.m_context.m_samples),
                             std::FormalEskfStartupArray<ObservationOwner::ContextRecord, Layout::context_capacity>>);
#endif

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

struct Imu
{
    using Owner = Session::imu_history_type;
    decltype(std::declval<Owner>().m_configuration) configuration;
    decltype(std::declval<Owner>().m_timing) timing;
    decltype(std::declval<Owner>().m_previous) previous;
    decltype(std::declval<Owner>().m_fusion_time_us) fusion;
    decltype(std::declval<Owner>().m_fault) fault;
    RingMetadata ring;
#if FORMAL_ESKF_TEST_NATIVE
    Owner::interval_type interval;
#endif
    unsigned slot;

    Imu(Owner const & owner, unsigned selected)
        : configuration(owner.m_configuration), timing(owner.m_timing), previous(owner.m_previous),
          fusion(owner.m_fusion_time_us), fault(owner.m_fault), ring(owner.m_samples),
#if FORMAL_ESKF_TEST_NATIVE
          interval(owner.m_samples.m_samples[selected % Layout::imu_capacity]),
#endif
          slot(selected)
    {
    }

    bool unchanged(Owner const & owner) const
    {
        bool const retained =
            ring.unchanged(owner.m_samples) && timing_proof::same(owner.m_configuration, configuration) &&
            imu_proof::same_timing(owner.m_timing, timing) && session_proof::same_input(owner.m_previous, previous) &&
            owner.m_fusion_time_us == fusion && owner.m_fault == fault;
#if FORMAL_ESKF_TEST_NATIVE
        return retained && same_interval(owner.m_samples.m_samples[slot % Layout::imu_capacity], interval);
#else
        return retained;
#endif
    }
};

struct Output
{
    using Owner = Session::output_predictor_type;
    decltype(std::declval<Owner>().m_parameters) parameters;
    decltype(std::declval<Owner>().m_retention) retention;
    decltype(std::declval<Owner>().m_configuration) configuration;
    decltype(std::declval<Owner>().m_current) current;
    decltype(std::declval<Owner>().m_rebase) rebase;
    decltype(std::declval<Owner>().m_accel_bias) accel;
    decltype(std::declval<Owner>().m_gyro_bias) gyro;
    decltype(std::declval<Owner>().m_angular_rate_correction) correction;
    decltype(std::declval<Owner>().m_output_angular_rate_b) rate;
    decltype(std::declval<Owner>().m_velocity_error_sum) velocity_sum;
    decltype(std::declval<Owner>().m_position_error_sum) position_sum;
    decltype(std::declval<Owner>().m_error) error;
    decltype(std::declval<Owner>().m_filter_interval_s) interval;
    decltype(std::declval<Owner>().m_fusion_time_us) fusion;
    decltype(std::declval<Owner>().m_tracking) tracking;
    decltype(std::declval<Owner>().m_fault) fault;
    RingMetadata ring;
#if FORMAL_ESKF_TEST_NATIVE
    Owner::Sample history;
    Owner::Sample staged;
#endif
    unsigned slot;

    Output(Owner const & owner, unsigned selected)
        : parameters(owner.m_parameters), retention(owner.m_retention), configuration(owner.m_configuration),
          current(owner.m_current), rebase(owner.m_rebase), accel(owner.m_accel_bias), gyro(owner.m_gyro_bias),
          correction(owner.m_angular_rate_correction), rate(owner.m_output_angular_rate_b),
          velocity_sum(owner.m_velocity_error_sum), position_sum(owner.m_position_error_sum), error(owner.m_error),
          interval(owner.m_filter_interval_s), fusion(owner.m_fusion_time_us), tracking(owner.m_tracking),
          fault(owner.m_fault), ring(owner.m_history),
#if FORMAL_ESKF_TEST_NATIVE
          history(owner.m_history.m_samples[selected % Layout::imu_capacity]),
          staged(owner.m_staged[selected % Layout::imu_capacity]),
#endif
          slot(selected)
    {
    }

    bool unchanged(Owner const & owner) const
    {
        bool const retained =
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
            owner.m_tracking == tracking && owner.m_fault == fault;
#if FORMAL_ESKF_TEST_NATIVE
        return retained && same_sample(owner.m_history.m_samples[slot % Layout::imu_capacity], history) &&
               same_sample(owner.m_staged[slot % Layout::imu_capacity], staged);
#else
        return retained;
#endif
    }
};

struct Observations
{
    using Owner = Session::observation_history_type;
    decltype(std::declval<Owner>().m_timing) timing;
    decltype(std::declval<Owner>().m_filter_timing) filter;
    decltype(std::declval<Owner>().m_gnss_time) gnss_time;
    decltype(std::declval<Owner>().m_magnetic_time) magnetic_time;
    decltype(std::declval<Owner>().m_barometer_time) barometer_time;
    decltype(std::declval<Owner>().m_barometer_push_time_us) barometer_push;
    decltype(std::declval<Owner>().m_configuration) configuration;
    decltype(std::declval<Owner>().m_seed_time_us) seed;
    decltype(std::declval<Owner>().m_latest_time_us) latest;
    decltype(std::declval<Owner>().m_fusion_time_us) fusion;
    decltype(std::declval<Owner>().m_advanced_at_us) advanced;
    decltype(std::declval<Owner>().m_average_period_us) average;
    decltype(std::declval<Owner>().m_configured) configured;
    RingMetadata gnss_ring;
    RingMetadata magnetic_ring;
    RingMetadata barometer_ring;
    RingMetadata context_ring;
#if FORMAL_ESKF_TEST_NATIVE
    Owner::GnssObservation gnss;
    Owner::MagneticObservation magnetic;
    Owner::BarometerObservation barometer;
    Owner::ContextRecord context;
#endif
    unsigned slot;

    Observations(Owner const & owner, unsigned selected)
        : timing(owner.m_timing), filter(owner.m_filter_timing), gnss_time(owner.m_gnss_time),
          magnetic_time(owner.m_magnetic_time), barometer_time(owner.m_barometer_time),
          barometer_push(owner.m_barometer_push_time_us), configuration(owner.m_configuration),
          seed(owner.m_seed_time_us), latest(owner.m_latest_time_us), fusion(owner.m_fusion_time_us),
          advanced(owner.m_advanced_at_us), average(owner.m_average_period_us), configured(owner.m_configured),
          gnss_ring(owner.m_gnss), magnetic_ring(owner.m_magnetic), barometer_ring(owner.m_barometer),
          context_ring(owner.m_context),
#if FORMAL_ESKF_TEST_NATIVE
          gnss(owner.m_gnss.m_samples[selected % Layout::gnss_capacity]),
          magnetic(owner.m_magnetic.m_samples[selected % Layout::magnetic_capacity]),
          barometer(owner.m_barometer.m_samples[selected % Layout::barometer_capacity]),
          context(owner.m_context.m_samples[selected % Layout::context_capacity]),
#endif
          slot(selected)
    {
    }

    bool unchanged(Owner const & owner) const
    {
        bool const retained =
            gnss_ring.unchanged(owner.m_gnss) && magnetic_ring.unchanged(owner.m_magnetic) &&
            barometer_ring.unchanged(owner.m_barometer) && context_ring.unchanged(owner.m_context) &&
            construction_proof::same_observation_timing(owner.m_timing, timing) &&
            imu_proof::same_timing(owner.m_filter_timing, filter) && same_timeline(owner.m_gnss_time, gnss_time) &&
            same_timeline(owner.m_magnetic_time, magnetic_time) &&
            same_timeline(owner.m_barometer_time, barometer_time) && owner.m_barometer_push_time_us == barometer_push &&
            timing_proof::same(owner.m_configuration, configuration) && owner.m_seed_time_us == seed &&
            owner.m_latest_time_us == latest && owner.m_fusion_time_us == fusion &&
            owner.m_advanced_at_us == advanced && same(owner.m_average_period_us, average) &&
            owner.m_configured == configured;
#if FORMAL_ESKF_TEST_NATIVE
        return retained && same_gnss(owner.m_gnss.m_samples[slot % Layout::gnss_capacity], gnss) &&
               same_stamp(owner.m_magnetic.m_samples[slot % Layout::magnetic_capacity], magnetic) &&
               same_matrix(owner.m_magnetic.m_samples[slot % Layout::magnetic_capacity].sample.field_b,
                           magnetic.sample.field_b) &&
               same_stamp(owner.m_barometer.m_samples[slot % Layout::barometer_capacity], barometer) &&
               same(owner.m_barometer.m_samples[slot % Layout::barometer_capacity].sample.altitude_m,
                    barometer.sample.altitude_m) &&
               observation_configuration_proof::same_context(owner.m_context.m_samples[slot % Layout::context_capacity],
                                                             context);
#else
        return retained;
#endif
    }
};

#if FORMAL_ESKF_PROOF_STARTUP_FRAME == 6
using Values = Imu;

inline auto const & component(Session const & owner) { return owner.m_imu_history; }
#elif FORMAL_ESKF_PROOF_STARTUP_FRAME == 7
using Values = Output;

inline auto const & component(Session const & owner) { return owner.m_output; }
#else
using Values = Observations;

inline auto const & component(Session const & owner) { return owner.m_observations; }
#endif

struct Frame;
Frame const * active;

struct Frame
{
    Session const * owner;
    mutable Values values;

    Frame(Session const & session, unsigned slot) : owner(&session), values(component(session), slot) { active = this; }

    void check() const
    {
        __ESBMC_assert(
            values.unchanged(component(*owner)),
            "Startup caller retains complete history metadata and every physical payload outside participant calls");
    }

    void refresh() const { values = Values(component(*owner), values.slot); }
};

inline void before_participant() { active->check(); }

inline void after_participant() { active->refresh(); }
} // namespace startup_history_proof
