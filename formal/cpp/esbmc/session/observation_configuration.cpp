// SPDX-License-Identifier: BSD-3-Clause

#include "timing_oracle.hpp"
#include "observation_frame.hpp"

#ifndef FORMAL_ESKF_PROOF_OBSERVATION_FRAME
#define FORMAL_ESKF_PROOF_OBSERVATION_FRAME 0
#endif

namespace observation_configuration_proof
{
using geographic_frame_proof::same;
using session_proof::Layout;
using session_proof::Observations;

bool check_configuration(Observations & owner, formal_eskf::runtime::TimingParameters request)
{
#if FORMAL_ESKF_PROOF_OBSERVATION_FRAME
    RingMetadata const gnss_metadata(owner.m_gnss), magnetic_metadata(owner.m_magnetic),
        barometer_metadata(owner.m_barometer), context_metadata(owner.m_context);
    Observations::GnssObservation gnss[Layout::gnss_capacity];
    Observations::MagneticObservation magnetic[Layout::magnetic_capacity];
    Observations::BarometerObservation barometer[Layout::barometer_capacity];
    Observations::ContextRecord context[Layout::context_capacity];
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
    auto const gnss_time = owner.m_gnss_time;
    auto const magnetic_time = owner.m_magnetic_time;
    auto const barometer_time = owner.m_barometer_time;
    auto const timing = owner.m_timing;
    auto const filter = owner.m_filter_timing;
    auto const seed = owner.m_seed_time_us;
    auto const latest = owner.m_latest_time_us;
    auto const fusion = owner.m_fusion_time_us;
    auto const advanced = owner.m_advanced_at_us;
    auto const barometer_push = owner.m_barometer_push_time_us;
    auto const average = owner.m_average_period_us;
#else
    auto const configuration = owner.m_configuration;
    auto const configured = owner.m_configured;
    auto expected = configuration;
    // Admission and sizing are independently checked producer obligations.
    // Here the real helpers establish the expected caller result and delivery;
    // neither is replaced by a summary or assumed to succeed.
    bool const eligible =
        owner.m_seed_time_us == 0 && owner.valid_timing() &&
        formal_eskf::runtime::configure_timing(request, owner.m_filter_timing, Layout::imu_capacity, expected);

#endif
    bool const accepted = owner.configure(request, Layout::imu_capacity);
#if !FORMAL_ESKF_PROOF_OBSERVATION_FRAME
    __ESBMC_assert(accepted == eligible,
                   "Observation configure admits exactly the unseeded timing and capacity domain");
    if (accepted)
    {
        __ESBMC_assert(owner.m_configured && timing_proof::same(owner.m_configuration, expected),
                       "Observation configure publishes the complete derived configuration");
    }
    else
    {
        __ESBMC_assert(owner.m_configured == configured && timing_proof::same(owner.m_configuration, configuration),
                       "Rejected observation configure preserves the previous configuration and flag");
    }

#else
    __ESBMC_assert(construction_proof::same_observation_timing(owner.m_timing, timing) &&
                       imu_proof::same_timing(owner.m_filter_timing, filter) &&
                       same_timeline(owner.m_gnss_time, gnss_time) &&
                       same_timeline(owner.m_magnetic_time, magnetic_time) &&
                       same_timeline(owner.m_barometer_time, barometer_time) && owner.m_seed_time_us == seed &&
                       owner.m_latest_time_us == latest && owner.m_fusion_time_us == fusion &&
                       owner.m_advanced_at_us == advanced && owner.m_barometer_push_time_us == barometer_push &&
                       same(owner.m_average_period_us, average),
                   "Observation configure retains all profiles, timelines, epochs and averaging state");
    __ESBMC_assert(gnss_metadata.unchanged(owner.m_gnss) && magnetic_metadata.unchanged(owner.m_magnetic) &&
                       barometer_metadata.unchanged(owner.m_barometer) && context_metadata.unchanged(owner.m_context),
                   "Observation configure retains every ring cursor and active length");
    // Compare every physical cell, including inactive slots. Fixed loops avoid
    // an unnecessary symbolic-index multiplexer over the whole payload array.
    for (unsigned slot = 0; slot < Layout::gnss_capacity; ++slot)
    {
        __ESBMC_assert(same_gnss(owner.m_gnss.m_samples[slot], gnss[slot]),
                       "Observation configure retains every typed field of all GNSS slots");
    }
    for (unsigned slot = 0; slot < Layout::magnetic_capacity; ++slot)
    {
        auto const & a = owner.m_magnetic.m_samples[slot];
        auto const & b = magnetic[slot];
        __ESBMC_assert(same_stamp(a, b) && geographic_frame_proof::same_matrix(a.sample.field_b, b.sample.field_b),
                       "Observation configure retains every typed field of all magnetic slots");
    }
    for (unsigned slot = 0; slot < Layout::barometer_capacity; ++slot)
    {
        auto const & a = owner.m_barometer.m_samples[slot];
        auto const & b = barometer[slot];
        __ESBMC_assert(same_stamp(a, b) && same(a.sample.altitude_m, b.sample.altitude_m),
                       "Observation configure retains every typed field of all barometer slots");
    }
    for (unsigned slot = 0; slot < Layout::context_capacity; ++slot)
    {
        __ESBMC_assert(same_context(owner.m_context.m_samples[slot], context[slot]),
                       "Observation configure retains every typed field of all context slots");
    }
#endif
    return accepted;
}
} // namespace observation_configuration_proof

void verify_session_observation_configuration(session_proof::Observations owner,
                                              formal_eskf::runtime::TimingParameters request)
{
    observation_configuration_proof::check_configuration(owner, request);
}
