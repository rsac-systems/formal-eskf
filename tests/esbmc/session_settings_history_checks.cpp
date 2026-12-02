// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/settings_history.cpp"
#include <cstdio>
#include <cstdlib>

void __ESBMC_assert(bool condition, char const * description)
{
    if (!condition)
    {
        std::fprintf(stderr, "%s\n", description);
        std::abort();
    }
}

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible settings history witness"); }

float nondet_float() { std::abort(); }

using namespace settings_history_proof;
using session_proof::Layout;

template <typename Ring> void ring_metadata(Ring & ring)
{
    ring.m_length = 3;
    ring.m_count = 2;
    ring.m_oldest = 1;
    ring.m_write = 0;
}

void populate(Session & owner)
{
    auto const nan = std::numeric_limits<double>::quiet_NaN();
    auto & imu = owner.m_imu_history;
    ring_metadata(imu.m_samples);
    imu.m_previous.time_us = 11;
    imu.m_previous.source.gyroscope_id = 13;
    imu.m_previous.delta_angle_b(0) = nan;
    imu.m_fusion_time_us = 17;
#if !FORMAL_ESKF_PROOF_SETTINGS_ARRAY
    for (unsigned slot = 0; slot < Layout::imu_capacity; ++slot)
    {
        auto & interval = imu.m_samples.m_samples[slot];
        interval.time_us = 19 + slot;
        interval.start_time_us = 23 + slot;
        interval.arrival_time_us = 29 + slot;
        interval.hold_period_us = 31 + slot;
        interval.sample = imu.m_previous;
        interval.sample.source.accelerometer_calibration = 5;
        interval.sample.accelerometer_clipping_available = false;
        interval.sample.accelerometer_clipping = 3;
        interval.sample.gyroscope_clipping = 5;
        interval.sample.delta_velocity_b(2) = -0.;
        interval.held_rate.angular_rate_b(2) = 37. + slot;
    }

#endif
    auto & output = owner.m_output;
    ring_metadata(output.m_history);
    output.m_current.time_us = 41;
    output.m_current.p_n(1) = nan;
    output.m_rebase.prepared = true;
    output.m_rebase.velocity_sum(2) = -0.;
    output.m_filter_interval_s = nan;
    output.m_velocity_error_sum(1) = 43.;
    for (unsigned slot = 0; slot < Layout::imu_capacity; ++slot)
    {
#if FORMAL_ESKF_PROOF_SETTINGS_ARRAY
        Session::output_predictor_type::Sample sample;
#else
        auto & sample = output.m_history.m_samples[slot];
#endif
        sample.time_us = 47 + slot;
        sample.start_time_us = 53 + slot;
        sample.angular_period_us = 59 + slot;
        sample.v_n(0) = nan;
        sample.p_n(2) = -0.;
        output.m_staged[slot] = sample;
        output.m_staged[slot].p_n(0) = 61. + slot;
    }

    auto & observations = owner.m_observations;
    ring_metadata(observations.m_gnss);
    ring_metadata(observations.m_magnetic);
    ring_metadata(observations.m_barometer);
    ring_metadata(observations.m_context);
    observations.m_gnss_time.source = {67, 7, 71};
    observations.m_magnetic_time.generation = 73;
    observations.m_barometer_push_time_us = 79;
    observations.m_average_period_us = -0.;
    observations.m_seed_time_us = 83;
#if !FORMAL_ESKF_PROOF_SETTINGS_ARRAY
    for (unsigned slot = 0; slot < Layout::gnss_capacity; ++slot)
    {
        auto & sample = observations.m_gnss.m_samples[slot];
        sample.sample.stamp.source = {89, 11, 97};
        sample.time_us = 101 + slot;
        sample.generation = 103 + slot;
        sample.sample.hdop = nan;
        sample.sample.velocity_n(2) = -0.;
        sample.sample.spoofed = true;
    }
    for (unsigned slot = 0; slot < Layout::magnetic_capacity; ++slot)
    {
        auto & sample = observations.m_magnetic.m_samples[slot];
        sample.arrival_time_us = 107 + slot;
        sample.sample.field_b(1) = nan;
        sample.sample.field_b(2) = -0.;
    }
    for (unsigned slot = 0; slot < Layout::barometer_capacity; ++slot)
    {
        auto & sample = observations.m_barometer.m_samples[slot];
        sample.half_period_us = 109 + slot;
        sample.sample.altitude_m = nan;
    }
    for (unsigned slot = 0; slot < Layout::context_capacity; ++slot)
    {
        auto & sample = observations.m_context.m_samples[slot];
        sample.time_us = 113 + slot;
        sample.land_known = true;
        sample.in_ground_effect = true;
    }
#endif
}

int main()
{
    for (Setting setting : {Setting::gravity, Setting::magnetic, Setting::positions, Setting::gnss, Setting::view})
    {
        for (bool valid : {false, true})
        {
            for (bool fault : {false, true})
            {
                for (std::uint64_t epoch : {0U, 1000U})
                {
                    for (auto phase : {Session::Phase::idle, Session::Phase::magnetic_model})
                    {
                        Session owner{session_proof::profile::session_parameters<Session>()};
                        populate(owner);
                        owner.m_parameters_valid = valid;
                        owner.m_fault = fault;
                        owner.m_time_us = epoch;
                        owner.m_phase = phase;
                        Request request{};
                        request.setting = setting;
                        request.gravity = !owner.m_gravity_enabled;
                        request.magnetic = {true, true, .7};
                        request.positions.imu_b(0) = 1.;
                        request.positions.gnss_b(1) = 2.;
                        request.gnss = owner.gnss_controls();
                        request.gnss.fusion.velocity = !request.gnss.fusion.velocity;
                        request.gnss.checks.satellites = !request.gnss.checks.satellites;

                        // Each check starts from a fresh fixture. An erroneous
                        // write to a late slot must not become the next baseline.
                        auto check_owner = [&](auto check)
                        {
                            Session candidate{session_proof::profile::session_parameters<Session>()};
                            populate(candidate);
                            candidate.m_parameters_valid = valid;
                            candidate.m_fault = fault;
                            candidate.m_time_us = epoch;
                            candidate.m_phase = phase;
                            check(candidate, request);
                        };
                        check_owner(check_imu);
                        check_owner(check_output);
                        check_owner(check_observations);
                    }
                }
            }
        }
    }
}
