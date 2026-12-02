// SPDX-License-Identifier: BSD-3-Clause

#define FORMAL_ESKF_PROOF_REPORT_DRAIN 0
#define FORMAL_ESKF_PROOF_REPORT_FRAME 0
#include "../../formal/cpp/esbmc/session/diagnostic_frame.cpp"
#include <cstdio>
#include <cstdlib>
#include <limits>

void __ESBMC_assert(bool condition, char const * description)
{
    if (!condition)
    {
        std::fprintf(stderr, "%s\n", description);
        std::abort();
    }
}

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible diagnostic view witness"); }

float nondet_float() { std::abort(); }

void seed(session_proof::Session & owner)
{
    owner.m_session_id = 17;
    owner.m_time_us = 101;
    owner.m_covariance_time_us = 97;
    owner.m_completed_fusion_us = 89;
    owner.m_frame_epoch = 3;
    owner.m_output.m_current.time_us = 103;
    owner.m_imu_raw_time_us = 107;
    owner.m_imu_arrival_time_us = 109;
    owner.m_evaluation_order = 113;
    owner.m_reports[5].innovation = {-0., 7., std::numeric_limits<double>::quiet_NaN()};
    owner.m_reports[5].epoch = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
    owner.m_reports[5].counts = {13, 14, 15, 16, 17, 18, 19};
    owner.m_gnss.sample_time_us = 127;
    owner.m_gnss_quality_epoch.raw_time_us = 131;
    owner.m_magnetic.sample_time_us = 137;
    owner.m_magnetic_quality_epoch.raw_time_us = 139;
    owner.m_imu_history.m_samples.m_samples[63].time_us = 149;
    owner.m_output.m_staged[63].time_us = 151;
    owner.m_output.m_history.m_samples[63].time_us = 157;
    owner.m_observations.m_context.m_samples[127].time_us = 163;
    owner.m_observations.m_barometer.m_samples[127].sample.altitude_m = -0.;
}

template <bool Drain, unsigned Frame> void frame(bool initialized, bool fault)
{
    session_proof::Session owner{session_proof::profile::session_parameters<session_proof::Session>()};
    seed(owner);
    owner.m_initialized = initialized;
    owner.m_fault = fault;
    reporting_frame_proof::check<Drain, Frame>(owner, 1009, {});
}

template <unsigned Frame = 0> void frames(bool initialized, bool fault)
{
    // Each observer starts before any tested operation. An earlier bad write
    // must never become a later frame's expected state.
    frame<false, Frame>(initialized, fault);
    frame<true, Frame>(initialized, fault);
    if constexpr (Frame < 7)
    {
        frames<Frame + 1>(initialized, fault);
    }
}

int main()
{
    using session_proof::Session;
    Session owner{session_proof::profile::session_parameters<Session>()};
    seed(owner);
    snapshot_proof::Capabilities capabilities;
    capabilities.session_epoch_us = 167;
    capabilities.attitude = {true, false, 173, {}};
    capabilities.msl_altitude = {false, true, 179, {}};

    for (bool initialized : {false, true})
    {
        for (bool fault : {false, true})
        {
            owner.m_initialized = initialized;
            owner.m_fault = fault;
            snapshot_proof::check(owner, 181, capabilities);
            frames(initialized, fault);
        }
    }
}
