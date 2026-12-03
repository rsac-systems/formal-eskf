// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/fusion_protocol.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible fusion protocol witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace fusion_protocol_proof;
    for (bool available : {false, true})
    {
        Session session{profile::session_parameters<Session>()};
        Interval interval{};
        interval.time_us = 7000;
        check_begin(session, interval, available);
    }

    // Exhaust the independent stage decisions and both entry phases. Distinct
    // estimates distinguish stale feedback from the final continuity result.
    for (unsigned choices = 0; choices < 2048; ++choices)
    {
        Session session{profile::session_parameters<Session>()};
        session.m_time_us = session.m_covariance_time_us = 11000;
        session.m_completed_fusion_us = 7000;
        session.m_bias_stability_completion = (choices & 512) ? 7000 : 3000;
        session.m_phase = (choices & 128) ? Session::Phase::magnetic_model : Session::Phase::fusion_completion;
        session.m_navigation_frame.m_working.m_initialized = (choices & 256) != 0;
        session.m_model_request = {true, 17., 19., 23., 29.};
        session.m_imu_context.time_us = 11000;
        session.m_imu_context.land = {10000, true, false, true, false};
        session.m_filtered_imu_source = {11, 13, 2, 3};
        session.m_zero_velocity_imu_valid = true;
        session.m_accelerometer_stability.m_state.last_eligible_us = 31;
        session.m_accelerometer_stability.m_state.learning = true;
        session.m_gyroscope_stability.m_state.last_eligible_us = 37;
        session.m_gyroscope_stability.m_state.learning = true;
        auto & accel = session.m_accelerometer_stability.m_state;
        auto & gyro = session.m_gyroscope_stability.m_state;
        accel.anchor(0) = 0.125;
        gyro.anchor(2) = -0.;
        accel.eligible_us = 20'000'001;
        gyro.eligible_us = 10'000'000;
        accel.stable = true;
        gyro.stable = false;
        accel.device_id = 11;
        gyro.device_id = 13;
        accel.calibration = 2;
        gyro.calibration = 3;
        accel.estimate_us = 29;
        gyro.estimate_us = 35;
        accel.evaluation_us = 31;
        gyro.evaluation_us = 37;
        Decisions decisions{bool(choices & 1),
                            bool(choices & 2),
                            bool(choices & 4),
                            bool(choices & 8),
                            bool(choices & 16),
                            bool(choices & 1024),
                            bool(choices & 32),
                            67,
                            (choices & 64) ? Status::success : Status::non_finite_input};
        Estimate magnetic{}, stationary{}, continuity{};
        magnetic.state.p_n(1) = 41;
        stationary.state.p_n(1) = 43;
        continuity.state.p_n(1) = 47;
        magnetic.covariance(14, 14) = 53;
        stationary.covariance(14, 14) = 59;
        continuity.covariance(14, 14) = 61;
        Model model;
        if (choices & 128)
        {
            model.emplace();
        }
        check_completion(session, model, decisions, magnetic, stationary, continuity);
    }
}
