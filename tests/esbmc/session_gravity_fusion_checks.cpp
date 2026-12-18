// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/gravity_fusion.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible gravity witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace session_gravity_proof;
    double const numbers[]{-0., .1, 1., -3., NAN, INFINITY, -INFINITY, 1.e300};
    unsigned count = 0;
    for (unsigned mode = 0; mode < 256; ++mode)
    {
        for (unsigned failure = 0; failure < 8; ++failure)
        {
            Session owner({});
            owner.m_initialized = mode & 1;
            owner.m_gravity_enabled = mode & 2;
            owner.m_gnss.lifecycle.m_state.horizontal_position.active = mode & 4;
            owner.m_gnss.lifecycle.m_state.velocity.active = mode & 8;
            owner.m_imu_context.land.known = mode & 16;
            owner.m_imu_context.land.at_rest = mode & 32;
            owner.m_gravity.clipping_available = mode & 64;
            owner.m_gravity.active = true;
            owner.m_gravity.samples = UINT64_MAX;
            owner.m_gravity.corrections = UINT64_MAX;
            owner.m_gravity.interval_us = 8000;
            owner.m_fault = failure == 7;
            owner.m_fault_count = UINT64_MAX;
            owner.m_statistics.errors = UINT64_MAX;
            owner.m_failure_status = Status::domain_error;
            owner.m_failure_operation = Operation::gnss_control;
            owner.m_time_us = 100000;
            owner.m_covariance_time_us = 99000;
            owner.m_completed_fusion_us = 98000;
            owner.m_delayed_imu_arrival_us = 130000;
            owner.m_evaluation_order = UINT64_MAX;
            owner.m_session_id = 12;
            owner.m_frame_epoch = 17;
            owner.m_parameters.gravity_n = Session::vector3(numbers[mode % 8], numbers[(mode + 1) % 8], 9.80665);
            owner.m_state.p_n(0) = NAN;
            owner.m_state.b_g(2) = -0.;
            owner.m_covariance(14, 0) = NAN;
            owner.m_covariance(0, 14) = -0.;
            owner.report(Session::Group::gravity).counts.evaluations = UINT64_MAX;
            owner.report(Session::Group::gravity).last_correction_us = 70000;
            owner.report(Session::Group::gravity).last_reset_us = 60000;

            Input input;
            input.time_us = 97000;
            input.angular_period_us = mode & 1 ? 3900 : 4100;
            input.acceleration_period_us = 4000;
            input.accelerometer_clipping_available = mode & 128;
            input.source.accelerometer_id = 63;
            input.source.accelerometer_calibration = 19;
            Imu imu;
            imu.specific_force_b = Session::vector3(1., -2., -9.);
            imu.angular_rate_b = Session::vector3(.3, -.6, -0.);

            Results results;
            results.gravity_squared = numbers[(mode + failure) % 8];
            results.tilt_status = failure == 1 ? Status::non_finite_input : Status::success;
            results.limit_status = failure == 5 || failure == 7 ? Status::non_finite_result : Status::success;
            results.tilt.m_aligned = mode & 2;
            results.tilt.m_variance = failure == 1 ? NAN : .04;
            results.sampler.m_interval_us = 12;
            results.sampler.m_magnitude.m_filtered_specific_force_b(1) = NAN;
            results.observation.status = failure == 2 ? Status::out_of_range : Status::success;
            results.observation.ready = failure != 3;
            results.observation.clipping_mask = mode & 7;
            results.observation.interval_us = 12000;
            results.observation.specific_force_b = Session::vector3(3., 2., -8.);
            results.observation.magnitude = {Status::success, bool(mode & 2), 77.};
            auto & measurement = results.fusion.measurement;
            measurement.status = failure == 4 ? Status::non_finite_result : Status::success;
            measurement.decision = failure == 6 ? formal_eskf::runtime::FusionDecision::rejected
                                                : formal_eskf::runtime::FusionDecision::fused;
            measurement.diagnostics_valid = mode & 16;
            measurement.innovation = Session::vector3(-.4, 2., -3.);
            measurement.innovation_variance = Session::vector3(10., 21., 32.);
            measurement.test_ratio = Session::vector3(.4, 1.1, .05);
            results.fusion.conditions = {Status::success, bool(mode & 4), bool(mode & 8)};
            results.corrected.p_n = Session::vector3(31., 32., NAN);
            results.corrected.b_a(1) = -0.;
            results.limited.p_n = Session::vector3(41., 42., -0.);
            results.limited.b_g(2) = NAN;
            results.covariance(0, 14) = 217.;
            results.covariance(14, 0) = -0.;
            results.covariance(14, 14) = NAN;

#if !FORMAL_ESKF_PROOF_GRAVITY_WEIGHT_CONTRACT
            verify_session_gravity_weight(owner.m_parameters.gravity_n);
#endif
            check(owner, input, imu, mode & 7, results);
            ++count;
        }
    }
    std::printf("Gravity fusion native cases: %u\n", count);
}
