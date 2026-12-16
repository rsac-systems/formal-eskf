// SPDX-License-Identifier: BSD-3-Clause
#define FORMAL_ESKF_TEST_NATIVE 1
#if FORMAL_ESKF_TEST_NOMINAL
#include "../../formal/cpp/esbmc/aggregate_nominal.cpp"
#else
#include "../../formal/cpp/esbmc/aggregate_covariance.cpp"
#endif
#include "integrated_checks.hpp"

int main()
{
    Parameters p;
    p.minimum_quaternion_norm = Scalar(0.01);
    p.dt_min = Scalar(0.001);
    p.dt_max = Scalar(0.02);
    p.quaternion_squared_norm_tolerance = Scalar(0.001);
    p.gravity_n(2) = Scalar(9.8);
    Input u;
    u.angular_interval_s = Scalar(0.004);
    u.acceleration_interval_s = Scalar(0.006);
    u.elapsed_interval_s = Scalar(0.0055);
    u.delta_angle_b(1) = Scalar(0.08);
    u.delta_velocity_b(0) = Scalar(0.13);
    State state, output;
    state.b_a(2) = Scalar(0.002);
    state.b_g(1) = Scalar(0.01);
    state.v_n(1) = 2;
    output.v_n(1) = 99;
    Limits limits{Scalar(0.3), Scalar(0.4)};
    Replies replies{};
    auto const nan = std::numeric_limits<Scalar>::quiet_NaN();
#if FORMAL_ESKF_TEST_NOMINAL
    replies.raw = limits.raw_angle_rad;
    replies.corrected = limits.corrected_angle_rad;
    replies.rotated(2) = Scalar(0.7);
    for (bool alias : {false, true})
    {
        auto run = [&]() { verify_aggregate_nominal(state, u, p, limits, replies, output, alias); };
        for (auto code : {Status::success, Status::non_finite_input, Status::domain_error})
        {
            replies.composition = code;
            run();
        }
        replies.composition = Status::success;
        replies.exponential = Status::domain_error;
        run();
        replies.exponential = Status::success;
        replies.corrected = Scalar(0.5);
        run();
        replies.corrected = limits.corrected_angle_rad;
        auto const saved = u;
        u.elapsed_interval_s = nan;
        run();
        u.angular_interval_s = 0;
        run();
        u = saved;
    }
#else
    Covariance covariance, result;
    covariance(4, 9) = Scalar(0.3);
    result(0, 14) = 42;
    replies.prior_finite = true;
    replies.transition_finite = true;
    for (auto & finite : replies.noise_finite)
    {
        finite = true;
    }
    replies.force_product(2, 1) = Scalar(1.1);
    replies.endpoint.p_n(2) = 31;
    replies.final_status = Status::success;
    replies.finished(14, 0) = Scalar(0.1);
    replies.propagated(7, 8) = Scalar(0.25);
    replies.prior_rotation = Matrix::identity();
    replies.prior_rotation(1, 0) = Scalar(0.2);
    replies.increment_rotation(1, 2) = Scalar(-0.6);
    replies.increment_rotation(2, 0) = Scalar(0.35);
    replies.driven_a(0, 1) = Scalar(0.75);
    replies.driven_g(1, 0) = Scalar(0.5);
    auto & noise = p.process_noise;
    noise.specific_force_variance(1) = 1;
    noise.angular_rate_variance(0) = 2;
    noise.accelerometer_bias_random_walk_variance_density(1) = 3;
    noise.gyroscope_bias_random_walk_variance_density(2) = 4;
    auto run = [&]()
    {
        for (bool state_alias : {false, true})
        {
            verify_aggregate_covariance(state, covariance, u, p, limits, output, result, replies, state_alias);
        }
    };
    run();
    replies.final_status = Status::non_finite_result;
    run();
    for (auto & finite : replies.noise_finite)
    {
        finite = false;
        run();
        finite = true;
    }
    replies.nominal = Status::domain_error;
    run();
    replies.angle = Status::out_of_range;
    run();
    noise.angular_rate_variance(2) = Scalar(-1);
    run();
    covariance(14, 14) = nan;
    replies.prior_finite = false;
    run();
    replies.admission = Status::invalid_quaternion_norm;
    run();
#endif
}
