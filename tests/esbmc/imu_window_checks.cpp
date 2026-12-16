// SPDX-License-Identifier: BSD-3-Clause
#define FORMAL_ESKF_TEST_NATIVE 1
#if FORMAL_ESKF_TEST_SEGMENT
#include "../../formal/cpp/esbmc/imu_schedule.cpp"
#include "../../formal/cpp/esbmc/sensor_input.cpp"
#include "../../formal/cpp/esbmc/imu_segment.cpp"
#else
#include "../../formal/cpp/esbmc/imu_accumulation.cpp"
#include "../../formal/cpp/esbmc/sensor_interval.cpp"
#endif
#include "integrated_checks.hpp"

int main()
{
    Parameters p{};
    p.producer = ImuIntegration::integrated;
    p.target_interval_s = Scalar(0.01);
    p.maximum_angle_rad = Scalar(1.3);
    p.minimum_quaternion_norm = Scalar(0.001);
    p.minimum_period_us = 2000;
    p.maximum_period_us = 6000;
    p.maximum_duration_us = 16000;
    p.maximum_endpoint_skew_us = p.maximum_window_skew_us = 500;
    p.maximum_aggregate_endpoint_skew_us = p.maximum_aggregate_window_skew_us = 700;
    Owner prior{p};
    ImuSource const source{17, 18, 1, 2};
#if FORMAL_ESKF_TEST_SEGMENT
    verify_imu_accumulator_seed(prior, 1000, source);
    verify_imu_accumulator_seed(prior, 0, source);
    for (auto mean : {Scalar(0.005), Scalar(0.03), Scalar(0.00001), std::numeric_limits<Scalar>::max()})
    {
        auto owner = prior;
        owner.m_mean_interval_s = mean;
        verify_imu_schedule(owner);
    }
#endif
    prior.m_endpoint = 1000;
    prior.m_source = source;
    prior.m_required_samples = 2;
    prior.m_minimum_interval_s = Scalar(0.005);
    prior.m_target_interval_s = Scalar(0.010);
    Input sample;
    sample.source = source;
    sample.time_us = 5000;
    sample.angular_period_us = 4000;
    sample.acceleration_period_us = 3800;
    sample.delta_angle_b(1) = Scalar(0.05);
    sample.delta_velocity_b(2) = Scalar(-0.1);
    auto previous = sample;
    previous.time_us = 1000;
    previous.delta_velocity_b(0) = Scalar(0.12);
    previous.delta_angle_b(2) = Scalar(-0.03);
    ImuTiming timing{};
    timing.filter_interval_us = 4000;
    timing.minimum_period_us = 2000;
    timing.maximum_period_us = 6000;
    timing.maximum_interval_us = 12000;
    timing.maximum_age_us = 4000;
    timing.maximum_lag_us = 200000;
    timing.gap_tolerance_us = 150;
    for (unsigned gap : {0U, 150U, 151U})
    {
        auto current = sample;
        current.time_us += gap;
        current.source.gyroscope_calibration += 1;
#if !FORMAL_ESKF_TEST_SEGMENT
        Rates rates;
        rates.angular_rate_b(1) = Scalar(0.5);
        rates.specific_force_b(2) = Scalar(-0.3);
        verify_sensor_interval(previous, current, current.time_us + 1, timing, rates);
#else
        for (unsigned mask : {0U, 1U, 7U, 8U})
        {
            current.accelerometer_clipping = mask;
            for (bool available : {true, false})
            {
                current.accelerometer_clipping_available = available;
                verify_sensor_input(current, previous, current.time_us + 4000, timing, available);
                verify_sensor_input(current, previous, current.time_us + 4001, timing, available);
            }
        }
#endif
    }
    prior.m_group.sample = previous;
    prior.m_group.samples = 1;
    prior.m_group.time_us = 1000;
    prior.m_group.arrival_time_us = 1050;
    prior.m_group.first_source = source;
    Replies replies{};
#if FORMAL_ESKF_TEST_SEGMENT
    verify_sensor_aggregate(prior.m_group);
    replies.basis = Matrix3::identity();
    replies.basis(2, 0) = Scalar(0.3);
    for (auto norm : {Scalar(0.1), p.maximum_angle_rad, Scalar(2), std::numeric_limits<Scalar>::infinity()})
    {
        replies.norm = norm;
        verify_imu_segment(prior, sample.delta_angle_b, sample.delta_velocity_b, 4000, 3800, replies);
        verify_imu_segment(prior, sample.delta_angle_b, sample.delta_velocity_b, 4000, 15000, replies);
    }
#else
    Group sentinel{};
    sentinel.time_us = 731;
    replies.required = 3;
    replies.angle(0) = Scalar(0.1);
    replies.hold.velocity(1) = Scalar(3);
    replies.real.velocity(0) = Scalar(1);
    for (auto count : {0U, 1U, 32U})
    {
        auto owner = prior;
        owner.m_group.samples = count;
        if (!count)
        {
            owner.m_group = {};
        }
        for (auto hold : {0U, 200U})
        {
            Interval interval;
            interval.sample = sample;
            interval.sample.source.accelerometer_calibration += 1;
            interval.sample.time_us = interval.time_us = 5000 + hold;
            interval.arrival_time_us = 5500;
            interval.start_time_us = 1000;
            interval.hold_period_us = hold;
            interval.held_rate.angular_rate_b(0) = Scalar(2);
            interval.held_rate.specific_force_b(2) = Scalar(-9);
            for (unsigned variant = 0; variant < 7; ++variant)
            {
                auto responses = replies;
                responses.elapsed =
                    Scalar(owner.m_group.sample.angular_period_us + hold + sample.angular_period_us) * Scalar(1e-6);
                responses.scheduled = variant != 1;
                if (variant == 2)
                {
                    responses.logarithm = Status::domain_error;
                }
                if (variant == 3)
                {
                    responses.real.status = Status::non_finite_result;
                }
                if (variant == 4)
                {
                    responses.hold.status = Status::out_of_range;
                }
                auto u = interval;
                if (variant == 5)
                {
                    u.sample.accelerometer_clipping_available = false;
                }
                if (variant == 6)
                {
                    u.start_time_us = 999;
                }
                verify_imu_accumulation(owner, u, sentinel, responses);
            }
        }
    }
#endif
}
