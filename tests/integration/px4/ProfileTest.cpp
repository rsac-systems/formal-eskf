// SPDX-License-Identifier: BSD-3-Clause
#include "ModuleTest.hpp"

#include <bit>
#include <deque>
#include <matrix/matrix/math.hpp>
#include <px4_platform_common/param.h>

namespace formal_eskf::testing
{
namespace
{
namespace profile = formal_eskf::px4::profile;

template <typename Matrix> bool same_bits(Matrix const & a, Matrix const & b)
{
    for (std::size_t r = 0; r < Matrix::row_count; ++r)
    {
        for (std::size_t c = 0; c < Matrix::column_count; ++c)
        {
            if (std::bit_cast<std::uint64_t>(a(r, c)) != std::bit_cast<std::uint64_t>(b(r, c)))
            {
                return false;
            }
        }
    }
    return true;
}

// Independent chronological ledger of the specified rounded-count/strict-time
// schedule. No production history/accumulator helper supplies expected endpoints.
struct AggregateSchedule
{
    double mean = .005, target = .010, minimum = .005;
    unsigned required = 2, samples = 0, duration_us = 0;

    bool append(unsigned angular_us, unsigned held_us = 0)
    {
        ++samples;
        duration_us += angular_us + held_us;
        mean = .9 * mean + .1 * (double(angular_us) * 1e-6);
        bool const emit =
            (samples >= required && double(duration_us) * 1e-6 > minimum) || double(duration_us) * 1e-6 > target;
        if (emit)
        {
            required = std::max(1U, unsigned(.010 / mean + .5));
            target = double(required) * mean;
            minimum = std::max(double(required - 1) * mean, .5 * mean);
            samples = duration_us = 0;
        }
        return emit;
    }
};
} // namespace

void profile_timing(ProfileTiming timing)
{
    ImuFixture test;
    auto & session = test.filter.m_session;
    std::deque<std::uint64_t> pending;
    AggregateSchedule schedule;
    auto const seed = test.imu.timestamp_sample;
    std::uint64_t expected_fusion = seed;
    unsigned emitted = 0, predicted = 0, raw_only = 0;
    unsigned const length = ESKF_CFG_IMU_ACCUMULATION ? 29
                                                      : 1 + (200000 + profile::history::minimum_period_us - 1) /
                                                                profile::history::minimum_period_us;
    expect(session.imu_history().configuration().imu_length == length,
           "retention length follows the declared worst admitted interval and delay");
    auto const & noise = session.estimator_parameters().process_noise;
    expect(noise.specific_force_variance(0) ==
                   (ESKF_CFG_IMU_ACCUMULATION ? ESKF_CFG_AGG_ACCEL_VARIANCE : ESKF_CFG_ACCEL_VARIANCE) &&
               noise.angular_rate_variance(0) ==
                   (ESKF_CFG_IMU_ACCUMULATION ? ESKF_CFG_AGG_GYRO_VARIANCE : ESKF_CFG_GYRO_VARIANCE),
           "declared effective variances reach the estimator without count or nominal-rate scaling");
    for (unsigned i = 0; i < 800; ++i)
    {
        unsigned period = profile::input_period_us;
        if (timing == ProfileTiming::minimum || (timing == ProfileTiming::jitter && i % 3 == 0))
        {
            period = profile::history::minimum_period_us;
        }
        if (timing == ProfileTiming::maximum || (timing == ProfileTiming::jitter && i % 3 == 2))
        {
            period = profile::history::maximum_period_us;
        }
        test.imu.delta_angle_dt = test.imu.delta_velocity_dt = period;
        test.imu.delta_velocity[2] = float(-9.80665 * period * 1e-6);
        auto const covariance = session.covariance();
        auto const attempts = session.m_prediction_attempts;
        auto const endpoint = test.imu.timestamp_sample + period;
        bool const emits = !ESKF_CFG_IMU_ACCUMULATION || schedule.append(period);
        if (emits)
        {
            ++emitted;
            pending.push_back(endpoint);
        }
        bool const predicts =
            ESKF_CFG_IMU_ACCUMULATION ? (!pending.empty() && endpoint - pending.front() >= 200000) : emitted >= length;
        if (predicts)
        {
            expected_fusion = pending.front();
            pending.pop_front();
            ++predicted;
        }
        test.step(period);
        expect(!session.fault() && session.output_predictor().current().time_us == endpoint &&
                   session.fusion_time_us() == expected_fusion && session.statistics().predictions == predicted &&
                   session.m_prediction_attempts == attempts + predicts,
               "independent event ledger matches current propagation and at most one delayed prediction per input");
        if (!predicts)
        {
            ++raw_only;
            expect(same_bits(session.covariance(), covariance),
                   "raw-only callbacks perform no covariance work or hidden correction");
        }
        else
        {
            expect(session.output_predictor().fusion_time_us() == expected_fusion &&
                       session.imu_history().fusion_time_us() == expected_fusion,
                   "feedback and acknowledgment use the exact selected main endpoint");
        }
        expect(session.imu_history().entries() <= length && session.output_predictor().entries() <= length,
               "actual retained records fit configured fixed capacity through repeated wraps");
    }
    expect(predicted > 150 && raw_only > 0 && session.statistics().gaps == 0,
           "the fixture reaches mature wrapped history without fabricated holds");
}

void profile_source()
{
    std::int32_t const gravity = 0;
    expect(param_set_no_notification(param_find("FESKF_GRAV_EN"), &gravity) == 0,
           "exclude observation corrections while checking source-reset ownership");
    ImuFixture test;
    auto & session = test.filter.m_session;
    for (unsigned i = 0; i < 500; ++i)
    {
        test.step();
    }
    session.m_state.b_a = FormalEskf::vector3(.01, -.02, .03);
    session.m_state.b_g = FormalEskf::vector3(-.001, .002, -.003);
    ++test.imu.accel_device_id;
    ++test.imu.gyro_calibration_count;
    test.step();
    auto const change_time = test.imu.timestamp_sample;
    expect(!session.fault() && session.imu_history().source().accelerometer_id == test.imu.accel_device_id &&
               session.imu_history().source().gyroscope_calibration == test.imu.gyro_calibration_count &&
               linalg::max_abs(session.state().b_a) == 0 && linalg::max_abs(session.state().b_g) == 0 &&
               session.fusion_time_us() < change_time,
           "admitted ingress resets the changed biases before the source event reaches delayed fusion");
    auto const accel = FormalEskf::vector3(.04, -.03, .02);
    auto const gyro = FormalEskf::vector3(-.004, .003, -.002);
    session.m_state.b_a = accel;
    session.m_state.b_g = gyro;
    for (unsigned i = 0; i < 500; ++i)
    {
        test.step();
        expect(!session.fault() && same_bits(session.state().b_a, accel) && same_bits(session.state().b_g, gyro),
               "delayed consumption never replays the source reset over replacement estimates");
    }
    expect(session.fusion_time_us() > change_time && session.statistics().predictions > 100,
           "source event drains through real delayed prediction and repeated ring wraps");
}

void profile_aggregate_motion()
{
#if ESKF_CFG_IMU_ACCUMULATION
    ImuFixture test;
    auto & session = test.filter.m_session;
    AggregateSchedule schedule;
    matrix::Dcm<double> rotation;
    matrix::Vector3<double> velocity{};
    unsigned samples = 0, angle_us = 0, force_us = 0, clipping = 0;
    unsigned emitted = 0, mixed_groups = 0, held_groups = 0;
    bool accel_changed = false, gyro_changed = false, held = false;
    auto source = session.imu_history().source();
    auto first_source = source;
    auto const seed = test.imu.timestamp_sample;
    std::uint64_t start = seed;

    struct Event
    {
        std::uint64_t time;
        bool excluded;
    };

    std::deque<Event> pending;
    auto append = [&](matrix::Vector3<double> const & angle, matrix::Vector3<double> const & force)
    {
        // Independent PX4 rotation implementation, not formal-eskf Exp/Log.
        matrix::Dcm<double> const increment{matrix::AxisAngle<double>{angle}};
        rotation = rotation * increment;
        velocity = increment.transpose() * velocity + (force + increment.transpose() * force) * .5;
    };
    auto previous_angle = matrix::Vector3<double>{0., 0., 0.};
    auto previous_force = matrix::Vector3<double>{0., 0., double(test.imu.delta_velocity[2])};
    for (unsigned i = 0; i < 500; ++i)
    {
        unsigned const angular_dt = i % 3 == 0 ? 3800 : i % 3 == 1 ? 4000 : 4200;
        unsigned const force_dt = angular_dt == 4000 ? 3950 : angular_dt;
        unsigned const hold = i == 17 ? 1000 : 0;
        auto const previous_source = source;
        if (hold != 0)
        {
            append(previous_angle * (double(hold) / test.imu.delta_angle_dt),
                   previous_force * (double(hold) / test.imu.delta_velocity_dt));
            held = true;
        }
        test.imu.delta_angle_dt = angular_dt;
        test.imu.delta_velocity_dt = force_dt;
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            test.imu.delta_angle[axis] = axis == i % 3 ? .002f : -.0003f;
            test.imu.delta_velocity[axis] =
                axis == 2 ? float(-9.80665 * force_dt * 1e-6) : float((axis == i % 2 ? .2 : -.1) * force_dt * 1e-6);
        }
        test.imu.delta_velocity_clipping = i == 11 ? 1 : i == 12 ? 2 : 0;
        if (i == 5)
        {
            ++test.imu.accel_device_id;
        }
        if (i == 6)
        {
            ++test.imu.gyro_calibration_count;
        }
        accel_changed |= source.accelerometer_id != test.imu.accel_device_id;
        gyro_changed |= source.gyroscope_calibration != test.imu.gyro_calibration_count;
        source.accelerometer_id = test.imu.accel_device_id;
        source.gyroscope_calibration = test.imu.gyro_calibration_count;
        if (samples == 0)
        {
            first_source = hold != 0 ? previous_source : source;
        }
        previous_angle = matrix::Vector3<double>{double(test.imu.delta_angle[0]), double(test.imu.delta_angle[1]),
                                                 double(test.imu.delta_angle[2])};
        previous_force = matrix::Vector3<double>{double(test.imu.delta_velocity[0]), double(test.imu.delta_velocity[1]),
                                                 double(test.imu.delta_velocity[2])};
        append(previous_angle, previous_force);
        ++samples;
        angle_us += angular_dt + hold;
        force_us += force_dt + hold;
        clipping |= test.imu.delta_velocity_clipping;
        bool const emit = schedule.append(angular_dt, hold);
        auto const endpoint = test.imu.timestamp_sample + angular_dt + hold;
        if (emit)
        {
            pending.push_back({endpoint, accel_changed || gyro_changed || held});
        }
        auto const gravity_samples = session.gravity().samples;
        test.step(angular_dt + hold);
        expect(!session.fault() && bool(session.m_imu_history.emitted()) == emit,
               "source, clipping and held-input events retain the independent group emission schedule");
        if (emit)
        {
            ++emitted;
            mixed_groups += accel_changed || gyro_changed;
            held_groups += held;
            auto const & actual = *session.m_imu_history.emitted();
            auto const & a = actual.sample.delta_angle_b;
            matrix::Dcm<double> const actual_rotation{
                matrix::AxisAngle<double>{matrix::Vector3<double>{a(0), a(1), a(2)}}};
            double rotation_error = 0., force_error = 0.;
            for (unsigned row = 0; row < 3; ++row)
            {
                force_error = std::max(force_error, std::abs(actual.sample.delta_velocity_b(row) - velocity(row)));
                for (unsigned column = 0; column < 3; ++column)
                {
                    rotation_error =
                        std::max(rotation_error, std::abs(actual_rotation(row, column) - rotation(row, column)));
                }
            }
            expect(rotation_error < 1e-11 && force_error < 1e-11 && actual.samples == samples &&
                       actual.start_time_us == start && actual.time_us == endpoint &&
                       actual.sample.angular_period_us == angle_us &&
                       actual.sample.acceleration_period_us == force_us && actual.accelerometer_clipping == clipping &&
                       actual.accelerometer_changed == accel_changed && actual.gyroscope_changed == gyro_changed &&
                       actual.has_hold == held && actual.first_source.matches(first_source) &&
                       actual.sample.source.matches(source) && actual.arrival_time_us == endpoint + 700,
                   "actual emitted body-frame aggregate preserves noncommuting motion, unequal durations and all "
                   "provenance");
            start = endpoint;
            rotation = matrix::Dcm<double>{};
            velocity = {};
            samples = angle_us = force_us = clipping = 0;
            accel_changed = gyro_changed = held = false;
        }
        if (!pending.empty() && endpoint - pending.front().time >= 200000)
        {
            if (pending.front().excluded)
            {
                expect(session.gravity().samples == gravity_samples,
                       "mixed-source or held aggregates cannot create a real gravity observation");
            }
            pending.pop_front();
        }
    }
    expect(emitted > 150 && mixed_groups > 0 && held_groups == 1 && session.gravity().samples > 0,
           "motion fixture reaches wrapped histories, real gravity observations and excluded partial-group events");
#else
    expect(false, "aggregate motion requires the compiled accumulator");
#endif
}

void profile_fault(bool feedback)
{
    ImuFixture test;
    auto & session = test.filter.m_session;
    for (unsigned i = 0; i < 500; ++i)
    {
        test.step();
    }
    auto const before = session.fusion_time_us();
    auto const completed = session.output_predictor().fusion_time_us();
    expect(!session.fault() && session.statistics().predictions > 0,
           "failure begins after real profile-specific prediction and feedback");
    if (feedback)
    {
        // Preserve storage/payload, but remove the required endpoint tag.
        auto & history = session.m_output.m_history;
        for (std::size_t i = 0; i < history.get_length(); ++i)
        {
            if (history[i].time_us > completed && history[i].time_us - completed < 100000)
            {
                history[i].time_us += 1;
            }
        }
    }
    else
    {
        test.imu.delta_angle_clipping = vehicle_imu_s::CLIPPING_Z;
    }
    for (unsigned i = 0; i < 10 && !session.fault(); ++i)
    {
        test.step();
    }
    expect(session.fault() && !session.output_validity(clock_us).healthy &&
               session.output_predictor().fusion_time_us() == completed &&
               (feedback ? session.fusion_time_us() > before : session.fusion_time_us() == before),
           "invalid ingress cannot advance main state; missing feedback retains prior stage commits but no completion");
    auto const operation = feedback ? runtime::InsOperation::output_feedback : runtime::InsOperation::input;
    expect(session.m_failure_operation == operation && session.statistics().errors == 1,
           "the first failed phase owns the terminal diagnostic exactly once");
    auto const state = session.state();
    auto const covariance = session.covariance();
    auto const committed = session.fusion_time_us();
    auto const predictions = session.statistics().predictions;
    test.imu.delta_angle_clipping = 0;
    for (unsigned tick = 0; tick < 20; ++tick)
    {
        test.step();
        expect(session.fault() && session.statistics().predictions == predictions &&
                   session.m_failure_operation == operation && session.statistics().errors == 1 &&
                   session.fusion_time_us() == committed && same_bits(session.covariance(), covariance) &&
                   same_bits(session.state().p_n, state.p_n) && same_bits(session.state().v_n, state.v_n) &&
                   same_bits(session.state().q_nb.coefficients(), state.q_nb.coefficients()),
               "valid data after failure cannot clear the latch, replace its origin or modify earlier commits");
    }
}
} // namespace formal_eskf::testing
