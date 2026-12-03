// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/prediction_protocol.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible prediction witness"); }

float nondet_float() { std::abort(); }

namespace
{
using namespace prediction_protocol_proof;

enum class Failure
{
    none,
    hold,
    bias,
    prediction,
    timing,
    selection,
    heading,
    gnss,
    health,
    height,
    gravity,
    simultaneous
};

void populate(Session & session)
{
    session.m_time_us = session.m_covariance_time_us = 100000;
    session.m_completed_fusion_us = 90000;
    session.m_filtered_imu_source = {11, 13, 1, 2};
    session.m_gravity_source = {23, 29, 3, 4};
    session.m_gravity_clipping_available = true;
    session.m_gravity_conditions = {Status::success, true, true};
    session.m_gravity.active = true;
    session.m_gravity.clipping_available = false;
    session.m_gravity.samples = 17;
    session.m_gravity.corrections = 19;
    session.m_gravity.interval_us = 12000;
    auto & sampler = session.m_gravity.sampler;
    sampler.m_magnitude.m_initialized = true;
    sampler.m_magnitude.m_filtered_specific_force_b(2) = -9.7;
    sampler.m_delta_velocity(1) = -0.25;
    sampler.m_samples = 3;
    sampler.m_interval_us = 7000;
    sampler.m_clipping_mask = 5;
    sampler.m_average_period_us = 2300.;
    sampler.m_required_samples = 4;
    sampler.m_target_period_us = 9200.;
    sampler.m_minimum_period_us = 6900.;
    auto & heading = session.m_magnetic.heading;
    heading.m_acceleration(0) = 2.;
    heading.m_state = {0.2, -0.1, 2., true, true, true};
    heading.m_heading_seed_pending = true;
    auto & health = session.m_vertical_health.m_state;
    health.bad_sample = health.bad_clipping = health.bad_vertical_acceleration = true;
    health.clip_count = {3, 5, 7};
    health.last_bad_time_us = 80000;
    health.last_good_time_us = 70000;
    health.last_update_time_us = 100000;
    auto & report = session.m_reports[unsigned(Session::Group::gravity)];
    report.epoch.raw_time_us = 99000;
    report.innovation[2] = 4.;
    report.last_correction_us = 80000;
    report.last_reset_us = 70000;
    report.counts = {17, 19, 23, 29, 31, 37, 41};
    session.m_average_imu_interval = 0.003;
    session.m_failure_operation = Operation::gravity;
    session.m_failure_status = Status::domain_error;
    session.m_statistics.errors = 3;
    session.m_fault_count = 5;
}

Results outcomes(Failure failure)
{
    Results results{};
    results.begin_observations = true;
    results.context.time_us = 99000;
    results.context.land = {98000, true, false, false, true};
    results.rates.specific_force_b(2) = -9.8;
    results.rates.angular_rate_b(0) = 0.1;
    results.acceleration(0) = 3.;
    results.average_interval = 0.004;
    results.acceleration_permissions = {false, true, false};
    results.selection.operation = Operation::observation_selection;
    results.gnss.operation = Operation::vertical_health;
    results.height.operation = Operation::gravity;
    results.gravity.operation = Operation::magnetic;
    unsigned tag = 1;
    for (auto effect : {&results.hold_result, &results.prediction_result, &results.selection.estimate,
                        &results.gnss.estimate, &results.height.estimate, &results.gravity.estimate})
    {
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            effect->state.p_n(axis) = double(tag + axis);
            effect->state.b_a(axis) = 0.1 * double(tag + axis);
        }
        Covariance covariance;
        for (unsigned row = 0; row < 15; ++row)
        {
            for (unsigned column = 0; column < 15; ++column)
            {
                covariance(row, column) = double(1000 * tag + 15 * row + column);
            }
        }
        covariance(14, 13) = -0.;
        covariance(13, 14) = std::numeric_limits<double>::quiet_NaN();
        effect_covariance(*effect) = covariance_projection(covariance);
        ++tag;
    }

    switch (failure)
    {
    case Failure::none:
        break;
    case Failure::hold:
        results.hold = Status::out_of_range;
        break;
    case Failure::bias:
        results.bias = Status::non_finite_input;
        break;
    case Failure::prediction:
        results.prediction = Status::domain_error;
        break;
    case Failure::timing:
        results.begin_observations = false;
        break;
    case Failure::selection:
        results.selection.status = Status::non_finite_result;
        break;
    case Failure::heading:
        results.heading = Status::out_of_range;
        break;
    case Failure::gnss:
        results.gnss.status = Status::non_finite_result;
        break;
    case Failure::health:
        results.health = Status::domain_error;
        break;
    case Failure::height:
        results.height.status = Status::out_of_range;
        break;
    case Failure::gravity:
        results.gravity.status = Status::non_finite_input;
        break;
    case Failure::simultaneous:
        results.bias = Status::domain_error;
        results.prediction = Status::non_finite_result;
        results.selection.status = results.gnss.status = results.height.status = results.gravity.status =
            Status::out_of_range;
        results.heading = results.health = Status::non_finite_input;
        break;
    }
    return results;
}
} // namespace

int main()
{
    // Every storage coefficient participates in the passive oracle. Signed zero
    // is retained and NaNs compare by classification, not payload.
    Covariance first, second;
    for (unsigned row = 0; row < 15; ++row)
    {
        for (unsigned column = 0; column < 15; ++column)
        {
            second(row, column) = 1.;
            __ESBMC_assert(!same_covariance(first, second), "Prediction observer covers every covariance cell");
            for (unsigned watched = 0; watched < 15; ++watched)
            {
                __ESBMC_assert(bool(same_covariance_row(first, second, watched)) == (watched != row),
                               "Prediction row partitions cover precisely their fifteen coefficients");
            }
            second(row, column) = -0.;
            __ESBMC_assert(!same_covariance(first, second), "Prediction observer distinguishes signed zero");
            first(row, column) = second(row, column) = std::numeric_limits<double>::quiet_NaN();
            __ESBMC_assert(same_covariance(first, second), "Prediction observer preserves NaN classification");
            first(row, column) = second(row, column) = 0.;
        }
    }
    for (unsigned index = 0; index < unsigned(Stop::count); ++index)
    {
        for (bool hold : {false, true})
        {
            auto results = outcomes(Failure::simultaneous);
            results.hold = results.bias = results.prediction = results.heading = results.health = Status::domain_error;
            results.selection.status = results.gnss.status = results.height.status = results.gravity.status =
                Status::non_finite_result;
            results.begin_observations = false;
            auto const stop = static_cast<Stop>(index);
            if (!select_stop(results, stop, hold))
            {
                __ESBMC_assert(stop == Stop::hold && !hold, "Only an absent hold excludes its failure partition");
                continue;
            }
            bool const successes[] = {
                !hold || formal_eskf::succeeded(results.hold),    formal_eskf::succeeded(results.bias),
                formal_eskf::succeeded(results.prediction),       results.begin_observations,
                formal_eskf::succeeded(results.selection.status), formal_eskf::succeeded(results.heading),
                formal_eskf::succeeded(results.gnss.status),      formal_eskf::succeeded(results.health),
                formal_eskf::succeeded(results.height.status),    formal_eskf::succeeded(results.gravity.status)};
            unsigned first_failure = 0;
            for (unsigned stage = 0; stage < 10; ++stage)
            {
                if (!successes[stage])
                {
                    first_failure = stage + 1;
                    break;
                }
            }
            __ESBMC_assert(first_failure == index, "Every partition selects exactly its declared first failure");
            Session session{session_proof::profile::session_parameters<Session>()};
            populate(session);
            auto & interval = session.m_imu_history.m_samples.m_samples[63];
            interval.start_time_us = 100000;
            interval.sample.time_us = interval.time_us = hold ? 105000 : 104000;
            interval.hold_period_us = hold ? 1000 : 0;
            interval.sample.angular_period_us = 4000;
            interval.sample.acceleration_period_us = 2000;
            check_prediction(session, interval, results);
        }
    }
    for (bool hold : {false, true})
    {
        for (bool source_change : {false, true})
        {
            for (bool clipping_available : {false, true})
            {
                for (unsigned clipping : {0U, 1U, 7U})
                {
                    for (auto failure : {Failure::none, Failure::hold, Failure::bias, Failure::prediction,
                                         Failure::timing, Failure::selection, Failure::heading, Failure::gnss,
                                         Failure::health, Failure::height, Failure::gravity, Failure::simultaneous})
                    {
                        Interval interval;
                        interval.start_time_us = 100000;
                        interval.sample.time_us = interval.time_us = hold ? 105000 : 104000;
                        interval.arrival_time_us = interval.time_us + 100;
                        interval.sample.angular_period_us = 4000;
                        interval.sample.acceleration_period_us = 2000;
                        interval.sample.accelerometer_clipping = clipping;
                        interval.sample.gyroscope_clipping = clipping == 7;
                        interval.sample.accelerometer_clipping_available = clipping_available;
                        interval.sample.source = source_change ? formal_eskf::runtime::ImuSource{17, 19, 3, 4}
                                                               : formal_eskf::runtime::ImuSource{11, 13, 1, 2};
                        interval.hold_period_us = hold ? 1000 : 0;
                        for (unsigned slot : {0U, 31U, 63U})
                        {
                            Session borrowed{session_proof::profile::session_parameters<Session>()};
                            populate(borrowed);
                            borrowed.m_imu_history.m_samples.m_samples[slot] = interval;
#if defined(FORMAL_ESKF_TEST_PREDICTION_PHASES)
                            auto const results = outcomes(failure);
                            for (unsigned phase = 0; phase < 4; ++phase)
                            {
                                Session candidate{session_proof::profile::session_parameters<Session>()};
                                populate(candidate);
                                candidate.m_imu_history.m_samples.m_samples[slot] = interval;
                                if (phase > 1)
                                {
                                    candidate.m_time_us = candidate.m_covariance_time_us = interval.sample.time_us;
                                }
                                if (phase == 1)
                                {
                                    candidate.m_imu_context = results.context;
                                }
                                check_phase(candidate, candidate.m_imu_history.m_samples.m_samples[slot], results,
                                            phase);
                            }
#endif
                            check_prediction(borrowed, borrowed.m_imu_history.m_samples.m_samples[slot],
                                             outcomes(failure));
                        }
                    }
                }
            }
        }
    }
}
