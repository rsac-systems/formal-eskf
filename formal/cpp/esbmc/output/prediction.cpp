// SPDX-License-Identifier: BSD-3-Clause

#include "boundary.hpp"

namespace
{
using namespace output_boundary;
using Interval = imu_proof::Interval;
using Rates = formal_eskf::ImuSample<Backend>;
Interval expected_interval;
Rates mean;
Sample held_result, real_result, pending;
bool held_ok, real_ok;
unsigned advances, means, stores, additions, subtractions;
Vector rate_sum, published_rate;
Scalar held_duration, real_duration;
bool holding;
} // namespace

// Actual Matrix addition/subtraction are checked separately for these same
// scalar/backend types. The owner proves operands, evaluation order and exact
// publication for every possible primitive return, including NaN and infinity.
namespace formal_eskf::linalg
{
template <> output_proof::Vector output_proof::Vector::operator+(output_proof::Vector const & other) const
{
    expect_current(pending);
    check();
    __ESBMC_assert(stores == 1 && additions++ == 0 && subtractions == 0,
                   "Output rate addition follows successful history publication");
    for (std::size_t i = 0; i < 3; ++i)
    {
        __ESBMC_assert(same((*this)(i), mean.angular_rate_b(i)) &&
                           same(other(i), values[field::angular_correction_x + i]),
                       "Output rate addition uses measured rate and tracking correction");
    }
    return rate_sum;
}

template <> output_proof::Vector output_proof::Vector::operator-(output_proof::Vector const & other) const
{
    check();
    __ESBMC_assert(additions == 1 && subtractions++ == 0, "Output rate subtraction follows the complete addition");
    for (std::size_t i = 0; i < 3; ++i)
    {
        __ESBMC_assert(same((*this)(i), rate_sum(i)) && same(other(i), values[field::gyro_bias_x + i]),
                       "Output rate subtraction uses the sum and learned gyro bias");
    }
    return published_rate;
}
} // namespace formal_eskf::linalg

namespace formal_eskf::runtime
{
template <> ImuSample<output_proof::Backend> ImuInput<output_proof::Backend>::mean_rates() const
{
    check();
    __ESBMC_assert(means == 0 && advances == static_cast<unsigned>(holding),
                   "Output prediction requests mean rates once after successful hold");
    __ESBMC_assert(imu_proof::same_input(*this, expected_interval.sample),
                   "Output prediction forwards every integrated input field to mean rates");

    ++means;
    return mean;
}
} // namespace formal_eskf::runtime

namespace formal_eskf::runtime
{
template <>
bool OutputPredictor<output_proof::Backend, 64>::advance(Sample & candidate, ImuSample<output_proof::Backend> imu,
                                                         value_type dt) const
{
    check();
    __ESBMC_assert(this == owner && advances < 2 && same_sample(candidate, pending),
                   "Output prediction advances the complete staged candidate on its owner");

    bool const held = holding && advances == 0;
    for (std::size_t i = 0; i < 3; ++i)
    {
        __ESBMC_assert(same(imu.specific_force_b(i),
                            (held ? expected_interval.held_rate.specific_force_b(i) : mean.specific_force_b(i))) &&
                           same(imu.angular_rate_b(i),
                                (held ? expected_interval.held_rate.angular_rate_b(i) : mean.angular_rate_b(i))),
                       "Output prediction passes the selected held or real rate unchanged");
    }

    // These durations are finite and positive: periods are uint32, the real
    // interval is admitted, and a hold is called only for a nonzero period.
    // Exact IEEE equality therefore also establishes the original bit frame;
    // signed-zero and NaN payload distinctions cannot occur at this boundary.
    if (held)
    {
        __ESBMC_assert(std::isfinite(held_duration) && held_duration > Scalar{0} && dt == held_duration && means == 0,
                       "Output prediction forwards held duration before mean rates");
    }
    else
    {
        __ESBMC_assert(std::isfinite(real_duration) && real_duration > Scalar{0} && dt == real_duration && means == 1,
                       "Output prediction forwards real duration after mean rates");
    }

    bool const ok = held ? held_ok : real_ok;
    if (ok)
    {
        Sample const & result = held ? held_result : real_result;
        candidate.q_nb = result.q_nb;
        candidate.v_n = result.v_n;
        candidate.p_n = result.p_n;
        pending = candidate;
    }

    ++advances;
    return ok;
}
} // namespace formal_eskf::runtime

template <> void formal_eskf::runtime::RingBuffer<output_proof::Sample, 64>::push(Sample const & sample)
{
    check();
    __ESBMC_assert(this == &owner->m_history && stores == 0 && means == 1 && advances == (holding ? 2U : 1U) &&
                       real_ok && (!holding || held_ok),
                   "Output prediction publishes only after every propagation succeeds");

    pending.time_us = expected_interval.time_us;
    pending.start_time_us = expected_interval.start_time_us;
    pending.angular_period_us = expected_interval.sample.angular_period_us;
    __ESBMC_assert(same_sample(sample, pending), "Output prediction sends the full endpoint to typed storage");

    auto const length = integers[field::length];
    bool const full = integers[field::count] == length;
    integers[field::count] = full ? integers[field::count] : integers[field::count] + 1;
    integers[field::oldest] =
        full ? (integers[field::oldest] + 1 == length ? 0 : integers[field::oldest] + 1) : integers[field::oldest];
    integers[field::write] = integers[field::write] + 1 == length ? 0 : integers[field::write] + 1;
    __ESBMC_init_object(owner);
    restore_outer();
    capture_storage();
    ++stores;
}

void check_output_prediction(Output & object, Interval interval, Sample hold, Sample real, Rates rates,
                             bool hold_success, bool real_success, Vector sum, Vector rate)
{
    output_proof::bind_parameters(object);
    owner = &object;
    metadata(object);
    __ESBMC_assume(interval.sample.angular_period_us >= 3800 && interval.sample.angular_period_us <= 4200 &&
                   interval.sample.acceleration_period_us >= 3800 && interval.sample.acceleration_period_us <= 4200);
    capture();
    expected_interval = interval;
    held_duration = static_cast<Scalar>(interval.hold_period_us) * static_cast<Scalar>(1e-6);
    real_duration = static_cast<Scalar>(interval.sample.angular_period_us) * static_cast<Scalar>(1e-6);
    held_result = hold;
    real_result = real;
    held_ok = hold_success;
    real_ok = real_success;
    mean = rates;
    rate_sum = sum;
    published_rate = rate;
    pending = object.m_current;
    holding = interval.hold_period_us != 0;
    advances = means = stores = additions = subtractions = 0;
    auto expected_fault = fault;
    bool eligible = integers[field::time] != 0 && fault == Output::Fault::none;
    if (eligible && (interval.start_time_us != integers[field::time] || interval.time_us != interval.sample.time_us ||
                     interval.time_us <= interval.start_time_us))
    {
        eligible = false;
        expected_fault = Output::Fault::epoch_mismatch;
    }

    bool const full = integers[field::count] == integers[field::length];
    if (eligible && full && object.m_history.m_samples[integers[field::oldest]].time_us > integers[field::fusion_time])
    {
        eligible = false;
        expected_fault = Output::Fault::history_loss;
    }

    if (eligible && integers[field::count] + 1 >= integers[field::length])
    {
        // The next retained sample is one logical ring position after oldest
        // when full. Eligibility establishes a nonzero configured length.
        auto const index = full ? (integers[field::oldest] + 1) % integers[field::length] : integers[field::oldest];
        auto const lag = interval.time_us - object.m_history.m_samples[index].time_us;
        if (lag < integers[field::minimum_lag] || lag > profile::history::maximum_lag_us)
        {
            eligible = false;
            expected_fault = Output::Fault::lag_out_of_range;
        }
    }

    bool const run_real = eligible && (!holding || held_ok);
    bool const expected = run_real && real_ok;
    if (eligible && !expected)
    {
        expected_fault = Output::Fault::numerical_failure;
    }

    rebase_prepared = false;
    bool const accepted = object.predict(interval);
    __ESBMC_assert(accepted == expected &&
                       advances == static_cast<unsigned>(eligible && holding) + static_cast<unsigned>(run_real) &&
                       means == static_cast<unsigned>(run_real) && stores == static_cast<unsigned>(expected) &&
                       additions == static_cast<unsigned>(expected) && subtractions == static_cast<unsigned>(expected),
                   "Output prediction exact guard precedence, segment order and publication count");

    fault = expected_fault;
    if (expected)
    {
        expect_current(pending);
        for (std::size_t i = 0; i < 3; ++i)
        {
            values[field::propagated_rate_x + i] = published_rate(i);
        }
    }

    check();
    __ESBMC_assert(imu_proof::same_input(interval.sample, expected_interval.sample) &&
                       interval.time_us == expected_interval.time_us &&
                       interval.start_time_us == expected_interval.start_time_us &&
                       interval.hold_period_us == expected_interval.hold_period_us &&
                       interval.arrival_time_us == expected_interval.arrival_time_us,
                   "Output prediction preserves integrated input and interval epochs");

    for (std::size_t i = 0; i < 3; ++i)
    {
        __ESBMC_assert(same(interval.held_rate.specific_force_b(i), expected_interval.held_rate.specific_force_b(i)) &&
                           same(interval.held_rate.angular_rate_b(i), expected_interval.held_rate.angular_rate_b(i)),
                       "Output prediction preserves held input rates");
    }

    output_proof::check_parameters(object);
}

void verify_output_prediction(Output object, Interval interval, Sample hold, Sample real, Rates rates,
                              bool hold_success, bool real_success, Vector sum, Vector rate)
{
    check_output_prediction(object, interval, hold, real, rates, hold_success, real_success, sum, rate);
}
