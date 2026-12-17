// SPDX-License-Identifier: BSD-3-Clause

#include "observation_block.hpp"

namespace clock_proof
{
using namespace selection_proof;
using Interval = Observations::interval_type;
namespace profile = session_proof::profile::history;
static_assert(profile::timing.minimum_period_us == 3800 && profile::timing.maximum_period_us == 4200 &&
              profile::timing.filter_interval_us == 4000 && profile::timing.maximum_lag_us == 300000 &&
              profile::observation_timing.interval_history_weight == 0.99 &&
              profile::observation_timing.interval_sample_weight == 0.01);

Observations const * receiver;
Context response;
std::uint64_t endpoint, age;
unsigned calls;

bool eligible(ObservationFrame const & frame, Interval const & interval)
{
    auto const end = interval.time_us;
    auto const & sample = interval.sample;
    if (end > frame.latest || end <= frame.fusion)
    {
        return false;
    }
    auto const lag = frame.latest - end;
    return frame.seed != 0 && frame.latest != frame.advanced && interval.start_time_us == frame.fusion &&
           sample.time_us == end && lag >= frame.configuration.minimum_lag_us && lag <= 300000 &&
           sample.angular_period_us >= 3800 && sample.angular_period_us <= 4200 &&
           sample.acceleration_period_us >= 3800 && sample.acceleration_period_us <= 4200;
}
} // namespace clock_proof

namespace formal_eskf::runtime
{
// The independent context-search profiles supply the value, including stale
// and unknown flags. The prediction wrapper must forward it without masking.
template <>
clock_proof::Context clock_proof::Observations::lookup_context(std::uint64_t time, std::uint64_t maximum_age) const
{
    using namespace clock_proof;
    __ESBMC_assert(this == receiver && time == endpoint && maximum_age == age && calls == 0,
                   "Use the actual delayed endpoint and caller age for the sole lookup");
    ++calls;
    return response;
}
} // namespace formal_eskf::runtime

namespace clock_proof
{
void check(Observations & history, Interval const & interval, Context const & result, std::uint64_t maximum_age)
{
    history.m_timing = profile::observation_timing;
    history.m_filter_timing = profile::timing;
    __ESBMC_assume(history.m_average_period_us >= 3800. && history.m_average_period_us <= 4200.);
    ObservationBlock block(history);
    auto & frame = block.frame;
    auto const ready = eligible(frame, interval);
    receiver = &history;
    endpoint = interval.time_us;
    age = maximum_age;
    response = result;
    calls = 0;

    __ESBMC_assert(history.next_fusion(interval) == ready, "Inclusive lag and independent gyro and force windows");
    auto const context = history.prediction_context(interval, maximum_age);
    __ESBMC_assert(calls == unsigned(ready) && session_proof::same_context(context, ready ? result : Context{}),
                   "Only an eligible delayed interval can consume context");
    block.check(history);

    bool const accepted = history.begin_fusion(interval);
    __ESBMC_assert(accepted == ready, "Commit exactly the interval accepted for prediction");
    if (ready)
    {
        auto const & sample = interval.sample;
        auto const period = 0.5 * (double(sample.angular_period_us) + double(sample.acceleration_period_us));
        frame.average = 0.99 * frame.average + 0.01 * period;
        frame.fusion = endpoint;
        frame.advanced = frame.latest;
        __ESBMC_assert(!history.next_fusion(interval), "The same real endpoint cannot advance fusion twice");
    }
    block.check(history);
    receiver = nullptr;
}
} // namespace clock_proof

void verify_session_observation_clock(session_proof::Observations history, clock_proof::Interval interval,
                                      session_proof::Context result, std::uint64_t maximum_age)
{
    clock_proof::check(history, interval, result, maximum_age);
}

// The guard bounds each independent duration. Establish closure of the
// binary64 recurrence separately from the storage frames.
void verify_session_observation_period(session_proof::Observations history, double average, std::uint32_t gyro,
                                       std::uint32_t accel)
{
    __ESBMC_assume(average >= 3800. && average <= 4200.);
    __ESBMC_assume(gyro >= 3800 && gyro <= 4200 && accel >= 3800 && accel <= 4200);
    auto const period = (double(gyro) + double(accel)) / 2.;
    history.m_average_period_us = 0.99 * average + 0.01 * period;
    auto const mean = history.m_average_period_us;
    __ESBMC_assert(mean >= 3800. && mean <= 4200., "The seeded period interval is inductive");
    auto const half = history.half_period_us();
    __ESBMC_assert(half == static_cast<std::uint32_t>(mean) / 2 && half >= 1900 && half <= 2100,
                   "The next ingress freezes the truncated half of the updated mean");
}
