// SPDX-License-Identifier: BSD-3-Clause

#include "imu_accumulation.hpp"

using namespace accumulation_proof;

using Rates = formal_eskf::ImuSample<Linalg>;

struct HoldTrace
{
    Input const * previous;
    Rates rates;
    unsigned calls;
};

HoldTrace hold_trace;

// verify_sensor_input checks the conversion on the admitted sample.
// A hold may consume any result, but only from that previous sample.
namespace formal_eskf::runtime
{
template <> Rates ImuInput<Linalg>::mean_rates() const
{
    ++hold_trace.calls;
    __ESBMC_assert(same_input(*this, *hold_trace.previous), "Use prior sample rates for the hold");
    return hold_trace.rates;
}
} // namespace formal_eskf::runtime

void verify_sensor_interval(Input previous, Input sample, std::uint64_t arrival, ImuTiming timing, Rates reply)
{
    __ESBMC_assume(valid_imu_timing(timing) && previous.time_us < sample.time_us && previous.angular_period_us > 0 &&
                   previous.acceleration_period_us > 0);
    auto const elapsed = sample.time_us - previous.time_us;
    __ESBMC_assume(elapsed <= timing.maximum_interval_us && elapsed >= timing.minimum_period_us);
    auto const prior = previous;
    auto const old = sample;
    hold_trace = {&prior, reply, 0};
    auto const interval = imu_interval(previous, sample, arrival, timing);
    auto const gap = elapsed > old.angular_period_us ? elapsed - old.angular_period_us : 0;
    bool const hold = gap > timing.gap_tolerance_us;
    __ESBMC_assert(interval.start_time_us == prior.time_us && interval.time_us == old.time_us &&
                       interval.arrival_time_us == arrival && same_input(interval.sample, old) &&
                       interval.hold_period_us == (hold ? gap : 0),
                   "Acquisition, interval start, arrival and hold remain distinct");
    auto const expected = hold ? reply : Rates{};
    __ESBMC_assert(hold_trace.calls == unsigned(hold) &&
                       same_vector(interval.held_rate.angular_rate_b, expected.angular_rate_b) &&
                       same_vector(interval.held_rate.specific_force_b, expected.specific_force_b),
                   "Only a positive gap above tolerance uses the prior sample rates");
    __ESBMC_assert(same_input(old, sample) && same_input(prior, previous),
                   "Hold construction preserves both input records");
}

#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
