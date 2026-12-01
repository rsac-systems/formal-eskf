// SPDX-License-Identifier: BSD-3-Clause

#include <formal_eskf/runtime/history/timing.hpp>

extern void __ESBMC_assert(bool, char const *);

namespace timing_proof
{
using namespace formal_eskf::runtime;

bool timing_domain(ImuTiming const & t)
{
    return 0 < t.minimum_period_us && t.minimum_period_us <= t.filter_interval_us &&
           t.filter_interval_us <= t.maximum_period_us && t.maximum_period_us <= t.maximum_interval_us &&
           t.filter_interval_us <= 2147483647U && t.gap_tolerance_us <= t.maximum_interval_us && t.maximum_lag_us != 0;
}

struct Plan
{
    bool accepted{};
    TimingConfiguration configuration{};
};

Plan expected(TimingParameters const & p, ImuTiming const & t, std::size_t capacity)
{
    Plan result;
    if (!timing_domain(t) || capacity < 2 || p.filter_interval_us != static_cast<std::int32_t>(t.filter_interval_us) ||
        p.fusion_delay_ms <= 0 || p.gnss_delay_ms < 0 || p.magnetic_delay_ms < 0 || p.barometer_delay_ms < 0)
    {
        return result;
    }

    auto & c = result.configuration;
    c.minimum_lag_us = std::uint64_t(p.fusion_delay_ms) * 1000;
    c.gnss_delay_us = std::uint64_t(p.gnss_delay_ms) * 1000;
    c.magnetic_delay_us = std::uint64_t(p.magnetic_delay_ms) * 1000;
    c.barometer_delay_us = std::uint64_t(p.barometer_delay_ms) * 1000;
    // Every source must fit separately; no production maximum reduction is used.
    std::uint64_t const half_period = t.maximum_period_us / 2;
    if (c.minimum_lag_us > t.maximum_lag_us ||
        c.minimum_lag_us < t.gnss_arrival_age_us + c.gnss_delay_us + half_period ||
        c.minimum_lag_us < t.magnetic_arrival_age_us + c.magnetic_delay_us + half_period ||
        c.minimum_lag_us < t.barometer_arrival_age_us + c.barometer_delay_us + half_period)
    {
        return result;
    }

    // Euclidean quotient/remainder define the minimum covering interval count.
    // FormalESKF.Runtime.Timing proves this formula covers the lag and is
    // minimal. Accepted lag is at most UINT32_MAX; the widened duration product
    // fits uint64_t. Both endpoints require one more retained sample.
    std::uint64_t const intervals =
        c.minimum_lag_us / t.minimum_period_us + (c.minimum_lag_us % t.minimum_period_us != 0);
    c.imu_length = static_cast<std::size_t>(intervals + 1);
    result.accepted = c.imu_length <= capacity && intervals * t.maximum_period_us <= t.maximum_lag_us;
    return result;
}

bool same(TimingConfiguration const & a, TimingConfiguration const & b)
{
    return a.minimum_lag_us == b.minimum_lag_us && a.gnss_delay_us == b.gnss_delay_us &&
           a.magnetic_delay_us == b.magnetic_delay_us && a.barometer_delay_us == b.barometer_delay_us &&
           a.imu_length == b.imu_length;
}
} // namespace timing_proof

void verify_session_timing_formulas(formal_eskf::runtime::TimingParameters request,
                                    formal_eskf::runtime::ImuTiming timing, std::size_t capacity,
                                    formal_eskf::runtime::TimingConfiguration output)
{
    using namespace timing_proof;
    auto const before = output;
    auto const plan = expected(request, timing, capacity);
    __ESBMC_assert(valid_imu_timing(timing) == timing_domain(timing),
                   "Timing profile admits exactly its ordered domain");
    auto const accepted = configure_timing(request, timing, capacity, output);
    __ESBMC_assert(accepted == plan.accepted,
                   "Timing configuration admits exactly the independent capacity and delay domain");
    if (accepted)
    {
        __ESBMC_assert(same(output, plan.configuration), "Timing configuration publishes every derived field together");
    }
    else
    {
        __ESBMC_assert(same(output, before), "Rejected timing configuration preserves the complete output");
    }
}
