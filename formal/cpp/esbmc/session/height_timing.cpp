// SPDX-License-Identifier: BSD-3-Clause

#include "height_frame.hpp"

namespace height_timing_proof
{
using session_proof::Height;
using Timing = formal_eskf::runtime::TimingParameters;

struct Plan
{
    bool accepted{};
    unsigned count{};
};

Plan expected(Timing const & request)
{
    if (request.filter_interval_us <= 0 || request.fusion_delay_ms <= 0)
    {
        return {};
    }

    auto const period = static_cast<std::uint64_t>(request.filter_interval_us);
    auto const lag = static_cast<std::uint64_t>(request.fusion_delay_ms) * 1000;
    // Exact ceiling and round-half-up formulas are justified in Runtime.Timing.
    // These use the effective period, without a jitter/capacity endpoint term.
    auto imu_intervals = (lag + period - 1) / period;
    if (imu_intervals < 2)
    {
        imu_intervals = 2;
    }
    auto count = (3 * lag + period) / (2 * period);
    if (count > imu_intervals)
    {
        count = imu_intervals;
    }
    return {count > 0 && count <= std::numeric_limits<unsigned>::max() - 2U, static_cast<unsigned>(count)};
}

void check_configuration(Height & owner, Timing request)
{
    auto expected_owner = owner;
    auto const plan = expected(request);
    bool const eligible = owner.m_started == 0 && plan.accepted;
    if (eligible)
    {
        expected_owner.m_parameters.barometer_warmup_samples = plan.count;
    }

    bool const accepted = owner.configure_timing(request);
    __ESBMC_assert(accepted == eligible, "Height timing accepts exactly the warmup domain before startup");
    __ESBMC_assert(session_proof::same_height(owner, expected_owner),
                   "Height timing changes only the accepted warmup count and preserves every other owner field");
}
} // namespace height_timing_proof

void verify_session_height_warmup(formal_eskf::runtime::TimingParameters request, unsigned output)
{
    auto const before = output;
    auto const plan = height_timing_proof::expected(request);
    auto const accepted = session_proof::Height::warmup_count(request, output);
    __ESBMC_assert(accepted == plan.accepted && output == (accepted ? plan.count : before),
                   "Height warmup computes the admitted count or preserves the original scalar output");
}

void verify_session_height_timing_frame(session_proof::Height owner, formal_eskf::runtime::TimingParameters request)
{
    height_timing_proof::check_configuration(owner, request);
}
