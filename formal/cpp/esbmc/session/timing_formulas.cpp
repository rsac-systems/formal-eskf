// SPDX-License-Identifier: BSD-3-Clause

#include "timing_oracle.hpp"

extern void __ESBMC_assert(bool, char const *);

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
