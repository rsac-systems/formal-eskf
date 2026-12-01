// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/timing_formulas.cpp"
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

void witness()
{
    using namespace formal_eskf::runtime;
    ImuTiming timing{4000, 1000, 5000, 10000, 1000, 20000, 100000, 0, 0, 0};
    TimingParameters request{4000, 20, 1, 2, 3};
    TimingConfiguration output{11, 12, 13, 14, 15};
    verify_session_timing_formulas(request, timing, 21, {11, 12, 13, 14, 15});
    __ESBMC_assert(configure_timing(request, timing, 21, output) && output.imu_length == 21 &&
                       output.minimum_lag_us == 20000 && output.gnss_delay_us == 1000 &&
                       output.magnetic_delay_us == 2000 && output.barometer_delay_us == 3000,
                   "The independent accepted witness retains twenty intervals and both endpoints");
}

int main()
{
    using namespace formal_eskf::runtime;
    for (std::uint64_t lag : {1ULL, 999ULL, 1000ULL, 1001ULL, 20000ULL, 4294967295ULL})
    {
        for (std::uint32_t period : {1U, 999U, 1000U, 1001U, 4000U, 0xffffffffU})
        {
            auto const count = lag / period + (lag % period != 0);
            __ESBMC_assert(count == (lag - 1) / period + 1 && lag <= count * period && (count - 1) * period < lag,
                           "Euclidean interval count matches the alternate ceiling and minimal coverage bounds");
        }
    }

    witness();
    ImuTiming const base{4000, 1000, 5000, 10000, 1000, 20000, 100000, 0, 0, 0};
    TimingParameters const request{4000, 20, 1, 2, 3};
    for (auto capacity : {std::size_t{0}, std::size_t{1}, std::size_t{2}, std::size_t{20}, std::size_t{21},
                          std::size_t{22}, std::size_t{64}, std::numeric_limits<std::size_t>::max()})
    {
        for (std::uint32_t period : {0U, 1U, 999U, 1000U, 1001U, 3999U, 4000U, 4001U, 0xffffffffU})
        {
            auto t = base;
            t.minimum_period_us = period;
            verify_session_timing_formulas(request, t, capacity, {11, 12, 13, 14, 15});
        }
        for (auto delay : {-1, 0, 1, 19, 20, 21, 100, std::numeric_limits<std::int32_t>::max()})
        {
            auto p = request;
            p.fusion_delay_ms = delay;
            verify_session_timing_formulas(p, base, capacity, {11, 12, 13, 14, 15});
        }
    }
    for (auto age : {0U, 14499U, 14500U, 14501U, 20000U, 0xffffffffU})
    {
        auto t = base;
        t.barometer_arrival_age_us = age;
        verify_session_timing_formulas(request, t, 64, {11, 12, 13, 14, 15});
    }
    auto t = base;
    t.minimum_period_us = t.maximum_period_us = 4000;
    auto p = request;
    p.fusion_delay_ms = 100;
    verify_session_timing_formulas(p, t, 26, {11, 12, 13, 14, 15});
    t = {1, 1, 1, 1, 1, 0xffffffffU, 0xffffffffU, 0, 0, 0};
    p = {1, 4294967, 0, 0, 0};
    verify_session_timing_formulas(p, t, std::numeric_limits<std::size_t>::max(), {11, 12, 13, 14, 15});
    std::puts("Timing formula native controls: pass");
}
