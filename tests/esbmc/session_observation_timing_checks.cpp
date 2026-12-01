// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/observation_timing.cpp"
#include <cstdio>
#include <cstdlib>

void __ESBMC_assert(bool condition, char const * description)
{
    if (!condition)
    {
        std::fprintf(stderr, "%s\n", description);
        std::abort();
    }
}

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible observation timing witness"); }

float nondet_float() { std::abort(); }

using session_proof::Layout;
using session_proof::Observations;

Observations baseline()
{
    formal_eskf::runtime::ObservationTiming timing{};
    timing.imu = {1000, 1000, 1000, 1000, 0, 0, 1000, 0, 0, 0};
    timing.maximum_age_us = 1000;
    timing.gnss_spacing_us = timing.magnetic_spacing_us = timing.barometer_spacing_us = 1000;
    timing.interval_history_weight = timing.interval_sample_weight = 0.5;
    return Observations{timing};
}

void check(Observations const & owner, bool expected)
{
    check_session_observation_timing(owner);
    __ESBMC_assert(owner.valid_timing() == expected, "Observation timing native boundary has its independent result");
}

void source_boundaries()
{
    constexpr auto large = std::numeric_limits<std::uint32_t>::max();

    struct Case
    {
        std::size_t intervals;
        std::uint32_t gnss, magnetic, barometer;
    };

    constexpr Case cases[]{
        {Layout::gnss_capacity - 2, 1000, large, large},
        {Layout::magnetic_capacity - 2, large, 1000, large},
        {Layout::barometer_capacity - 2, large, large, 1000},
    };
    for (auto const & test : cases)
    {
        for (int offset : {-1, 0, 1})
        {
            auto owner = baseline();
            owner.m_timing.gnss_spacing_us = test.gnss;
            owner.m_timing.magnetic_spacing_us = test.magnetic;
            owner.m_timing.barometer_spacing_us = test.barometer;
            owner.m_timing.imu.maximum_age_us =
                static_cast<std::uint32_t>(static_cast<std::int64_t>(test.intervals) * 1000 - 2000 + offset);
            check(owner, offset <= 0);
        }
    }
}

void context_boundaries()
{
    constexpr auto large = std::numeric_limits<std::uint32_t>::max();
    for (int offset : {-1, 0, 1})
    {
        auto owner = baseline();
        owner.m_filter_timing.minimum_period_us = owner.m_filter_timing.maximum_period_us =
            owner.m_filter_timing.maximum_interval_us = owner.m_filter_timing.filter_interval_us = 2000;
        owner.m_timing.gnss_spacing_us = owner.m_timing.magnetic_spacing_us = owner.m_timing.barometer_spacing_us =
            large;
        owner.m_timing.maximum_age_us =
            static_cast<std::uint32_t>(static_cast<std::int64_t>(Layout::context_capacity - 1) * 1000 - 2000 + offset);
        check(owner, offset <= 0);
    }
}

void invalid_domains()
{
    {
        auto owner = baseline();
        owner.m_timing.gnss_spacing_us = 0;
        check(owner, false);
    }
    {
        auto owner = baseline();
        owner.m_timing.magnetic_spacing_us = 0;
        check(owner, false);
    }
    {
        auto owner = baseline();
        owner.m_timing.barometer_spacing_us = 0;
        check(owner, false);
    }
    {
        auto owner = baseline();
        owner.m_timing.maximum_age_us = 0;
        check(owner, false);
    }
    {
        auto owner = baseline();
        owner.m_timing.imu.minimum_period_us = 0;
        check(owner, false);
    }
    {
        auto owner = baseline();
        owner.m_filter_timing.minimum_period_us = 0;
        check(owner, false);
    }

    struct Weights
    {
        double history, sample;
        bool accepted;
    };

    Weights const cases[]{{0., 1., true},
                          {-0., 1., true},
                          {1., 0., true},
                          {0.75, 0.25, true},
                          {0.5, 0.4, false},
                          {-0.5, 1.5, false},
                          {std::numeric_limits<double>::infinity(), 0., false},
                          {0., std::numeric_limits<double>::quiet_NaN(), false}};
    for (auto const & test : cases)
    {
        auto owner = baseline();
        owner.m_timing.interval_history_weight = test.history;
        owner.m_timing.interval_sample_weight = test.sample;
        check(owner, test.accepted);
    }
}

void widened_retention()
{
    auto owner = baseline();
    constexpr auto large = std::numeric_limits<std::uint32_t>::max();
    owner.m_timing.imu = {1000000000, 1000000000, 1000000000, 1000000000, 0, large, large, 0, 0, 0};
    owner.m_filter_timing = owner.m_timing.imu;
    owner.m_timing.maximum_age_us = large;
    owner.m_timing.gnss_spacing_us = large / 10;
    owner.m_timing.magnetic_spacing_us = owner.m_timing.barometer_spacing_us = large;
    check(owner, false);
}

void separate_filter_timing()
{
    auto owner = baseline();
    constexpr auto large = std::numeric_limits<std::uint32_t>::max();
    owner.m_timing.imu.maximum_age_us = (Layout::gnss_capacity - 2) * 1000 - 2000;
    owner.m_timing.magnetic_spacing_us = owner.m_timing.barometer_spacing_us = large;
    check(owner, true);
    owner.m_filter_timing.maximum_lag_us += 1000;
    check(owner, false);
}

int main()
{
    check(baseline(), true);
    source_boundaries();
    context_boundaries();
    invalid_domains();
    widened_retention();
    separate_filter_timing();
    std::puts("Observation timing controls: pass");
}
