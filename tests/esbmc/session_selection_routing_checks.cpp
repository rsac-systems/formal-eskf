// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/selection_routing.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible selection routing witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace selection_routing_proof;
    for (unsigned pattern = 0; pattern < 128; ++pattern)
    {
        Session owner{session_proof::profile::session_parameters<Session>()};
        owner.m_time_us = 101;
        owner.m_gnss.input = {13, 17, 19, 23, {}, 29};
        owner.m_gnss.input.sample.stamp = {11, {2, 3, 5}};
        owner.m_magnetic.input.time_us = 31;
        owner.m_barometer.time_us = 37;
        owner.m_settings.gnss.context_maximum_age_us = 41;
        owner.m_settings.magnetic.context_maximum_age_us = 43;
        owner.m_statistics.retired_observations = UINT64_MAX - 1;

        Results results;
        results.gnss = {static_cast<Selection>(pattern % 4), 7};
        results.magnetic = {static_cast<Selection>(pattern / 4 % 4), 11};
        results.barometer = {static_cast<Selection>(pattern / 16 % 4), 13};
        if (results.gnss.decision < Selection::empty)
        {
            results.gnss.retired = 0;
        }
        if (results.magnetic.decision < Selection::empty)
        {
            results.magnetic.retired = 0;
        }
        if (results.barometer.decision < Selection::empty)
        {
            results.barometer.retired = 0;
        }
        results.gnss_output = {47, 53, 59, 61, {}, 67};
        results.gnss_output.sample.stamp = {45, {7, 11, 13}};
        results.gnss_output.sample.latitude_deg = std::numeric_limits<double>::quiet_NaN();
        results.magnetic_output.time_us = pattern < 64 ? 71 : 0;
        results.magnetic_output.sample.field_b(0) = -0.;
        results.magnetic_output.sample.stamp = {73, {17, 19, 23}};
        results.barometer_output.time_us = 79;
        results.barometer_output.sample.altitude_m = std::numeric_limits<double>::quiet_NaN();
        results.gnss_context = {83, {89, true, false, true, false}, {97, false, true, false}};
        results.magnetic_context = {103, {107, false, true, false, true}, {109, true, false, true}};

        check_routing(owner, results);
    }
}
