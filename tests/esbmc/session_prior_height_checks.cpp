// SPDX-License-Identifier: BSD-3-Clause
#include "../../formal/cpp/esbmc/session/prior_height.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible prior-height witness"); }

float nondet_float() { std::abort(); }

int main()
{
    auto parameters = profile::height_parameters<Height>();
    for (std::uint64_t epoch : {std::uint64_t{0}, std::uint64_t{123}, UINT64_MAX})
    {
        for (double altitude : {-12001., -12000., -0., 0., 432., 100000., 100001., double(NAN), double(INFINITY)})
        {
            Height owner{parameters};
            owner.m_started = 7;
            owner.m_barometer_samples = 11;
            owner.m_sessions[0].data_time = 13;
            owner.m_sessions[1].device_id = 17;
            owner.m_sessions[1].bias.value = -5;
            check_session_prior_height(owner, epoch, altitude);
        }
    }
    for (double invalid : {-1., 0., double(NAN), double(INFINITY)})
    {
        Height owner{parameters};
        owner.m_parameters.gate_sigma = invalid;
        owner.m_started = 19;
        check_session_prior_height(owner, 123, 432);
    }
    std::puts("Session prior-height native witnesses: pass");
}
