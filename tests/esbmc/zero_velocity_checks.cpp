// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/zero_velocity.cpp"
#include <cstdio>
#include <cstdlib>

void __ESBMC_assert(bool condition, char const * description)
{
    if (!condition)
    {
        std::fprintf(stderr, "%s\n", description);
        std::exit(1);
    }
}

float nondet_float() { std::abort(); }

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Invalid clock witness"); }

int main()
{
    Update history;
    history.m_previous_rest = true;
    history.m_state.sample = {1000, 980, 990, {10, 20, 3, 4}, true, false, false};
    history.m_state.last_success_us = 1000;
    history.m_state.attempts = 2;
    history.m_state.successes = 1;
    history.m_state.attempted = history.m_state.fused = true;
    history.m_state.variance = value_type{1};

    Result result{};
    result.state.v_n(2) = 7;
    result.covariance(14, 14) = 9;
    Permissions mask{};
    mask.accelerometer[1] = false;
    mask.gyroscope[2] = false;

    for (auto time : {0U, 999U, 1000U, 201000U, 201001U})
    {
        for (unsigned flags = 0; flags < 32; ++flags)
        {
            auto sample = history.m_state.sample;
            sample.time_us = time;
            sample.at_rest = flags & 1;
            sample.tilt_aligned = flags & 2;
            sample.vertical_velocity_aiding = flags & 4;
            sample.source.gyroscope_calibration += (flags & 8) != 0;
            for (auto status : {Status::success, Status::not_positive_definite})
            {
                result.status = status;
                verify_zero_velocity(history, sample, flags & 16, {}, {}, value_type{1}, mask, result);
            }
        }
    }
}
