// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/ground_effect.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible ground-effect wiring witness"); }

float nondet_float() { std::abort(); }

template <typename Owner> unsigned witnesses()
{
    using namespace session_ground_proof;
    unsigned count = 0;
    for (unsigned mode = 0; mode < 64; ++mode)
    {
        for (unsigned outcomes = 0; outcomes < 4; ++outcomes)
        {
            for (bool matching : {false, true})
            {
                Owner owner{session_proof::profile::session_parameters<Owner>()};
                owner.m_initialized = mode & 1;
                owner.m_fault = mode & 2;
                owner.m_fault_count = UINT64_MAX;
                owner.m_statistics.errors = UINT64_MAX;
                owner.m_failure_status = Status::ill_conditioned;
                owner.m_failure_operation = Operation::bias_reset;
                owner.m_operation = Operation::vertical_health;
                owner.m_time_us = 100;
                owner.m_covariance_time_us = 99;
                owner.m_completed_fusion_us = 98;
                Event event{matching ? 200U : 201U, 188, 189, 31, std::uint8_t(mode), true, false, true};
                Results result{};
                result.latest.time_us = 200;
                result.delayed.time_us = 120;
                result.has_latest = mode & 4;
                result.has_delayed = mode & 8;
                result.push_result = outcomes & 1;
                result.update_result = outcomes & 2;
                result.half_period = mode & 16 ? 2000 : UINT32_MAX;
                result.after_push.event = event;
                result.after_update.event = event;
                result.after_update.event.request = mode & 32;
                result.push_counts.rejected = 255;
                result.update_counts.expired = 256;
                owner.m_state.p_n(0) = NAN;
                owner.m_state.b_a(2) = -0.;
                for (unsigned row = 0; row < 15; ++row)
                {
                    for (unsigned column = 0; column < 15; ++column)
                    {
                        owner.m_covariance(row, column) = 1000 + row * 15 + column;
                    }
                }
                owner.m_covariance(14, 0) = NAN;
                owner.m_covariance(0, 14) = -0.;
                check(owner, event, result);
                ++count;
            }
        }
    }
    return count;
}

int main()
{
    auto const disabled = witnesses<session_proof::Session>();
    auto const enabled = witnesses<session_ground_proof::EnabledSession>();
    std::printf("Ground-effect wiring cases: %u disabled, %u enabled\n", disabled, enabled);
}
