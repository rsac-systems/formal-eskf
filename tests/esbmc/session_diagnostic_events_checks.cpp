// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/diagnostic_events.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible diagnostic witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace diagnostic_proof;
    Diagnostic seed;
    seed.epoch = {2, 3, 5, 7, 11, 13, 17, 19, 23, 29, 31, 37};
    seed.reset = {{41, 43, 47, 53, 59, 61, 67, 71, 73, 79, 83, 89}, Status::domain_error, true, true};
    seed.counts = {101, 103, 107, 109, 113, 127, 131};
    seed.last_correction_us = 137;
    seed.last_reset_us = 139;
    seed.innovation = {-0., std::numeric_limits<double>::quiet_NaN(), 151.};
    seed.variance = {157., 163., 167.};
    seed.test_ratio = {173., 179., 181.};
    seed.fusion_innovation = {191., 193., 197.};
    seed.gate_valid = seed.innovation_limited = true;
    seed.dimension = 3;
    seed.outcome = Outcome::corrected;
    seed.status = Status::non_finite_input;
    seed.transaction_status = Status::out_of_range;
    Epoch when{211, 223, 227, 229, 233, 239, 241, 251, 257, 263, 269, 7};

    for (bool wrap : {false, true})
    {
        if (wrap)
        {
            auto const maximum = std::numeric_limits<std::uint64_t>::max();
            seed.counts = {maximum, maximum, maximum, maximum, maximum, maximum, maximum};
        }
        auto changed = seed;
        source(changed);
        for (auto outcome : {Outcome::none, Outcome::checked, Outcome::inhibited, Outcome::rejected, Outcome::corrected,
                             Outcome::failed, Outcome::rolled_back})
        {
            for (bool attempted : {false, true})
            {
                changed = seed;
                evaluate(changed, when, outcome, Status::non_finite_result, attempted);
            }
        }

        for (bool committed : {false, true})
        {
            changed = seed;
            reset(changed, when, Status::domain_error, committed);
            for (bool valid : {false, true})
            {
                for (auto decision : {Decision::failed, Decision::rejected, Decision::fused})
                {
                    Result result;
                    result.decision = decision;
                    result.status = Status::non_finite_result;
                    result.diagnostics_valid = valid;
                    for (unsigned axis = 0; axis < size; ++axis)
                    {
                        result.innovation(axis) = axis ? Scalar{11} : -Scalar{0};
                        result.innovation_variance(axis) = std::numeric_limits<Scalar>::infinity();
                        result.test_ratio(axis) = std::numeric_limits<Scalar>::quiet_NaN();
                    }
                    changed = seed;
                    record(changed, when, result, committed);
                }
                for (auto status : {Status::success, Status::non_finite_result})
                {
                    Check result;
                    result.status = status;
                    result.diagnostics_valid = valid;
                    result.rejected = committed;
                    for (unsigned axis = 0; axis < size; ++axis)
                    {
                        result.innovation(axis) = -Scalar{0};
                        result.innovation_variance(axis) = Scalar{13};
                        result.test_ratio(axis) = Scalar{17};
                    }
                    changed = seed;
                    check(changed, when, result);
                }
            }
        }
    }
}
