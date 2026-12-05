// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/guard_apply.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Feasible correction publication fixture"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace guard_apply_proof;
    Covariance covariance, previous;
    Column K, delta;
    Row H;
    Replies base{};
    base.finish_status = Status::success;
    for (unsigned row = 0; row < 15; ++row)
    {
        K(row) = row + 0.25;
        delta(row) = -10. - row;
        H(0, row) = 0.5 + row;
        base.delta(row) = 2. + row;
        for (unsigned column = 0; column < 15; ++column)
        {
            covariance(row, column) = row * 15. + column;
            previous(row, column) = -1000. - row * 15. - column;
            base.gain_product(row, column) = row + column * 0.125;
            base.joseph(row, column) = -500. + row * 15. + column;
            base.finished(row, column) = 1000. + row * 15. + column;
        }
    }
    auto const r = ScalarMatrix::from_row_major({0.});
    auto const V = ScalarMatrix::from_row_major({0.5});
    unsigned count = 0;
    double const values[]{0., -0., 1., -2., std::numeric_limits<double>::max(), INFINITY, -INFINITY, NAN};
    for (Status status : {Status::success, Status::non_finite_result, Status::domain_error})
    {
        for (unsigned index = 0; index < 225; ++index)
        {
            for (double value : values)
            {
                auto reply = base;
                reply.finish_status = status;
                reply.gain_product(index / 15, index % 15) = value;
                verify_continuity_guard_apply(covariance, previous, K, H, r, V, delta, reply);
                reply = base;
                reply.finish_status = status;
                reply.delta(index % 15) = value;
                reply.finished(index / 15, index % 15) = value;
                verify_continuity_guard_apply(covariance, previous, K, H, r, V, delta, reply);
                count += 2;
            }
        }
    }
    std::printf("Guard correction publication witnesses: %u\n", count);
}
