// SPDX-License-Identifier: BSD-3-Clause

#define main session_injection_unused_main
#include "../../formal/cpp/esbmc/step.cpp"
#undef main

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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible injection witness"); }

float nondet_float() { std::abort(); }

int main()
{
    State state, output;
    Error error;
    LeafResults replies{};
    replies.exponential = -state.q_nb;
    replies.composition = -state.q_nb;
    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        state.p_n(axis) = Scalar(axis + 1);
        state.v_n(axis) = Scalar(axis + 4);
        state.b_a(axis) = Scalar(axis + 7);
        state.b_g(axis) = Scalar(axis + 10);
        error.delta_p_n(axis) = 2;
        error.delta_v_n(axis) = 3;
        error.delta_theta_b(axis) = 4;
        error.delta_b_a(axis) = 5;
        error.delta_b_g(axis) = 6;
    }
    for (unsigned first = 0; first < 9; ++first)
    {
        for (unsigned second = 0; second < 9; ++second)
        {
            replies.exponential_status = static_cast<Status>(first);
            replies.composition_status = static_cast<Status>(second);
            verify_nominal_injection_frame(state, error, 0.125, output, replies);
        }
    }

    replies.exponential_status = replies.composition_status = Status::success;
    state.p_n(0) = std::numeric_limits<Scalar>::max();
    error.delta_p_n(0) = std::numeric_limits<Scalar>::max();
    verify_nominal_injection_frame(state, error, 0.125, output, replies);
    state.b_a(2) = std::numeric_limits<Scalar>::quiet_NaN();
    verify_nominal_injection_frame(state, error, 0.125, output, replies);
}
