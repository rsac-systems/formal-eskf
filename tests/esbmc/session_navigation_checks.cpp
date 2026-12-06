// SPDX-License-Identifier: BSD-3-Clause

#define main session_navigation_unused_main
#if defined(TEST_SESSION_RECOVERY)
#include "../../formal/cpp/esbmc/navigation_recovery.cpp"
#elif defined(TEST_SESSION_RESET)
#include "../../formal/cpp/esbmc/navigation_reset.cpp"
#elif defined(TEST_SESSION_FRAME_RESET)
#include "../../formal/cpp/esbmc/session/frame_reset.cpp"
#endif
#undef main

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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible navigation witness"); }

float nondet_float() { std::abort(); }

template <typename Matrix> Matrix entries(double offset)
{
    Matrix result;
    for (unsigned row = 0; row < Matrix::row_count; ++row)
    {
        for (unsigned column = 0; column < Matrix::column_count; ++column)
        {
            result(row, column) = offset + row * Matrix::column_count + column;
        }
    }
    return result;
}

int main()
{
#if defined(TEST_SESSION_RECOVERY)
#if FORMAL_ESKF_PROOF_RECOVERY_BOUNDARY != 0
    State state;
    state.p_n = entries<decltype(state.p_n)>(10);
    state.v_n = entries<decltype(state.v_n)>(20);
    auto P = entries<Covariance>(1);
    auto r = entries<Residual>(1);
    auto H = entries<Jacobian>(5);
    auto V = entries<Noise>(2);
#endif
#if FORMAL_ESKF_PROOF_RECOVERY_BOUNDARY == 2
    State output, next;
    output.p_n = entries<decltype(state.p_n)>(30);
    next.p_n = entries<decltype(state.p_n)>(40);
    auto output_P = entries<Covariance>(300);
    auto next_P = entries<Covariance>(600);
#endif
    Scalar const sigma = 2;
#if FORMAL_ESKF_PROOF_RECOVERY_BOUNDARY != 1
    Scalar const nan = std::numeric_limits<Scalar>::quiet_NaN();
#endif
    for (unsigned option = 0; option < 32; ++option)
    {
#if FORMAL_ESKF_PROOF_RECOVERY_BOUNDARY != 1
        Check check;
        check.status = Status::success;
        check.diagnostics_valid = (option & 1) != 0;
        check.rejected = (option & 2) != 0;
        for (unsigned axis = 0; axis < width; ++axis)
        {
            check.innovation(axis) = axis == width - 1 ? Scalar{9} : Scalar{1};
            check.innovation_variance(axis) = Scalar{4};
            check.test_ratio(axis) = axis == width - 1 ? Scalar{4} : Scalar{0.25};
        }
        bool const allowed = (option & 4) != 0;
        Scalar const root = (option & 8) != 0 ? nan : Scalar{2};
#endif
#if FORMAL_ESKF_PROOF_RECOVERY_BOUNDARY == 0
        NavigationCheck navigation;
        navigation.gate = check;
        navigation.fusion_innovation = check.innovation;
        for (unsigned axis = 0; axis < width; ++axis)
        {
            verify_navigation_limit(navigation, axis, sigma, allowed, root);
        }
#elif FORMAL_ESKF_PROOF_RECOVERY_BOUNDARY == 1
        for (unsigned code = 0; code < 9; ++code)
        {
            verify_navigation_diagnostics(state, P, r, H, V, 0.125, sigma, V, static_cast<Status>(code));
        }
#else
        Conditions conditions;
        conditions.bad_vertical_acceleration = allowed;
        conditions.speed_accuracy = (option & 16) != 0 ? nan : Scalar{0.5};
        conditions.maximum_speed_accuracy = 2;
        Permissions permissions;
        permissions.accelerometer = {false, true, false};
        permissions.gyroscope = {true, false, true};
        for (Scalar deadzone : {Scalar{-1}, Scalar{0}, Scalar{3}, Scalar{10}, nan})
        {
            for (unsigned code = 0; code < 9; ++code)
            {
                verify_navigation_recovery(state, P, r, V, 0.125, sigma, conditions, allowed, permissions, check, root,
                                           output, output_P, next, next_P, static_cast<Status>(code), deadzone, H);
            }
        }
#endif
    }
#elif defined(TEST_SESSION_RESET)
    State state, output;
    state.p_n = entries<decltype(state.p_n)>(10);
    state.v_n = entries<decltype(state.v_n)>(20);
    output.p_n = entries<decltype(state.p_n)>(30);
    auto P = Covariance::identity();
    auto measurement = entries<Observation>(3);
    auto variance = entries<Observation>(0.25);
#if FORMAL_ESKF_PROOF_NAVIGATION_CALLER
    auto target = entries<Covariance>(300);
    auto delta = entries<Observation>(60);
    for (unsigned code = 0; code < 9; ++code)
    {
        for (unsigned row = 0; row < 15; ++row)
        {
            for (unsigned column = 0; column < 15; ++column)
            {
                verify_navigation_reset(state, P, measurement, variance, output, target, delta,
                                        static_cast<Status>(code), row, column);
            }
        }
    }
#else
    verify_navigation_validation(state, P, measurement, variance);
    P(14, 14) = -1;
    verify_navigation_validation(state, P, measurement, variance);
    P(14, 14) = 1;
    P(0, 1) = 1;
    verify_navigation_validation(state, P, measurement, variance);
    P(0, 1) = 0;
    variance(0) = std::numeric_limits<Scalar>::quiet_NaN();
    verify_navigation_validation(state, P, measurement, variance);
#endif
#elif defined(TEST_SESSION_FRAME_RESET)
    using namespace frame_reset_proof;
    State state;
    state.p_n = entries<Vector>(1);
    auto P = entries<Covariance>(2);
    Replies supplied;
    supplied.forward.p_n = entries<Vector>(10);
    supplied.reset.p_n = entries<Vector>(20);
    supplied.backward.p_n = entries<Vector>(30);
    supplied.forward_covariance = entries<Covariance>(300);
    supplied.reset_covariance = entries<Covariance>(600);
    supplied.backward_covariance = entries<Covariance>(900);
    supplied.delta = entries<Vector>(3);
    Transform transform;
    transform.rotation = Matrix::from_row_major({0, -1, 0, 1, 0, 0, 0, 0, 1});
    transform.translation = entries<Vector>(4);
    auto measurement = entries<Vector>(8);
    auto variance = entries<Vector>(12);
    auto delta = entries<Vector>(16);
    for (unsigned selected = 0; selected < 5; ++selected)
    {
        for (unsigned stage = 0; stage < 3; ++stage)
        {
            for (unsigned code = 0; code < 9; ++code)
            {
                supplied.forward_status = stage == 0 ? static_cast<Status>(code) : Status::success;
                supplied.reset_status = stage == 1 ? static_cast<Status>(code) : Status::success;
                supplied.backward_status = stage == 2 ? static_cast<Status>(code) : Status::success;
                verify_frame_navigation_reset(state, P, transform, static_cast<Group>(selected), measurement, variance,
                                              0.125, delta, supplied);
            }
        }
    }
    supplied.forward_status = supplied.reset_status = supplied.backward_status = Status::success;
    transform.translation(2) = std::numeric_limits<Scalar>::infinity();
    verify_frame_navigation_reset(state, P, transform, Group::velocity, measurement, variance, 0.125, delta, supplied);
#endif
}
