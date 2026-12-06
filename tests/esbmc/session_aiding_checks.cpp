// SPDX-License-Identifier: BSD-3-Clause

#define main session_aiding_unused_main
#if defined(TEST_SESSION_INNOVATION)
#include "../../formal/cpp/esbmc/innovation.cpp"
#elif defined(TEST_SESSION_MEASUREMENT)
#include "../../formal/cpp/esbmc/measurement_fusion.cpp"
#elif defined(TEST_SESSION_ACCEL_MODEL)
#include "../../formal/cpp/esbmc/observation_models.cpp"
#elif defined(TEST_SESSION_ACCEL_CORRECTION)
#include "../../formal/cpp/esbmc/observations.cpp"
#elif defined(TEST_SESSION_MAG_GEOMETRY)
#include "../../formal/cpp/esbmc/magnetic_geometry.cpp"
#elif defined(TEST_SESSION_MAG_CORRECTION)
#include "../../formal/cpp/esbmc/magnetic_correction.cpp"
#elif defined(TEST_SESSION_ACCEL_FUSION)
#include "../../formal/cpp/esbmc/accelerometer_fusion.cpp"
#elif defined(TEST_SESSION_MAG_FUSION)
#include "../../formal/cpp/esbmc/magnetic_fusion.cpp"
#else
#error "Select one session aiding native witness"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible aiding witness"); }

float nondet_float() { std::abort(); }

template <typename Matrix> Matrix entries(double offset)
{
    Matrix result;
    for (std::size_t row = 0; row < Matrix::row_count; ++row)
    {
        for (std::size_t column = 0; column < Matrix::column_count; ++column)
        {
            result(row, column) = offset + double(10 * row + column);
        }
    }
    return result;
}

int main()
{
#if defined(TEST_SESSION_INNOVATION)
    auto residual = entries<vector_type>(0.125);
    auto variance = entries<vector_type>(1);
    check_type output;
    output.test_ratio = entries<vector_type>(3);
    for (Scalar value : {Scalar{0}, Scalar{1}, Scalar{-1}, std::numeric_limits<Scalar>::min(),
                         std::numeric_limits<Scalar>::max(), std::numeric_limits<Scalar>::quiet_NaN()})
    {
        verify_innovation(residual, variance, value, output);
        variance(0) = value;
        verify_innovation(residual, variance, 2, output);
    }
#elif defined(TEST_SESSION_MEASUREMENT)
    State state, next;
    next.p_n = entries<Vector3>(5);
    Results replies{};
    replies.state = next;
    replies.covariance = entries<Covariance>(9);
    replies.PHt = entries<Gain>(2);
    replies.S = entries<Noise>(3);
    replies.gate.test_ratio = entries<Residual>(0.125);
    auto const P = entries<Covariance>(1);
    auto const r = entries<Residual>(0.25);
    auto const H = entries<Jacobian>(0.5);
    auto const V = entries<Noise>(1);
    for (unsigned stage = 0; stage < 4; ++stage)
    {
        for (unsigned outcome = 0; outcome < 9; ++outcome)
        {
            replies.covariance_status = replies.gate_status = replies.correction_status = Status::success;
            if (stage == 0)
            {
                replies.covariance_status = static_cast<Status>(outcome);
            }
            if (stage == 1)
            {
                replies.gate_status = static_cast<Status>(outcome);
            }
            if (stage == 2)
            {
                replies.correction_status = static_cast<Status>(outcome);
            }
            replies.gate.rejected = stage == 3;
            for (bool only : {false, true})
            {
                verify_measurement_fusion(state, P, r, H, V, 0.125, 2, next, P, replies, {}, only);
            }
        }
    }
#elif defined(TEST_SESSION_ACCEL_MODEL) || defined(TEST_SESSION_ACCEL_CORRECTION)
    using namespace observation_proof;
    state_type state, next;
    auto const reference = entries<vector_type>(1);
    auto const rotation = entries<rotation_type>(0.125);
#if defined(TEST_SESSION_ACCEL_MODEL)
    verify_observation_jacobian(state, reference, rotation);
#else
    auto const P = entries<covariance_type>(1);
    auto const sample = entries<residual_type>(2);
    auto const V = entries<noise_type>(0.5);
    next.p_n = entries<vector_type>(4);
    Result replies{next, entries<covariance_type>(8), Status::success};
    for (unsigned status = 0; status < 9; ++status)
    {
        replies.status = static_cast<Status>(status);
        verify_observation(state, P, sample, V, reference, 0.125, next, P, replies, rotation, {});
    }
#endif
#elif defined(TEST_SESSION_MAG_GEOMETRY)
    auto const rotation = entries<Matrix3>(0.125);
    auto const field = entries<Vector3>(1);
    verify_magnetic_observation(Quaternion{}, field, entries<Vector3>(3), rotation);
    verify_magnetic_projector(rotation, entries<Matrix3>(7));
    verify_magnetic_gain(rotation, entries<Gain>(2));
#elif defined(TEST_SESSION_MAG_CORRECTION)
    State state, next;
    auto const P = entries<Covariance>(1);
    auto const field = entries<Vector3>(0.5);
    Results replies{};
    replies.observation.R = entries<Matrix3>(0.125);
    replies.observation.h_m_b = field;
    replies.observation.r = field;
    replies.projector = entries<Matrix3>(0.25);
    replies.attitude_gain = entries<Matrix3>(2);
    replies.gain = entries<Gain>(3);
    replies.delta = entries<Correction>(4);
    replies.joseph = entries<Covariance>(5);
    replies.reset = entries<Covariance>(6);
    replies.injected.p_n = entries<Vector3>(7);
    for (unsigned stage = 0; stage < 7; ++stage)
    {
        for (unsigned value = 0; value < 9; ++value)
        {
            replies.observation.status = replies.projector_status = replies.gain_status = Status::success;
            replies.projection_status = replies.correction_status = replies.injection_status = replies.reset_status =
                Status::success;
            Status * statuses[] = {&replies.observation.status, &replies.projector_status,  &replies.gain_status,
                                   &replies.projection_status,  &replies.correction_status, &replies.injection_status,
                                   &replies.reset_status};
            *statuses[stage] = static_cast<Status>(value);
            verify_magnetic_correction(state, P, field, entries<Vector3>(12), entries<Noise>(1), 0.125, next, P,
                                       replies, {});
        }
    }
#elif defined(TEST_SESSION_ACCEL_FUSION)
    using namespace accel_fusion_proof;
    State state, next;
    next.p_n = entries<Vector>(4);
    auto const P = entries<Covariance>(1);
    auto const field = entries<Vector>(2);
    for (unsigned flags = 0; flags < 64; ++flags)
    {
        Conditions conditions;
        conditions.enabled = flags & 1;
        conditions.attitude_seeded = flags & 2;
        conditions.horizontal_aiding = flags & 4;
        conditions.at_rest = flags & 8;
        conditions.clipped[2] = flags & 32;
        Magnitude magnitude;
        magnitude.within_gravity_band = flags & 16;
        for (unsigned value = 0; value < 9; ++value)
        {
            Output replies{next, entries<Covariance>(8), static_cast<Status>(value)};
            verify_accelerometer_fusion(state, P, field, entries<Vector>(9.8), entries<Noise>(1), 0.125, conditions,
                                        magnitude, {}, next, P, replies);
        }
    }
#elif defined(TEST_SESSION_MAG_FUSION)
    using namespace magnetic_fusion_proof;
    State state, next;
    next.p_n = entries<Vector>(4);
    auto const P = entries<Covariance>(1);
    auto const field = entries<Vector>(2);
    Replies replies{};
    replies.predicted = field;
    replies.residual = entries<Vector>(0.125);
    replies.state = next;
    replies.covariance = entries<Covariance>(8);
    for (unsigned flags = 0; flags < 32; ++flags)
    {
        replies.field.accepted = flags & 1;
        replies.field.diagnostics_valid = true;
        replies.observation_status = (flags & 2) ? Status::success : Status::domain_error;
        replies.gate.diagnostics_valid = flags & 4;
        replies.gate.rejected = flags & 8;
        replies.correction_status = (flags & 16) ? Status::success : Status::non_finite_result;
        for (unsigned source = 0; source < 4; ++source)
        {
            verify_magnetic_fusion(state, P, field, entries<Vector>(8), entries<Vector>(12), source, entries<Noise>(1),
                                   {}, {}, true, 0.125, 2, {}, next, P, replies);
        }
    }
#endif
}
