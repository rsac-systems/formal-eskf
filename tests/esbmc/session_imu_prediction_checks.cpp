// SPDX-License-Identifier: BSD-3-Clause

#include <cstdio>
#include <cstdlib>
#include <limits>

#define main unused_imu_prediction_entry
#include "../../formal/cpp/esbmc/imu_prediction.cpp"
#undef main

void __ESBMC_assert(bool condition, char const * description)
{
    if (!condition)
    {
        std::fprintf(stderr, "%s\n", description);
        std::abort();
    }
}

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible IMU prediction witness"); }

float nondet_float() { std::abort(); }

Noise noise(Scalar offset)
{
    Noise result;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        result.specific_force_variance(axis) = offset + Scalar(axis + 1);
        result.angular_rate_variance(axis) = offset + Scalar(axis + 4);
        result.accelerometer_bias_random_walk_variance_density(axis) = offset + Scalar(axis + 7);
        result.gyroscope_bias_random_walk_variance_density(axis) = offset + Scalar(axis + 10);
    }
    return result;
}

int main()
{
    unsigned cases = 0;
    Matrix covariance;
    for (unsigned row = 0; row < 15; ++row)
    {
        for (unsigned column = 0; column < 15; ++column)
        {
            covariance(row, column) = Scalar(15 * row + column + 1);
        }
    }
    covariance(0, 14) = -Scalar{0};
    covariance(1, 13) = std::numeric_limits<Scalar>::quiet_NaN();

#if FORMAL_ESKF_PROOF_IMU_PREDICTION_CALLER
    Parameters parameters;
    parameters.process_noise = noise(0);
    parameters.gravity_n(2) = Scalar{9};
    parameters.minimum_quaternion_norm = Scalar{0.1};
    parameters.quaternion_squared_norm_tolerance = Scalar{0.01};
    parameters.dt_min = Scalar{0.001};
    parameters.dt_max = Scalar{0.05};
    State state, candidate;
    candidate.q_nb = -candidate.q_nb;
    Imu imu;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        state.p_n(axis) = Scalar(axis + 1);
        state.v_n(axis) = Scalar(axis + 4);
        state.b_a(axis) = Scalar(axis + 7);
        state.b_g(axis) = Scalar(axis + 10);
        candidate.p_n(axis) = Scalar(axis + 21);
        candidate.v_n(axis) = Scalar(axis + 24);
        candidate.b_a(axis) = Scalar(axis + 27);
        candidate.b_g(axis) = Scalar(axis + 30);
        imu.specific_force_b(axis) = Scalar(axis + 40);
        imu.angular_rate_b(axis) = Scalar(axis + 43);
    }
    auto candidate_covariance = covariance * Scalar{2};
    for (auto selection : {Status::success, Status::domain_error, Status::non_finite_input})
    {
        for (auto inhibition : {Status::success, Status::out_of_range, Status::non_finite_result})
        {
            for (auto prediction : {Status::success, Status::invalid_quaternion_norm, Status::ill_conditioned})
            {
                for (unsigned clipping : {0U, 1U, 4U, 7U, 8U, 255U})
                {
                    for (bool faulty : {false, true})
                    {
                        verify_imu_prediction(state, covariance, imu, Scalar{0.004}, parameters,
                                              static_cast<std::uint8_t>(clipping), faulty, Scalar{20}, selection,
                                              inhibition, prediction, noise(50), noise(70), candidate,
                                              candidate_covariance);
                        ++cases;
                    }
                }
            }
        }
    }
#else
    Scalar const values[]{Scalar{0},
                          -Scalar{0},
                          Scalar{-1},
                          Scalar{1},
                          Scalar{10},
                          std::numeric_limits<Scalar>::infinity(),
                          std::numeric_limits<Scalar>::quiet_NaN()};
    for (unsigned clipping = 0; clipping < 8; ++clipping)
    {
        for (bool faulty : {false, true})
        {
            formal_eskf::runtime::ImuNoiseConditions conditions;
            conditions.bad_vertical_acceleration = faulty;
            for (unsigned axis = 0; axis < 3; ++axis)
            {
                conditions.accelerometer_clipped[axis] = (clipping & (1U << axis)) != 0;
            }
            for (auto value : values)
            {
                verify_prediction_noise(noise(0), conditions, value, noise(40));
                ++cases;
                for (unsigned axis = 0; axis < 3; ++axis)
                {
                    auto input = noise(0);
                    input.specific_force_variance(axis) = value;
                    verify_prediction_noise(input, conditions, Scalar{20}, noise(40));
                    input = noise(0);
                    input.angular_rate_variance(axis) = value;
                    verify_prediction_noise(input, conditions, Scalar{20}, noise(40));
                    input = noise(0);
                    input.accelerometer_bias_random_walk_variance_density(axis) = value;
                    verify_prediction_noise(input, conditions, Scalar{20}, noise(40));
                    input = noise(0);
                    input.gyroscope_bias_random_walk_variance_density(axis) = value;
                    verify_prediction_noise(input, conditions, Scalar{20}, noise(40));
                    cases += 4;
                }
            }
        }
    }
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        for (Scalar offset : {Scalar{-1}, Scalar{0}, Scalar{1}})
        {
            auto input = covariance;
            input(9 + axis, 9 + axis) = noise(0).specific_force_variance(axis) + offset;
            input(12 + axis, 12 + axis) = noise(0).angular_rate_variance(axis) + offset;
            verify_prediction_bias(input, noise(0));
            ++cases;
        }
        for (auto value : values)
        {
            auto input = covariance;
            input(9 + axis, 9 + axis) = value;
            verify_prediction_bias(input, noise(0));
            input = covariance;
            input(12 + axis, 12 + axis) = value;
            verify_prediction_bias(input, noise(0));
            auto invalid_noise = noise(0);
            invalid_noise.angular_rate_variance(axis) = value;
            verify_prediction_bias(covariance, invalid_noise);
            cases += 3;
        }
    }
#endif
    std::printf("Session IMU prediction cases: %u\n", cases);
}
