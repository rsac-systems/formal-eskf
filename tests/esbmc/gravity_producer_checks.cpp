// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_TEST_GRAVITY_PRODUCER <= 1
#include "../../formal/cpp/esbmc/accelerometer_sample.cpp"
#elif FORMAL_ESKF_TEST_GRAVITY_PRODUCER == 2
#include "../../formal/cpp/esbmc/accelerometer_sample_timing.cpp"
#elif FORMAL_ESKF_TEST_GRAVITY_PRODUCER == 3
#include "../../formal/cpp/esbmc/accelerometer_sample_owner.cpp"
#else
#include "../../formal/cpp/esbmc/accelerometer_runtime.cpp"
#endif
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible gravity producer witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using Scalar = contract_proof::Scalar;
    Scalar const values[]{Scalar{0},
                          -Scalar{0},
                          Scalar{-1},
                          Scalar{1},
                          Scalar{9.80665},
                          std::numeric_limits<Scalar>::denorm_min(),
                          std::numeric_limits<Scalar>::max(),
                          Scalar{INFINITY},
                          Scalar{-INFINITY},
                          Scalar{NAN}};
    unsigned cases = 0;

#if FORMAL_ESKF_TEST_GRAVITY_PRODUCER <= 1
    using namespace sample_proof;
    Sampler history;
    history.m_delta_velocity = Vector::from_row_major({Scalar{1}, Scalar{-2}, Scalar{3}});
    history.m_magnitude.m_initialized = true;
    history.m_magnitude.m_filtered_specific_force_b = Vector::from_row_major({Scalar{4}, Scalar{5}, Scalar{-6}});
    history.m_samples = 3;
    history.m_interval_us = 4000;
    history.m_clipping_mask = 2;
    history.m_average_period_us = 4000;

    for (auto value : values)
    {
        Imu imu;
        imu.specific_force_b = Vector::from_row_major({value, Scalar{2}, Scalar{-3}});
        imu.angular_rate_b = Vector::from_row_major({Scalar{0.4}, value, Scalar{-0.6}});
#if FORMAL_ESKF_TEST_GRAVITY_PRODUCER == 0
        verify_sample_initialization(history);
        verify_sample_inverse_frame({}, imu.specific_force_b);
        auto arbitrary = history;
        arbitrary.m_delta_velocity(2) = value;
        verify_sample_initialization(arbitrary);
        for (auto divisor : values)
        {
            verify_sample_division(imu.specific_force_b, divisor);
        }
        ++cases;
#else
        for (auto dt : values)
        {
            for (auto status : {Status::success, Status::non_finite_result, Status::domain_error})
            {
                for (auto rotated : values)
                {
                    verify_sample_integration(history, imu, dt, Scalar{1e-9},
                                              Vector::from_row_major({Scalar{7}, Scalar{-8}, Scalar{9}}), {}, status,
                                              Vector::from_row_major({rotated, Scalar{-2}, Scalar{3}}),
                                              Vector::from_row_major({Scalar{4}, rotated, Scalar{-6}}));
                    ++cases;
                }
            }
        }
#endif
    }

#elif FORMAL_ESKF_TEST_GRAVITY_PRODUCER == 2
    // Construction invokes the same round boundary with the exact initial ratio.
    timing_proof::rounded = 2;
    Sampler history;
    history.m_magnitude.m_initialized = true;
    history.m_magnitude.m_filtered_specific_force_b(0) = Scalar{-3};
    history.m_interval_us = 1234;
    history.m_samples = 7;
    history.m_clipping_mask = -1;
    history.m_delta_velocity(2) = Scalar{5};
    for (double average : {1., 2., 4000., 5000., 10000., 50000.})
    {
        history.m_average_period_us = average;
        verify_sample_clear(history, std::round(10000. / average));
        for (double rounded : {0., 1., 2., 50000.})
        {
            verify_sample_clear(history, rounded);
            ++cases;
        }
    }
    for (double ratio : {0.02, 0.499999, 0.5, 0.500001, 1., 1.5, 2., 49999.5, 50000.})
    {
        verify_sample_round(ratio);
        ++cases;
    }
    (void)values;

#elif FORMAL_ESKF_TEST_GRAVITY_PRODUCER == 3
    using namespace owner_proof;
    Sampler history;
    Imu imu;
    imu.specific_force_b(2) = Scalar{9.80665};
    imu.angular_rate_b(1) = Scalar{0.1};
    Replies reply;
    reply.accumulated = Vector::from_row_major({Scalar{1}, Scalar{-2}, Scalar{3}});
    reply.filtered = Vector::from_row_major({Scalar{4}, Scalar{5}, Scalar{-6}});
    reply.count = 2;
    reply.target = 10000;
    reply.minimum = 5000;
    for (bool pending : {false, true})
    {
        history.m_samples = pending ? 1 : 0;
        history.m_interval_us = pending ? 5000 : 0;
        history.m_clipping_mask = pending ? -1 : 0;
        for (std::uint64_t period : {0ULL, 1ULL, 4999ULL, 5000ULL, 5001ULL, 10000ULL, 50000ULL, 50001ULL})
        {
            for (int clipping : {-2, -1, 0, 1, 7, 8})
            {
                for (auto integration : {Status::success, Status::domain_error})
                {
                    reply.integration = integration;
                    for (auto magnitude : {Status::success, Status::non_finite_result})
                    {
                        reply.magnitude = {magnitude, false, Scalar{0}};
                        for (auto value : values)
                        {
                            reply.quotient = Vector::from_row_major({value, Scalar{2}, Scalar{3}});
                            verify_sample_transition(history, imu, period, clipping, Scalar{1e-9}, reply);
                            auto invalid = imu;
                            invalid.specific_force_b(0) = NAN;
                            verify_sample_transition(history, invalid, period, clipping, Scalar{1e-9}, reply);
                            cases += 2;
                        }
                    }
                }
            }
        }
    }

#else
    using Vector = accel_proof::Vector;
    for (bool initialized : {false, true})
    {
        accel_proof::Magnitude history;
        history.m_initialized = initialized;
        for (auto prior : values)
        {
            history.m_filtered_specific_force_b = Vector::from_row_major({prior, Scalar{-2}, Scalar{3}});
            verify_accelerometer_magnitude_initialization(history);
            for (auto value : values)
            {
                verify_accelerometer_magnitude(history, Vector::from_row_major({Scalar{1}, value, Scalar{3}}));
                ++cases;
            }
        }
    }
    // A normal seed this large fails the norm check. Inject finite history
    // here so the filter subtraction itself overflows on the selected axis.
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        auto const limit = std::numeric_limits<Scalar>::max();
        for (auto prior : {limit, -limit})
        {
            accel_proof::Magnitude history;
            history.m_initialized = true;
            history.m_filtered_specific_force_b(axis) = prior;
            Vector sample{};
            sample(axis) = -prior;
            __ESBMC_assert(!std::isfinite(sample(axis) - prior), "Expected component overflow");
            verify_accelerometer_magnitude(history, sample);
            ++cases;
        }
    }

    for (unsigned flags = 0; flags < 256; ++flags)
    {
        Conditions conditions;
        conditions.enabled = (flags & 1) != 0;
        conditions.attitude_seeded = (flags & 2) != 0;
        conditions.horizontal_aiding = (flags & 4) != 0;
        conditions.at_rest = (flags & 8) != 0;
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            conditions.clipped[axis] = (flags & (32U << axis)) != 0;
        }
        for (auto status : {Status::success, Status::non_finite_input})
        {
            verify_accelerometer_conditions(conditions, {status, (flags & 16) != 0, Scalar{NAN}});
            ++cases;
        }
    }
#endif
    std::printf("Gravity producer witnesses: %u\n", cases);
}
