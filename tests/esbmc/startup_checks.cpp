// SPDX-License-Identifier: BSD-3-Clause

// Reachable controls for the startup source oracles, not arbitrary-input proofs.
#if FORMAL_ESKF_TEST_STARTUP == 0
#include "../../formal/cpp/esbmc/initialization/configuration.cpp"
#elif FORMAL_ESKF_TEST_STARTUP == 1
#include "../../formal/cpp/esbmc/initialization/collection.cpp"
#elif FORMAL_ESKF_TEST_STARTUP == 2
#include "../../formal/cpp/esbmc/initialization/covariance.cpp"
#elif FORMAL_ESKF_TEST_STARTUP == 3
#include "../../formal/cpp/esbmc/initialization/seed.cpp"
#else
#error Select a startup oracle
#endif

using namespace startup_proof;

void verify_startup_witness()
{
    Parameters p;
    p.gravity = Scalar{8};
    p.minimum_force_ratio = Scalar{0.5};
    p.maximum_force_ratio = Scalar{1.5};
    p.maximum_angular_rate = Scalar{1};
    p.filter_time_constant = Scalar{1};
    p.minimum_interval = Scalar{0.125};
    p.minimum_quaternion_norm = Scalar{0.125};
    p.tilt_variance = Scalar{0.25};
    p.accelerometer_bias_variance = Scalar{0.5};
    p.gyroscope_bias_variance = Scalar{0.125};
    p.position_variance = {Scalar{1}, Scalar{2}, Scalar{3}};
    p.velocity_variance = {Scalar{4}, Scalar{5}, Scalar{6}};
    Startup owner{p};
    owner.m_filtered.specific_force_b(0) = Scalar{4};
    owner.m_filtered.specific_force_b(2) = Scalar{-8};
    owner.m_filtered.angular_rate_b(1) = Scalar{0.5};
    owner.m_collected = owner.m_ready = true;

#if FORMAL_ESKF_TEST_STARTUP == 0
    verify_startup_constructor(p);
    verify_startup_configuration(owner);
    verify_startup_reset(owner);
    owner.m_parameters.minimum_force_ratio = Scalar{2};
    verify_startup_configuration(owner);
#elif FORMAL_ESKF_TEST_STARTUP == 1
    Products arithmetic;
    arithmetic.old_force(0) = Scalar{1};
    arithmetic.new_force(0) = Scalar{2};
    arithmetic.old_rate(0) = Scalar{3};
    arithmetic.new_rate(0) = Scalar{4};
    arithmetic.force(2) = Scalar{-8};
    arithmetic.rate(1) = Scalar{0.5};
    Imu input;
    input.specific_force_b(2) = Scalar{-8};
    input.angular_rate_b(1) = Scalar{0.25};
    verify_startup_collection(owner, input, Scalar{0.25}, Scalar{0.5}, Scalar{8}, Scalar{0.5}, arithmetic);
    verify_startup_collection(owner, input, Scalar{0.25}, Scalar{0.5}, Scalar{4}, Scalar{1}, arithmetic);
    verify_startup_collection(owner, input, Scalar{0.25}, Scalar{0.5}, Scalar{12}, Scalar{1}, arithmetic);
    verify_startup_collection(owner, input, Scalar{0.25}, Scalar{0.5}, Scalar{16}, Scalar{0.5}, arithmetic);
    verify_startup_collection(owner, input, Scalar{0}, Scalar{0.5}, Scalar{8}, Scalar{0.5}, arithmetic);
    verify_startup_collection(owner, input, Scalar{0.25}, Scalar{0.5}, std::numeric_limits<Scalar>::quiet_NaN(),
                              Scalar{0.5}, arithmetic);
    owner.m_collected = false;
    verify_startup_collection(owner, input, Scalar{0.25}, Scalar{0.5}, Scalar{8}, Scalar{0.5}, arithmetic);
#elif FORMAL_ESKF_TEST_STARTUP == 2
    State candidate, state;
    candidate.p_n(0) = Scalar{5};
    state.p_n(0) = Scalar{9};
    Covariance P;
    P(14, 0) = Scalar{17};
    Matrix3 variance, R, first, second;
    variance(0, 0) = Scalar{1};
    R(0, 1) = Scalar{2};
    first(1, 0) = Scalar{3};
    second(2, 1) = Scalar{4};
    verify_startup_covariance(owner, candidate, variance, state, P, R, first, second);
    second(2, 1) = std::numeric_limits<Scalar>::infinity();
    verify_startup_covariance(owner, candidate, variance, state, P, R, first, second);
#elif FORMAL_ESKF_TEST_STARTUP == 3
    State state, produced;
    state.p_n(0) = Scalar{9};
    produced.p_n(0) = Scalar{5};
    Covariance P, next;
#if FORMAL_ESKF_TEST_NATIVE
    // A mismatch at one physical coordinate must reach the same witness index.
    for (unsigned index = 0; index < 225; ++index)
    {
        auto & cell = next(index / 15, index % 15);
        __ESBMC_assert(same_covariance_cell(P, next, index), "Equal seed covariance cell");
        cell = -Scalar{0};
        __ESBMC_assert(!same_covariance_cell(P, next, index), "Seed covariance witness detects a signed-zero change");
        cell = Scalar{0};
    }
#endif
    P(14, 0) = Scalar{17};
    next(2, 1) = Scalar{4};
    Quaternion q;
    std::array<Scalar, 3> variance{Scalar{1}, Scalar{2}, Scalar{3}};
    verify_startup_attitude_seed(owner, q, variance, state, P, produced, next, Status::success, 224);
    verify_startup_attitude_seed(owner, q, variance, state, P, produced, next, Status::non_finite_result, 224);
    variance[1] = Scalar{0};
    verify_startup_attitude_seed(owner, q, variance, state, P, produced, next, Status::success, 224);
    verify_startup_imu_seed(owner, state, P, q, produced, next, Status::success, Status::success, Scalar{8},
                            Scalar{0.5}, Scalar{0.25}, Scalar{0.5}, Scalar{0.25}, Scalar{0.125}, Scalar{1}, 224);
    verify_startup_imu_seed(owner, state, P, q, produced, next, Status::success, Status::non_finite_result, Scalar{0},
                            Scalar{0.5}, Scalar{0.25}, Scalar{0.5}, Scalar{0.25}, Scalar{0.125}, Scalar{1}, 224);
    verify_startup_imu_seed(owner, state, P, q, produced, next, Status::domain_error, Status::success, Scalar{8},
                            Scalar{0.5}, Scalar{0.25}, Scalar{0.5}, Scalar{0.25}, Scalar{0.125}, Scalar{1}, 224);
    owner.m_ready = false;
    verify_startup_imu_seed(owner, state, P, q, produced, next, Status::success, Status::success, Scalar{8},
                            Scalar{0.5}, Scalar{0.25}, Scalar{0.5}, Scalar{0.25}, Scalar{0.125}, Scalar{1}, 224);
#endif
}

#if FORMAL_ESKF_TEST_NATIVE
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible startup witness"); }

float nondet_float() { std::abort(); }

int main() { verify_startup_witness(); }
#else
int main() { return 0; }
#endif
