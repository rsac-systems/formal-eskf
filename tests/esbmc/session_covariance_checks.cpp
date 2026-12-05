// SPDX-License-Identifier: BSD-3-Clause

#define main covariance_proof_unused_main
#if FORMAL_ESKF_PROOF_PCOV_CONTRACT
#include "../../formal/cpp/esbmc/covariance_prediction.cpp"
#else
#include "../../formal/cpp/esbmc/covariance_generated.cpp"
#endif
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible covariance witness"); }

float nondet_float() { std::abort(); }

int main()
{
#if FORMAL_ESKF_PROOF_PCOV_CONTRACT
    using namespace pcov_proof;
    constexpr Status statuses[]{Status::success, Status::domain_error, Status::non_finite_result};
    unsigned count = 0;
    for (unsigned stage = 0; stage < 81; ++stage)
    {
        for (unsigned input = 0; input < 8; ++input)
        {
            State state;
            state.p_n(0) = NAN;
            state.q_nb = pcov_proof::Quaternion::identity();
            state.b_a(1) = input == 2 ? NAN : Scalar{0};
            Parameters parameters;
            parameters.dt_min = Scalar{.001};
            parameters.dt_max = Scalar{.05};
            parameters.minimum_quaternion_norm = Scalar{.5};
            Imu imu;
            imu.angular_rate_b(2) = input == 3 ? INFINITY : Scalar{.2};
            Matrix covariance, output;
            covariance(14, 0) = NAN;
            output(0, 14) = -Scalar{0};
            Results results{};
            results.covariance_finite = input != 1;
            results.quaternion_status = statuses[stage % 3];
            results.noise_status = statuses[(stage / 3) % 3];
            results.transition_status = statuses[(stage / 9) % 3];
            results.finish_status = statuses[(stage / 27) % 3];
            results.force_scaled(2, 1) = input == 4 ? INFINITY : Scalar{.7};
            results.propagated(0, 14) = Scalar{17};
            results.propagated(14, 0) = -Scalar{0};
            results.propagated(14, 14) = NAN;
            results.finished = results.propagated;
            Scalar const dt = input == 5   ? Scalar{0}
                              : input == 6 ? Scalar{.051}
                              : input == 7 ? Scalar(NAN)
                                           : Scalar{.004};
            Calls::quaternion = Calls::finite = Calls::noise = Calls::transition = Calls::rotation = Calls::product =
                Calls::sandwich = Calls::noise_sandwich = Calls::generated = Calls::finish = Calls::scale = 0;
#if !ESKF_CODEGEN
            Calls::add = 0;
#endif
            verify_predict_covariance(state, covariance, imu, dt, parameters, output, results);
            ++count;
        }
    }
    std::printf("Covariance caller native cases: %u\n", count);
#else
    using namespace generated_pcov_proof;
    for (unsigned sample = 0; sample < 8; ++sample)
    {
        Matrix F, P, output;
        Matrix3 R;
        NoiseMatrix Q;
        for (unsigned row = 0; row < 15; ++row)
        {
            for (unsigned column = 0; column < 15; ++column)
            {
                F(row, column) = Scalar(row * 15 + column + 1) / Scalar{113};
                P(row, column) = Scalar(row * 19 + column + 1) / Scalar{71};
                output(row, column) = -Scalar(row + column + 1);
            }
        }
        P(14, 0) = sample & 1 ? Scalar(NAN) : -Scalar{0};
        F(0, 14) = sample & 2 ? Scalar(INFINITY) : Scalar{.25};
        Q(11, 11) = sample & 4 ? Scalar(INFINITY) : Scalar{.125};
        verify_generated_covariance(F, P, R, Q);
        verify_publish_covariance(P, output);
    }
    std::puts("Covariance kernel/publication native cases: 8");
#endif
}
