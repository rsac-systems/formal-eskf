// SPDX-License-Identifier: BSD-3-Clause

#define main session_numerical_unused_main
#include "../../formal/cpp/esbmc/session/numerical_frames.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible numerical-frame witness"); }

float nondet_float() { std::abort(); }

int main()
{
    ScalarResults values{1, 1, 0, 1, 0};
    Quaternion sentinel;
    prepare(values);
    __ESBMC_assert(Quaternion::from_coefficients(0, 1, 0, 0, 0.125, sentinel) == Status::success,
                   "Numerical witness: construct a distinct output sentinel");
    Vector const zero;
    Vector const nonzero = Vector::from_row_major({1, 2, -3});
    Vector4 const coefficients = Vector4::from_row_major({1, 2, 3, 4});
    Matrix3 output;
    for (std::size_t row = 0; row < 3; ++row)
    {
        for (std::size_t column = 0; column < 3; ++column)
        {
            output(row, column) = Scalar(3 * row + column + 1);
        }
    }

    Scalar const nan = std::numeric_limits<Scalar>::quiet_NaN();
    Scalar const inf = std::numeric_limits<Scalar>::infinity();
    for (Scalar result : {Scalar{1}, Scalar{0}, Scalar{-1}, nan, inf})
    {
        for (Scalar minimum : {Scalar{0.125}, Scalar{0}, nan})
        {
            values = {result, result, result, result, result};
            verify_session_quaternion_constructor_frame(coefficients, minimum, sentinel, values);
            verify_session_exp_frame(zero, minimum, sentinel, values);
            verify_session_exp_frame(nonzero, minimum, sentinel, values);
            verify_session_composition_frame(sentinel, -sentinel, minimum, sentinel, values);
            verify_session_log_frame(sentinel, nonzero, values);
            verify_session_jacobian_frame(zero, output, values);
            verify_session_jacobian_frame(nonzero, output, values);
            verify_session_transition_frame(nonzero, 0.125, minimum, output, values);
        }
    }

    Noise noise;
    noise.specific_force_variance = nonzero;
    NoiseMatrix noise_output;
    noise_output(11, 11) = 42;
    verify_session_noise_frame(noise, 0.125, noise_output);
    noise.specific_force_variance = zero;
    verify_session_noise_frame(noise, 0.125, noise_output);
    verify_session_noise_frame(noise, nan, noise_output);
    verify_session_rotation_matrix_frame(sentinel, 0.125);
    verify_session_inverse_rotation_frame(sentinel, nonzero);
    verify_session_matrix_scale_frame(output, inf);

    // Feasible success controls are independent of the preservation assertions.
    // A body that always rejects cannot satisfy these witnesses.
    Quaternion q;
    values = {1, 1, 0, 1, 0};
    prepare(values);
    __ESBMC_assert(formal_eskf::so3::exp(zero, 0.125, q) == Status::success,
                   "Numerical witness: actual Exp success is reachable");
    prepare(values);
    __ESBMC_assert(formal_eskf::so3::compose_normalized(q, sentinel, 0.125, q) == Status::success,
                   "Numerical witness: actual composition success is reachable");
    Vector v;
    prepare(values);
    __ESBMC_assert(formal_eskf::so3::log(sentinel, v) == Status::success,
                   "Numerical witness: actual Log success is reachable");
    prepare(values);
    __ESBMC_assert(formal_eskf::so3::right_jacobian(nonzero, output) == Status::success,
                   "Numerical witness: actual Jacobian success is reachable");
    prepare(values);
    __ESBMC_assert(formal_eskf::detail::attitude_error_transition(nonzero, 0.125, 0.125, output) == Status::success,
                   "Numerical witness: actual transition success is reachable");
    __ESBMC_assert(formal_eskf::discretize_process_noise(noise, 0.125, noise_output) == Status::success,
                   "Numerical witness: actual process noise success is reachable");
}
