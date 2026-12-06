// SPDX-License-Identifier: BSD-3-Clause

#include "../initialization/support.hpp"
#include <formal_eskf/eskf/covariance_prediction.hpp>
#include <formal_eskf/so3/right_jacobian.hpp>

namespace numerical_frame_proof
{
using namespace startup_proof;
using Vector4 = formal_eskf::linalg::Vector<Backend, 4>;
using Matrix3 = formal_eskf::linalg::Matrix<Backend, 3, 3>;
using Noise = formal_eskf::configuration::Ins::ProcessNoise<Backend>;
using NoiseMatrix = formal_eskf::linalg::Matrix<Backend, 12, 12>;
using covariance_oracle::same_matrix;

static_assert(FORMAL_ESKF_PROOF_BINARY64 && ESKF_CODEGEN && !ESKF_QUAT_APPROX);
#if FORMAL_ESKF_PROOF_SESSION_SOLVE
#error "Numerical frame producers require arbitrary roots, not the Cholesky pivot observer"
#endif
static_assert(!FORMAL_ESKF_PROOF_CONSTRUCTOR_CONTRACT && !FORMAL_ESKF_PROOF_ACCESS_CONTRACT &&
              !FORMAL_ESKF_PROOF_PRODUCT_ENTRY_CONTRACT && !FORMAL_ESKF_PROOF_DOT_CONTRACT);

// Every return used by these actual bodies is an independent arbitrary IEEE
// value. No finite, positive, unit-norm or accurate-library premise is added.
// The ordinary session recorder bounds each primitive to two calls; the
// assertions below establish the narrower bounds needed by each producer.
struct ScalarResults
{
    Scalar root0, root1, sine, cosine, angle;
};

void prepare(ScalarResults const & values)
{
    Math::sqrt = {};
    Math::sqrt.first = values.root0;
    Math::sqrt.second = values.root1;
    Math::sin = {};
    Math::sin.first = values.sine;
    Math::cos = {};
    Math::cos.first = values.cosine;
    Math::atan2 = {};
    Math::atan2.first = values.angle;
}

bool same_quaternion(Quaternion const & a, Quaternion const & b)
{
    return same(a.q0(), b.q0()) && same(a.q1(), b.q1()) && same(a.q2(), b.q2()) && same(a.q3(), b.q3());
}

bool same_noise(Noise const & a, Noise const & b)
{
    return same_matrix(a.specific_force_variance, b.specific_force_variance) &&
           same_matrix(a.angular_rate_variance, b.angular_rate_variance) &&
           same_matrix(a.accelerometer_bias_random_walk_variance_density,
                       b.accelerometer_bias_random_walk_variance_density) &&
           same_matrix(a.gyroscope_bias_random_walk_variance_density, b.gyroscope_bias_random_walk_variance_density);
}

void calls_at_most(unsigned roots, unsigned trig, unsigned angles)
{
    __ESBMC_assert(Math::sqrt.calls <= roots && Math::sin.calls <= trig && Math::cos.calls <= trig &&
                       Math::atan2.calls <= angles,
                   "Session numerical frame: scalar returns cover every actual call");
}
} // namespace numerical_frame_proof

using namespace numerical_frame_proof;

void verify_session_quaternion_constructor_frame(Vector4 input, Scalar minimum, Quaternion output, ScalarResults values)
{
    auto const before = input;
    auto const old_output = output;
    prepare(values);
    auto const status = Quaternion::from_coefficients(input, minimum, output);
    __ESBMC_assert(same_matrix(input, before), "Session constructor frame: every coefficient input is preserved");
    __ESBMC_assert(status == Status::success || same_quaternion(output, old_output),
                   "Session constructor frame: failed normalization preserves the complete output");
    calls_at_most(1, 0, 0);
}

void verify_session_exp_frame(Vector input, Scalar minimum, Quaternion output, ScalarResults values)
{
    auto const before = input;
    auto const old_output = output;
    prepare(values);
    auto const status = formal_eskf::so3::exp(input, minimum, output);
    __ESBMC_assert(same_matrix(input, before), "Session Exp frame: every rotation-vector input is preserved");
    __ESBMC_assert(status == Status::success || same_quaternion(output, old_output),
                   "Session Exp frame: failure preserves the complete output");
    calls_at_most(2, 1, 0);
}

void verify_session_composition_frame(Quaternion a, Quaternion b, Scalar minimum, Quaternion output,
                                      ScalarResults values)
{
    auto const before_a = a;
    auto const before_b = b;
    auto const old_output = output;
    prepare(values);
    auto const status = formal_eskf::so3::compose_normalized(a, b, minimum, output);
    __ESBMC_assert(same_quaternion(a, before_a) && same_quaternion(b, before_b),
                   "Session composition frame: both complete quaternion inputs are preserved");
    __ESBMC_assert(status == Status::success || same_quaternion(output, old_output),
                   "Session composition frame: failure preserves the complete output");
    calls_at_most(1, 0, 0);
}

void verify_session_log_frame(Quaternion input, Vector output, ScalarResults values)
{
    auto const before = input;
    auto const old_output = output;
    prepare(values);
    auto const status = formal_eskf::so3::log(input, output);
    __ESBMC_assert(same_quaternion(input, before), "Session Log frame: every quaternion input is preserved");
    __ESBMC_assert(status == Status::success || same_matrix(output, old_output),
                   "Session Log frame: failure preserves all three output coordinates");
    calls_at_most(1, 0, 1);
}

void verify_session_jacobian_frame(Vector input, Matrix3 output, ScalarResults values)
{
    auto const before = input;
    auto const old_output = output;
    prepare(values);
    auto const status = formal_eskf::so3::right_jacobian(input, output);
    __ESBMC_assert(same_matrix(input, before), "Session Jacobian frame: every correction input is preserved");
    __ESBMC_assert(status == Status::success || same_matrix(output, old_output),
                   "Session Jacobian frame: failure preserves all nine output coefficients");
    calls_at_most(1, 1, 0);
}

void verify_session_transition_frame(Vector input, Scalar dt, Scalar minimum, Matrix3 output, ScalarResults values)
{
    auto const before = input;
    auto const old_output = output;
    prepare(values);
    auto const status = formal_eskf::detail::attitude_error_transition(input, dt, minimum, output);
    __ESBMC_assert(same_matrix(input, before), "Session transition frame: all angular rates are preserved");
    __ESBMC_assert(status == Status::success || same_matrix(output, old_output),
                   "Session transition frame: failure preserves all nine output coefficients");
    calls_at_most(2, 1, 0);
}

void verify_session_noise_frame(Noise input, Scalar dt, NoiseMatrix output)
{
    auto const before = input;
    auto const old_output = output;
    auto const status = formal_eskf::discretize_process_noise(input, dt, output);
    __ESBMC_assert(same_noise(input, before), "Session noise frame: all four variance groups are preserved");
    __ESBMC_assert(status == Status::success || same_matrix(output, old_output),
                   "Session noise frame: failure preserves the complete noise matrix");
}

void verify_session_rotation_matrix_frame(Quaternion input, Scalar tolerance)
{
    auto const before = input;
    (void)formal_eskf::so3::to_rotation_matrix(input);
    (void)formal_eskf::detail::validate_prediction_quaternion(input, tolerance);
    __ESBMC_assert(same_quaternion(input, before),
                   "Session rotation frame: conversion and admission preserve every quaternion coefficient");
}

void verify_session_inverse_rotation_frame(Quaternion quaternion, Vector vector)
{
    auto const before_q = quaternion;
    auto const before_v = vector;
    (void)formal_eskf::so3::inverse_rotate(quaternion, vector);
    __ESBMC_assert(same_quaternion(quaternion, before_q) && same_matrix(vector, before_v),
                   "Session inverse rotation frame: all quaternion and vector inputs are preserved");
}

void verify_session_matrix_scale_frame(Matrix3 input, Scalar scale)
{
    auto const before = input;
    (void)(input * scale);
    __ESBMC_assert(same_matrix(input, before), "Session matrix scale frame: all nine input coefficients are preserved");
}

int main() { return 0; }
