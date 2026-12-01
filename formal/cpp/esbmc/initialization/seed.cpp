// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"

namespace
{
using namespace startup_proof;
using Matrix3 = formal_eskf::linalg::Matrix<Backend, 3, 3>;
using Vector4 = formal_eskf::linalg::Vector<Backend, 4>;
Startup const * expected_owner;
Quaternion constructed;
Vector4 normalization_input;
Scalar minimum_norm;
Status constructor_status, covariance_status;
State covariance_input, published_state;
Covariance published_covariance;
Matrix3 variance_input;
unsigned constructors, covariances, checked_coefficient;

void check_seed_state(State const & actual, Quaternion const & attitude)
{
    __ESBMC_assert(same(actual.q_nb.q0(), attitude.q0()) && same(actual.q_nb.q1(), attitude.q1()) &&
                       same(actual.q_nb.q2(), attitude.q2()) && same(actual.q_nb.q3(), attitude.q3()),
                   "Seed forwards every coefficient of the qualified or normalized attitude");
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        // Explicit constants are independent of the production State defaults.
        __ESBMC_assert(same(actual.p_n(axis), Scalar{0}) && same(actual.v_n(axis), Scalar{0}) &&
                           same(actual.b_a(axis), Scalar{0}) && same(actual.b_g(axis), Scalar{0}),
                       "Startup seeds every position, velocity and residual bias coefficient to positive zero");
    }
}

void prepare(Startup const & owner, State const & state, Covariance const & covariance, Status status)
{
    expected_owner = &owner;
    published_state = state;
    published_covariance = covariance;
    covariance_status = status;
    constructors = covariances = 0;
    Math::hypot = {};
    Math::atan2 = {};
    Math::sin = {};
    Math::cos = {};
}

void check_result(Status status, Status expected, State const & state, Covariance const & covariance,
                  State const & prior_state, Covariance const & prior_covariance)
{
    __ESBMC_assert(status == expected, "Seed preserves the first producer failure status");
    if (status == Status::success)
    {
        __ESBMC_assert(same_state(state, published_state), "Seed publishes the complete successful nominal result");
        __ESBMC_assert(same_covariance_cell(covariance, published_covariance, checked_coefficient),
                       "Seed publishes the arbitrary successful covariance coefficient");
    }
    else
    {
        __ESBMC_assert(same_state(state, prior_state), "Failed seed preserves the complete nominal output");
        __ESBMC_assert(same_covariance_cell(covariance, prior_covariance, checked_coefficient),
                       "Failed seed preserves the arbitrary covariance output coefficient");
    }
}
} // namespace

namespace formal_eskf::so3
{
template <> Status Quaternion::from_coefficients(vector4_type const & input, value_type minimum, Quaternion & output)
{
    __ESBMC_assert(constructors++ == 0 && covariances == 0,
                   "Seed normalizes its attitude before covariance preparation");
    normalization_input = input;
    minimum_norm = minimum;
    if (constructor_status == Status::success)
    {
        output = constructed;
    }
    return constructor_status;
}
} // namespace formal_eskf::so3

namespace formal_eskf::runtime
{
template <>
Status Startup::seed_covariance(state_type const & candidate, Matrix3 const & variance, state_type & state,
                                covariance_type & covariance) const
{
    __ESBMC_assert(this == expected_owner && covariances++ == 0,
                   "Seed covariance preparation uses the original owner once");
    covariance_input = candidate;
    variance_input = variance;
    if (covariance_status == Status::success)
    {
        state = published_state;
        covariance = published_covariance;
    }
    return covariance_status;
}
} // namespace formal_eskf::runtime

void verify_startup_attitude_seed(Startup owner, Quaternion attitude, std::array<Scalar, 3> variance, State state,
                                  Covariance covariance, State produced_state, Covariance produced_covariance,
                                  Status status, unsigned coefficient)
{
    // The coordinate is independent of production inputs and control flow.
    // Universal quantification covers all 225 cells without 225 repeated guards.
    __ESBMC_assume(coefficient < 225);
    checked_coefficient = coefficient;
    Snapshot saved;
    capture(owner, saved);
    auto const prior_state = state;
    auto const prior_covariance = covariance;
    auto const external_attitude = attitude;
    Scalar const prior_variance[3] = {variance[0], variance[1], variance[2]};
    auto const prior_attitude = FORMAL_ESKF_PROOF_ALIAS ? state.q_nb : attitude;
    bool admitted = owner.valid() && contract_proof::finite_vector(prior_attitude.coefficients());
    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        admitted = std::isfinite(variance[axis]) && variance[axis] > Scalar{0} && admitted;
    }
    prepare(owner, produced_state, produced_covariance, status);

    auto const result =
        owner.seed_attitude(FORMAL_ESKF_PROOF_ALIAS ? state.q_nb : attitude, variance, state, covariance);
    check_result(result, admitted ? status : Status::domain_error, state, covariance, prior_state, prior_covariance);
    __ESBMC_assert(constructors == 0 && covariances == static_cast<unsigned>(admitted),
                   "Caller-qualified attitude is forwarded without a second normalization or implicit IMU collection");
    if (admitted)
    {
        check_seed_state(covariance_input, prior_attitude);
        for (std::size_t row = 0; row < 3; ++row)
        {
            for (std::size_t column = 0; column < 3; ++column)
            {
                __ESBMC_assert(same(variance_input(row, column), row == column ? variance[row] : Scalar{0}),
                               "External attitude uncertainty remains in local NED axes before transport");
            }
        }
    }
    __ESBMC_assert(same(attitude.q0(), external_attitude.q0()) && same(attitude.q1(), external_attitude.q1()) &&
                       same(attitude.q2(), external_attitude.q2()) && same(attitude.q3(), external_attitude.q3()),
                   "Attitude seeding preserves the separate attitude input");
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        __ESBMC_assert(same(variance[axis], prior_variance[axis]), "Attitude seeding preserves every input variance");
    }
    same_owner(owner, saved);
}

void verify_startup_imu_seed(Startup owner, State state, Covariance covariance, Quaternion q, State produced_state,
                             Covariance produced_covariance, Status q_status, Status p_status, Scalar horizontal,
                             Scalar angle0, Scalar angle1, Scalar cosine0, Scalar cosine1, Scalar sine0, Scalar sine1,
                             unsigned coefficient)
{
    __ESBMC_assume(coefficient < 225);
    checked_coefficient = coefficient;
    Snapshot saved;
    capture(owner, saved);
    auto const prior_state = state;
    auto const prior_covariance = covariance;
    prepare(owner, produced_state, produced_covariance, p_status);
    constructed = q;
    constructor_status = q_status;
    Math::hypot.first = horizontal;
    Math::atan2.first = angle0;
    Math::atan2.second = angle1;
    Math::cos.first = cosine0;
    Math::cos.second = cosine1;
    Math::sin.first = sine0;
    Math::sin.second = sine1;

    auto const status = owner.seed(state, covariance);
    auto const expected = !saved.m_ready ? Status::domain_error : q_status != Status::success ? q_status : p_status;
    check_result(status, expected, state, covariance, prior_state, prior_covariance);
    __ESBMC_assert(constructors == static_cast<unsigned>(saved.m_ready) &&
                       covariances == static_cast<unsigned>(saved.m_ready && q_status == Status::success),
                   "IMU seed requires readiness and successful attitude construction before covariance");
    if (saved.m_ready)
    {
        auto const & f = saved.m_filtered.specific_force_b;
        bool const roll_defined = horizontal > Scalar{0};
        Scalar const roll = roll_defined ? angle0 : Scalar{0};
        Scalar const pitch = roll_defined ? angle1 : angle0;
        __ESBMC_assert(Math::hypot.calls == 1 && same(Math::hypot.y0, f(1)) && same(Math::hypot.x0, f(2)),
                       "Tilt seed uses the lateral/vertical force magnitude");
        __ESBMC_assert(Math::atan2.calls == (roll_defined ? 2U : 1U), "Vertical pitch chooses a zero roll gauge");
        if (roll_defined)
        {
            __ESBMC_assert(same(Math::atan2.y0, -f(1)) && same(Math::atan2.x0, -f(2)) && same(Math::atan2.y1, f(0)) &&
                               same(Math::atan2.x1, horizontal),
                           "Roll and pitch use the declared body specific-force axes and signs");
        }
        else
        {
            __ESBMC_assert(same(Math::atan2.y0, f(0)) && same(Math::atan2.x0, horizontal),
                           "The vertical-gauge branch still computes pitch from forward force");
        }
        __ESBMC_assert(Math::cos.calls == 2 && Math::sin.calls == 2 && same(Math::cos.argument0, roll / Scalar{2}) &&
                           same(Math::sin.argument0, roll / Scalar{2}) &&
                           same(Math::cos.argument1, pitch / Scalar{2}) && same(Math::sin.argument1, pitch / Scalar{2}),
                       "Quaternion seed uses half roll and half pitch");
        __ESBMC_assert(
            same(normalization_input(0), cosine0 * cosine1) && same(normalization_input(1), sine0 * cosine1) &&
                same(normalization_input(2), cosine0 * sine1) && same(normalization_input(3), -sine0 * sine1) &&
                same(minimum_norm, saved.m_parameters.minimum_quaternion_norm),
            "Normalization receives scalar-first zero-yaw quaternion coefficients and the configured norm bound");
    }
    else
    {
        __ESBMC_assert(Math::hypot.calls == 0 && Math::atan2.calls == 0 && Math::sin.calls == 0 && Math::cos.calls == 0,
                       "An unready seed does not evaluate attitude mathematics");
    }
    if (covariances != 0)
    {
        check_seed_state(covariance_input, q);
        for (std::size_t row = 0; row < 3; ++row)
        {
            for (std::size_t column = 0; column < 3; ++column)
            {
                __ESBMC_assert(same(variance_input(row, column),
                                    row == column && row < 2 ? saved.m_parameters.tilt_variance : Scalar{0}),
                               "IMU seed has local tilt uncertainty and a zero-variance relative-yaw gauge");
            }
        }
    }
    same_owner(owner, saved);
}
