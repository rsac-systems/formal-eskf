// SPDX-License-Identifier: BSD-3-Clause

#include "covariance_oracle.hpp"
#include "aggregate_prediction.hpp"

namespace aggregate_proof
{
using Matrix = formal_eskf::linalg::Matrix<Linalg, 3, 3>;
using Covariance = formal_eskf::linalg::Matrix<Linalg, 15, 15>;

using covariance_oracle::same_matrix;

struct Replies
{
    Status admission, angle, nominal;
    Quaternion increment;
    State endpoint;
    Matrix prior_rotation, increment_rotation, force_product;
    bool prior_finite, transition_finite;
    bool noise_finite[4];
    Matrix driven_a, driven_g;
    Covariance propagated, finished;
    Status final_status;
};

struct Trace
{
    State const * state;
    Input const * input;
    Parameters const * parameters;
    Limits const * limits;
    Covariance const * prior;
    Replies const * result;
    unsigned admissions, increments, endpoints, rotations, products, finishes, checks, cross_products;
    unsigned noise_checks;
    Covariance transition;
};

Trace recording;

void check_prior(State const & state, Input const & input, Parameters const & parameters)
{
    __ESBMC_assert(same_state(state, *recording.state) && same_input(input, *recording.input) &&
                       same_parameters(parameters, *recording.parameters),
                   "Each stage receives the original prior and exact intervals");
}

Status group_status(Vector3 const & variance)
{
    if (!finite_vector(variance))
    {
        return Status::non_finite_input;
    }
    return variance(0) < 0 || variance(1) < 0 || variance(2) < 0 ? Status::domain_error : Status::success;
}

// Independent block indexing for the right/body model.
Scalar transition(unsigned i, unsigned j, Matrix const & r, Matrix const & d, Matrix const & cross, Scalar tau)
{
    if (i < 3 && j >= 3 && j < 6)
    {
        return (j == i + 3 ? Scalar{1} : Scalar{0}) * tau;
    }
    if (i >= 3 && i < 6)
    {
        auto const row = i - 3;
        if (j >= 6 && j < 9)
        {
            return cross(row, j - 6) * (-tau);
        }
        if (j >= 9 && j < 12)
        {
            return r(row, j - 9) * (-tau);
        }
    }
    if (i >= 6 && i < 9)
    {
        if (j >= 6 && j < 9)
        {
            return d(j - 6, i - 6);
        }
        if (j >= 12)
        {
            return d(j - 12, i - 6) * (-tau);
        }
    }
    return i == j ? Scalar{1} : Scalar{0};
}
} // namespace aggregate_proof

namespace formal_eskf::detail
{
using namespace aggregate_proof;

template <> Status validate_aggregate_input<Linalg>(State const & s, Input const & u, Parameters const & p)
{
    check_prior(s, u, p);
    ++recording.admissions;
    return recording.result->admission;
}

template <>
Status aggregate_increment<Linalg>(State const & s, Input const & u, Parameters const & p, Limits const & limits,
                                   Quaternion & q)
{
    check_prior(s, u, p);
    __ESBMC_assert(same(limits.raw_angle_rad, recording.limits->raw_angle_rad) &&
                       same(limits.corrected_angle_rad, recording.limits->corrected_angle_rad),
                   "Increment receives both angle limits");
    ++recording.increments;
    if (succeeded(recording.result->angle))
    {
        q = recording.result->increment;
    }
    return recording.result->angle;
}

template <>
Status aggregate_nominal<Linalg>(State const & s, Input const & u, Parameters const & p, Quaternion const & q,
                                 State & candidate)
{
    check_prior(s, u, p);
    __ESBMC_assert(same_vector(q.coefficients(), recording.result->increment.coefficients()) &&
                       same_state(candidate, *recording.state),
                   "Nominal starts with the prior and admitted increment");
    ++recording.endpoints;
    candidate = recording.result->endpoint; // The private candidate may be dirty even on failure.
    return recording.result->nominal;
}

// The shared finalizer verifies the finite guard and symmetric write.
// Check every input coefficient here, permitting any successful posterior.
template <> Status finish_covariance<Linalg, 15>(Covariance & candidate, Covariance & output)
{
    ++recording.finishes;
    Scalar values[225]{}, transported[225]{}, a[9]{}, w[9]{};
    covariance_oracle::flatten(candidate, values);
    covariance_oracle::flatten(recording.result->propagated, transported);
    covariance_oracle::flatten(recording.result->driven_a, a);
    covariance_oracle::flatten(recording.result->driven_g, w);
    auto const & n = recording.parameters->process_noise;
    auto const elapsed = recording.input->elapsed_interval_s;
    bool valid = true;
    for (unsigned i = 0; i < 15; ++i)
    {
        for (unsigned j = 0; j < 15; ++j)
        {
            Scalar driven = 0;
            if (i >= 3 && i < 6 && j >= 3 && j < 6)
            {
                driven = a[3 * (i - 3) + j - 3];
            }
            if (i >= 6 && i < 9 && j >= 6 && j < 9)
            {
                driven = w[3 * (i - 6) + j - 6];
            }
            if (i == j && i >= 9 && i < 12)
            {
                driven = n.accelerometer_bias_random_walk_variance_density(i - 9) * elapsed;
            }
            if (i == j && i >= 12)
            {
                driven = n.gyroscope_bias_random_walk_variance_density(i - 12) * elapsed;
            }
            valid = same(values[15 * i + j], transported[15 * i + j] + driven) && valid;
        }
    }
    __ESBMC_assert(valid, "All driven blocks, elapsed-time bias noise and off-block entries reach finalization");
    if (succeeded(recording.result->final_status))
    {
        output = recording.result->finished;
    }
    return recording.result->final_status;
}
} // namespace formal_eskf::detail

namespace formal_eskf::so3
{
using namespace aggregate_proof;

template <> Matrix to_rotation_matrix<Linalg>(Quaternion const & q)
{
    bool const prior = recording.rotations++ == 0;
    __ESBMC_assert(
        same_vector(q.coefficients(), (prior ? recording.state->q_nb : recording.result->increment).coefficients()),
        "Covariance uses the start attitude then the corrected rotation increment");
    return prior ? recording.result->prior_rotation : recording.result->increment_rotation;
}
} // namespace formal_eskf::so3

namespace formal_eskf::linalg
{
// The all-entry finite predicate is checked separately by the shared reset
// storage profiles. Avoid a symbolic early return at each of the 225 cells.
template <> bool all_finite(aggregate_proof::Covariance const & matrix)
{
    using namespace aggregate_proof;
    if (recording.checks++ == 0)
    {
        __ESBMC_assert(same_matrix(matrix, *recording.prior),
                       "Every coefficient of the original covariance reaches validation");
        return recording.result->prior_finite;
    }
    auto const & u = *recording.input;
    auto const tau = (u.angular_interval_s + u.acceleration_interval_s) * Scalar{0.5};
    Scalar values[225]{};
    covariance_oracle::flatten(matrix, values);
    bool valid = true;
    for (unsigned i = 0; i < 15; ++i)
    {
        for (unsigned j = 0; j < 15; ++j)
        {
            auto const expected =
                transition(i, j, recording.result->prior_rotation, recording.result->increment_rotation,
                           recording.result->force_product, tau);
            valid = same(values[i * 15 + j], expected) && valid;
        }
    }
    __ESBMC_assert(valid, "All transition coefficients use the truncated right-error model");
    recording.transition = matrix;
    return recording.result->transition_finite;
}

void verify_noise_matrix(aggregate_proof::Matrix const & variances, unsigned group)
{
    using namespace aggregate_proof;
    auto const & u = *recording.input;
    auto const & n = recording.parameters->process_noise;
    auto const tau = (u.angular_interval_s + u.acceleration_interval_s) * Scalar{0.5};
    for (unsigned i = 0; i < 3; ++i)
    {
        Scalar diagonal;
        switch (group)
        {
        case 0:
            diagonal = (n.specific_force_variance(i) * tau) * tau;
            break;
        case 1:
            diagonal = (n.angular_rate_variance(i) * tau) * tau;
            break;
        case 2:
            diagonal = n.accelerometer_bias_random_walk_variance_density(i) * u.elapsed_interval_s;
            break;
        default:
            diagonal = n.gyroscope_bias_random_walk_variance_density(i) * u.elapsed_interval_s;
            break;
        }
        for (unsigned j = 0; j < 3; ++j)
        {
            __ESBMC_assert(same(variances(i, j), i == j ? diagonal : Scalar{0}),
                           "Only rate variances get two factors of the mean duration");
        }
    }
}

template <> bool all_finite(aggregate_proof::Matrix const & matrix)
{
    using namespace aggregate_proof;
    auto const group = recording.noise_checks++;
    __ESBMC_assert(recording.checks == 2 && group < 4, "Validate the four noise blocks after checking the transition");
    verify_noise_matrix(matrix, group);
    return recording.result->noise_finite[group];
}

// As in the direct covariance proof, observe both complete operands and
// allow every 3x3 result. The fixed-array product has its own profile.
template <>
template <>
aggregate_proof::Matrix Matrix<contract_proof::Linalg, 3, 3>::operator*<3>(aggregate_proof::Matrix const & right) const
{
    using namespace aggregate_proof;
    auto const & u = *recording.input;
    auto const & state = *recording.state;
    ++recording.cross_products;
    __ESBMC_assert(same_matrix(*this, recording.result->prior_rotation),
                   "The velocity Jacobian uses the prior rotation");
    Scalar force[3]{};
    for (unsigned i = 0; i < 3; ++i)
    {
        force[i] = u.delta_velocity_b(i) / u.acceleration_interval_s - state.b_a(i);
    }
    Scalar const hat[9] = {Scalar{0}, -force[2], force[1], force[2], Scalar{0},
                           -force[0], -force[1], force[0], Scalar{0}};
    Scalar values[9]{};
    covariance_oracle::flatten(right, values);
    for (unsigned i = 0; i < 9; ++i)
    {
        __ESBMC_assert(same(values[i], hat[i]), "The cross matrix uses specific force in the acceleration window");
    }
    return recording.result->force_product;
}

template <>
aggregate_proof::Matrix sandwich<contract_proof::Linalg, 3, 3>(aggregate_proof::Matrix const & basis,
                                                               aggregate_proof::Matrix const & variances)
{
    using namespace aggregate_proof;
    bool const accel = recording.products++ == 0;
    for (unsigned i = 0; i < 3; ++i)
    {
        for (unsigned j = 0; j < 3; ++j)
        {
            __ESBMC_assert(same(basis(i, j), accel ? recording.result->prior_rotation(i, j)
                                                   : recording.result->increment_rotation(j, i)),
                           "Body accelerometer and gyro noise use distinct transported bases");
        }
    }
    __ESBMC_assert(recording.noise_checks == 4, "Every noise block must pass its own finite check");
    verify_noise_matrix(variances, accel ? 0U : 1U);
    return accel ? recording.result->driven_a : recording.result->driven_g;
}

template <>
aggregate_proof::Covariance sandwich<contract_proof::Linalg, 15, 15>(aggregate_proof::Covariance const & f,
                                                                     aggregate_proof::Covariance const & p)
{
    using namespace aggregate_proof;
    __ESBMC_assert(recording.products++ == 2 && same_matrix(p, *recording.prior),
                   "F transports the unmodified covariance after both noise products");
    __ESBMC_assert(recording.checks == 2 && same_matrix(f, recording.transition),
                   "The checked transition reaches the covariance product unchanged");
    return recording.result->propagated;
}
} // namespace formal_eskf::linalg

using namespace aggregate_proof;

void verify_aggregate_covariance(State state, Covariance covariance, Input input, Parameters parameters, Limits limits,
                                 State output, Covariance result, Replies replies, bool state_in_place)
{
    constexpr bool covariance_in_place = FORMAL_ESKF_PROOF_ALIAS != 0;
    auto const prior = state;
    auto const p = covariance;
    auto const u = input;
    auto const args = parameters;
    auto const bounds = limits;
    auto & destination = state_in_place ? state : output;
    auto & published = covariance_in_place ? covariance : result;
    auto const old = destination;
    auto const old_p = published;
    recording = {&prior, &u, &args, &bounds, &p, &replies, 0, 0, 0, 0, 0, 0, 0, 0, 0, {}};
    auto const actual =
        formal_eskf::predict_aggregate(state, covariance, input, parameters, limits, destination, published);
    auto expected = replies.admission;
    auto const & n = args.process_noise;
    if (succeeded(expected) && !replies.prior_finite)
    {
        expected = Status::non_finite_input;
    }
    if (succeeded(expected))
    {
        expected = group_status(n.specific_force_variance);
    }
    if (succeeded(expected))
    {
        expected = group_status(n.angular_rate_variance);
    }
    if (succeeded(expected))
    {
        expected = group_status(n.accelerometer_bias_random_walk_variance_density);
    }
    if (succeeded(expected))
    {
        expected = group_status(n.gyroscope_bias_random_walk_variance_density);
    }
    __ESBMC_assert(recording.admissions == 1 && recording.increments == unsigned(succeeded(expected)),
                   "Noise validation precedes angle evaluation");
    if (succeeded(expected))
    {
        expected = replies.angle;
    }
    __ESBMC_assert(recording.endpoints == unsigned(succeeded(expected)),
                   "Nominal evaluation follows angular admission");
    if (succeeded(expected))
    {
        expected = replies.nominal;
    }
    auto const tau = (u.angular_interval_s + u.acceleration_interval_s) * Scalar{0.5};
    Vector3 f;
    if (succeeded(expected))
    {
        for (unsigned i = 0; i < 3; ++i)
        {
            f(i) = u.delta_velocity_b(i) / u.acceleration_interval_s - prior.b_a(i);
        }
        if (!std::isfinite(tau) || !finite_vector(f))
        {
            expected = Status::non_finite_result;
        }
    }
    __ESBMC_assert(recording.rotations == (succeeded(expected) ? 2U : 0U),
                   "Invalid aggregate rate stops before covariance construction");
    __ESBMC_assert(recording.checks == unsigned(succeeded(replies.admission)) + unsigned(succeeded(expected)) &&
                       recording.cross_products == unsigned(succeeded(expected)),
                   "The prior and transition are checked at their own stage");
    if (succeeded(expected))
    {
        bool valid = replies.transition_finite;
        unsigned checks = 0;
        for (unsigned i = 0; i < 4 && valid; ++i)
        {
            ++checks;
            valid = replies.noise_finite[i];
        }
        __ESBMC_assert(recording.noise_checks == checks, "Noise validation stops on the first failure");
        if (!valid)
        {
            expected = Status::non_finite_result;
        }
    }
    __ESBMC_assert(recording.products == (succeeded(expected) ? 3U : 0U),
                   "Non-finite transition and noise prevent all sandwich calls");
    __ESBMC_assert(recording.finishes == unsigned(succeeded(expected)), "Only the complete prediction is finalized");
    if (succeeded(expected))
    {
        expected = replies.final_status;
    }
    __ESBMC_assert(actual == expected, "Joint prediction propagates the first failure including finalization failure");
    __ESBMC_assert((succeeded(actual) ? same_matrix(published, replies.finished) : same_matrix(published, old_p)),
                   "Finalizer success publishes the complete covariance and failure retains every old entry");
    __ESBMC_assert(same_state(destination, succeeded(actual) ? replies.endpoint : old),
                   "Only joint success publishes the endpoint state");
    __ESBMC_assert((state_in_place || same_state(state, prior)) &&
                       (covariance_in_place || same_matrix(covariance, p)) && same_input(input, u) &&
                       same_parameters(parameters, args) && same(limits.raw_angle_rad, bounds.raw_angle_rad) &&
                       same(limits.corrected_angle_rad, bounds.corrected_angle_rad),
                   "Joint propagation preserves all non-aliased inputs");
}
#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
