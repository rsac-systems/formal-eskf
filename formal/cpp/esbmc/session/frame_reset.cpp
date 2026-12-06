// SPDX-License-Identifier: BSD-3-Clause

#include "../initialization/support.hpp"
#include <formal_eskf/runtime/fusion/frame_navigation.hpp>

namespace frame_reset_proof
{
using namespace startup_proof;
using covariance_oracle::same_matrix;
using Matrix = formal_eskf::linalg::Matrix<Backend, 3, 3>;
using Vector2 = formal_eskf::linalg::Vector<Backend, 2>;
using Transform = formal_eskf::geodesy::NedTransform<Backend>;
using Group = formal_eskf::runtime::NavigationReset;

struct Replies
{
    State forward, reset, backward;
    Covariance forward_covariance, reset_covariance, backward_covariance;
    Vector delta;
    Status forward_status, reset_status, backward_status;
};

State * state_target;
Covariance * covariance_target;
State const * prior;
Covariance const * prior_covariance;
Transform const * frame;
Transform inverse;
Vector const * measurement;
Vector const * variances;
Replies const * replies;
Scalar minimum;
Group group;
unsigned rebases, resets;

bool same_transform(Transform const & a, Transform const & b)
{
    return same_matrix(a.rotation, b.rotation) && same_matrix(a.translation, b.translation);
}

void unpublished()
{
    __ESBMC_assert(startup_proof::same_state(*state_target, *prior) &&
                       same_matrix(*covariance_target, *prior_covariance),
                   "Frame reset: caller state and covariance remain unchanged until backward rebase succeeds");
}

void reset_request(State const & state, Covariance const & P, State & output, Covariance & output_P, Group selected)
{
    unpublished();
    __ESBMC_assert(rebases == 1 && replies->forward_status == Status::success && resets++ == 0 && group == selected &&
                       startup_proof::same_state(state, replies->forward) &&
                       same_matrix(P, replies->forward_covariance) && &state == &output && &P == &output_P &&
                       &output != state_target && &output_P != covariance_target,
                   "Frame reset: selected recovery receives the forward result and updates only separate scratch");
    // Scratch may change even on failure. Only the outer transaction owns the
    // caller outputs; the actual recovery producer has a stronger failure frame.
    output = replies->reset;
    output_P = replies->reset_covariance;
}
} // namespace frame_reset_proof

namespace formal_eskf::runtime
{
template <>
Status rebase_origin<startup_proof::Backend>(startup_proof::State const & state, startup_proof::Covariance const & P,
                                             frame_reset_proof::Transform const & transform,
                                             startup_proof::Scalar minimum, startup_proof::State & output,
                                             startup_proof::Covariance & output_P)
{
    using namespace frame_reset_proof;
    unpublished();
    __ESBMC_assert(same(minimum, frame_reset_proof::minimum) && rebases < 2,
                   "Frame reset: both rebases retain the original norm threshold");
    if (rebases++ == 0)
    {
        __ESBMC_assert(resets == 0 && &state == state_target && &P == covariance_target && &output != state_target &&
                           &output_P != covariance_target && same_transform(transform, *frame),
                       "Frame reset: forward rebase receives the original state, covariance and declared frame");
        output = replies->forward;
        output_P = replies->forward_covariance;
        return replies->forward_status;
    }
    __ESBMC_assert(resets == 1 && replies->reset_status == Status::success &&
                       startup_proof::same_state(state, replies->reset) && same_matrix(P, replies->reset_covariance) &&
                       &output == state_target && &output_P == covariance_target && same_transform(transform, inverse),
                   "Frame reset: backward rebase receives the reset scratch and exact inverse transform");
    // The paired actual rebase producer is failure atomic in this alias layout.
    if (replies->backward_status == Status::success)
    {
        output = replies->backward;
        output_P = replies->backward_covariance;
    }
    return replies->backward_status;
}

template <>
Status reset_gnss_horizontal_position<startup_proof::Backend>(
    startup_proof::State const & state, startup_proof::Covariance const & P,
    frame_reset_proof::Vector2 const & measurement, frame_reset_proof::Vector2 const & variances,
    startup_proof::State & output, startup_proof::Covariance & output_P, frame_reset_proof::Vector2 & delta)
{
    using namespace frame_reset_proof;
    reset_request(state, P, output, output_P, Group::horizontal_position);
    for (unsigned i = 0; i < 2; ++i)
    {
        __ESBMC_assert(same(measurement(i), (*frame_reset_proof::measurement)(i)) &&
                           same(variances(i), (*frame_reset_proof::variances)(i)),
                       "Frame reset: horizontal recovery consumes only North/East measurement and variances");
        delta(i) = replies->delta(i);
    }
    return replies->reset_status;
}

template <>
Status
reset_vertical_position<startup_proof::Backend>(startup_proof::State const & state, startup_proof::Covariance const & P,
                                                startup_proof::Scalar measurement, startup_proof::Scalar variance,
                                                startup_proof::State & output, startup_proof::Covariance & output_P,
                                                startup_proof::Scalar & delta)
{
    using namespace frame_reset_proof;
    reset_request(state, P, output, output_P, Group::vertical_position);
    __ESBMC_assert(same(measurement, (*frame_reset_proof::measurement)(2)) &&
                       same(variance, (*frame_reset_proof::variances)(2)),
                   "Frame reset: height recovery consumes the declared Down measurement and variance");
    delta = replies->delta(2);
    return replies->reset_status;
}

template <>
Status
reset_vertical_velocity<startup_proof::Backend>(startup_proof::State const & state, startup_proof::Covariance const & P,
                                                startup_proof::Scalar measurement, startup_proof::Scalar variance,
                                                startup_proof::State & output, startup_proof::Covariance & output_P,
                                                startup_proof::Scalar & delta)
{
    using namespace frame_reset_proof;
    reset_request(state, P, output, output_P, Group::vertical_velocity);
    __ESBMC_assert(same(measurement, (*frame_reset_proof::measurement)(2)) &&
                       same(variance, (*frame_reset_proof::variances)(2)),
                   "Frame reset: vertical velocity recovery consumes the declared Down measurement and variance");
    delta = replies->delta(2);
    return replies->reset_status;
}

template <>
Status reset_velocity<startup_proof::Backend>(startup_proof::State const & state, startup_proof::Covariance const & P,
                                              startup_proof::Vector const & measurement,
                                              startup_proof::Vector const & variances, startup_proof::State & output,
                                              startup_proof::Covariance & output_P, startup_proof::Vector & delta)
{
    using namespace frame_reset_proof;
    reset_request(state, P, output, output_P, Group::velocity);
    __ESBMC_assert(same_matrix(measurement, *frame_reset_proof::measurement) &&
                       same_matrix(variances, *frame_reset_proof::variances),
                   "Frame reset: velocity recovery consumes all three measurement axes and variances");
    delta = replies->delta;
    return replies->reset_status;
}
} // namespace formal_eskf::runtime

void verify_frame_navigation_reset(startup_proof::State state, startup_proof::Covariance covariance,
                                   frame_reset_proof::Transform frame, frame_reset_proof::Group group,
                                   startup_proof::Vector measurement, startup_proof::Vector variances,
                                   startup_proof::Scalar minimum, startup_proof::Vector delta,
                                   frame_reset_proof::Replies outcomes)
{
    using namespace frame_reset_proof;
    auto const before_state = state;
    auto const before_covariance = covariance;
    auto const before_frame = frame;
    auto const before_measurement = measurement;
    auto const before_variances = variances;
    auto const before_delta = delta;
    frame_reset_proof::state_target = &state;
    frame_reset_proof::covariance_target = &covariance;
    frame_reset_proof::prior = &before_state;
    frame_reset_proof::prior_covariance = &before_covariance;
    frame_reset_proof::frame = &before_frame;
    frame_reset_proof::measurement = &before_measurement;
    frame_reset_proof::variances = &before_variances;
    frame_reset_proof::minimum = minimum;
    frame_reset_proof::group = group;
    frame_reset_proof::replies = &outcomes;
    rebases = resets = 0;

    bool inverse_finite = true;
    for (unsigned row = 0; row < 3; ++row)
    {
        Scalar product = 0;
        for (unsigned column = 0; column < 3; ++column)
        {
            inverse.rotation(row, column) = frame.rotation(column, row);
            product = product + frame.rotation(column, row) * frame.translation(column);
        }
        inverse.translation(row) = -product;
        inverse_finite &= std::isfinite(inverse.translation(row));
    }
    bool const valid_group = group == Group::horizontal_position || group == Group::vertical_position ||
                             group == Group::velocity || group == Group::vertical_velocity;
    Status const expected = outcomes.forward_status != Status::success ? outcomes.forward_status
                            : !valid_group                             ? Status::domain_error
                            : outcomes.reset_status != Status::success ? outcomes.reset_status
                            : !inverse_finite                          ? Status::non_finite_result
                                                                       : outcomes.backward_status;
    Vector expected_delta;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        bool const selected = group == Group::velocity || (group == Group::horizontal_position ? axis < 2 : axis == 2);
        expected_delta(axis) = selected ? outcomes.delta(axis) : Scalar{0};
    }
    auto const actual = formal_eskf::runtime::reset_navigation_in_frame(state, covariance, frame, group, measurement,
                                                                        variances, minimum, delta);
    __ESBMC_assert(actual == expected &&
                       resets == (outcomes.forward_status == Status::success && valid_group ? 1U : 0U) &&
                       rebases == (outcomes.forward_status == Status::success && valid_group &&
                                           outcomes.reset_status == Status::success && inverse_finite
                                       ? 2U
                                       : 1U),
                   "Frame reset: exact stage order, invalid-group rejection and first failure propagation");
    bool const success = actual == Status::success;
    __ESBMC_assert(startup_proof::same_state(state, success ? outcomes.backward : before_state) &&
                       same_matrix(covariance, success ? outcomes.backward_covariance : before_covariance) &&
                       same_matrix(delta, success ? expected_delta : before_delta),
                   "Frame reset: publish complete state, covariance and selected-axis delta only after success");
    __ESBMC_assert(same_transform(frame, before_frame) && same_matrix(measurement, before_measurement) &&
                       same_matrix(variances, before_variances),
                   "Frame reset: declared frame and all borrowed measurements remain unchanged");
}

int main() { return 0; }
