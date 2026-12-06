// SPDX-License-Identifier: BSD-3-Clause

#include "../height_transaction_support.hpp"

#ifndef FORMAL_ESKF_PROOF_HEIGHT_SOURCE
#define FORMAL_ESKF_PROOF_HEIGHT_SOURCE 0
#endif

#ifndef FORMAL_ESKF_PROOF_HEIGHT_STAGE
#define FORMAL_ESKF_PROOF_HEIGHT_STAGE 3
#endif

namespace height_geographic_reset_proof
{
using namespace height_transaction_proof;
using Prediction = Manager::prediction_type;
using Transform = formal_eskf::geodesy::NedTransform<Backend>;
using Frame = formal_eskf::geodesy::LocalNed<Backend>;
using Datum = formal_eskf::runtime::HeightDatum<Backend>;
using Vector = Manager::vector_type;
using Geometry = Manager::Geometry;
static_assert(FORMAL_ESKF_PROOF_BINARY64 && FORMAL_ESKF_PROOF_SESSION_SOLVE && ESKF_CODEGEN);
static_assert(std::is_same_v<Backend, startup_proof::Backend>);
static_assert(FORMAL_ESKF_PROOF_HEIGHT_SOURCE == 0 || FORMAL_ESKF_PROOF_HEIGHT_SOURCE == 1);

struct Replies
{
    Scalar altitude;
    Transform transform;
    State state;
    Covariance covariance;
    Vector ignored_delta;
    Status prediction, frame, reset;
};

Manager const * owner;
State const * prior;
Covariance const * prior_P;
Geometry const * geometry;
Replies const * replies;
Scalar measured_altitude, variance;
unsigned predictions, frames, resets;
} // namespace height_geographic_reset_proof

namespace formal_eskf::runtime
{
template <>
Status HeightAiding<startup_proof::Backend>::height_prediction(state_type const & state, Geometry const * geometry,
                                                               prediction_type & output) const
{
    using namespace height_geographic_reset_proof;
    __ESBMC_assert(this == owner && geometry == height_geographic_reset_proof::geometry && &state == prior &&
                       predictions++ == 0 && frames == 0 && resets == 0,
                   "Geographic height reset: predict the original state's height in the declared geometry first");
    output.altitude = replies->altitude;
    return replies->prediction;
}

template <>
Status HeightAiding<startup_proof::Backend>::height_frame(state_type const & state, Geometry const & geometry,
                                                          geodesy::NedTransform<startup_proof::Backend> & output) const
{
    using namespace height_geographic_reset_proof;
    __ESBMC_assert(this == owner && &geometry == height_geographic_reset_proof::geometry && &state == prior &&
                       predictions == 1 && replies->prediction == Status::success && frames++ == 0 && resets == 0,
                   "Geographic height reset: derive the same estimated-point frame only after height prediction");
    output = replies->transform;
    return replies->frame;
}

template <>
Status
reset_navigation_in_frame<startup_proof::Backend>(startup_proof::State & state, startup_proof::Covariance & covariance,
                                                  height_geographic_reset_proof::Transform const & transform,
                                                  NavigationReset group, startup_proof::Vector const & measurement,
                                                  startup_proof::Vector const & variances, double minimum,
                                                  startup_proof::Vector & delta)
{
    using namespace height_geographic_reset_proof;
    __ESBMC_assert(
        predictions == 1 && frames == 1 && replies->frame == Status::success && resets++ == 0 && &state == prior &&
            &covariance == prior_P && group == NavigationReset::vertical_position &&
            same_matrix(transform.rotation, replies->transform.rotation) &&
            same_matrix(transform.translation, replies->transform.translation) &&
            same(minimum, owner->m_parameters.minimum_quaternion_norm),
        "Geographic height reset: recover Down in the prepared frame with original state, covariance and norm");
    __ESBMC_assert(same(measurement(0), Scalar{0}) && same(measurement(1), Scalar{0}) &&
                       same(measurement(2), replies->altitude - measured_altitude) && same(variances(0), Scalar{0}) &&
                       same(variances(1), Scalar{0}) && same(variances(2), variance),
                   "Geographic height reset: predicted-minus-measured Down and only the supplied vertical variance");
    if (replies->reset == Status::success)
    {
        state = replies->state;
        covariance = replies->covariance;
        delta = replies->ignored_delta;
    }
    return replies->reset;
}
} // namespace formal_eskf::runtime

void verify_session_geographic_height_reset(height_geographic_reset_proof::Manager owner, startup_proof::State state,
                                            startup_proof::Covariance covariance, std::uint64_t now, double altitude,
                                            double variance, height_geographic_reset_proof::Result result,
                                            height_geographic_reset_proof::Frame frame,
                                            height_geographic_reset_proof::Datum datum, double reference,
                                            height_geographic_reset_proof::Replies outcomes)
{
    using namespace height_geographic_reset_proof;
    // Disjoint first-failure partitions cover every status triple. Numerical
    // values and the complete prior/reply objects remain arbitrary in each.
    static_assert(FORMAL_ESKF_PROOF_HEIGHT_STAGE <= 3);
    unsigned const stage = outcomes.prediction != Status::success ? 0U
                           : outcomes.frame != Status::success    ? 1U
                           : outcomes.reset != Status::success    ? 2U
                                                                  : 3U;
    __ESBMC_assume(stage == FORMAL_ESKF_PROOF_HEIGHT_STAGE);
    // These are identities under the partition premise. Materialize the fixed
    // successes so symbolic execution eliminates the impossible earlier paths.
    if constexpr (FORMAL_ESKF_PROOF_HEIGHT_STAGE >= 1)
        outcomes.prediction = Status::success;
    if constexpr (FORMAL_ESKF_PROOF_HEIGHT_STAGE >= 2)
        outcomes.frame = Status::success;
    if constexpr (FORMAL_ESKF_PROOF_HEIGHT_STAGE == 3)
        outcomes.reset = Status::success;
    auto const before = owner;
    auto const before_state = state;
    auto expected_state = state;
    auto expected_P = covariance;
    auto expected = owner;
    auto expected_result = result;
    constexpr unsigned index = FORMAL_ESKF_PROOF_HEIGHT_SOURCE;
    constexpr auto source = static_cast<Source>(index);
    Geometry geometry{frame, datum, reference};
    height_geographic_reset_proof::owner = &owner;
    height_geographic_reset_proof::prior = &state;
    height_geographic_reset_proof::prior_P = &covariance;
    height_geographic_reset_proof::geometry = &geometry;
    height_geographic_reset_proof::replies = &outcomes;
    height_geographic_reset_proof::measured_altitude = altitude;
    height_geographic_reset_proof::variance = variance;
    predictions = frames = resets = 0;
    Status const status = outcomes.prediction != Status::success ? outcomes.prediction
                          : outcomes.frame != Status::success    ? outcomes.frame
                                                                 : outcomes.reset;
    expected_result.status = status;
    expected_result.evidence[index].reset_attempted = true;
    if (status != Status::success)
    {
        expected_result.evidence[index].reset_status = status;
    }
    else
    {
        expected_state = outcomes.state;
        expected_P = outcomes.covariance;
        Scalar const delta = outcomes.altitude - altitude;
        expected.m_sessions[0].bias.value = before.m_sessions[0].bias.value + delta;
        expected.m_sessions[1].bias.value = before.m_sessions[1].bias.value + delta;
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            expected_result.position_delta_n(axis) =
                result.position_delta_n(axis) + (outcomes.state.p_n(axis) - before_state.p_n(axis));
        }
        expected_result.height_delta = result.height_resets == 0 ? delta : result.height_delta + delta;
        expected_result.height_resets = result.height_resets + 1;
        expected.m_last_height_progress = now;
        expected.m_sessions[index].progress_time = now;
        expected.m_sessions[index].reset_time = now;
        expected.m_sessions[index].fusion_reset = true;
        expected_result.diagnostics[index].time_us = before.m_sessions[index].sample_time;
        expected_result.diagnostics[index].reset = true;
    }
    owner.reset_height(source, now, altitude, variance, state, covariance, result, &geometry);
    __ESBMC_assert(predictions == 1 && frames == unsigned(outcomes.prediction == Status::success) &&
                       resets == unsigned(outcomes.prediction == Status::success && outcomes.frame == Status::success),
                   "Geographic height reset: first failure stops all later stages");
    check_manager(owner, expected);
    check_result(result, expected_result);
    check_state(state, expected_state);
    check_matrix(covariance, expected_P);
}

int main() { return 0; }
