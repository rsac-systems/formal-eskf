// SPDX-License-Identifier: BSD-3-Clause

#include "../height_transaction_support.hpp"

#ifndef FORMAL_ESKF_PROOF_HEIGHT_SOURCE
#define FORMAL_ESKF_PROOF_HEIGHT_SOURCE 0
#endif

namespace height_recovery_proof
{
using namespace height_transaction_proof;
using Geometry = Manager::Geometry;
using Frame = formal_eskf::geodesy::LocalNed<Backend>;
using Datum = formal_eskf::runtime::HeightDatum<Backend>;
using Transform = formal_eskf::geodesy::NedTransform<Backend>;
using Vector = Manager::vector_type;
static_assert(FORMAL_ESKF_PROOF_SESSION_SOLVE && FORMAL_ESKF_PROOF_BINARY64 && ESKF_CODEGEN);
static_assert(FORMAL_ESKF_PROOF_HEIGHT_SOURCE == 0 || FORMAL_ESKF_PROOF_HEIGHT_SOURCE == 1);
constexpr unsigned index = FORMAL_ESKF_PROOF_HEIGHT_SOURCE;
constexpr Source selected = static_cast<Source>(index);

struct Replies
{
    Manager owner{{}};
    State position, velocity;
    Covariance position_P, velocity_P;
    Result result;
    Scalar altitude;
    Transform transform;
    Vector delta;
    Status prediction, frame, velocity_status;
};

Manager const * owner;
State const * state_address;
Covariance const * P_address;
Geometry const * geometry;
Replies const * replies;
Scalar observed, variance;
std::uint64_t now;
unsigned resets, predictions, frames, velocities;
} // namespace height_recovery_proof

namespace formal_eskf::runtime
{
template <>
void HeightAiding<startup_proof::Backend>::reset_height(Source source, std::uint64_t time, double altitude,
                                                        double variance, state_type & state, covariance_type & P,
                                                        Result & result, Geometry const * geometry)
{
    using namespace height_recovery_proof;
    __ESBMC_assert(this == owner && source == selected && time == now && resets++ == 0 && predictions == 0 &&
                       same(altitude, observed) && same(variance, height_recovery_proof::variance) &&
                       geometry == height_recovery_proof::geometry && &state == state_address && &P == P_address,
                   "Height recovery: reset uses the selected source, observed altitude, variance and same geometry");
    // Overapproximate every permitted partial child write, including failures.
    // The exact reset contract supplies stronger ownership/domain facts separately.
    *this = replies->owner;
    state = replies->position;
    P = replies->position_P;
    result = replies->result;
}

template <>
Status HeightAiding<startup_proof::Backend>::height_prediction(state_type const & state, Geometry const * geometry,
                                                               prediction_type & output) const
{
    using namespace height_recovery_proof;
    __ESBMC_assert(this == owner && resets == 1 && replies->result.status == Status::success && predictions++ == 0 &&
                       geometry == height_recovery_proof::geometry && &state == state_address,
                   "Height recovery: predict after height reset using its actual candidate and unchanged geometry");
    check_state(state, replies->position);
    output.altitude = replies->altitude;
    return replies->prediction;
}

template <>
Status HeightAiding<startup_proof::Backend>::height_frame(state_type const & state, Geometry const & geometry,
                                                          geodesy::NedTransform<startup_proof::Backend> & output) const
{
    using namespace height_recovery_proof;
    __ESBMC_assert(this == owner && predictions == 1 && replies->prediction == Status::success && frames++ == 0 &&
                       &geometry == height_recovery_proof::geometry && &state == state_address,
                   "Height recovery: velocity frame is prepared only after successful post-reset height prediction");
    check_state(state, replies->position);
    output = replies->transform;
    return replies->frame;
}

template <>
Status reset_navigation_in_frame<startup_proof::Backend>(startup_proof::State & state, startup_proof::Covariance & P,
                                                         height_recovery_proof::Transform const & transform,
                                                         NavigationReset group,
                                                         startup_proof::Vector const & measurement,
                                                         startup_proof::Vector const & variances, double minimum,
                                                         startup_proof::Vector & delta)
{
    using namespace height_recovery_proof;
    __ESBMC_assert(frames == 1 && replies->frame == Status::success && velocities++ == 0 && &state == state_address &&
                       &P == P_address && group == NavigationReset::vertical_velocity &&
                       same_matrix(transform.rotation, replies->transform.rotation) &&
                       same_matrix(transform.translation, replies->transform.translation) &&
                       same(minimum, replies->owner.m_parameters.minimum_quaternion_norm),
                   "Height recovery: zero vertical velocity uses the post-height candidate in the prepared frame");
    check_state(state, replies->position);
    check_matrix(P, replies->position_P);
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        __ESBMC_assert(
            same(measurement(axis), Scalar{0}) &&
                same(variances(axis), axis == 2 ? replies->owner.m_parameters.reset_velocity_variance : Scalar{0}),
            "Height recovery: zero velocity and only the declared vertical reset variance");
    }
    if (replies->velocity_status == Status::success)
    {
        state = replies->velocity;
        P = replies->velocity_P;
        delta = replies->delta;
    }
    return replies->velocity_status;
}
} // namespace formal_eskf::runtime

void verify_session_geographic_height_recovery(height_recovery_proof::Manager owner, startup_proof::State state,
                                               startup_proof::Covariance P, std::uint64_t now,
                                               height_recovery_proof::Sample sample, double variance,
                                               height_recovery_proof::Result result,
                                               height_recovery_proof::Acceleration acceleration, bool velocity_aiding,
                                               height_recovery_proof::Frame frame, height_recovery_proof::Datum datum,
                                               double reference, height_recovery_proof::Replies outcomes)
{
    using namespace height_recovery_proof;
    __ESBMC_assume(owner.m_sessions[index].progress_time <= now);
    auto const before = owner;
    bool const prior_history = history_domain(owner, now);
    bool const prior_control = control_domain(owner);
    auto expected = owner;
    auto expected_state = state;
    auto expected_P = P;
    auto expected_result = result;
    auto const original_sample = sample;
    auto const progress = owner.m_last_height_progress == 0 ? owner.m_started : owner.m_last_height_progress;
    auto const & health = acceleration.times;
    bool const unhealthy = health.update_time_us != 0 && health.update_time_us <= now &&
                           health.last_good_time_us <= health.update_time_us &&
                           (health.last_good_time_us == 0 || now - health.last_good_time_us > 500000U);
    bool const needs_reset =
        unhealthy || (progress != 0 && now > progress && now - progress > owner.m_parameters.fusion_timeout_us);
    bool const reset = owner.m_reference == selected && needs_reset;
    bool const predicted = reset && outcomes.result.status == Status::success;
    bool const prediction_ok = predicted && outcomes.prediction == Status::success;
    bool const vertical =
        prediction_ok && index == 0 && !velocity_aiding && outcomes.owner.m_parameters.zero_velocity_on_barometer_reset;
    bool const velocity_called = vertical && outcomes.frame == Status::success;
    bool const velocity_ok = velocity_called && outcomes.velocity_status == Status::success;
    Geometry geometry{frame, datum, reference};
    height_recovery_proof::owner = &owner;
    state_address = &state;
    P_address = &P;
    height_recovery_proof::geometry = &geometry;
    replies = &outcomes;
    observed = index == 0 ? owner.m_barometer_lpf - owner.m_sessions[index].bias.value : sample.altitude;
    height_recovery_proof::variance = variance;
    height_recovery_proof::now = now;
    resets = predictions = frames = velocities = 0;

    if (reset)
    {
        expected = outcomes.owner;
        expected_state = outcomes.position;
        expected_P = outcomes.position_P;
        expected_result = outcomes.result;
        if (predicted)
            expected_result.status = outcomes.prediction;
        if (prediction_ok)
        {
            expected.m_sessions[index].bias.value =
                (index == 0 ? outcomes.owner.m_barometer_lpf : sample.altitude) - outcomes.altitude;
            if (vertical)
            {
                expected_result.status = outcomes.frame;
                if (velocity_called)
                {
                    expected_result.status = outcomes.velocity_status;
                    expected_result.velocity_delta = velocity_ok ? outcomes.delta(2) : Scalar{0};
                    if (velocity_ok)
                    {
                        expected_state = outcomes.velocity;
                        expected_P = outcomes.velocity_P;
                        ++expected_result.velocity_resets;
                    }
                    expected_result.velocity_delta_n = expected_state.v_n - outcomes.position.v_n;
                }
            }
        }
    }
    else if (now - owner.m_sessions[index].progress_time > owner.m_parameters.fusion_timeout_us)
    {
        auto & aid = expected.m_sessions[index];
        aid.active = false;
        aid.stop_reason = Reason::fusion_timeout;
        aid.fusion = {};
        if (expected.m_reference == selected)
            expected.m_reference = Source::none;
        aid.fault = index == 0 && !needs_reset;
    }
    owner.recover(selected, now, sample, variance, velocity_aiding, state, P, result, acceleration, &geometry);
    __ESBMC_assert(resets == unsigned(reset) && predictions == unsigned(predicted) && frames == unsigned(vertical) &&
                       velocities == unsigned(velocity_called),
                   "Height recovery: exact source authority, health/timeout decision and first-failure stage ordering");
    check_manager(owner, expected);
    // These implications discharge the process caller's invariant premises
    // once the independently checked reset producer supplies its full frame.
    // They add no assumption on the arbitrary partial-write summary above.
    __ESBMC_assert(!prior_history || (reset && !history_domain(outcomes.owner, now)) || history_domain(owner, now),
                   "Height recovery: chronological and bias-domain preservation composes with reset");
    __ESBMC_assert(!prior_control || (reset && !control_domain(outcomes.owner)) || control_domain(owner),
                   "Height recovery: control-domain preservation composes with reset");
    __ESBMC_assert((reset && !same_owner_constants(outcomes.owner, before)) || same_owner_constants(owner, before),
                   "Height recovery: reset frame preserves settings, datum and owner epochs");
    check_state(state, expected_state);
    check_matrix(P, expected_P);
    check_result(result, expected_result);
    __ESBMC_assert(same_sample(sample, original_sample), "Height recovery: borrowed measurement is unchanged");
}

int main() { return 0; }
