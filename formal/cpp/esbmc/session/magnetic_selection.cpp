// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_STARTUP_ARRAY
#include "startup_array.hpp"
#endif
#include "magnetic_contract.hpp"
#include "observation_frame.hpp"

#include "innovation_contract.hpp"

namespace magnetic_selection_proof
{
using namespace session_proof;
using Lifecycle = Session::magnetic_lifecycle_type;
using Conditions = Lifecycle::Conditions;
using Sample = Session::MagneticSample;
using Vector = Session::vector3_type;
using magnetic_contract::same_conditions;
using magnetic_contract::same_lifecycle;
using magnetic_contract::same_sample;
using magnetic_contract::same_source;

Session const * caller;
unsigned requests;
Sample expected_sample;
Conditions expected_conditions;

Conditions conditions(Session const & owner, std::uint64_t generation)
{
    auto const & context = owner.m_magnetic.context;
    Conditions result;
    result.enabled =
        owner.m_output.m_current.time_us == 0 || (owner.m_observations.m_magnetic_time.source.device_id != 0 &&
                                                  owner.m_observations.m_magnetic_time.generation == generation);
    result.horizontal_aiding =
        owner.m_gnss.lifecycle.m_state.horizontal_position.active || owner.m_gnss.lifecycle.m_state.velocity.active;
    bool const known = context.land.known || context.vehicle.known;
    bool const flying = context.land.known ? !context.land.landed : context.vehicle.armed;
    result.flight_state = !known   ? Lifecycle::FlightState::unknown
                          : flying ? Lifecycle::FlightState::in_air
                                   : Lifecycle::FlightState::on_ground;
    result.at_rest = context.land.known && context.land.at_rest;
    return result;
}

Sample sample(Session const & owner)
{
    auto const & input = owner.m_magnetic.input;
    Sample result;
    if (input.time_us > owner.m_magnetic.sample_time_us && input.time_us <= owner.m_time_us)
    {
        result.time_us = input.time_us;
        result.source = {input.sample.stamp.source.device_id, input.sample.stamp.source.calibration_count, 0};
        result.field_b = input.sample.field_b;
        result.fresh = owner.m_time_us - input.time_us < owner.m_settings.magnetic.timing.maximum_interval_us;
        auto const x = input.sample.field_b(0);
        auto const y = input.sample.field_b(1);
        auto const z = input.sample.field_b(2);
        // Exact selected-backend dot evaluation, including underflow/overflow.
        // This preliminary gate does not certify field plausibility or a finite norm.
        auto const squared = ((0. + x * x) + y * y) + z * z;
        result.usable = result.fresh && result.source.device_id != 0 && std::isfinite(x) && std::isfinite(y) &&
                        std::isfinite(z) && squared > 0.;
    }
    return result;
}

} // namespace magnetic_selection_proof

namespace formal_eskf::runtime
{
template <> void session_proof::Session::prepare_magnetic_model()
{
    using namespace magnetic_selection_proof;
    __ESBMC_assert(
        this == caller && requests++ == 0 && same_sample(m_pending_magnetic, expected_sample) &&
            same_conditions(m_pending_conditions, expected_conditions) && m_phase == Phase::fusion_completion &&
            !m_model_request.required && same(m_model_request.latitude_deg, 0.) &&
            same(m_model_request.longitude_deg, 0.) && same(m_model_request.origin_latitude_deg, 0.) &&
            same(m_model_request.origin_longitude_deg, 0.),
        "Magnetic begin reaches model entry once with consumed sample, captured conditions and cleared request");
    // Terminal entry observer only. The separate request proof owns post-state.
}
} // namespace formal_eskf::runtime

namespace magnetic_selection_proof
{
void check_conditions(Session const & owner)
{
    __ESBMC_assert(same_conditions(owner.magnetic_conditions(), conditions(owner, owner.m_magnetic.generation)),
                   "Magnetic conditions use selected land precedence, group activity and current source generation");
}

void check(Session & owner, bool begin)
{
    auto const before = owner.m_magnetic;
    auto const state = owner.m_state;
    auto const covariance = owner.m_covariance;
    auto const events = owner.m_innovations.magnetic;
    auto const time = owner.m_time_us;
    auto const covariance_time = owner.m_covariance_time_us;
    auto const completed = owner.m_completed_fusion_us;
    auto const heading = owner.m_heading_aligned;
    auto const external = owner.m_external_heading;
    bool const consume = before.input.time_us > before.sample_time_us && before.input.time_us <= time;
    bool const interrupted = consume && before.input.generation != before.generation &&
                             before.input.sample.stamp.source.device_id == before.source.device_id &&
                             before.input.sample.stamp.source.calibration_count == before.source.calibration_count;
    auto lifecycle = before.lifecycle;
    if (interrupted)
    {
        // Independent reset specification; never call the producer for expected values.
        lifecycle.m_state = {};
        lifecycle.m_sample_count = 0;
        lifecycle.m_heading_reset_required = false;
    }
    expected_sample = sample(owner);
    caller = &owner;
    requests = 0;
    Sample actual;
    if (begin)
    {
        // Conditions are captured after consumption updates the generation.
        expected_conditions = conditions(owner, consume ? before.input.generation : before.generation);
        owner.begin_magnetic();
        actual = owner.m_pending_magnetic;
        __ESBMC_assert(
            same_conditions(owner.m_pending_conditions, expected_conditions) &&
                requests == unsigned(expected_sample.usable && owner.m_tilt_alignment.aligned()) &&
                owner.m_phase == Session::Phase::fusion_completion && !owner.m_model_request.required &&
                same(owner.m_model_request.latitude_deg, 0.) && same(owner.m_model_request.longitude_deg, 0.) &&
                same(owner.m_model_request.origin_latitude_deg, 0.) &&
                same(owner.m_model_request.origin_longitude_deg, 0.),
            "Magnetic begin captures conditions after source consumption and requests only with usable tilted input");
    }
    else
    {
        actual = owner.consume_magnetic_sample();
    }
    __ESBMC_assert(
        same_sample(actual, expected_sample) &&
            owner.m_magnetic.sample_time_us == (consume ? before.input.time_us : before.sample_time_us) &&
            owner.m_magnetic.generation == (consume ? before.input.generation : before.generation),
        "Magnetic consumption uses each nonfuture selected epoch once with strict age and body field admission");
    __ESBMC_assert(
        same_lifecycle(owner.m_magnetic.lifecycle, lifecycle) &&
            owner.m_magnetic.filter.m_initialized == (!interrupted && before.filter.m_initialized) &&
            covariance_oracle::same_matrix(owner.m_magnetic.filter.m_field_b,
                                           interrupted ? Vector{} : before.filter.m_field_b),
        "Magnetic interrupted source clears qualification/filter but retains lifecycle time/source/configuration");
    auto const & h = owner.m_magnetic.heading;
    auto const & old = before.heading;
    __ESBMC_assert(
        covariance_oracle::same_matrix(h.m_acceleration, old.m_acceleration) &&
            same(h.m_state.horizontal_acceleration, old.m_state.horizontal_acceleration) &&
            h.m_state.observable == old.m_state.observable &&
            same(h.m_state.innovation, interrupted ? 0. : old.m_state.innovation) &&
            same(h.m_state.filtered_innovation, interrupted ? 0. : old.m_state.filtered_innovation) &&
            h.m_state.innovation_valid == (!interrupted && old.m_state.innovation_valid) &&
            h.m_state.consistent == (interrupted || old.m_state.consistent) &&
            h.m_heading_seed_pending == (!interrupted && old.m_heading_seed_pending) &&
            owner.m_heading_aligned == (interrupted ? external : heading) && owner.m_external_heading == external,
        "Magnetic interruption clears only heading evidence and retains acceleration observability/external heading");
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        auto expected = events[axis];
        if (interrupted)
        {
            expected = {};
            expected.clear = true;
        }
        auto const & event = owner.m_innovations.magnetic[axis];
        __ESBMC_assert(event.clear == expected.clear && event.measurement == expected.measurement &&
                           event.reset == expected.reset && event.time_us == expected.time_us &&
                           same(event.innovation, expected.innovation) && same(event.test_ratio, expected.test_ratio),
                       "Magnetic source interruption clears every axis event without fabricating measurement/reset");
    }
    __ESBMC_assert(
        observation_configuration_proof::same_stamp(owner.m_magnetic.input, before.input) &&
            covariance_oracle::same_matrix(owner.m_magnetic.input.sample.field_b, before.input.sample.field_b) &&
            same_source(owner.m_magnetic.source, before.source) &&
            session_proof::same_context(owner.m_magnetic.context, before.context) &&
            owner.m_magnetic.horizontal_aiding == before.horizontal_aiding &&
            owner.m_magnetic.corrections == before.corrections && startup_proof::same_state(owner.m_state, state) &&
            covariance_oracle::same_matrix(owner.m_covariance, covariance) && owner.m_time_us == time &&
            owner.m_covariance_time_us == covariance_time && owner.m_completed_fusion_us == completed,
        "Magnetic selection retains complete input/context, state/P, correction counts and estimator epochs");
}
} // namespace magnetic_selection_proof

void verify_session_magnetic_conditions(session_proof::Session owner)
{
    magnetic_selection_proof::check_conditions(owner);
}

void verify_session_magnetic_consumption(session_proof::Session owner)
{
    magnetic_selection_proof::check(owner, false);
}

void verify_session_magnetic_begin(session_proof::Session owner) { magnetic_selection_proof::check(owner, true); }
