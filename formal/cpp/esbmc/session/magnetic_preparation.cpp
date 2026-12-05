// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_STARTUP_ARRAY
#include "startup_array.hpp"
#endif
#include "magnetic_contract.hpp"
#include "diagnostic_contract.hpp"

namespace magnetic_preparation_proof
{
using namespace session_proof;
using magnetic_contract::Conditions;
using magnetic_contract::Lifecycle;
using magnetic_contract::Sample;
using Heading = formal_eskf::runtime::MagneticHeading<Backend>;
using Field = formal_eskf::runtime::MagneticFieldCheck<double>;
using Vector = Session::vector3_type;

struct Results
{
    Status heading_status;
    Heading heading;
    Field field;
    Vector observation, health;
};

Session * caller;
Results supplied;
Sample captured;
Conditions captured_conditions;
bool heading_aligned;
unsigned headings, fields, observation_references, health_references;

bool same_field(Field const & a, Field const & b)
{
    return a.status == b.status && a.accepted == b.accepted && a.diagnostics_valid == b.diagnostics_valid &&
           a.strength_checked == b.strength_checked && a.inclination_checked == b.inclination_checked &&
           a.heading_checked == b.heading_checked && a.failures.reference == b.failures.reference &&
           a.failures.strength == b.failures.strength && a.failures.inclination == b.failures.inclination &&
           a.failures.horizontal_field == b.failures.horizontal_field && a.failures.heading == b.failures.heading &&
           same(a.strength, b.strength) && same(a.reference_strength, b.reference_strength) &&
           same(a.inclination_error, b.inclination_error) && same(a.heading_error, b.heading_error);
}

bool same_heading(Heading const & a, Heading const & b)
{
    return covariance_oracle::same_matrix(a.m_acceleration, b.m_acceleration) &&
           same(a.m_state.innovation, b.m_state.innovation) &&
           same(a.m_state.filtered_innovation, b.m_state.filtered_innovation) &&
           same(a.m_state.horizontal_acceleration, b.m_state.horizontal_acceleration) &&
           a.m_state.innovation_valid == b.m_state.innovation_valid && a.m_state.observable == b.m_state.observable &&
           a.m_state.consistent == b.m_state.consistent && a.m_heading_seed_pending == b.m_heading_seed_pending;
}
} // namespace magnetic_preparation_proof

namespace formal_eskf::runtime
{
template <>
session_proof::Session::vector3_type session_proof::Session::magnetic_reference(vector3_type const & input) const
{
    using namespace magnetic_preparation_proof;
    __ESBMC_assert(this == caller && captured.usable,
                   "Magnetic preparation transforms references only for a usable sample");
    if (&input == &m_magnetic_model.observation_n())
    {
        ++observation_references;
        return supplied.observation;
    }
    __ESBMC_assert(&input == &m_magnetic_model.health_n(),
                   "Magnetic preparation distinguishes observation and optional health references");
    ++health_references;
    return supplied.health;
}

template <>
Status magnetic_preparation_proof::Heading::update(so3::UnitQuaternion<session_proof::Backend> const & attitude,
                                                   vector_type const & body, vector_type const & reference,
                                                   Parameters const & parameters, bool aligned, bool aiding)
{
    using namespace magnetic_preparation_proof;
    __ESBMC_assert(
        this == &caller->m_magnetic.heading && headings++ == 0 && fields == 0 && &attitude == &caller->m_state.q_nb &&
            covariance_oracle::same_matrix(body, captured.field_b) &&
            covariance_oracle::same_matrix(reference, supplied.observation) && aligned == heading_aligned &&
            aiding == captured_conditions.horizontal_aiding &&
            same(parameters.heading_noise, caller->m_settings.magnetic.heading_noise_rad) &&
            same(parameters.acceleration_limit, caller->m_settings.magnetic.acceleration_limit_m_s2) &&
            same(parameters.minimum_horizontal_field, caller->m_settings.magnetic.field.minimum_horizontal_field),
        "Magnetic preparation checks heading with current attitude, transformed field and owned settings");
    *this = supplied.heading;
    return supplied.heading_status;
}

template <>
MagneticFieldCheck<double> check_magnetic_field<session_proof::Backend>(
    so3::UnitQuaternion<session_proof::Backend> const & attitude, magnetic_preparation_proof::Vector const & body,
    magnetic_preparation_proof::Vector const & observation, magnetic_preparation_proof::Vector const * health,
    MagneticFieldParameters<double> const & parameters, bool heading_observable, MagneticFieldChecks const & checks)
{
    using namespace magnetic_preparation_proof;
    __ESBMC_assert(fields++ == 0 && headings == 1 && supplied.heading_status == Status::success &&
                       &attitude == &caller->m_state.q_nb && covariance_oracle::same_matrix(body, captured.field_b) &&
                       covariance_oracle::same_matrix(observation, supplied.observation) &&
                       (health != nullptr) == caller->m_magnetic_model.available() &&
                       (health == nullptr || covariance_oracle::same_matrix(*health, supplied.health)) &&
                       &parameters == &caller->m_settings.magnetic.field && !heading_observable &&
                       &checks == &caller->m_settings.magnetic.checks,
                   "Magnetic preparation qualifies field after heading and preserves optional model availability");
    return supplied.field;
}
} // namespace formal_eskf::runtime

namespace magnetic_preparation_proof
{
void check(Session & owner, Sample const & sample, Conditions const & conditions, Lifecycle::Sample & event,
           Results const & results)
{
    caller = &owner;
    supplied = results;
    captured = sample;
    captured_conditions = conditions;
    headings = fields = observation_references = health_references = 0;
    auto const state = owner.m_state;
    auto const covariance = owner.m_covariance;
    auto const heading = owner.m_magnetic.heading;
    auto const source = owner.m_magnetic.source;
    auto const lifecycle = owner.m_magnetic.lifecycle;
    auto const epoch = owner.m_magnetic_quality_epoch;
    auto const diagnostic = owner.m_diagnostic_magnetic_quality;
    auto const evaluated = owner.m_magnetic_quality_evaluated;
    auto const order = owner.m_evaluation_order;
    auto const initial_event = event;
    auto const time = owner.m_time_us;
    auto const covariance_time = owner.m_covariance_time_us;
    auto const completion = owner.m_completed_fusion_us;

    bool const new_source =
        sample.source.device_id != source.device_id || sample.source.calibration_count != source.calibration_count;
    bool const ground = conditions.flight_state == Lifecycle::FlightState::on_ground;
    bool const revoke = (new_source && sample.source.device_id != 0 &&
                         (ground || (lifecycle.m_state.active && !conditions.horizontal_aiding))) ||
                        (lifecycle.m_state.recovery_reason == Lifecycle::RecoveryReason::source_changed && ground);
    heading_aligned = revoke ? owner.m_external_heading : owner.m_heading_aligned;
    bool const qualified = sample.usable && results.heading_status == Status::success;
    Field expected_field;
    if (qualified)
    {
        expected_field = results.field;
    }
    else if (sample.usable)
    {
        expected_field.status = results.heading_status;
    }
    auto expected_event = initial_event;
    if (sample.source.device_id != 0)
    {
        expected_event = {sample.time_us, sample.source, false};
    }
    if (qualified)
    {
        expected_event.field_accepted = results.field.accepted;
    }
    auto expected_epoch = epoch;
    if (sample.usable)
    {
        expected_epoch = {};
        expected_epoch.session_id = owner.m_session_id;
        expected_epoch.raw_time_us = owner.m_magnetic.input.sample.stamp.time_us;
        expected_epoch.arrival_time_us = owner.m_magnetic.input.arrival_time_us;
        expected_epoch.selection_time_us = owner.m_magnetic.input.time_us;
        expected_epoch.evaluation_time_us = time;
        expected_epoch.source_generation = owner.m_magnetic.input.generation;
        expected_epoch.frame_epoch = owner.m_frame_epoch;
        expected_epoch.order = order + 1;
        expected_epoch.device_id = owner.m_magnetic.input.sample.stamp.source.device_id;
        expected_epoch.calibration_count = owner.m_magnetic.input.sample.stamp.source.calibration_count;
        expected_epoch.reference_id = owner.m_magnetic_model.reference_id();
    }

    auto const status = owner.prepare_magnetic_observation(sample, conditions, event);
    __ESBMC_assert(status == expected_field.status && headings == unsigned(sample.usable) &&
                       fields == unsigned(qualified) &&
                       observation_references == unsigned(sample.usable) + unsigned(qualified) &&
                       health_references == unsigned(qualified),
                   "Magnetic preparation stops at heading failure and never checks an unusable sample");
    __ESBMC_assert(owner.m_heading_aligned == heading_aligned &&
                       magnetic_contract::same_source(owner.m_magnetic.source,
                                                      sample.source.device_id != 0 ? sample.source : source) &&
                       event.time_us == expected_event.time_us &&
                       magnetic_contract::same_source(event.source, expected_event.source) &&
                       event.field_accepted == expected_event.field_accepted,
                   "Magnetic preparation revokes heading only for the specified source/recovery conditions");
    __ESBMC_assert(same_heading(owner.m_magnetic.heading, sample.usable ? results.heading : heading) &&
                       same_field(owner.m_magnetic.observation.field, expected_field) &&
                       magnetic_contract::same_lifecycle(owner.m_magnetic.lifecycle, lifecycle),
                   "Magnetic preparation retains heading effects and leaves lifecycle consumption to its caller");
    __ESBMC_assert(
        diagnostic_proof::same(owner.m_magnetic_quality_epoch, expected_epoch) &&
            same_field(owner.m_diagnostic_magnetic_quality, sample.usable ? expected_field : diagnostic) &&
            owner.m_magnetic_quality_evaluated == (sample.usable || evaluated) &&
            owner.m_evaluation_order == order + unsigned(sample.usable),
        "Magnetic preparation publishes quality with actual measurement, arrival, selection and model epochs");
    __ESBMC_assert(startup_proof::same_state(owner.m_state, state) &&
                       covariance_oracle::same_matrix(owner.m_covariance, covariance) &&
                       magnetic_contract::same_sample(sample, captured) &&
                       magnetic_contract::same_conditions(conditions, captured_conditions) && owner.m_time_us == time &&
                       owner.m_covariance_time_us == covariance_time && owner.m_completed_fusion_us == completion,
                   "Magnetic preparation preserves numerical state, covariance, borrowed inputs and fusion clocks");
}
} // namespace magnetic_preparation_proof

void verify_session_magnetic_preparation(session_proof::Session owner, magnetic_contract::Sample sample,
                                         magnetic_contract::Conditions conditions,
                                         magnetic_contract::Lifecycle::Sample event,
                                         magnetic_preparation_proof::Results results)
{
    magnetic_preparation_proof::check(owner, sample, conditions, event, results);
}
