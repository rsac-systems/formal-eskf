// SPDX-License-Identifier: BSD-3-Clause

#ifndef FORMAL_ESKF_PROOF_CONFIG_REGION
#define FORMAL_ESKF_PROOF_CONFIG_REGION 0
#endif
#ifndef FORMAL_ESKF_PROOF_CONSTRUCTION_PROFILE_CALLER
#define FORMAL_ESKF_PROOF_CONSTRUCTION_PROFILE_CALLER 0
#endif
#ifndef FORMAL_ESKF_PROOF_CONSTRUCTION_SUMMARIES
#define FORMAL_ESKF_PROOF_CONSTRUCTION_SUMMARIES FORMAL_ESKF_PROOF_CONSTRUCTION_PROFILE_CALLER
#endif
#include "construction_support.hpp"
#include "parameter_frame.hpp"
#include "../barometric_configuration.hpp"

namespace construction_proof
{
using Barometer = Session::barometric_type;
inline Barometer const * barometric_result;
inline Barometer * barometric_receiver;
inline session_proof::Status barometric_status;
inline unsigned barometric_calls;

// Pure comparisons use bitwise conjunction to avoid symbolic short-circuit
// branches while preserving the complete field relation.
bool same_barometer(Barometer const & a, Barometer const & b)
{
    return (a.m_configured == b.m_configured) & (same(a.m_reference_pressure_pa, b.m_reference_pressure_pa)) &
           (same(a.m_height_scale, b.m_height_scale)) & (same(a.m_exponent, b.m_exponent)) &
           (same(a.m_minimum_pressure_pa, b.m_minimum_pressure_pa)) &
           (same(a.m_maximum_pressure_pa, b.m_maximum_pressure_pa)) &
           (same(a.m_minimum_altitude_m, b.m_minimum_altitude_m)) &
           (same(a.m_maximum_altitude_m, b.m_maximum_altitude_m));
}

void check_copies(Session const & owner, Session::Parameters const & p)
{
    __ESBMC_assert((same_estimator(owner.m_parameters, p.estimator)) &
                       (startup_proof::same_parameters(owner.m_startup.m_parameters, p.startup)) &
                       (same_continuity(owner.m_continuity.m_parameters, p.continuity)),
                   "Construction retains the complete estimator, startup and continuity profiles");
    __ESBMC_assert((same_observation_timing(owner.m_observations.m_timing, p.observation_timing)) &
                       (imu_proof::same_timing(owner.m_observations.m_filter_timing, p.observation_timing.imu)) &
                       (same_output(owner.m_output.m_parameters, p.output)) &
                       (imu_proof::same_timing(owner.m_output.m_retention, p.output.timing)),
                   "Construction retains complete observation/output timing and parameters");
    __ESBMC_assert((same_height(owner.m_height_aiding.m_parameters, p.height)) &
                       (same(owner.m_height_aiding.m_precision.position_m, p.geographic_precision.position_m)) &
                       (same(owner.m_height_aiding.m_precision.rotation, p.geographic_precision.rotation)) &
                       (same_bias_learning(owner.m_bias_learning.parameters(), p.bias_learning)),
                   "Construction retains complete height, geographic precision and bias-learning profiles");
    __ESBMC_assert((same_quality(owner.m_gnss.quality_parameters, p.gnss_quality)) &
                       (owner.m_gnss_fusion.horizontal_position == p.gnss_fusion.horizontal_position) &
                       (owner.m_gnss_fusion.height == p.gnss_fusion.height) &
                       (owner.m_gnss_fusion.velocity == p.gnss_fusion.velocity),
                   "Construction retains every GNSS quality and fusion setting");
    __ESBMC_assert((same_settings(owner.m_settings, p.settings)) &
                       (same(owner.m_geographic_precision.position_m, p.geographic_precision.position_m)) &
                       (same(owner.m_geographic_precision.rotation, p.geographic_precision.rotation)) &
                       (imu_proof::same_timing(owner.m_imu_timing, p.observation_timing.imu)) &
                       (owner.m_session_id == p.session_id) & (owner.m_configuration.id == p.configuration_id) &
                       (owner.m_magnetic_model.m_lookup_interval_us == p.magnetic_lookup_interval_us),
                   "Construction retains the complete session settings, identities and lookup interval");
    __ESBMC_assert(
        (same(owner.m_origin.projection.m_radius, p.settings.projection_radius_m)) &
            (same(owner.m_gnss.previous_fix.m_radius, p.settings.projection_radius_m)) &
            (same(owner.m_average_imu_interval, p.settings.imu.nominal_interval_s)) &
            (same(owner.m_observations.m_average_period_us, double(p.observation_timing.imu.filter_interval_us))),
        "Construction routes the original map radius and independent nominal periods");
    double const interval = std::isfinite(p.output.nominal_interval_s) && p.output.nominal_interval_s >= 0.
                                ? p.output.nominal_interval_s
                                : 0.;
    __ESBMC_assert(same(owner.m_output.m_filter_interval_s, interval),
                   "Construction seeds output timing with a finite nonnegative interval or positive zero");
    for (auto const & aid : owner.m_height_aiding.m_sessions)
    {
        __ESBMC_assert((same(aid.bias.maximum_variance, p.height.bias.initial_maximum_variance)) &
                           (same(aid.bias.dt, p.height.bias.initial_interval_s)) & (same(aid.bias.value, 0.)) &
                           (same(aid.bias.variance, 0.)) & (same(aid.bias.signed_ratio, 0.)) &
                           (same(aid.bias.positive_time, 0.)) & (same(aid.bias.negative_time, 0.)),
                       "Construction seeds both height-bias owners from the original profile");
    }
}

void check_barometer(Barometer const & barometer, Session::Parameters const & p,
                     barometric_proof::Configuration const & expected)
{
    __ESBMC_assert(barometer.m_configured, "Successful barometric configuration publishes a usable cache");
    __ESBMC_assert(same(barometer.m_reference_pressure_pa, p.barometer_model.reference_pressure_pa) &&
                       same(barometer.m_height_scale, expected.scale) &&
                       same(barometer.m_exponent, expected.exponent) &&
                       same(barometer.m_minimum_pressure_pa, expected.minimum_pressure) &&
                       same(barometer.m_maximum_pressure_pa, expected.maximum_pressure) &&
                       same(barometer.m_minimum_altitude_m, expected.minimum_altitude) &&
                       same(barometer.m_maximum_altitude_m, expected.maximum_altitude),
                   "Construction publishes every derived barometric setting only after complete configuration");
}
} // namespace construction_proof

#if FORMAL_ESKF_PROOF_CONSTRUCTION_PROFILE_CALLER
namespace formal_eskf::runtime
{
template <>
Status construction_proof::Barometer::configure(parameters_type const & parameters, limits_type const & limits)
{
    using namespace construction_proof;
    __ESBMC_assert(&parameters == &requested_parameters->barometer_model &&
                       &limits == &requested_parameters->barometer_sensor && barometric_calls++ == 0,
                   "Construction passes the complete original atmosphere and sensor domains exactly once");
    Barometer const initial;
    __ESBMC_assert(same_barometer(*this, initial),
                   "Construction invokes barometric configuration on its complete default owner");
    barometric_receiver = this;
    if (barometric_status == Status::success)
    {
        auto const & result = *barometric_result;
        m_configured = result.m_configured;
        m_reference_pressure_pa = result.m_reference_pressure_pa;
        m_height_scale = result.m_height_scale;
        m_exponent = result.m_exponent;
        m_minimum_pressure_pa = result.m_minimum_pressure_pa;
        m_maximum_pressure_pa = result.m_maximum_pressure_pa;
        m_minimum_altitude_m = result.m_minimum_altitude_m;
        m_maximum_altitude_m = result.m_maximum_altitude_m;
    }
    return barometric_status;
}
} // namespace formal_eskf::runtime

void check_session_construction_profile(session_proof::Session::Parameters const & parameters, bool accepted_parameters,
                                        construction_proof::Barometer const & result, session_proof::Status status,
                                        unsigned character)
{
    using namespace construction_proof;
    Session::Parameters const before = parameters;
    char const diagnostic[] = "arbitrary static rejection";
    parameter_rejection = diagnostic;
    parameters_accepted = accepted_parameters;
    requested_parameters = &parameters;
    parameter_calls = scalar_zeros = vector_zeros = rotation_zeros = covariance_zeros = 0;
    barometric_result = &result;
    barometric_status = status;
    barometric_calls = 0;
    barometric_receiver = nullptr;

    Session owner{parameters};

    check_copies(owner, before);
    __ESBMC_assert(barometric_calls == 1, "Construction configures the barometer exactly once");
    __ESBMC_assert(barometric_receiver == &owner.m_barometric,
                   "Construction configures the actual session barometer owner");
    if (status == session_proof::Status::success)
    {
        __ESBMC_assert(same_barometer(owner.m_barometric, result),
                       "Construction retains every successful barometric result field");
    }
    else
    {
        Barometer const initial;
        __ESBMC_assert(same_barometer(owner.m_barometric, initial),
                       "Construction retains every default barometric field on rejection");
    }
    __ESBMC_assert(same_profile(parameters, before), "Construction preserves the complete supplied profile");

    char const * reason = nullptr;
    unsigned size = 0;
    if (!accepted_parameters)
    {
        reason = diagnostic;
        size = sizeof(diagnostic);
    }
    else if (!owner.m_startup.valid())
    {
        reason = "startup parameters";
        size = sizeof("startup parameters");
    }
    else if (!owner.m_continuity.valid())
    {
        reason = "continuity parameters";
        size = sizeof("continuity parameters");
    }
    else if (!owner.m_height_aiding.valid_parameters())
    {
        reason = "height parameters";
        size = sizeof("height parameters");
    }
    bool const fault = status != session_proof::Status::success;
    if (fault)
    {
        reason = "barometer model/sensor limits";
        size = sizeof("barometer model/sensor limits");
    }
    __ESBMC_assert(parameter_calls == 1 && owner.m_parameters_valid == (reason == nullptr) &&
                       (owner.m_configuration.error == nullptr) == (reason == nullptr),
                   "Construction admission follows static, startup, continuity, height and barometer precedence");
    if (reason == diagnostic)
    {
        __ESBMC_assert(owner.m_configuration.error == diagnostic,
                       "Construction preserves the exact returned static diagnostic pointer");
    }
    if (reason != nullptr && reason != diagnostic && owner.m_configuration.error != nullptr &&
        reason != owner.m_configuration.error && character < size)
    {
        __ESBMC_assert(owner.m_configuration.error[character] == reason[character],
                       "Construction retains the first component diagnostic with barometer failure precedence");
    }
    __ESBMC_assert(owner.m_fault == fault && owner.m_fault_count == unsigned(fault) &&
                       owner.m_statistics.errors == unsigned(fault) && owner.m_failure_status == status &&
                       owner.m_operation == session_proof::Operation::initialization &&
                       owner.m_failure_operation ==
                           (fault ? session_proof::Operation::initialization : session_proof::Operation::none),
                   "Only barometric configuration failure latches one initialization fault with its exact status");
}

void verify_session_construction_profile(session_proof::Session::Parameters parameters, bool accepted_parameters,
                                         construction_proof::Barometer result, session_proof::Status status,
                                         unsigned character)
{
    check_session_construction_profile(parameters, accepted_parameters, result, status, character);
}
#else
void check_session_construction_barometer(construction_proof::Barometer & owner,
                                          session_proof::Session::Parameters const & parameters, double lower_power,
                                          double upper_power)
{
    using namespace construction_proof;
    Barometer const before = owner;
    Session::Parameters const input = parameters;
    power = {lower_power, upper_power};
    barometric_proof::Configuration const expected(parameters.barometer_model, parameters.barometer_sensor, lower_power,
                                                   upper_power);
    auto const status = owner.configure(parameters.barometer_model, parameters.barometer_sensor);
    __ESBMC_assert(status == expected.status,
                   "Exact session barometer producer admits the complete domain with ordered failures");
    __ESBMC_assert(same_profile(parameters, input),
                   "Exact session barometer producer preserves the complete supplied profile");
    __ESBMC_assert(power.calls == expected.powers, "Exact session barometer producer preserves the power call count");
    if (power.calls != 0)
    {
        __ESBMC_assert(same(power.base0, expected.lower_base) && same(power.exponent0, expected.inverse_exponent),
                       "Construction routes the first atmospheric power arguments");
    }
    if (power.calls == 2)
    {
        __ESBMC_assert(same(power.base1, expected.upper_base) && same(power.exponent1, expected.inverse_exponent),
                       "Construction routes the second atmospheric power arguments");
    }
    if (status == session_proof::Status::success)
    {
        check_barometer(owner, parameters, expected);
    }
    else
    {
        __ESBMC_assert(same_barometer(owner, before),
                       "Exact session barometer producer preserves every cached field on failure");
    }
}

void verify_session_construction_barometer(construction_proof::Barometer owner,
                                           session_proof::Session::Parameters parameters, double lower_power,
                                           double upper_power)
{
    auto const & model = parameters.barometer_model;
    auto const & limits = parameters.barometer_sensor;
    static_assert(FORMAL_ESKF_PROOF_CONFIG_REGION <= 2);
    // Disjoint regions exhaust non-finite, finite-invalid and finite-valid
    // parameter domains. Power results remain arbitrary in every region.
    if constexpr (FORMAL_ESKF_PROOF_CONFIG_REGION == 0)
    {
        __ESBMC_assume(!barometric_proof::parameter_fields_finite(model, limits));
    }
    else
    {
        __ESBMC_assume(barometric_proof::parameter_fields_finite(model, limits));
        __ESBMC_assume(barometric_proof::parameter_domain(model, limits) == (FORMAL_ESKF_PROOF_CONFIG_REGION == 2));
    }
    check_session_construction_barometer(owner, parameters, lower_power, upper_power);
}
#endif
