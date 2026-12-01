// SPDX-License-Identifier: BSD-3-Clause

#include "parameter_frame.hpp"
#include "timing_oracle.hpp"

namespace output_configuration_proof
{
using session_proof::Layout;
using Owner = session_proof::Session::output_predictor_type;
using Parameters = formal_eskf::runtime::OutputParameters;
using Timing = formal_eskf::runtime::TimingParameters;
static_assert(std::is_same_v<Owner, formal_eskf::runtime::OutputPredictor<session_proof::Backend, 64, false>>);

bool positive(double value) { return std::isfinite(value) && value > 0.; }

bool nonnegative(double value) { return std::isfinite(value) && value >= 0.; }

bool parameter_domain(Parameters const & p)
{
    // For binary64, finite upper bound plus this chain supplies finite positive
    // minimum/nominal/maximum periods without duplicating narrowing predicates.
    bool const periods = std::isfinite(p.maximum_interval_s) && 0. < p.minimum_interval_s &&
                         p.minimum_interval_s <= p.nominal_interval_s && p.nominal_interval_s <= p.maximum_interval_s;
    return positive(p.gravity_m_s2) && positive(p.minimum_quaternion_norm) && positive(p.velocity_time_constant_s) &&
           positive(p.position_time_constant_s) && periods && nonnegative(p.quaternion_squared_norm_tolerance) &&
           nonnegative(p.attitude_tracking_gain) && nonnegative(p.integral_tracking_gain) &&
           nonnegative(p.interval_history_weight) && nonnegative(p.interval_sample_weight) &&
           p.interval_history_weight + p.interval_sample_weight == 1. && timing_proof::timing_domain(p.timing);
}

bool check_parameters(Owner const & owner)
{
    auto const parameters = owner.m_parameters;
    auto const retention = owner.m_retention;
    bool const accepted = owner.valid_parameters();
    __ESBMC_assert(accepted == parameter_domain(parameters),
                   "Output parameters admit exactly the direct binary64 numerical and timing domain");
    __ESBMC_assert(construction_proof::same_output(owner.m_parameters, parameters) &&
                       imu_proof::same_timing(owner.m_retention, retention),
                   "Output parameter validation retains both complete parameter profiles");
    return accepted;
}

bool check_configuration(Owner & owner, Timing request)
{
    auto const previous = owner.m_configuration;
    auto const length = owner.m_history.m_length;
    auto expected = previous;
    // The separately checked parameter and timing producers supply the domain
    // and candidate. No downstream operation is assumed to succeed.
    bool const eligible =
        owner.m_current.time_us == 0 && owner.m_fault == Owner::Fault::none && owner.valid_parameters() &&
        formal_eskf::runtime::configure_timing(request, owner.m_retention, Layout::imu_capacity, expected);

    bool const accepted = owner.configure(request);
    __ESBMC_assert(!owner.m_rebase.prepared,
                   "Every output configure attempt cancels the prepared rebase, including rejection");
    __ESBMC_assert(accepted == eligible, "Output configure admits exactly the unstarted fault-free parameter domain");
    if (accepted)
    {
        __ESBMC_assert(timing_proof::same(owner.m_configuration, expected) &&
                           owner.m_history.m_length == expected.imu_length && expected.imu_length >= 2 &&
                           expected.imu_length <= Layout::imu_capacity,
                       "Output configure publishes every derived timing field and the bounded active length");
    }
    else
    {
        __ESBMC_assert(timing_proof::same(owner.m_configuration, previous) && owner.m_history.m_length == length,
                       "Rejected output configure retains all derived timing fields and the active length");
    }
    return accepted;
}
} // namespace output_configuration_proof

void verify_session_output_parameters(output_configuration_proof::Owner owner)
{
    output_configuration_proof::check_parameters(owner);
}

void verify_session_output_configuration(output_configuration_proof::Owner owner,
                                         formal_eskf::runtime::TimingParameters request)
{
    output_configuration_proof::check_configuration(owner, request);
}
