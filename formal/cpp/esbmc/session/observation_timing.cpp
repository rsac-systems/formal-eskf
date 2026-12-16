// SPDX-License-Identifier: BSD-3-Clause

#define FORMAL_ESKF_PROOF_DIRECT_TIMING
#include "support.hpp"
#include "timing_oracle.hpp"

namespace observation_timing_proof
{
bool admitted(formal_eskf::runtime::ObservationTiming const & timing, formal_eskf::runtime::ImuTiming const & filter)
{
    if (!timing_proof::timing_domain(timing.imu) || !timing_proof::timing_domain(filter) ||
        timing.maximum_age_us == 0 || timing.gnss_spacing_us == 0 || timing.magnetic_spacing_us == 0 ||
        timing.barometer_spacing_us == 0 || !(timing.interval_history_weight >= 0.) ||
        !(timing.interval_history_weight <= 1.) || !(timing.interval_sample_weight >= 0.) ||
        !(timing.interval_sample_weight <= 1.) || timing.interval_history_weight + timing.interval_sample_weight != 1.)
    {
        return false;
    }

    using session_proof::Layout;
    // Timing.intervalCount_eq_shifted_div and reserved_slots_fit justify
    // this bounded C++ translation of the capacity requirement. ESBMC checks
    // the real operands, guards and arithmetic; Lean/C++ correspondence is reviewed.
    std::uint64_t const source_duration =
        std::uint64_t(filter.maximum_lag_us) + timing.maximum_age_us + timing.imu.maximum_age_us;
    std::uint64_t const context_duration =
        std::uint64_t(filter.maximum_lag_us) + timing.maximum_age_us + timing.imu.maximum_interval_us;
    auto const intervals = [](std::uint64_t duration, std::uint64_t period)
    { return (duration + period - 1) / period; };
    return intervals(source_duration, timing.gnss_spacing_us) + 2 <= Layout::gnss_capacity &&
           intervals(source_duration, timing.magnetic_spacing_us) + 2 <= Layout::magnetic_capacity &&
           intervals(source_duration, timing.barometer_spacing_us) + 2 <= Layout::barometer_capacity &&
           intervals(context_duration, timing.imu.minimum_period_us) <= Layout::context_capacity - 1;
}
} // namespace observation_timing_proof

void check_session_observation_timing(session_proof::Observations const & owner)
{
    __ESBMC_assert(owner.valid_timing() == observation_timing_proof::admitted(owner.m_timing, owner.m_filter_timing),
                   "Observation timing accepts exactly the specified domain and reserved-slot counts");
}

void verify_session_observation_timing(session_proof::Observations owner) { check_session_observation_timing(owner); }
