// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/magnetic_preparation.cpp"
#include <cstdio>
#include <cstdlib>

void __ESBMC_assert(bool condition, char const * description)
{
    if (!condition)
    {
        std::fprintf(stderr, "%s\n", description);
        std::abort();
    }
}

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible magnetic preparation witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace magnetic_preparation_proof;
    unsigned count = 0;
    for (unsigned mode = 0; mode < 512; ++mode)
    {
        for (unsigned outcome = 0; outcome < 4; ++outcome)
        {
            Session owner({});
            owner.m_heading_aligned = mode & 1;
            owner.m_external_heading = mode & 2;
            owner.m_magnetic.lifecycle.m_state.active = mode & 4;
            owner.m_magnetic.lifecycle.m_state.recovery_reason =
                mode & 8 ? Lifecycle::RecoveryReason::source_changed : Lifecycle::RecoveryReason::none;
            owner.m_magnetic.source = {7, 2, 3};
            owner.m_magnetic_model.m_reference_id = 41;
            owner.m_magnetic_model.m_model.m_state.reference_id = mode & 16 ? 41 : 0;
            owner.m_magnetic_quality_evaluated = true;
            owner.m_diagnostic_magnetic_quality.status = Status::non_finite_input;
            owner.m_diagnostic_magnetic_quality.strength = NAN;
            owner.m_magnetic_quality_epoch.order = 71;
            owner.m_evaluation_order = UINT64_MAX;
            owner.m_time_us = 12345;
            owner.m_covariance_time_us = 12344;
            owner.m_completed_fusion_us = 12000;
            owner.m_session_id = 18;
            owner.m_frame_epoch = 23;
            owner.m_state.p_n(1) = NAN;
            owner.m_covariance(0, 14) = -0.;
            owner.m_covariance(14, 0) = NAN;
            owner.m_magnetic.input.time_us = 11000;
            owner.m_magnetic.input.arrival_time_us = 12500;
            owner.m_magnetic.input.sample.stamp = {11500, {17, 19, 0}};
            owner.m_magnetic.input.generation = 39;

            Sample sample;
            sample.source = {mode & 32 ? 8U : 7U, std::uint8_t(mode & 64 ? 3 : 2), 41};
            if (outcome == 3)
            {
                sample.source.device_id = 0;
            }
            sample.time_us = 11100;
            sample.usable = mode & 128;
            sample.fresh = true;
            sample.field_b = Session::vector3(27., -0., 19.);
            Conditions conditions;
            conditions.horizontal_aiding = mode & 256;
            conditions.flight_state = outcome & 1 ? Lifecycle::FlightState::on_ground : Lifecycle::FlightState::in_air;
            Lifecycle::Sample event{9000, {81, 7, 13}, true};
            Results results;
            results.heading_status = outcome == 1 ? Status::out_of_range : Status::success;
            results.heading.m_state.filtered_innovation = NAN;
            results.heading.m_state.consistent = mode & 32;
            results.field.status = outcome == 2 ? Status::domain_error : Status::success;
            results.field.accepted = mode & 64;
            results.field.heading_error = -0.;
            results.field.reference_strength = NAN;
            results.observation = Session::vector3(31., 32., 33.);
            results.health = Session::vector3(41., 42., 43.);

            check(owner, sample, conditions, event, results);
            ++count;
        }
    }
    std::printf("Magnetic preparation native cases: %u\n", count);
}
