// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/magnetic_completion.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible magnetic completion witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace magnetic_completion_proof;
    unsigned count = 0;
    for (unsigned mode = 0; mode < 128; ++mode)
    {
        for (unsigned failure = 0; failure < 10; ++failure)
        {
            for (auto action : {Action::none, Action::reset})
            {
                Session owner{session_proof::profile::session_parameters<Session>()};
                owner.m_time_us = 100;
                owner.m_covariance_time_us = 99;
                owner.m_completed_fusion_us = 98;
                owner.m_tilt_alignment.m_aligned = mode & 1;
                owner.m_heading_aligned = true;
                owner.m_external_heading = mode & 8;
                owner.m_magnetic.horizontal_aiding = !(mode & 16);
                owner.m_pending_conditions = {.enabled = true,
                                              .horizontal_aiding = bool(mode & 16),
                                              .at_rest = true,
                                              .flight_state = Lifecycle::FlightState::on_ground};
                owner.m_pending_magnetic = {Session::vector3_type::from_row_major({21., 22., 23.}),
                                            {1, 2, 3},
                                            95,
                                            bool(mode & 2),
                                            bool(mode & 4)};
                owner.m_settings.magnetic.timing = {0, 200, 30};
                auto & lifecycle = owner.m_magnetic.lifecycle;
                lifecycle.m_state = {bool(mode & 32),
                                     Action::none,
                                     false,
                                     Lifecycle::StopReason::none,
                                     Lifecycle::RecoveryReason::none,
                                     1,
                                     1,
                                     80,
                                     0};
                lifecycle.m_parameters = owner.m_settings.magnetic.timing;
                lifecycle.m_source = {1, 2, 13};
                lifecycle.m_update_time_us = 90;
                lifecycle.m_sample_time_us = 85;
                lifecycle.m_sample_count = mode & 32 ? 4 : 0;
                owner.m_magnetic.heading.m_state.consistent = true;
                owner.m_magnetic.filter.m_field_b = Session::vector3_type::from_row_major({NAN, -0., 41.});
                owner.m_magnetic.filter.m_initialized = true;
                owner.m_magnetic.corrections = 400;
                owner.m_statistics.rejections = 500;
                owner.m_fault = failure == 8;
                owner.m_fault_count = UINT64_MAX;
                owner.m_statistics.errors = UINT64_MAX;
                owner.m_failure_status = Status::ill_conditioned;
                owner.m_failure_operation = Operation::bias_reset;
                owner.m_evaluation_order = 17;
                owner.m_frame_epoch = 18;
                owner.m_magnetic.input.sample.stamp = {200, {1, 2, 0}};
                owner.m_magnetic.input.arrival_time_us = 300;
                owner.m_magnetic.input.time_us = 95;
                owner.m_magnetic.input.generation = 11;
                if (failure == 3)
                {
                    owner.m_settings.magnetic.timing.maximum_interval_us = 0;
                }
                if (failure == 9)
                {
                    owner.m_pending_conditions.flight_state = static_cast<Lifecycle::FlightState>(99);
                }
                for (unsigned axis = 0; axis < 3; ++axis)
                {
                    owner.m_innovations.magnetic[axis] = {false, true, true, 60 + axis, double(70 + axis), NAN};
                }

                Results results{};
                results.model_status = failure == 1 ? Status::domain_error : Status::success;
                results.preparation = failure == 2 ? Status::non_finite_input : Status::success;
                results.filter_status = failure == 4 ? Status::non_finite_result : Status::success;
                results.fusion_status = failure == 5 ? Status::out_of_range : Status::success;
                results.reset_status = failure == 6 ? Status::domain_error : Status::success;
                results.reference = failure == 7 ? 0 : 13;
                results.heading_source =
                    mode & 64 ? Model::HeadingSource::magnetic_north : Model::HeadingSource::geographic;
                results.prepared_heading = !(mode & 8);
                results.field_accepted = mode & 64;
                results.consistent = true;
                results.event = {95, {1, 2, 13}, bool(mode & 64)};
                results.fused = lifecycle;
                results.fused.m_state.action = action;
                results.fused.m_state.active = false;
                results.reset = lifecycle;
                results.reset.m_state.active = mode & 32;
                results.reset.m_state.action = Action::none;
                results.fusion_return = failure != 5;
                results.reset_heading = true;
                results.reset_external = !(mode & 8);
                results.decision = mode & 32 ? Decision::fused : Decision::rejected;
                results.filtered.m_initialized = true;
                results.filtered.m_field_b = Session::vector3_type::from_row_major({-0., NAN, 43.});
                results.fused_order = UINT64_MAX;
                results.reset_frame = 101;
                results.fused_report.counts.resets = UINT64_MAX;
                results.fused_report.counts.reset_failures = UINT64_MAX;
                results.fused_report.innovation[0] = NAN;
                results.fused_report.innovation[2] = -0.;
                results.fused_estimate.state.p_n(0) = 61;
                results.reset_estimate.state.p_n(0) = 62;
                for (unsigned row = 0; row < 15; ++row)
                {
                    for (unsigned column = 0; column < 15; ++column)
                    {
                        auto const cell = row * 15 + column;
                        owner.m_covariance(row, column) = 1000 + cell;
                        results.fused_estimate.covariance(row, column) = 2000 + cell;
                        results.reset_estimate.covariance(row, column) = 3000 + cell;
                    }
                }
                owner.m_covariance(0, 14) = NAN;
                results.fused_estimate.covariance(14, 0) = -0.;
                results.reset_estimate.covariance(14, 14) = NAN;
                check(owner, results, Model::sample_type{0.1, 0.2, 45.});
                ++count;
            }
        }
    }
    std::printf("Magnetic completion native cases: %u\n", count);
}
