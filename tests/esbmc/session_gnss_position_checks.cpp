// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/gnss_position.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible GNSS position witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace gnss_position_proof;
    using Decision = formal_eskf::runtime::FusionDecision;
    enum class Failure
    {
        none,
        frame,
        observation,
        feedback,
        numerical_reset,
        continuity,
        lifecycle,
        output_fault,
        output_refusal
    };
    unsigned count = 0;
    double const accuracies[]{0., -0., -1., .5, 2., NAN, INFINITY, -INFINITY};
    for (unsigned action = 0; action < 4; ++action)
    {
        for (unsigned mode = 0; mode < 64; ++mode)
        {
            for (auto stop :
                 {Failure::none, Failure::frame, Failure::observation, Failure::feedback, Failure::numerical_reset,
                  Failure::continuity, Failure::lifecycle, Failure::output_fault, Failure::output_refusal})
            {
                Session owner({});
                owner.m_time_us = 1000;
                owner.m_covariance_time_us = 999;
                owner.m_completed_fusion_us = 900;
                owner.m_gnss.sample.time_us = 800;
                owner.m_gnss.input = {};
                owner.m_gnss.input.sample.stamp = {810, {13, 17, 19}};
                owner.m_gnss.input.time_us = 800;
                owner.m_gnss.input.arrival_time_us = 1200;
                owner.m_gnss.input.generation = 23;
                owner.m_gnss.input.sample.horizontal_accuracy_m = accuracies[mode % 8];
                owner.m_settings.gnss.minimum_position_noise_m = .25;
                owner.m_settings.gnss.maximum_position_noise_m = 1.5;
                owner.m_gnss.lifecycle.m_state.horizontal_position.action = static_cast<Action>(action);
                owner.m_gnss.lifecycle.m_state.horizontal_position.active = mode & 1;
                owner.m_gnss.lifecycle.m_state.horizontal_position.recovery_required = true;
                owner.m_gnss.lifecycle.m_state.horizontal_position.start_time_us = 123;
                owner.m_gnss.lifecycle.m_sample_time_us = stop == Failure::lifecycle ? 799 : 800;
                owner.m_gnss.lifecycle.m_update_time_us = 1000;
                owner.m_gnss.position_test_ratio = -0.;
                owner.m_gnss.position_rejected = true;
                for (auto & event : owner.m_innovations.position)
                {
                    event = {true, bool(mode & 2), bool(mode & 4), 987, -0., NAN};
                }
                owner.m_state.p_n = Vector::from_row_major({-0., NAN, 123.});
                for (unsigned row = 0; row < 15; ++row)
                {
                    for (unsigned column = 0; column < 15; ++column)
                    {
                        owner.m_covariance(row, column) = row * 15 + column + 1.;
                    }
                }
                owner.m_covariance(14, 0) = -0.;
                owner.m_covariance(0, 14) = NAN;
                owner.m_fault = mode & 8;
                owner.m_fault_count = owner.m_statistics.errors = UINT64_MAX;
                owner.m_failure_status = Status::domain_error;
                owner.m_failure_operation = Operation::prediction;
                owner.m_evaluation_order = UINT64_MAX;
                owner.m_session_id = 31;
                owner.m_frame_epoch = 37;
                auto & report = owner.report(Session::Group::gnss_position);
                report.dimension = 3;
                report.counts = {UINT64_MAX, UINT64_MAX, UINT64_MAX, UINT64_MAX, UINT64_MAX, UINT64_MAX, UINT64_MAX};
                report.last_reset_us = 701;
                report.last_correction_us = 702;
                report.innovation[0] = -0.;
                report.test_ratio[2] = NAN;

                Results results;
                results.frame.rotation = Session::matrix3_type::from_row_major({0., -1., 0., 1., 0., 0., 0., 0., 1.});
                results.frame.translation = Vector::from_row_major({3., 4., 5.});
                results.offset = Vector::from_row_major({1., 2., mode & 16 ? NAN : -0.});
                // Conservative producer returns include values no physical noise model would emit.
                results.rotated_offset = Vector::from_row_major({accuracies[mode % 8], -3., NAN});
                results.variance = accuracies[mode % 8];
                results.model.H(0, 14) = 123.;
                results.model.H(1, 13) = NAN;
                results.model.innovation = Vector2::from_row_major({7., -0.});
                results.corrected.p_n = Vector::from_row_major({4., -0., NAN});
                results.feedback_state = results.corrected;
                results.feedback_state.b_g(2) = 13.;
                results.reset_state.p_n = Vector::from_row_major({8., 9., -0.});
                results.reset_state.v_n(1) = NAN;
                results.corrected_covariance = owner.m_covariance;
                results.corrected_covariance(14, 0) = 55.;
                results.reset_covariance = owner.m_covariance;
                results.reset_covariance(0, 14) = 77.;
                results.recovered.m_state.position.m_rank = 1;
                results.recovered.m_state.position.m_axes(2, 0) = 1.;
                results.recovered.m_state.epoch_us = 9999;
                results.feedback_lifecycle = owner.m_gnss.lifecycle;
                results.feedback_lifecycle.m_state.horizontal_position.action = Action::none;
                results.feedback_lifecycle.m_state.horizontal_position.last_fuse_time_us = 1000;
                results.frame_status = stop == Failure::frame ? Status::non_finite_input : Status::success;
                results.model_status = stop == Failure::observation ? Status::non_finite_result : Status::success;
                results.feedback_status = stop == Failure::feedback ? Status::non_finite_result : Status::success;
                results.feedback_return = stop != Failure::feedback;
                results.reset_status = stop == Failure::numerical_reset ? Status::domain_error : Status::success;
                results.recovery_status = stop == Failure::continuity ? Status::out_of_range : Status::success;
                results.output_status = stop == Failure::output_fault ? Status::non_finite_result : Status::success;
                results.output_return = stop != Failure::output_fault && stop != Failure::output_refusal;
                results.rejected = mode & 4;
                results.fusion.status = stop == Failure::feedback ? Status::non_finite_result : Status::success;
                results.fusion.decision = static_cast<Decision>(mode % 4);
                results.fusion.diagnostics_valid = mode & 32;
                results.fusion.innovation = Vector2::from_row_major({.1, .2});
                results.fusion.innovation_variance = Vector2::from_row_major({1., 2.});
                results.fusion.test_ratio = Vector2::from_row_major({mode & 16 ? NAN : -0., 0.});
                check(owner, results);
                ++count;
            }
        }
    }
    std::printf("GNSS position transaction native cases: %u\n", count);
}
