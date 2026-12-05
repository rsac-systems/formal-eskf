// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/gnss_velocity.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible GNSS velocity witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace gnss_velocity_proof;
    using Decision = formal_eskf::runtime::FusionDecision;
    enum class Failure
    {
        none,
        feedback,
        numerical_reset,
        continuity,
        lifecycle,
        output_fault,
        output_refusal
    };
    unsigned count = 0;
    for (unsigned action = 0; action < 4; ++action)
    {
        for (unsigned mode = 0; mode < 64; ++mode)
        {
            for (auto stop : {Failure::none, Failure::feedback, Failure::numerical_reset, Failure::continuity,
                              Failure::lifecycle, Failure::output_fault, Failure::output_refusal})
            {
                Session owner({});
                owner.m_time_us = 1000;
                owner.m_covariance_time_us = 999;
                owner.m_completed_fusion_us = 900;
                owner.m_velocity_seed_time_us = 7;
                owner.m_gnss.sample.time_us = 800;
                owner.m_gnss.input = {};
                owner.m_gnss.input.sample.stamp = {810, {13, 17, 19}};
                owner.m_gnss.input.time_us = 800;
                owner.m_gnss.input.arrival_time_us = 1200;
                owner.m_gnss.input.generation = 23;
                owner.m_gnss.lifecycle.m_state.velocity.action = static_cast<Action>(action);
                owner.m_gnss.lifecycle.m_state.velocity.active = mode & 1;
                owner.m_gnss.lifecycle.m_state.velocity.recovery_required = true;
                owner.m_gnss.lifecycle.m_state.velocity.start_time_us = 123;
                owner.m_gnss.lifecycle.m_sample_time_us = stop == Failure::lifecycle ? 799 : 800;
                owner.m_gnss.lifecycle.m_update_time_us = 1000;
                owner.m_gnss.velocity_test_ratios = Vector::from_row_major({2., -0., NAN});
                owner.m_gnss.velocity_rejected = true;
                owner.m_gnss.vertical_innovation = {true, 123., 456.};
                for (auto & event : owner.m_innovations.velocity)
                {
                    event = {true, bool(mode & 2), bool(mode & 4), 987, -0., NAN};
                }
                owner.m_state.p_n(0) = NAN;
                owner.m_state.v_n = Vector::from_row_major({-0., 8., 3.});
                owner.m_covariance(14, 0) = -0.;
                owner.m_covariance(0, 14) = NAN;
                owner.m_fault = mode & 8;
                owner.m_fault_count = owner.m_statistics.errors = UINT64_MAX;
                owner.m_failure_status = Status::domain_error;
                owner.m_failure_operation = Operation::prediction;
                owner.m_evaluation_order = UINT64_MAX;
                owner.m_session_id = 31;
                owner.m_frame_epoch = 37;
                auto & report = owner.report(Session::Group::gnss_velocity);
                report.dimension = 2;
                report.counts = {UINT64_MAX, UINT64_MAX, UINT64_MAX, UINT64_MAX, UINT64_MAX, UINT64_MAX, UINT64_MAX};
                report.last_reset_us = 701;
                report.last_correction_us = 702;
                report.innovation[0] = -0.;
                report.test_ratio[2] = NAN;

                Observation input;
                input.velocity_n = Vector::from_row_major({5., 6., 7.});
                input.variances = Vector::from_row_major({.2, .3, .4});
                Results results;
                results.corrected.v_n = Vector::from_row_major({4., -0., 2.});
                results.corrected.p_n(2) = NAN;
                results.feedback_state = results.corrected;
                results.feedback_state.b_g(2) = 13.;
                results.reset_state.v_n = Vector::from_row_major({8., 9., -0.});
                results.reset_state.p_n(1) = NAN;
                results.corrected_covariance(0, 14) = NAN;
                results.corrected_covariance(14, 0) = 55.;
                results.reset_covariance(14, 0) = -0.;
                results.reset_covariance(0, 14) = 77.;
                results.recovered.m_state.velocity.m_rank = 1;
                results.recovered.m_state.velocity.m_axes(2, 0) = 1.;
                results.recovered.m_state.epoch_us = 9999;
                results.feedback_lifecycle = owner.m_gnss.lifecycle;
                results.feedback_lifecycle.m_state.velocity.action = Action::none;
                results.feedback_lifecycle.m_state.velocity.last_fuse_time_us = 1000;
                results.feedback_status = stop == Failure::feedback ? Status::non_finite_result : Status::success;
                results.feedback_return = stop != Failure::feedback;
                results.reset_status = stop == Failure::numerical_reset ? Status::domain_error : Status::success;
                results.recovery_status = stop == Failure::continuity ? Status::out_of_range : Status::success;
                results.output_status = stop == Failure::output_fault ? Status::non_finite_result : Status::success;
                results.output_return = stop != Failure::output_fault && stop != Failure::output_refusal;
                results.reset_required = mode & 16;
                results.rejected = mode & 4;
                results.fusion.fusion.status = stop == Failure::feedback ? Status::non_finite_result : Status::success;
                results.fusion.fusion.decision = static_cast<Decision>(mode % 4);
                results.fusion.fusion.diagnostics_valid = mode & 32;
                results.fusion.fusion.innovation = Vector::from_row_major({.1, .2, .3});
                results.fusion.fusion.innovation_variance = Vector::from_row_major({1., 2., 3.});
                results.fusion.fusion.test_ratio = Vector::from_row_major({.01, 1., 2.});
                results.fusion.fusion_innovation = Vector::from_row_major({.1, .2, .25});
                results.fusion.innovation_limited = mode & 2;
                check(owner, input, results);
                ++count;
            }
        }
    }
    std::printf("GNSS velocity transaction native cases: %u\n", count);
}
