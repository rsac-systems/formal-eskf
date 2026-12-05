// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/magnetic_fusion.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible magnetic fusion witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace magnetic_fusion_proof;
    unsigned count = 0;
    for (unsigned mode = 0; mode < 256; ++mode)
    {
        for (unsigned outcome = 0; outcome < 4; ++outcome)
        {
            Session owner({});
            owner.m_magnetic.lifecycle.m_state.active = mode & 1;
            owner.m_magnetic.lifecycle.m_state.action = mode & 2 ? Lifecycle::Action::fuse : Lifecycle::Action::none;
            owner.m_magnetic.lifecycle.m_sample_time_us = mode & 4 ? 11000 : 9000;
            owner.m_magnetic.lifecycle.m_update_time_us = 12345;
            owner.m_magnetic.lifecycle.m_state.last_fuse_time_us = 12000;
            owner.m_magnetic.lifecycle.m_parameters.fusion_timeout_us = 100;
            owner.m_magnetic.lifecycle.m_reset_on_timeout = mode & 8;
            owner.m_magnetic.lifecycle.m_reset_sample_qualified = mode & 16;
            owner.m_magnetic_model.m_reference_id = 41;
            owner.m_magnetic_model.m_model.m_state.reference_id = mode & 32 ? 41 : 0;
            owner.m_evaluation_order = UINT64_MAX;
            owner.m_time_us = 12345;
            owner.m_covariance_time_us = 12344;
            owner.m_completed_fusion_us = 12000;
            owner.m_session_id = 18;
            owner.m_frame_epoch = 23;
            owner.m_operation = Operation::magnetic;
            owner.m_fault = mode & 64;
            owner.m_fault_count = UINT64_MAX;
            owner.m_statistics.errors = UINT64_MAX;
            owner.m_failure_status = Status::domain_error;
            owner.m_failure_operation = Operation::height;
            owner.m_magnetic.input.time_us = 11000;
            owner.m_magnetic.input.arrival_time_us = 12500;
            owner.m_magnetic.input.sample.stamp = {11500, {17, 19, 0}};
            owner.m_magnetic.input.generation = 39;
            owner.m_settings.magnetic.noise_variance = mode & 128 ? .04 : -0.;
            owner.report(Session::Group::magnetic).counts.evaluations = UINT64_MAX;
            owner.report(Session::Group::magnetic).last_reset_us = 6000;
            owner.m_innovations.magnetic[1].clear = true;
            owner.m_innovations.magnetic[2].reset = true;

            Sample sample;
            sample.source = {17, 19, 41};
            sample.time_us = 11000;
            sample.field_b = Session::vector3(27., -0., 19.);
            Results results;
            results.fusion.fusion.decision = static_cast<Decision>(outcome);
            results.fusion.fusion.status = mode & 8 ? Status::non_finite_result : Status::success;
            results.fusion.fusion.diagnostics_valid = mode & 16;
            results.fusion.fusion.innovation = Session::vector3(-1., NAN, -0.);
            results.fusion.fusion.test_ratio = Session::vector3(.2, .3, .4);
            results.fusion.fusion.innovation_variance = Session::vector3(2., 3., 4.);
            results.limit_status = mode & 32 ? Status::out_of_range : Status::success;
            results.corrected.p_n = Session::vector3(51., NAN, -0.);
            results.limited.p_n = Session::vector3(61., -0., NAN);
            results.covariance(0, 14) = -0.;
            results.covariance(14, 0) = NAN;
            results.observation = Session::vector3(31., 32., 33.);
            results.health = Session::vector3(41., 42., 43.);

            check(owner, sample, results);
            ++count;
        }
    }
    std::printf("Magnetic fusion native cases: %u\n", count);
}
