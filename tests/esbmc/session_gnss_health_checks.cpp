// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/gnss_health.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible GNSS health witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace gnss_health_proof;
    unsigned count = 0;
    for (unsigned mode = 0; mode < 64; ++mode)
    {
        for (unsigned outcome = 0; outcome < 3; ++outcome)
        {
            Session owner({});
            owner.m_fault = mode & 1;
            owner.m_fault_count = owner.m_statistics.errors = UINT64_MAX;
            owner.m_failure_status = Status::out_of_range;
            owner.m_failure_operation = Operation::prediction;
            owner.m_operation = Operation::gnss_velocity;
            owner.m_evaluation_order = mode & 2 ? UINT64_MAX : 23;
            owner.m_gnss.input.sample.stamp = {901, {7, 3, 17}};
            owner.m_gnss.input.time_us = 897;
            owner.m_gnss.input.arrival_time_us = 1100;
            owner.m_gnss.input.generation = 32;
            owner.m_session_id = 17;
            owner.m_frame_epoch = 71;
            owner.m_time_us = 1000;
            owner.m_covariance_time_us = 999;
            owner.m_completed_fusion_us = 800;
            owner.m_state.p_n(2) = NAN;
            owner.m_covariance(14, 0) = NAN;
            owner.m_covariance(0, 14) = -0.;
            owner.m_gnss.vertical_innovation = {bool(mode & 4), -0., NAN};
            owner.m_gnss.velocity_test_ratios = Session::vector3(NAN, -0., 31.);
            auto & diagnostic = owner.report(Session::Group::gnss_velocity);
            diagnostic.last_correction_us = 71;
            diagnostic.last_reset_us = 41;
            diagnostic.counts = {UINT64_MAX, 17, 19, 23, 27, 31, 37};
            diagnostic.reset.status = Status::domain_error;
            diagnostic.reset.attempted = true;
            diagnostic.reset.epoch.evaluation_time_us = 333;

            Observation observation;
            observation.covariance(0, 1) = NAN;
            observation.conditions = {bool(mode & 8), -0., 13.};
            Evidence evidence;
            evidence.gate.status = outcome == 0   ? Status::success
                                   : outcome == 1 ? Status::domain_error
                                                  : Status::non_finite_result;
            evidence.gate.diagnostics_valid = mode & 16;
            evidence.innovation_limited = mode & 32;
            evidence.gate.innovation = Session::vector3(NAN, -0., 7.);
            evidence.gate.innovation_variance = Session::vector3(3., 4., NAN);
            evidence.gate.test_ratio = Session::vector3(.5, 2., -0.);
            evidence.fusion_innovation = Session::vector3(-0., 31., mode & 4 ? -0. : 11.);

            check(owner, observation, evidence);
            ++count;
        }
    }
    std::printf("GNSS health native cases: %u\n", count);
}
