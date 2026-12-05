// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/gnss_feedback.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible GNSS feedback witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace gnss_feedback_proof;
    using Action = Session::gnss_lifecycle_type::Action;
    unsigned count = 0;
    for (unsigned mode = 0; mode < 64; ++mode)
    {
        for (unsigned selection = 0; selection < 4; ++selection)
        {
            for (unsigned outcome = 0; outcome < 4; ++outcome)
            {
                Session owner({});
                owner.m_gnss.lifecycle.m_update_time_us = 100;
                owner.m_gnss.lifecycle.m_sample_time_us = 80;
                owner.m_gnss.sample.time_us = mode & 1 ? 79 : 80;
                for (auto group : {Group::horizontal_position, Group::vertical_position, Group::velocity})
                {
                    auto * target = gnss_lifecycle_proof::group(owner.m_gnss.lifecycle, group);
                    target->active = mode & 2;
                    target->action = mode & 4 ? Action::none : Action::fuse;
                    target->last_fuse_time_us = 70;
                }
                owner.m_gnss.lifecycle.m_parameters = {5, 7, 11};
                owner.m_fault = mode & 8;
                owner.m_fault_count = owner.m_statistics.errors = UINT64_MAX;
                owner.m_failure_status = Status::out_of_range;
                owner.m_failure_operation = Operation::prediction;
                owner.m_operation = Operation::gnss_velocity;
                owner.m_statistics.rejections = UINT64_MAX;
                owner.m_gnss.corrections = UINT32_MAX;
                owner.m_gnss.position_rejected = owner.m_gnss.velocity_rejected = true;
                owner.m_state.p_n(0) = NAN;
                owner.m_covariance(14, 0) = -0.;
                owner.m_covariance(0, 14) = NAN;
                Results results;
                results.limited.p_n(1) = NAN;
                results.limited.b_g(2) = -0.;
                results.limit_status = mode & 16 ? Status::non_finite_result : Status::success;
                auto const numerical = mode & 32 ? Status::domain_error : Status::success;
                check(owner, static_cast<Group>(selection), static_cast<Decision>(outcome), numerical, results);
                ++count;
            }
        }
    }
    std::printf("GNSS feedback native cases: %u\n", count);
}
