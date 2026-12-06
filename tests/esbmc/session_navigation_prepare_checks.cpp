// SPDX-License-Identifier: BSD-3-Clause
#include "../../formal/cpp/esbmc/session/navigation_prepare.cpp"
#include "session_navigation_fixture.hpp"

int main()
{
    using namespace navigation_fixture;
    auto const different = frame(-1500.);
    navigation_prepare_proof::Results replies{
        different.m_candidate, different.m_to_reference, different.m_next_reference,
        Status::success,       Status::success,          Status::success};
    for (unsigned flags = 0; flags < 8; ++flags)
    {
        for (unsigned failures = 0; failures < 8; ++failures)
        {
            auto object = frame(1.);
            object.m_prepared = flags & 1;
            object.m_generation = flags & 2 ? std::numeric_limits<std::uint64_t>::max() : 17;
            object.m_working.m_initialized = flags & 4;
            replies.candidate_status = failures & 1 ? Status::domain_error : Status::success;
            replies.transform_status = failures & 2 ? Status::out_of_range : Status::success;
            replies.conversion_status = failures & 4 ? Status::non_finite_result : Status::success;
            auto const input = frame(3200.);
            verify_navigation_prepare(object, input.m_candidate.state, input.m_candidate.covariance, .125, {.01, .0001},
                                      replies);
        }
    }
}
