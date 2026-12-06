// SPDX-License-Identifier: BSD-3-Clause
#include "../../formal/cpp/esbmc/session/navigation_attachment.cpp"
#include "session_navigation_fixture.hpp"

int main()
{
    using namespace navigation_fixture;
    auto const different = frame(-1500.);
    navigation_attachment_proof::Results results{different.m_candidate.frame,
                                                 different.m_to_reference.rotation,
                                                 different.m_candidate.rotation,
                                                 different.m_candidate.state,
                                                 different.m_candidate.covariance,
                                                 different.m_to_reference,
                                                 different.m_next_reference,
                                                 Status::success,
                                                 Status::success,
                                                 Status::success,
                                                 Status::success,
                                                 Status::success,
                                                 Status::success};
    navigation_attachment_proof::Vector anchor;
    fill(anchor, 6.);
    for (unsigned flags = 0; flags < 8; ++flags)
    {
        auto object = frame(1.);
        object.m_working.m_initialized = flags & 1;
        object.m_reference.m_initialized = flags & 2;
        object.m_prepared = flags & 4;
        for (unsigned failures = 0; failures < 64; ++failures)
        {
            results.origin_status = failures & 1 ? Status::non_finite_input : Status::success;
            results.directions_status = failures & 2 ? Status::domain_error : Status::success;
            results.rotation_status = failures & 4 ? Status::out_of_range : Status::success;
            results.rebase_status = failures & 8 ? Status::non_finite_result : Status::success;
            results.transform_status = failures & 16 ? Status::domain_error : Status::success;
            results.conversion_status = failures & 32 ? Status::out_of_range : Status::success;
            auto const input = frame(3200.);
            verify_navigation_attachment(object, {46., 12., 300.}, input.m_candidate.state,
                                         input.m_candidate.covariance, anchor, .125, {.01, .0001}, results);
        }
    }
}
