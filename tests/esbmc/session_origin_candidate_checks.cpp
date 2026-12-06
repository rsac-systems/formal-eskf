// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/origin_candidate.cpp"
#include "session_navigation_fixture.hpp"

int main()
{
    using namespace origin_candidate_proof;
    auto const initial = navigation_fixture::frame(1.);
    auto const replacement = navigation_fixture::frame(10000.);
    Replies outcomes;
    outcomes.ecef = Vector::from_row_major({100., 200., 300.});
    outcomes.point = {25., 121., 123.};
    outcomes.candidate = replacement.m_candidate;
    outcomes.geographic = replacement.m_to_reference;
    Precision const settings{.125, .25};
    unsigned cases = 0;
    for (unsigned stop = 0; stop <= 7; ++stop)
    {
        for (unsigned failure = 1; failure <= 8; ++failure)
        {
            for (double retained : {-0., 17., std::numeric_limits<double>::quiet_NaN()})
            {
                auto value = initial.m_candidate;
                value.covariance(14, 0) = retained;
                outcomes.candidate.covariance(0, 14) = retained;
                outcomes.status.fill(Status::success);
                if (stop < 7)
                {
                    outcomes.status[stop] = static_cast<Status>(failure);
                }
                check_origin_candidate(value, initial.m_working, initial.m_candidate.state,
                                       initial.m_candidate.covariance, 1e-9, settings, outcomes);
                ++cases;
            }
        }
    }
    std::printf("Origin candidate native witnesses: pass (%u cases)\n", cases);
}
