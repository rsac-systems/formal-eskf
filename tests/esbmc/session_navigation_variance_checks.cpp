// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/navigation_variance.cpp"
#include "session_navigation_fixture.hpp"

int main()
{
    using namespace navigation_variance_proof;
    double const values[]{-0., 0.5, -3., INFINITY, NAN};
    unsigned cases = 0;
    for (unsigned block = 0; block <= 12; ++block)
    {
        for (unsigned failed = 0; failed < 2; ++failed)
        {
            for (auto value : values)
            {
                Session session({});
                navigation_fixture::fill(session.m_covariance, 4.);
                session.m_covariance(0, 14) = NAN;
                session.m_covariance(14, 0) = -0.;
                Session::GeographicFrame frame;
                frame.status = failed ? Status::non_finite_result : Status::success;
                navigation_fixture::fill(frame.rotation, 3.);
                Matrix attitude, projected;
                navigation_fixture::fill(attitude, -7.);
                navigation_fixture::fill(projected, 11.);
                attitude(1, 2) = value;
                projected(1, 1) = value;
                check_session_navigation_variance(session, block, frame, attitude, projected);
                ++cases;
            }
        }
    }
    std::printf("Navigation variance witnesses: %u\n", cases);
}
