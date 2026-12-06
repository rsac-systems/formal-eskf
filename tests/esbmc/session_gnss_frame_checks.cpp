// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/gnss_frame.cpp"
#include "session_navigation_fixture.hpp"

int main()
{
    using namespace gnss_frame_proof;
    double const values[]{0., -0., 3., -7., INFINITY, NAN};
    unsigned cases = 0;
    for (unsigned flags = 0; flags < 8; ++flags)
    {
        for (unsigned stop = 0; stop < 4; ++stop)
        {
            for (double value : values)
            {
                Session session({});
                session.m_navigation_frame = navigation_fixture::frame(3.);
                session.m_navigation_frame.m_working.m_initialized = (flags & 1) != 0;
                session.m_navigation_frame.m_reference.m_initialized = (flags & 2) != 0;
                session.m_navigation_frame.m_prepared = (flags & 4) != 0;
                session.m_gnss.input.sample.latitude_deg = value;
                session.m_gnss.input.sample.longitude_deg = -12.;
                session.m_gnss.input.sample.altitude_ellipsoid_m = 57.;
                Replies outcomes;
                outcomes.local = navigation_fixture::ned(-4., true);
                navigation_fixture::fill(outcomes.geographic.rotation, 8.);
                navigation_fixture::fill(outcomes.geographic.translation, 9.);
                navigation_fixture::fill(outcomes.converted.rotation, 10.);
                navigation_fixture::fill(outcomes.converted.translation, 11.);
                navigation_fixture::fill(outcomes.directions, 12.);
                outcomes.status = {Status::success, Status::success, Status::success};
                if (stop < 3)
                {
                    outcomes.status[stop] = Status::domain_error;
                }
                Transform initial;
                navigation_fixture::fill(initial.rotation, -11.);
                navigation_fixture::fill(initial.translation, -13.);
                check_session_gnss_frame(session, initial, outcomes);
                ++cases;
            }
        }
    }
    std::printf("GNSS frame witnesses: %u\n", cases);
}
