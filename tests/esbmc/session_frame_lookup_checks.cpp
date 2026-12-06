// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/frame_lookup.cpp"
#include "session_navigation_fixture.hpp"

int main()
{
    using namespace frame_lookup_proof;
    double const values[]{-0., -3., .5, INFINITY, NAN};
    unsigned cases = 0;
    for (unsigned flags = 0; flags < 8; ++flags)
    {
        for (auto value : values)
        {
            Session session({});
            session.m_navigation_frame = navigation_fixture::frame(3.);
            session.m_navigation_frame.m_working.m_initialized = (flags & 1) != 0;
            session.m_state.p_n = Vector::from_row_major({1., 2., 3.});
            session.m_output.m_current.p_n = Vector::from_row_major({11., 12., 13.});
            navigation_fixture::fill(session.m_origin_control.output_axes, -9.);
            Session::GeographicFrame frame;
            frame.status = (flags & 2) != 0 ? Status::success : Status::non_finite_result;
            frame.point = {value, 25., 50.};
            navigation_fixture::fill(frame.ecef, 7.);
            navigation_fixture::fill(frame.rotation, 8.);
            check_session_frame_lookup(session, Vector::from_row_major({.5, value, -.25}), frame, (flags & 4) != 0,
                                       Vector::from_row_major({2., 3., value}));
            ++cases;
        }
    }
    std::printf("Frame lookup witnesses: %u\n", cases);
}
