// SPDX-License-Identifier: BSD-3-Clause
#include "../../formal/cpp/esbmc/session/height_datum_update.cpp"
#include "session_navigation_fixture.hpp"

int main()
{
    using namespace height_datum_update_proof;
    double const values[]{0., -0., -55., 48., INFINITY, -INFINITY, NAN};
    for (unsigned flags = 0; flags < 16; ++flags)
    {
        for (double previous : values)
        {
            for (double separation : values)
            {
                Session session({});
                session.m_navigation_frame = navigation_fixture::frame(4.);
                session.m_height_datum.m_time_us = (flags & 1) != 0 ? 100 : 0;
                session.m_height_datum.m_separation = previous;
                session.m_origin_control.datum_frame = navigation_fixture::ned(10., true);
                session.m_origin_control.attempt_time_us = 30;
                session.m_origin_control.success_time_us = 20;
                session.m_origin_control.relative_height_ellipsoid_m = -0.;
                session.m_geographic_precision.position_m = .01;
                Replies result{};
                result.datum.m_time_us = 200;
                result.datum.m_separation = separation;
                result.frame = navigation_fixture::ned(17., true);
                result.converted = NAN;
                result.update = (flags & 2) != 0 ? Status::success : Status::out_of_range;
                result.origin = (flags & 4) != 0 ? Status::success : Status::domain_error;
                result.conversion = (flags & 8) != 0 ? Status::success : Status::non_finite_result;
                check_session_height_datum_update(session, 200, {45., 12., 125.}, 77., result);
            }
        }
    }
}
