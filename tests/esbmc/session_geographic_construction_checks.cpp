// SPDX-License-Identifier: BSD-3-Clause
#include "../../formal/cpp/esbmc/session/geographic_construction.cpp"
#include "session_navigation_fixture.hpp"

int main()
{
    using namespace geographic_construction_proof;
    double const values[]{0., -0., 3.25, -8., INFINITY, -INFINITY, NAN};
    for (unsigned selected = 0; selected < 4; ++selected)
    {
        for (unsigned stop = 0; stop <= 5; ++stop)
        {
            for (double value : values)
            {
                Session session({});
                session.m_navigation_frame = navigation_fixture::frame(10.);
                session.m_geographic_precision.rotation = .125;
                Replies result{};
                result.status.fill(Status::success);
                if (stop < 5)
                {
                    result.status[stop] = Status::non_finite_result;
                }
                result.ecef = Vector::from_row_major({31., 32., value});
                result.point = {43., 44., value};
                result.local = navigation_fixture::ned(50., true);
                navigation_fixture::fill(result.transform.rotation, 60.);
                navigation_fixture::fill(result.transform.translation, 70.);
                navigation_fixture::fill(result.converted, 80.);
                check_session_geographic_construction(session, Vector::from_row_major({value, -0., 3.}),
                                                      navigation_fixture::ned(90., true), selected, result);
            }
        }
    }
}
