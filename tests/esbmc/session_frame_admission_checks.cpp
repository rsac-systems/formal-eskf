// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/frame_admission.cpp"
#include "session_navigation_fixture.hpp"

int main()
{
    using namespace frame_admission_proof;
    double const values[]{-INFINITY, -1., -0., 0.5, 1., 2., 3., INFINITY, NAN};
    std::uint64_t const times[]{0, 1, 49, 50, 99, 100, 101, UINT64_MAX};
    unsigned cases = 0;
    for (unsigned flags = 0; flags < 8; ++flags)
    {
        for (auto time : times)
        {
            for (unsigned changed = 0; changed < 7; ++changed)
            {
                for (auto value : values)
                {
                    Session session({});
                    session.m_navigation_frame = navigation_fixture::frame(7.);
                    session.m_height_datum.m_time_us = (flags & 1) != 0 ? 50 : 0;
                    session.m_height_datum.m_separation = -0.;
                    session.m_origin_control.datum_frame = navigation_fixture::ned(19., true);
                    auto & limits = session.m_settings.origin;
                    limits.maximum_latitude_deg = 2.;
                    limits.minimum_height_m = -1.;
                    limits.maximum_height_m = 2.;
                    limits.maximum_speed_m_s = 2.;
                    limits.maximum_distance_m = 2.;
                    limits.maximum_angle_rad = 2.;
                    limits.trigger_distance_m = 1.;
                    limits.trigger_angle_rad = 1.;
                    limits.datum_maximum_age_us = 50;
                    limits.datum_maximum_distance_m = 2.;
                    Replies outcomes;
                    outcomes.geographic.status = (flags & 2) != 0 ? Status::domain_error : Status::success;
                    outcomes.geographic.point = {0.5, 7., 0.5};
                    navigation_fixture::fill(outcomes.geographic.rotation, 2.);
                    navigation_fixture::fill(outcomes.geographic.ecef, 3.);
                    navigation_fixture::fill(outcomes.datum_offset, 5.);
                    outcomes.datum_status = (flags & 4) != 0 ? Status::non_finite_input : Status::success;
                    outcomes.speed = outcomes.angle = outcomes.distance = outcomes.datum_distance = 0.5;
                    double * fields[]{&outcomes.geographic.point.latitude_deg,
                                      &outcomes.geographic.point.height_ellipsoid_m,
                                      &outcomes.speed,
                                      &outcomes.angle,
                                      &outcomes.distance,
                                      &outcomes.datum_distance,
                                      &limits.trigger_angle_rad};
                    *fields[changed] = value;
                    check_session_frame_admission(session, Vector::from_row_major({4., -2., 8.}),
                                                  Vector::from_row_major({-3., 7., 2.}), time, outcomes);
                    ++cases;
                }
            }
        }
    }
    std::printf("Frame admission witnesses: %u\n", cases);
}
