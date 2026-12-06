// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/frame_angle.cpp"
#include "session_navigation_fixture.hpp"

int main()
{
    using namespace frame_angle_proof;
    double const values[]{-INFINITY, -3., -1., -0., 0.5, 1., 2., 3., INFINITY, NAN};
    unsigned cases = 0;
    for (auto first : values)
    {
        for (auto second : values)
        {
            Matrix rotation;
            navigation_fixture::fill(rotation, first);
            rotation(0, 2) = second;
            rotation(2, 0) = -first;
            verify_session_frame_angle(rotation, first, second);
            for (unsigned changed = 0; changed < 4; ++changed)
            {
                Session session({});
                auto & limits = session.m_settings.origin;
                limits.maximum_latitude_deg = 2.;
                limits.minimum_height_m = -1.;
                limits.maximum_height_m = 2.;
                limits.maximum_distance_m = 2.;
                limits.maximum_angle_rad = 2.;
                Position point{0.5, 8., 0.5};
                double angle = 0.5, distance = 0.5;
                double * fields[]{&point.latitude_deg, &point.height_ellipsoid_m, &angle, &distance};
                *fields[changed] = first;
                check_session_output_frame_supported(session, Vector::from_row_major({second, -3., INFINITY}), point,
                                                     rotation, second, angle, distance);
                ++cases;
            }
        }
    }
    std::printf("Frame-angle witnesses: %u\n", cases);
}
