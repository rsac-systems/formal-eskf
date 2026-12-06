// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/body_geometry.cpp"
#include "session_output_geometry_fixture.hpp"
#include <bit>

int main()
{
    using namespace output_geometry_fixture;
    double const values[]{-0., -12., .5, INFINITY, NAN};
    unsigned cases = 0;
    for (unsigned flags = 0; flags < 128; ++flags)
    {
        for (auto value : values)
        {
            Session session({});
            Arguments input;
            Replies outcomes;
            prepare(session, input, outcomes, flags, value);
            Body geographic;
            geographic.binding = Body::Binding::geographic_projection;
            geographic.status = flags & 32 ? Status::success : Status::non_finite_result;
            geographic.position_n = Vector::from_row_major({41., 42., value});
            geographic.velocity_n = Vector::from_row_major({51., 52., 53.});
            geographic.geographic = {25., 121., 240.};
            geographic.altitude_msl_m = 218.;
            geographic.geographic_available = geographic.msl_available = true;
            geographic.epoch = {1, 2, 3, 4, 5};
            geographic.q_nb = outcomes.rotation;
            geographic.rotation = session.m_origin_control.output_axes;
            check_session_body_geometry(session, input, outcomes, geographic, (flags & 64) != 0);
            ++cases;
        }
    }
    // In addition to navigation non-finites, inspect each quaternion coefficient.
    // This native-only fixture supplies arbitrary representations, as the symbolic
    // entry does; it does not use checked quaternion construction to remove them.
    static_assert(sizeof(Quaternion) == sizeof(std::array<double, 4>));
    for (unsigned axis = 0; axis < 4; ++axis)
    {
        for (auto value : values)
        {
            Session session({});
            Arguments input;
            Replies outcomes;
            prepare(session, input, outcomes, 2, 1.);
            std::array<double, 4> coefficients{1., 0., 0., 0.};
            coefficients[axis] = value;
            input.attitude = std::bit_cast<Quaternion>(coefficients);
            check_session_body_geometry(session, input, outcomes, {}, false);
            ++cases;
        }
    }
    std::printf("Body geometry witnesses: %u\n", cases);
}
