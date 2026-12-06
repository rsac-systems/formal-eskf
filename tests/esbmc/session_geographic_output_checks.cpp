// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/geographic_output.cpp"
#include "session_output_geometry_fixture.hpp"

int main()
{
    using namespace output_geometry_fixture;
    double const values[]{-0., -12., .5, INFINITY, NAN};
    unsigned cases = 0;
    for (unsigned flags = 0; flags < 128; ++flags)
    {
        for (unsigned aliases = 0; aliases < 4; ++aliases)
        {
            for (auto value : values)
            {
                Session session({});
                Arguments input;
                Replies outcomes;
                prepare(session, input, outcomes, flags, value);
                geographic_output_proof::GeographicReplies earth;
                earth.frame.status = flags & 32 ? Status::success : Status::domain_error;
                earth.frame.point = {25., 121., value};
                earth.frame.rotation = session.m_origin_control.output_axes;
                earth.frame.ecef = Vector::from_row_major({100., 200., 300.});
                earth.datum_status = flags & 64 ? Status::success : Status::non_finite_result;
                earth.msl = value;
                earth.north = static_cast<float>(value);
                earth.east = -3.f;
                check_session_geographic_output(session, input, outcomes, earth, aliases);
                ++cases;
            }
        }
    }
    std::printf("Geographic output witnesses: %u\n", cases);
}
