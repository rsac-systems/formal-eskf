// SPDX-License-Identifier: BSD-3-Clause
#include "../../formal/cpp/esbmc/session/navigation_geometry.cpp"
#include "session_navigation_fixture.hpp"

int main()
{
    using namespace navigation_fixture;
    navigation_geometry_proof::Results results{};
    fill(results.ecef, 700.);
    results.position = {34., -120., 55.};
    fill(results.from, .75);
    fill(results.to, -2.);
    fill(results.converted, 50.);
    navigation_geometry_proof::Vector position;
    fill(position, 100.);
    navigation_geometry_proof::Matrix output;
    fill(output, -100.);
    for (unsigned flags = 0; flags < 4; ++flags)
    {
        auto object = frame(12.);
        object.m_working.m_initialized = flags & 1;
        object.m_reference.m_initialized = flags & 2;
        for (unsigned failure = 0; failure < 8; ++failure)
        {
            results.first = failure & 1 ? Status::domain_error : Status::success;
            results.second = failure & 2 ? Status::non_finite_input : Status::success;
            results.third = failure & 4 ? Status::out_of_range : Status::success;
            verify_navigation_geographic(object, position, {-50., 30., -500.}, results);
            verify_navigation_directions(object, ned(45., true), output, {.2, .03}, results);
        }
    }
}
