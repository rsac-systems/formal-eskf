// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/gnss_sample.cpp"
#include <cstdio>
#include <cstdlib>

void __ESBMC_assert(bool condition, char const * description)
{
    if (!condition)
    {
        std::fprintf(stderr, "%s\n", description);
        std::abort();
    }
}

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible GNSS sample witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace gnss_sample_proof;
    unsigned cases = 0;
    for (std::uint64_t reference : {std::uint64_t{0}, std::uint64_t{1}, UINT64_MAX})
    {
        for (double current : {0., -0., 100., double(INFINITY), double(NAN)})
        {
            for (double previous : {0., -0., 200., double(INFINITY), double(NAN)})
            {
                Session owner{session_proof::profile::session_parameters<Session>()};
                owner.m_gnss.previous_fix.m_time_us = reference;
                owner.m_gnss.previous_altitude = previous;
                owner.m_gnss.previous_ellipsoid_altitude = -400.;
                owner.m_gnss.input.time_us = 987;
                auto & gps = owner.m_gnss.input.sample;
                gps.stamp.time_us = 999;
                gps.latitude_deg = 25.;
                gps.longitude_deg = 121.;
                gps.altitude_msl_m = current;
                gps.altitude_ellipsoid_m = 150.;
                gps.hdop = 1.;
                gps.vdop = 2.;
                gps.fix_type = 3;
                gps.satellites = 9;
                gps.spoofed = true;
                gps.horizontal_accuracy_m = 4.;
                gps.vertical_accuracy_m = 5.;
                gps.speed_accuracy_m_s = 6.;
                gps.velocity_n = Session::vector3_type::from_row_major({1., -0., NAN});
                Sample output;
                output.time_us = 100;
                output.position_delta_n = Session::vector3_type::from_row_major({99., 98., 97.});
                check(owner, output, {NAN, -0.f, 31.f});
                ++cases;
            }
        }
    }
    std::printf("GNSS sample conversion native cases: %u\n", cases);
}
