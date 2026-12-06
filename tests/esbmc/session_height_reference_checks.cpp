// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/height_reference.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Invalid height-reference fixture"); }

float nondet_float() { std::abort(); }

int main()
{
    using session_proof::Height;
    double const values[] = {0., -0., 1., -3., 1e308, -1e308, INFINITY, -INFINITY, NAN};
    double const origins[] = {-12000., -11999., 0., 99999., 100000., NAN};
    unsigned cases = 0;
    for (unsigned mask = 0; mask < 8; ++mask)
    {
        for (auto origin : origins)
        {
            for (auto old_height : values)
            {
                for (auto new_height : values)
                {
                    for (auto bias : values)
                    {
                        Height owner({});
                        owner.m_parameters.minimum_altitude_m = -12000.;
                        owner.m_parameters.maximum_altitude_m = 100000.;
                        owner.m_started = mask & 4 ? 100 : 0;
                        owner.m_origin_altitude = 97.;
                        owner.m_barometer_lpf = -0.;
                        owner.m_barometer_samples = 17;
                        owner.m_tick = 112;
                        owner.m_last_height_progress = 109;
                        owner.m_gnss_reference_initialized = true;
                        owner.m_precision.position_m = .25;
                        for (unsigned source = 0; source < 2; ++source)
                        {
                            auto & aid = owner.m_sessions[source];
                            aid.sample_time = mask & (1U << source) ? 103 + source : 0;
                            aid.bias.value = source == 0 ? bias : -bias;
                            aid.bias.variance = source == 0 ? NAN : -0.;
                            aid.bias.dt = .4;
                            aid.data_time = 105 + source;
                            aid.fused_time = 102 + source;
                            aid.device_id = 41 + source;
                            aid.calibration_count = 7 + source;
                            aid.generation = 13 + source;
                            aid.active = source == 0;
                        }
                        height_reference_proof::check(owner, origin, old_height, new_height);
                        ++cases;
                    }
                }
            }
        }
    }
    std::printf("Height reference witnesses: %u\n", cases);
}
