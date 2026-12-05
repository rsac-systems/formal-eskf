// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_STARTUP_ARRAY
#include "startup_array.hpp"
#endif
#include "support.hpp"
#include "observation_frame.hpp"

namespace gnss_sample_proof
{
using namespace session_proof;
using Sample = formal_eskf::runtime::GnssQualitySample<Backend>;

struct Results
{
    double pdop;
    float north, east;
};

Session const * caller;
Results supplied;
unsigned projections;
} // namespace gnss_sample_proof

namespace formal_eskf::runtime
{
template <>
void session_proof::Session::projection_type::project(double latitude, double longitude, float & north,
                                                      float & east) const
{
    using namespace gnss_sample_proof;
    __ESBMC_assert(this == &caller->m_gnss.previous_fix && projections++ == 0 &&
                       same(latitude, caller->m_gnss.input.sample.latitude_deg) &&
                       same(longitude, caller->m_gnss.input.sample.longitude_deg),
                   "GNSS quality displacement uses its retained fix and the selected geographic coordinates");
    north = supplied.north;
    east = supplied.east;
}
} // namespace formal_eskf::runtime

namespace gnss_sample_proof
{
void check(Session const & owner, Sample output, Results results)
{
    caller = &owner;
    supplied = results;
    projections = 0;
    startup_proof::Math::hypot = {results.pdop, results.pdop, 0, 0, 0, 0, 0};
    auto const before = owner.m_gnss.input;
    auto const & gps = before.sample;
    auto const reference = owner.m_gnss.previous_fix.time_us();
    double const down = std::isfinite(gps.altitude_msl_m) && std::isfinite(owner.m_gnss.previous_altitude)
                            ? owner.m_gnss.previous_altitude - gps.altitude_msl_m
                            : owner.m_gnss.previous_ellipsoid_altitude - gps.altitude_ellipsoid_m;
    auto const status = owner.gnss_quality_sample(output);

    __ESBMC_assert(status == Status::success && startup_proof::Math::hypot.calls == 1 &&
                       same(startup_proof::Math::hypot.y0, gps.hdop) && same(startup_proof::Math::hypot.x0, gps.vdop) &&
                       same(output.pdop, results.pdop),
                   "Binary64 GNSS quality conversion forwards DOP without inventing a quality decision");
    __ESBMC_assert(output.time_us == before.time_us && output.position_reference_time_us == reference &&
                       output.fix_type == gps.fix_type && output.satellites == gps.satellites &&
                       output.spoofed == gps.spoofed && same(output.horizontal_accuracy, gps.horizontal_accuracy_m) &&
                       same(output.vertical_accuracy, gps.vertical_accuracy_m) &&
                       same(output.speed_accuracy, gps.speed_accuracy_m_s) &&
                       covariance_oracle::same_matrix(output.velocity_n, gps.velocity_n),
                   "GNSS quality sample preserves selected time, reference time and every receiver quality field");
    __ESBMC_assert(projections == unsigned(reference != 0),
                   "Only an existing GNSS fix requests horizontal displacement");
    __ESBMC_assert(same(output.position_delta_n(0), reference ? double(results.north) : 0.) &&
                       same(output.position_delta_n(1), reference ? double(results.east) : 0.) &&
                       same(output.position_delta_n(2), reference ? down : 0.),
                   "GNSS displacement uses projected horizontal metres and MSL Down with ellipsoid fallback");
    __ESBMC_assert(observation_configuration_proof::same_gnss(owner.m_gnss.input, before),
                   "GNSS quality conversion retains the complete selected receiver sample");
}
} // namespace gnss_sample_proof

void verify_session_gnss_sample(session_proof::Session owner, gnss_sample_proof::Sample output,
                                gnss_sample_proof::Results results)
{
    gnss_sample_proof::check(owner, output, results);
}
