// SPDX-License-Identifier: BSD-3-Clause
#include "geographic_frame.hpp"

namespace height_datum_update_proof
{
using namespace geographic_frame_proof;
using Datum = formal_eskf::runtime::HeightDatum<Backend>;

struct Replies
{
    Datum datum;
    Ned frame;
    double converted;
    Status update, origin, conversion;
};

Session const * owner;
Position const * input;
std::uint64_t expected_time;
double altitude;
Replies const * replies;
unsigned updates, origins, conversions;

bool same_datum(Datum const & a, Datum const & b)
{
    return geographic_frame_proof::same(a.m_separation, b.m_separation) && a.m_time_us == b.m_time_us;
}
} // namespace height_datum_update_proof

namespace formal_eskf::runtime
{
template <>
Status HeightDatum<session_proof::Backend>::update(std::uint64_t sample_time_us, double ellipsoid_m, double msl_m)
{
    using namespace height_datum_update_proof;
    __ESBMC_assert(updates++ == 0 && origins == 0 && conversions == 0 && this != &owner->m_height_datum &&
                       same_datum(*this, owner->m_height_datum) && sample_time_us == expected_time &&
                       geographic_frame_proof::same(ellipsoid_m, input->height_ellipsoid_m) &&
                       geographic_frame_proof::same(msl_m, altitude),
                   "Datum update stages a complete owner copy with the original GNSS pair and raw timestamp");
    // The caller discards a failed scratch update; permit all scratch writes.
    *this = replies->datum;
    return replies->update;
}

template <> Status convert_scalar<double>(double difference, double allowance, double & output)
{
    using namespace height_datum_update_proof;
    auto const previous = owner->m_height_datum.initialized() ? owner->m_height_datum.separation_m() : 0.;
    __ESBMC_assert(updates == 1 && origins == 1 && conversions++ == 0 && replies->origin == Status::success &&
                       geographic_frame_proof::same(difference, replies->datum.separation_m() - previous) &&
                       geographic_frame_proof::same(allowance, owner->m_geographic_precision.position_m),
                   "Datum update checks the local separation change after both candidate producers succeed");
    output = replies->converted;
    return replies->conversion;
}
} // namespace formal_eskf::runtime

namespace formal_eskf::geodesy
{
template <> Status LocalNed<session_proof::Backend>::set_origin(GeodeticPosition const & point)
{
    using namespace height_datum_update_proof;
    __ESBMC_assert(updates == 1 && origins++ == 0 && conversions == 0 && replies->update == Status::success &&
                       &point == input && this != &owner->m_origin_control.datum_frame,
                   "Datum update prepares a separate geographic anchor only after the datum stage succeeds");
    *this = replies->frame;
    return replies->origin;
}
} // namespace formal_eskf::geodesy

void check_session_height_datum_update(session_proof::Session & session, std::uint64_t epoch,
                                       geographic_frame_proof::Position point, double msl,
                                       height_datum_update_proof::Replies outcomes)
{
    using namespace height_datum_update_proof;
    owner = &session;
    input = &point;
    expected_time = epoch;
    altitude = msl;
    replies = &outcomes;
    updates = origins = conversions = 0;
    auto const before = session.m_height_datum;
    auto const control = session.m_origin_control;
    auto const navigation = session.m_navigation_frame;
    auto const original = point;
    bool const built = outcomes.update == Status::success;
    bool const converted = built && outcomes.origin == Status::success;
    bool const accepted = converted && outcomes.conversion == Status::success;

    bool const actual = session.update_height_datum(epoch, point, msl);

    __ESBMC_assert(actual == accepted && updates == 1 && origins == unsigned(built) &&
                       conversions == unsigned(converted),
                   "Datum update stops at the first failed preparation and commits only after precision admission");
    __ESBMC_assert(same_datum(session.m_height_datum, accepted ? outcomes.datum : before) &&
                       same_ned(session.m_origin_control.datum_frame, accepted ? outcomes.frame : control.datum_frame),
                   "Datum and geographic anchor publish together or both retain their old values");
    __ESBMC_assert(
        same_frame(session.m_navigation_frame, navigation) && same_position(point, original) &&
            same_matrix(session.m_origin_control.output_axes, control.output_axes) &&
            geographic_frame_proof::same(session.m_origin_control.relative_height_ellipsoid_m,
                                         control.relative_height_ellipsoid_m) &&
            session.m_origin_control.attempt_time_us == control.attempt_time_us &&
            session.m_origin_control.success_time_us == control.success_time_us,
        "Datum admission preserves navigation frames, origin-event clocks and the borrowed geographic point");
}

void verify_session_height_datum_update(session_proof::Session session, std::uint64_t epoch,
                                        geographic_frame_proof::Position point, double msl,
                                        height_datum_update_proof::Replies outcomes)
{
    check_session_height_datum_update(session, epoch, point, msl, outcomes);
}

#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
