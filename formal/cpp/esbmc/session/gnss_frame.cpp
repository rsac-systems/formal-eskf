// SPDX-License-Identifier: BSD-3-Clause

#include "geographic_frame.hpp"

namespace gnss_frame_proof
{
using namespace geographic_frame_proof;
using Transform = Frame::transform_type;
using Matrix = Session::matrix3_type;

struct Replies
{
    Ned local;
    Transform geographic, converted;
    Matrix directions;
    std::array<Status, 3> status;
};

Session const * owner;
Transform * target;
Replies const * replies;
Ned const * receiver;
unsigned stage;
} // namespace gnss_frame_proof

namespace formal_eskf::geodesy
{
template <> Status LocalNed<session_proof::Backend>::set_origin(GeodeticPosition const & point)
{
    using namespace gnss_frame_proof;
    auto const & gps = owner->m_gnss.input.sample;
    __ESBMC_assert(stage++ == 0 && this != &owner->m_navigation_frame.m_working &&
                       this != &owner->m_navigation_frame.m_reference &&
                       same_position(point, {gps.latitude_deg, gps.longitude_deg, gps.altitude_ellipsoid_m}),
                   "GNSS frame constructs receiver axes from the selected raw geodetic sample");
    receiver = this;
    if (replies->status[0] == Status::success)
    {
        *this = replies->local;
    }
    return replies->status[0];
}

template <>
Status LocalNed<session_proof::Backend>::transform_to(LocalNed const & destination,
                                                      NedTransform<session_proof::Backend> & output) const
{
    using namespace gnss_frame_proof;
    __ESBMC_assert(stage++ == 1 && this == &owner->m_navigation_frame.m_working && &destination == receiver &&
                       same_ned(destination, replies->local),
                   "GNSS frame transforms from the working origin to receiver axes");
    if (replies->status[1] == Status::success)
    {
        output = replies->geographic;
    }
    return replies->status[1];
}
} // namespace formal_eskf::geodesy

namespace formal_eskf::runtime
{
template <>
Status convert_transform<session_proof::Backend, session_proof::Backend>(gnss_frame_proof::Transform const & input,
                                                                         GeographicPrecision const & precision,
                                                                         gnss_frame_proof::Transform & output)
{
    using namespace gnss_frame_proof;
    __ESBMC_assert(stage++ == 2 && &output == target && same_matrix(input.rotation, replies->geographic.rotation) &&
                       same_matrix(input.translation, replies->geographic.translation) &&
                       &precision == &owner->m_geographic_precision,
                   "GNSS frame narrows both rotation and translation with the original precision policy");
    if (replies->status[2] == Status::success)
    {
        output = replies->converted;
    }
    return replies->status[2];
}

template <>
Status NavigationFrame<session_proof::Backend>::directions_to(frame_type const & destination,
                                                              gnss_frame_proof::Matrix & output,
                                                              GeographicPrecision const & precision) const
{
    using namespace gnss_frame_proof;
    __ESBMC_assert(stage++ == 1 && this == &owner->m_navigation_frame && &destination == receiver &&
                       same_ned(destination, replies->local) && &output == &target->rotation &&
                       &precision == &owner->m_geographic_precision &&
                       same_matrix(target->translation, Session::vector3_type{}),
                   "GNSS frame requests directions only before a position anchor without invented translation");
    if (replies->status[1] == Status::success)
    {
        output = replies->directions;
    }
    return replies->status[1];
}
} // namespace formal_eskf::runtime

void check_session_gnss_frame(session_proof::Session & session, gnss_frame_proof::Transform initial,
                              gnss_frame_proof::Replies outcomes)
{
    using namespace gnss_frame_proof;
    owner = &session;
    target = &initial;
    replies = &outcomes;
    stage = 0;
    receiver = nullptr;
    auto const navigation = session.m_navigation_frame;
    auto const raw = session.m_gnss.input.sample;
    auto expected = initial;
    unsigned calls = 1;
    Status status = outcomes.status[0];
    bool const anchored = navigation.m_working.m_initialized;
    if (status == Status::success)
    {
        ++calls;
        status = outcomes.status[1];
        if (!anchored)
        {
            expected = {};
            if (status == Status::success)
            {
                expected.rotation = outcomes.directions;
            }
        }
        else if (status == Status::success)
        {
            ++calls;
            status = outcomes.status[2];
            if (status == Status::success)
            {
                expected = outcomes.converted;
            }
        }
    }
    auto const actual = session.gnss_frame(initial);
    __ESBMC_assert(actual == status && stage == calls && same_matrix(initial.rotation, expected.rotation) &&
                       same_matrix(initial.translation, expected.translation),
                   "GNSS frame preserves failure precedence and the explicit directions-only output reset");
    __ESBMC_assert(
        same_frame(session.m_navigation_frame, navigation) &&
            geographic_frame_proof::same(session.m_gnss.input.sample.latitude_deg, raw.latitude_deg) &&
            geographic_frame_proof::same(session.m_gnss.input.sample.longitude_deg, raw.longitude_deg) &&
            geographic_frame_proof::same(session.m_gnss.input.sample.altitude_ellipsoid_m, raw.altitude_ellipsoid_m),
        "GNSS frame leaves live origins and the selected receiver location unchanged");
}

void verify_session_gnss_frame(session_proof::Session session, gnss_frame_proof::Transform initial,
                               gnss_frame_proof::Replies outcomes)
{
    check_session_gnss_frame(session, initial, outcomes);
}

#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
