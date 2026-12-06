// SPDX-License-Identifier: BSD-3-Clause

#include "geographic_frame.hpp"
#include "frame_relation.hpp"

namespace geographic_construction_proof
{
using namespace geographic_frame_proof;
using Vector = Session::vector3_type;
using Matrix = Session::matrix3_type;
using Transform = formal_eskf::geodesy::NedTransform<Backend>;
using Result = Session::GeographicFrame;

struct Replies
{
    Vector ecef;
    Position point;
    Ned local;
    Transform transform;
    Matrix converted;
    std::array<Status, 5> status;
};

Session const * owner;
Ned const * working;
Ned const * local;
Vector const * position;
Replies const * replies;
unsigned stage;
} // namespace geographic_construction_proof

namespace formal_eskf::geodesy
{
template <> Status LocalNed<session_proof::Backend>::ned_to_ecef(vector_type const & input, vector_type & output) const
{
    using namespace geographic_construction_proof;
    __ESBMC_assert(stage++ == 0 && this == working && same_matrix(input, *position),
                   "Geographic construction converts the complete local position through the requested working frame");
    if (replies->status[0] == Status::success)
    {
        output = replies->ecef;
    }
    return replies->status[0];
}

template <>
Status ecef_to_geodetic<session_proof::Backend>(geographic_construction_proof::Vector const & input,
                                                GeodeticPosition & output)
{
    using namespace geographic_construction_proof;
    __ESBMC_assert(stage++ == 1 && replies->status[0] == Status::success && same_matrix(input, replies->ecef),
                   "Geographic construction inverts only the preceding successful ECEF point");
    if (replies->status[1] == Status::success)
    {
        output = replies->point;
    }
    return replies->status[1];
}

template <> Status LocalNed<session_proof::Backend>::set_origin(GeodeticPosition const & point)
{
    using namespace geographic_construction_proof;
    __ESBMC_assert(stage++ == 2 && replies->status[1] == Status::success && this != working &&
                       this != &owner->m_navigation_frame.m_working && this != &owner->m_navigation_frame.m_reference &&
                       same_position(point, replies->point),
                   "Geographic construction initializes a distinct local tangent frame from the inverted point");
    local = this;
    if (replies->status[2] == Status::success)
    {
        *this = replies->local;
    }
    return replies->status[2];
}

template <>
Status LocalNed<session_proof::Backend>::transform_to(LocalNed const & destination,
                                                      NedTransform<session_proof::Backend> & output) const
{
    using namespace geographic_construction_proof;
    __ESBMC_assert(stage++ == 3 && replies->status[2] == Status::success && this == working && &destination == local &&
                       same_ned(destination, replies->local),
                   "Geographic construction transforms from working axes to the new point axes");
    if (replies->status[3] == Status::success)
    {
        output = replies->transform;
    }
    return replies->status[3];
}
} // namespace formal_eskf::geodesy

namespace formal_eskf::runtime
{
template <>
Status convert_matrix<session_proof::Backend, session_proof::Backend, 3, 3>(
    geographic_construction_proof::Matrix const & input, double allowance,
    geographic_construction_proof::Matrix & output)
{
    using namespace geographic_construction_proof;
    __ESBMC_assert(stage++ == 4 && replies->status[3] == Status::success &&
                       same_matrix(input, replies->transform.rotation) &&
                       geographic_frame_proof::same(allowance, owner->m_geographic_precision.rotation),
                   "Geographic construction narrows only rotation with the caller's rotation allowance");
    if (replies->status[4] == Status::success)
    {
        output = replies->converted;
    }
    return replies->status[4];
}
} // namespace formal_eskf::runtime

void check_session_geographic_construction(session_proof::Session & session,
                                           geographic_construction_proof::Vector input,
                                           geographic_frame_proof::Ned external, unsigned selected,
                                           geographic_construction_proof::Replies outcomes)
{
    using namespace geographic_construction_proof;
    __ESBMC_assume(selected < 4);
    owner = &session;
    position = &input;
    replies = &outcomes;
    stage = 0;
    local = nullptr;
    working = selected == 0   ? &external
              : selected == 2 ? &session.m_navigation_frame.m_reference
                              : &session.m_navigation_frame.m_working;
    auto const before = *working;
    auto const navigation = session.m_navigation_frame;
    auto const original = input;
    Result expected;
    unsigned calls = 0;
    Status status = Status::success;
    for (unsigned i = 0; i < 5 && status == Status::success; ++i)
    {
        status = outcomes.status[i];
        ++calls;
        if (status == Status::success)
        {
            if (i == 0)
            {
                expected.ecef = outcomes.ecef;
            }
            if (i == 1)
            {
                expected.point = outcomes.point;
            }
            if (i == 4)
            {
                expected.rotation = outcomes.converted;
            }
        }
    }
    expected.status = status;

    auto const actual = selected == 3 ? session.geographic_frame(input) : session.geographic_frame(input, *working);

    __ESBMC_assert(
        stage == calls && actual.status == expected.status && same_matrix(actual.ecef, expected.ecef) &&
            same_position(actual.point, expected.point) && same_matrix(actual.rotation, expected.rotation),
        "Geographic construction retains the first failure and only the successfully produced point and rotation");
    __ESBMC_assert(
        same_ned(*working, before) && same_frame(session.m_navigation_frame, navigation) &&
            same_matrix(input, original),
        "Geographic construction preserves external and borrowed working/reference frames and the local point");
}

void verify_session_geographic_construction(session_proof::Session session, geographic_construction_proof::Vector input,
                                            geographic_frame_proof::Ned external, unsigned selected,
                                            geographic_construction_proof::Replies outcomes)
{
    check_session_geographic_construction(session, input, external, selected, outcomes);
}

#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
