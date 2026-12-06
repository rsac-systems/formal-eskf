// SPDX-License-Identifier: BSD-3-Clause

#include "geographic_frame.hpp"
#include "frame_relation.hpp"

namespace origin_candidate_proof
{
using namespace geographic_frame_proof;
using Candidate = Frame::candidate_type;
using Vector = Session::vector3_type;
using Quaternion = Session::quaternion_type;
using Matrix = Session::matrix3_type;
using Transform = Frame::transform_type;
using Precision = formal_eskf::runtime::GeographicPrecision;

struct Replies
{
    Vector ecef;
    Position point;
    Candidate candidate;
    Transform geographic;
    std::array<Status, 7> status;
};

Candidate * owner;
Ned const * working;
State const * state;
Covariance const * covariance;
Precision const * precision;
Replies const * replies;
double minimum;
unsigned stage;

bool same_candidate(Candidate const & a, Candidate const & b)
{
    return same_ned(a.frame, b.frame) && same_matrix(a.transform.rotation, b.transform.rotation) &&
           same_matrix(a.transform.translation, b.transform.translation) &&
           same_matrix(a.rotation.coefficients(), b.rotation.coefficients()) &&
           frame_relation::same_state(a.state, b.state) && same_matrix(a.covariance, b.covariance);
}

void expect_stage(unsigned expected)
{
    __ESBMC_assert(stage == expected && (expected == 0 || replies->status[expected - 1] == Status::success),
                   "Origin candidate stops at the first failed producer and visits each next stage once");
    ++stage;
}
} // namespace origin_candidate_proof

namespace formal_eskf::geodesy
{
template <> Status LocalNed<session_proof::Backend>::ned_to_ecef(vector_type const & input, vector_type & output) const
{
    using namespace origin_candidate_proof;
    expect_stage(0);
    __ESBMC_assert(this == working && same_matrix(input, state->p_n),
                   "Origin candidate converts the complete original Cartesian position in the working frame");
    if (replies->status[0] == Status::success)
    {
        output = replies->ecef;
    }
    return replies->status[0];
}

template <>
Status ecef_to_geodetic<session_proof::Backend>(origin_candidate_proof::Vector const & input, GeodeticPosition & output)
{
    using namespace origin_candidate_proof;
    expect_stage(1);
    __ESBMC_assert(same_matrix(input, replies->ecef),
                   "Origin candidate inverts the successful ECEF point without changing its height datum");
    if (replies->status[1] == Status::success)
    {
        output = replies->point;
    }
    return replies->status[1];
}

template <> Status LocalNed<session_proof::Backend>::set_origin(GeodeticPosition const & point)
{
    using namespace origin_candidate_proof;
    expect_stage(2);
    __ESBMC_assert(this == &owner->frame && this != working && same_position(point, replies->point),
                   "Origin candidate constructs its own new tangent frame from the successful geographic point");
    if (replies->status[2] == Status::success)
    {
        *this = replies->candidate.frame;
    }
    return replies->status[2];
}

template <>
Status LocalNed<session_proof::Backend>::transform_to(LocalNed const & destination,
                                                      NedTransform<session_proof::Backend> & output) const
{
    using namespace origin_candidate_proof;
    expect_stage(3);
    __ESBMC_assert(this == working && &destination == &owner->frame && same_ned(destination, replies->candidate.frame),
                   "Origin candidate requests the old-working to new-working transform in that order");
    if (replies->status[3] == Status::success)
    {
        output = replies->geographic;
    }
    return replies->status[3];
}
} // namespace formal_eskf::geodesy

namespace formal_eskf::runtime
{
template <>
Status
convert_transform<session_proof::Backend, session_proof::Backend>(origin_candidate_proof::Transform const & input,
                                                                  GeographicPrecision const & settings,
                                                                  origin_candidate_proof::Transform & output)
{
    using namespace origin_candidate_proof;
    expect_stage(4);
    __ESBMC_assert(&settings == precision && &output == &owner->transform &&
                       same_matrix(input.rotation, replies->geographic.rotation) &&
                       same_matrix(input.translation, replies->geographic.translation),
                   "Origin candidate forwards both transform components and the original precision contract");
    if (replies->status[4] == Status::success)
    {
        output = replies->candidate.transform;
    }
    return replies->status[4];
}

template <>
Status rebase_origin<session_proof::Backend>(session_proof::State const & input, session_proof::Covariance const & P,
                                             origin_candidate_proof::Transform const & transform, double norm,
                                             session_proof::State & result, session_proof::Covariance & result_P)
{
    using namespace origin_candidate_proof;
    expect_stage(5);
    __ESBMC_assert(&input == state && &P == covariance && &transform == &owner->transform && &result == &owner->state &&
                       &result_P == &owner->covariance && geographic_frame_proof::same(norm, minimum) &&
                       same_matrix(transform.rotation, replies->candidate.transform.rotation) &&
                       same_matrix(transform.translation, replies->candidate.transform.translation),
                   "Origin candidate transforms the borrowed main state and full covariance only into owned scratch");
    if (replies->status[5] == Status::success)
    {
        result = replies->candidate.state;
        result_P = replies->candidate.covariance;
    }
    return replies->status[5];
}

template <>
Status frame_rotation<session_proof::Backend>(origin_candidate_proof::Matrix const & input,
                                              origin_candidate_proof::Quaternion & output)
{
    using namespace origin_candidate_proof;
    expect_stage(6);
    __ESBMC_assert(&input == &owner->transform.rotation && &output == &owner->rotation &&
                       same_matrix(input, replies->candidate.transform.rotation),
                   "Origin candidate derives the final quaternion from the same admitted transform");
    if (replies->status[6] == Status::success)
    {
        output = replies->candidate.rotation;
    }
    return replies->status[6];
}
} // namespace formal_eskf::runtime

void check_origin_candidate(origin_candidate_proof::Candidate & value, geographic_frame_proof::Ned frame,
                            session_proof::State input, session_proof::Covariance P, double norm,
                            origin_candidate_proof::Precision settings, origin_candidate_proof::Replies outcomes)
{
    using namespace origin_candidate_proof;
    auto expected = value;
    auto const old_frame = frame;
    auto const old_state = input;
    auto const old_P = P;
    auto const old_settings = settings;
    owner = &value;
    working = &frame;
    state = &input;
    covariance = &P;
    precision = &settings;
    minimum = norm;
    replies = &outcomes;
    stage = 0;
    unsigned calls = 0;
    Status expected_status = Status::success;
    for (unsigned index = 0; index < 7 && expected_status == Status::success; ++index)
    {
        expected_status = outcomes.status[index];
        ++calls;
        if (expected_status != Status::success)
        {
            continue;
        }
        if (index == 2)
        {
            expected.frame = outcomes.candidate.frame;
        }
        else if (index == 4)
        {
            expected.transform = outcomes.candidate.transform;
        }
        else if (index == 5)
        {
            expected.state = outcomes.candidate.state;
            expected.covariance = outcomes.candidate.covariance;
        }
        else if (index == 6)
        {
            expected.rotation = outcomes.candidate.rotation;
        }
    }

    auto const actual = value.prepare(frame, input, P, norm, settings);

    __ESBMC_assert(actual == expected_status && stage == calls && same_candidate(value, expected),
                   "Origin candidate retains earlier successful scratch stages and propagates the first failure");
    __ESBMC_assert(same_ned(frame, old_frame) && frame_relation::same_state(input, old_state) &&
                       same_matrix(P, old_P) &&
                       geographic_frame_proof::same(settings.rotation, old_settings.rotation) &&
                       geographic_frame_proof::same(settings.position_m, old_settings.position_m),
                   "Origin candidate never publishes into borrowed frame, state, covariance or precision inputs");
}

void verify_origin_candidate(origin_candidate_proof::Candidate value, geographic_frame_proof::Ned frame,
                             session_proof::State input, session_proof::Covariance P, double norm,
                             origin_candidate_proof::Precision settings, origin_candidate_proof::Replies outcomes)
{
    check_origin_candidate(value, frame, input, P, norm, settings, outcomes);
}

#if !FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
