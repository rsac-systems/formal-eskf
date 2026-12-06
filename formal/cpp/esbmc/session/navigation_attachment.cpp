// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_STARTUP_ARRAY
#include "startup_array.hpp"
#endif
#include "geographic_frame.hpp"
#include "frame_relation.hpp"

namespace navigation_attachment_proof
{
using namespace geographic_frame_proof;
using Vector = Frame::vector_type;
using Matrix = Ned::matrix_type;
using Quaternion = Session::quaternion_type;
using Transform = Frame::transform_type;
using Precision = formal_eskf::runtime::GeographicPrecision;

struct Results
{
    Ned frame;
    Matrix axes;
    Quaternion rotation;
    State state;
    Covariance covariance;
    Transform geographic, reference;
    Status origin_status, directions_status, rotation_status, rebase_status, transform_status, conversion_status;
};

Frame * owner;
Frame const * prior;
Position const * origin;
State const * state;
Covariance const * covariance;
Vector const * anchor;
Precision const * precision;
Results const * replies;
double minimum;
unsigned origins, directions, rotations, rebases, transforms, conversions;

void retained_publication()
{
    __ESBMC_assert(same_ned(owner->m_working, prior->m_working) && same_ned(owner->m_reference, prior->m_reference) &&
                       same_matrix(owner->m_to_reference.rotation, prior->m_to_reference.rotation) &&
                       same_matrix(owner->m_to_reference.translation, prior->m_to_reference.translation) &&
                       owner->m_generation == prior->m_generation && !owner->m_prepared,
                   "Navigation attachment retains live frames and cancels previous preparation before producers");
}

Vector offset(Matrix const & axes)
{
    Vector value;
    for (unsigned i = 0; i < 3; ++i)
    {
        double sum = 0.;
        for (unsigned j = 0; j < 3; ++j)
        {
            sum += axes(i, j) * (*anchor)(j);
        }
        value(i) = -sum;
    }
    return value;
}
} // namespace navigation_attachment_proof

namespace formal_eskf::geodesy
{
template <> Status LocalNed<session_proof::Backend>::set_origin(GeodeticPosition const & point)
{
    using namespace navigation_attachment_proof;
    retained_publication();
    __ESBMC_assert(origins++ == 0 && this == &owner->m_candidate.frame && &point == origin,
                   "Navigation attachment establishes the requested candidate origin without an old ECEF anchor");
    if (replies->origin_status == Status::success)
    {
        *this = replies->frame;
    }
    return replies->origin_status;
}

template <>
Status LocalNed<session_proof::Backend>::transform_to(LocalNed const & target,
                                                      NedTransform<session_proof::Backend> & output) const
{
    using namespace navigation_attachment_proof;
    retained_publication();
    __ESBMC_assert(transforms++ == 0 && rebases == 1 && replies->rebase_status == Status::success &&
                       prior->m_reference.m_initialized && this == &owner->m_candidate.frame &&
                       &target == &owner->m_reference,
                   "Navigation attachment retains the prior fixed reference when directions already exist");
    if (replies->transform_status == Status::success)
    {
        output = replies->geographic;
    }
    return replies->transform_status;
}
} // namespace formal_eskf::geodesy

namespace formal_eskf::runtime
{
template <>
Status NavigationFrame<session_proof::Backend>::directions_to(frame_type const & target,
                                                              linalg::Matrix<session_proof::Backend, 3, 3> & output,
                                                              GeographicPrecision const & settings) const
{
    using namespace navigation_attachment_proof;
    retained_publication();
    __ESBMC_assert(directions++ == 0 && origins == 1 && replies->origin_status == Status::success && this == owner &&
                       &target == &m_candidate.frame && &output == &owner->m_candidate.transform.rotation &&
                       &settings == precision && prior->m_reference.m_initialized,
                   "Navigation attachment transports known axes only after establishing the candidate frame");
    if (replies->directions_status == Status::success)
    {
        output = replies->axes;
    }
    return replies->directions_status;
}

template <>
Status frame_rotation<session_proof::Backend>(navigation_attachment_proof::Matrix const & input,
                                              navigation_attachment_proof::Quaternion & output)
{
    using namespace navigation_attachment_proof;
    retained_publication();
    __ESBMC_assert(rotations++ == 0 && directions == 1 && replies->directions_status == Status::success &&
                       &input == &owner->m_candidate.transform.rotation && &output == &owner->m_candidate.rotation &&
                       same_matrix(input, replies->axes),
                   "Navigation attachment validates the transported rotation before numerical rebasing");
    if (replies->rotation_status == Status::success)
    {
        output = replies->rotation;
    }
    return replies->rotation_status;
}

template <>
Status rebase_origin<session_proof::Backend>(session_proof::State const & input, session_proof::Covariance const & P,
                                             geodesy::NedTransform<session_proof::Backend> const & transform,
                                             double norm, session_proof::State & output_state,
                                             session_proof::Covariance & output_covariance)
{
    using namespace navigation_attachment_proof;
    retained_publication();
    auto const axes = prior->m_reference.m_initialized ? replies->axes : Matrix::identity();
    __ESBMC_assert(rebases++ == 0 && origins == 1 && &input == state && &P == covariance &&
                       &transform == &owner->m_candidate.transform && &output_state == &owner->m_candidate.state &&
                       &output_covariance == &owner->m_candidate.covariance &&
                       geographic_frame_proof::same(norm, minimum) && same_matrix(transform.rotation, axes) &&
                       same_matrix(transform.translation, offset(axes)),
                   "Navigation attachment rebases borrowed state with minus rotated local anchor and exact axes");
    // Arbitrary scratch writes also cover weaker producer failure contracts.
    output_state = replies->state;
    output_covariance = replies->covariance;
    return replies->rebase_status;
}

template <>
Status convert_transform<session_proof::Backend, session_proof::Backend>(
    geodesy::NedTransform<session_proof::Backend> const & input, GeographicPrecision const & settings,
    geodesy::NedTransform<session_proof::Backend> & output)
{
    using namespace navigation_attachment_proof;
    retained_publication();
    __ESBMC_assert(conversions++ == 0 && transforms == 1 && replies->transform_status == Status::success &&
                       &settings == precision && &output == &owner->m_next_reference &&
                       same_matrix(input.rotation, replies->geographic.rotation) &&
                       same_matrix(input.translation, replies->geographic.translation),
                   "Navigation attachment converts the candidate-to-fixed transform before preparation succeeds");
    if (replies->conversion_status == Status::success)
    {
        output = replies->reference;
    }
    return replies->conversion_status;
}
} // namespace formal_eskf::runtime

void verify_navigation_attachment(geographic_frame_proof::Frame object, geographic_frame_proof::Position point,
                                  session_proof::State input, session_proof::Covariance P,
                                  navigation_attachment_proof::Vector local_anchor, double norm,
                                  formal_eskf::runtime::GeographicPrecision settings,
                                  navigation_attachment_proof::Results results)
{
    using namespace navigation_attachment_proof;
    auto const old = object;
    auto expected = object;
    auto const old_input = input;
    auto const old_P = P;
    auto const old_anchor = local_anchor;
    owner = &object;
    prior = &old;
    origin = &point;
    state = &input;
    covariance = &P;
    anchor = &local_anchor;
    precision = &settings;
    replies = &results;
    minimum = norm;
    origins = directions = rotations = rebases = transforms = conversions = 0;
    unsigned stage = 0;
    expected.m_prepared = false;
    auto status = Status::domain_error;
    bool const axes = old.m_reference.m_initialized;
    if (!old.m_working.m_initialized)
    {
        stage = 1;
        status = results.origin_status;
        if (status == Status::success)
        {
            expected.m_candidate.frame = results.frame;
            expected.m_candidate.transform = {};
            expected.m_candidate.rotation = {};
            if (axes)
            {
                stage = 2;
                status = results.directions_status;
                if (status == Status::success)
                {
                    expected.m_candidate.transform.rotation = results.axes;
                    stage = 3;
                    status = results.rotation_status;
                    if (status == Status::success)
                    {
                        expected.m_candidate.rotation = results.rotation;
                    }
                }
            }
            if (status == Status::success)
            {
                stage = 4;
                expected.m_candidate.transform.translation = offset(expected.m_candidate.transform.rotation);
                expected.m_candidate.state = results.state;
                expected.m_candidate.covariance = results.covariance;
                expected.m_next_reference = {};
                status = results.rebase_status;
                if (status == Status::success && axes)
                {
                    stage = 5;
                    status = results.transform_status;
                    if (status == Status::success)
                    {
                        stage = 6;
                        status = results.conversion_status;
                        if (status == Status::success)
                        {
                            expected.m_next_reference = results.reference;
                        }
                    }
                }
                expected.m_prepared = status == Status::success;
            }
        }
    }
    auto const actual = object.prepare_attachment(point, input, P, local_anchor, norm, settings);
    __ESBMC_assert(actual == status && origins == unsigned(stage >= 1) && directions == unsigned(axes && stage >= 2) &&
                       rotations == unsigned(axes && stage >= 3) && rebases == unsigned(stage >= 4) &&
                       transforms == unsigned(stage >= 5) && conversions == unsigned(stage >= 6),
                   "Navigation attachment stops at the first failure and never invents old geographic coordinates");
    __ESBMC_assert(same_frame(object, expected) && frame_relation::same_state(input, old_input) &&
                       same_matrix(P, old_P) && same_matrix(local_anchor, old_anchor),
                   "Navigation attachment permits failed scratch changes but preserves every live and borrowed owner");
}

#if !FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
