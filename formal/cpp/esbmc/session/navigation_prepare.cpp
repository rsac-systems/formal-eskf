// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_STARTUP_ARRAY
#include "startup_array.hpp"
#endif
#include "geographic_frame.hpp"
#include "frame_relation.hpp"

namespace navigation_prepare_proof
{
using namespace geographic_frame_proof;
using Candidate = Frame::candidate_type;
using Transform = Frame::transform_type;
using Precision = formal_eskf::runtime::GeographicPrecision;

struct Results
{
    Candidate candidate;
    Transform geographic, reference;
    Status candidate_status, transform_status, conversion_status;
};

Frame * owner;
Frame const * prior;
State const * state;
Covariance const * covariance;
Precision const * precision;
Results const * replies;
double minimum;
unsigned candidates, transforms, conversions;

void retained_publication()
{
    __ESBMC_assert(same_ned(owner->m_working, prior->m_working) && same_ned(owner->m_reference, prior->m_reference) &&
                       same_matrix(owner->m_to_reference.rotation, prior->m_to_reference.rotation) &&
                       same_matrix(owner->m_to_reference.translation, prior->m_to_reference.translation) &&
                       owner->m_generation == prior->m_generation && !owner->m_prepared,
                   "Navigation preparation retains every live frame and clears prior preparation before producers");
}
} // namespace navigation_prepare_proof

namespace formal_eskf::runtime
{
template <>
Status OriginRebaseCandidate<session_proof::Backend>::prepare(geodesy::LocalNed<session_proof::Backend> const & working,
                                                              state_type const & input, covariance_type const & P,
                                                              double norm, GeographicPrecision const & settings)
{
    using namespace navigation_prepare_proof;
    retained_publication();
    __ESBMC_assert(candidates++ == 0 && this == &owner->m_candidate && &working == &owner->m_working &&
                       &input == navigation_prepare_proof::state && &P == navigation_prepare_proof::covariance &&
                       &settings == precision && geographic_frame_proof::same(norm, minimum),
                   "Navigation preparation forwards borrowed state covariance and precision into owned scratch");
    // The candidate contract allows partial scratch changes on failure. Returning
    // arbitrary complete scratch overapproximates them without publishing it.
    *this = replies->candidate;
    return replies->candidate_status;
}

template <>
Status convert_transform<session_proof::Backend, session_proof::Backend>(
    geodesy::NedTransform<session_proof::Backend> const & input, GeographicPrecision const & settings,
    geodesy::NedTransform<session_proof::Backend> & output)
{
    using namespace navigation_prepare_proof;
    retained_publication();
    __ESBMC_assert(conversions++ == 0 && candidates == 1 && transforms == 1 &&
                       replies->candidate_status == Status::success && replies->transform_status == Status::success &&
                       &settings == precision && &output == &owner->m_next_reference &&
                       same_matrix(input.rotation, replies->geographic.rotation) &&
                       same_matrix(input.translation, replies->geographic.translation),
                   "Navigation preparation converts the successful candidate-to-fixed transform into scratch");
    if (replies->conversion_status == Status::success)
    {
        output = replies->reference;
    }
    return replies->conversion_status;
}
} // namespace formal_eskf::runtime

namespace formal_eskf::geodesy
{
template <>
Status LocalNed<session_proof::Backend>::transform_to(LocalNed const & destination,
                                                      NedTransform<session_proof::Backend> & output) const
{
    using namespace navigation_prepare_proof;
    retained_publication();
    __ESBMC_assert(transforms++ == 0 && candidates == 1 && conversions == 0 &&
                       replies->candidate_status == Status::success && this == &owner->m_candidate.frame &&
                       &destination == &owner->m_reference,
                   "Navigation preparation transforms from the prepared working frame to the fixed reference");
    if (replies->transform_status == Status::success)
    {
        output = replies->geographic;
    }
    return replies->transform_status;
}
} // namespace formal_eskf::geodesy

void verify_navigation_prepare(geographic_frame_proof::Frame object, session_proof::State input,
                               session_proof::Covariance P, double norm,
                               formal_eskf::runtime::GeographicPrecision settings,
                               navigation_prepare_proof::Results results)
{
    using namespace navigation_prepare_proof;
    auto const old = object;
    auto expected = old;
    auto const old_input = input;
    auto const old_P = P;
    owner = &object;
    prior = &old;
    state = &input;
    covariance = &P;
    precision = &settings;
    replies = &results;
    minimum = norm;
    candidates = transforms = conversions = 0;
    bool const exhausted = old.m_generation == std::numeric_limits<std::uint64_t>::max();
    Status result = Status::out_of_range;
    unsigned stages = 0;
    expected.m_prepared = false;
    if (!exhausted)
    {
        stages = 1;
        expected.m_candidate = results.candidate;
        result = results.candidate_status;
        if (result == Status::success)
        {
            ++stages;
            result = results.transform_status;
        }
        if (result == Status::success)
        {
            ++stages;
            result = results.conversion_status;
            if (result == Status::success)
            {
                expected.m_next_reference = results.reference;
                expected.m_prepared = true;
            }
        }
    }
    auto const actual = object.prepare(input, P, norm, settings);
    __ESBMC_assert(actual == result && candidates == unsigned(stages >= 1) && transforms == unsigned(stages >= 2) &&
                       conversions == unsigned(stages >= 3),
                   "Navigation preparation stops at exhaustion or the first producer failure");
    __ESBMC_assert(same_frame(object, expected) && frame_relation::same_state(input, old_input) &&
                       same_matrix(P, old_P),
                   "Navigation preparation retains live owners and all borrowed numerical fields on every path");
}

#if !FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
