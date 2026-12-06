// SPDX-License-Identifier: BSD-3-Clause

#include "geographic_frame.hpp"
#include "reset_report_support.hpp"

#ifndef FORMAL_ESKF_PROOF_FRAME_PUBLICATION
#define FORMAL_ESKF_PROOF_FRAME_PUBLICATION 0
#endif

namespace frame_publication_proof
{
using namespace geographic_frame_proof;
using Vector = Session::vector3_type;
using Matrix = Session::matrix3_type;
using Body = Session::BodyOutput;
Session const * owner;
Body body;
Matrix axes;

struct Variances
{
    Vector position, velocity, attitude;
};

Variances variances;
unsigned calls, axes_calls, selected;
} // namespace frame_publication_proof

namespace formal_eskf::runtime
{
template <>
session_proof::Session::BodyOutput
session_proof::Session::body_output(vector3_type const & position, vector3_type const & velocity,
                                    quaternion_type const & attitude, vector3_type const & angular_rate) const
{
    using namespace frame_publication_proof;
    auto const & output = m_output.current();
    __ESBMC_assert(this == owner && calls++ == 0 && &position == &output.p_n && &velocity == &output.v_n &&
                       &attitude == &output.q_nb && same_matrix(angular_rate, m_output.angular_rate_b()),
                   "Body publication uses the current output estimate and angular rate, never the delayed main state");
    return body;
}

template <> session_proof::Session::matrix3_type session_proof::Session::delayed_output_axes() const
{
    using namespace frame_publication_proof;
    __ESBMC_assert(this == owner && axes_calls++ == 0 && calls == 0,
                   "Covariance publication computes its delayed axes once before projecting blocks");
    return axes;
}

template <>
session_proof::Session::vector3_type session_proof::Session::navigation_variance(std::size_t start,
                                                                                 matrix3_type const & rotation) const
{
    using namespace frame_publication_proof;
    __ESBMC_assert(this == owner && axes_calls == 1 && calls < 3 && same_matrix(rotation, axes) &&
                       start == (FORMAL_ESKF_PROOF_FRAME_PUBLICATION == 2 ? selected : 3 * calls),
                   "Covariance publication projects position, velocity and attitude through one delayed frame");
    unsigned const index = calls++;
    return index == 0 ? variances.position : index == 1 ? variances.velocity : variances.attitude;
}
} // namespace formal_eskf::runtime

void check_session_frame_publication(session_proof::Session & session, frame_publication_proof::Body body_reply,
                                     frame_publication_proof::Matrix frame, frame_publication_proof::Variances diagonal,
                                     unsigned block)
{
    using namespace frame_publication_proof;
    static_assert(FORMAL_ESKF_PROOF_FRAME_PUBLICATION >= 0 && FORMAL_ESKF_PROOF_FRAME_PUBLICATION <= 2);
    __ESBMC_assume(block <= 12);
    owner = &session;
    body = body_reply;
    axes = frame;
    variances = diagonal;
    selected = block;
    calls = axes_calls = 0;
    auto const state = session.m_state;
    auto const covariance = session.m_covariance;
    if constexpr (FORMAL_ESKF_PROOF_FRAME_PUBLICATION == 0)
    {
        auto expected = body_reply;
        expected.epoch = {session.m_session_id, session.m_seed_time_us, session.m_frame_epoch, session.m_origin.time_us,
                          session.m_output.current().time_us};
        expected.binding = body_reply.geographic_available ? Body::Binding::geographic_projection
                           : session.m_initialized && !session.m_navigation_frame.m_working.m_initialized
                               ? Body::Binding::local_cartesian
                               : Body::Binding::unavailable;
        auto const actual = session.body_output();
        __ESBMC_assert(
            reset_report_proof::same_body(actual, expected) && calls == 1 && axes_calls == 0,
            "Body publication stamps current sample provenance and representation without rewriting its result");
    }
    else if constexpr (FORMAL_ESKF_PROOF_FRAME_PUBLICATION == 1)
    {
        bool const ready = session.m_initialized && session.m_covariance_time_us != 0;
        auto const actual = session.navigation_variances();
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            __ESBMC_assert(ready ? geographic_frame_proof::same(actual.position(axis), diagonal.position(axis))
                                 : std::isnan(actual.position(axis)),
                           "Covariance publication returns each delayed position variance or an unavailable value");
            __ESBMC_assert(ready ? geographic_frame_proof::same(actual.velocity(axis), diagonal.velocity(axis))
                                 : std::isnan(actual.velocity(axis)),
                           "Covariance publication returns each delayed velocity variance or an unavailable value");
            __ESBMC_assert(ready ? geographic_frame_proof::same(actual.attitude(axis), diagonal.attitude(axis))
                                 : std::isnan(actual.attitude(axis)),
                           "Covariance publication returns each delayed attitude variance or an unavailable value");
        }
        auto const & epoch = actual.epoch;
        __ESBMC_assert(epoch.session_id == session.m_session_id && epoch.seed_time_us == session.m_seed_time_us &&
                           epoch.frame_epoch == session.m_frame_epoch &&
                           epoch.reference_time_us == session.m_origin.time_us &&
                           epoch.sample_time_us == session.m_covariance_time_us && calls == (ready ? 3U : 0U) &&
                           axes_calls == unsigned(ready),
                       "Covariance publication retains delayed covariance provenance even before availability");
    }
    else
    {

        auto const actual = session.navigation_variance(block);
        __ESBMC_assert(same_matrix(actual, diagonal.position) && calls == 1 && axes_calls == 1,
                       "Single covariance lookup forwards its selected block with delayed output axes");
    }
    __ESBMC_assert(frame_relation::same_state(session.m_state, state) &&
                       frame_relation::same_matrix(session.m_covariance, covariance),
                   "Output publication preserves the delayed estimate and complete covariance");
}

void verify_session_frame_publication(session_proof::Session session, frame_publication_proof::Body body_reply,
                                      frame_publication_proof::Matrix frame,
                                      frame_publication_proof::Variances diagonal, unsigned block)
{
    check_session_frame_publication(session, body_reply, frame, diagonal, block);
}

#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
