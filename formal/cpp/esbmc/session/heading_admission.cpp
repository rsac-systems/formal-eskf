// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"
#include "frame_relation.hpp"

#ifndef FORMAL_ESKF_PROOF_HEADING_ADMISSION
#define FORMAL_ESKF_PROOF_HEADING_ADMISSION 0
#endif

namespace heading_admission_proof
{
using namespace session_proof;
using Vector = Session::vector3_type;
Session const * owner;
Vector variance;
unsigned variance_calls;
} // namespace heading_admission_proof

namespace formal_eskf::runtime
{
template <> session_proof::Session::vector3_type session_proof::Session::rotation_variance_n() const
{
    using namespace heading_admission_proof;
    __ESBMC_assert(this == owner && variance_calls++ < 2,
                   "Heading admission reads the same original projected variance without changing state");
    return variance;
}
} // namespace formal_eskf::runtime

void check_session_heading_admission(session_proof::Session & session, heading_admission_proof::Vector variance)
{
    using namespace heading_admission_proof;
    static_assert(FORMAL_ESKF_PROOF_HEADING_ADMISSION >= 0 && FORMAL_ESKF_PROOF_HEADING_ADMISSION < 3);
    owner = &session;
    heading_admission_proof::variance = variance;
    variance_calls = 0;
    auto const before = session.m_state;
    auto const covariance = session.m_covariance;
    auto const continuity = session.m_continuity;
    auto const time = session.m_time_us;
    auto const covariance_time = session.m_covariance_time_us;
    auto const fault = session.m_fault;
    auto const & magnetic = session.m_magnetic;
    auto const & lifecycle = magnetic.lifecycle.state();
    auto const latest = lifecycle.last_fuse_time_us > lifecycle.last_reset_time_us ? lifecycle.last_fuse_time_us
                                                                                   : lifecycle.last_reset_time_us;
    bool const recent =
        latest != 0 && latest <= time && time - latest <= session.m_settings.magnetic.maximum_heading_age_us;
    bool const physical_support = lifecycle.active && session.m_heading_aligned &&
                                  magnetic.observation.field.accepted &&
                                  (!magnetic.horizontal_aiding || magnetic.heading.state().consistent);
    bool const uncertainty = variance(2) < session.m_settings.magnetic.maximum_heading_variance;
    bool const external = session.m_external_heading && !continuity.state().heading && uncertainty;
    // R-INS-CONTINUITY forbids a covariance-only reduction from restoring a
    // real heading reference. This is an acceptance property, not an assumption
    // about what the current implementation returns.
    bool const magnetic_valid = physical_support && recent && !continuity.state().heading && uncertainty;
    bool const reference =
        session.m_magnetic_model.heading_source() != Session::magnetic_model_type::HeadingSource::magnetic_north &&
        session.m_heading_reference_id == session.m_magnetic_model.reference_id() &&
        session.m_observations.magnetic_generation() == magnetic.generation &&
        session.m_observations.magnetic_source().device_id == magnetic.source.device_id;
    bool const expected = FORMAL_ESKF_PROOF_HEADING_ADMISSION == 0 ? external
                          : FORMAL_ESKF_PROOF_HEADING_ADMISSION == 1
                              ? magnetic_valid
                              : session.m_tilt_alignment.aligned() && (external || (magnetic_valid && reference));
    bool actual;
    if constexpr (FORMAL_ESKF_PROOF_HEADING_ADMISSION == 0)
    {
        actual = session.external_heading_valid();
    }
    else if constexpr (FORMAL_ESKF_PROOF_HEADING_ADMISSION == 1)
    {
        actual = session.magnetic_heading_valid();
    }
    else
    {
        actual = session.navigation_heading_valid();
    }

    __ESBMC_assert(
        actual == expected,
        "Heading admission requires genuine qualified reference and uncertainty without numerical regularization");
    __ESBMC_assert(!continuity.state().heading || !actual,
                   "Numerical heading intervention never qualifies a heading reference for navigation attachment");
    __ESBMC_assert(frame_relation::same_state(session.m_state, before) &&
                       frame_relation::same_matrix(session.m_covariance, covariance) &&
                       frame_relation::same_continuity(session.m_continuity, continuity) && session.m_time_us == time &&
                       session.m_covariance_time_us == covariance_time && session.m_fault == fault,
                   "Heading admission is observational and preserves covariance and intervention provenance");
}

void verify_session_heading_admission(session_proof::Session session, heading_admission_proof::Vector variance)
{
    check_session_heading_admission(session, variance);
}

#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
