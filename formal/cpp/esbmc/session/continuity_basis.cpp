// SPDX-License-Identifier: BSD-3-Clause

#include "geographic_frame.hpp"

namespace basis_proof
{
using namespace session_proof;
Session const * owner;
Session::FrameAdmission reply;
unsigned queries;
} // namespace basis_proof

namespace formal_eskf::runtime
{
template <>
session_proof::Session::FrameAdmission session_proof::Session::frame_admission(vector3_type const & position,
                                                                               vector3_type const & velocity,
                                                                               std::uint64_t time) const
{
    using namespace basis_proof;
    __ESBMC_assert(this == owner && !queries && &position == &m_state.p_n && &velocity == &m_state.v_n &&
                       time == m_output.m_current.time_us,
                   "Check the delayed position and velocity at the current output epoch");
    ++queries;
    return reply;
}
} // namespace formal_eskf::runtime

namespace basis_proof
{
void check(Session const & session, Session::FrameAdmission const & response)
{
    auto const before = session.m_navigation_frame;
    auto const position = session.m_state.p_n;
    auto const velocity = session.m_state.v_n;
    auto const epoch = session.m_output.m_current.time_us;
    bool const initialized = before.m_working.m_initialized;
    bool const use = initialized && response.within_domain && response.within_frame;
    owner = &session;
    reply = response;
    queries = 0;
    auto const basis = session.continuity_basis();
    __ESBMC_assert(queries == unsigned(initialized), "An absent frame bypasses admission");
    for (unsigned r = 0; r < 3; ++r)
    {
        for (unsigned c = 0; c < 3; ++c)
        {
            auto const expected = use ? response.frame.rotation(r, c) : double(r == c);
            __ESBMC_assert(geographic_frame_proof::same(basis(r, c), expected),
                           "Only a usable delayed frame supplies the continuity rotation; otherwise return identity");
        }
    }
    __ESBMC_assert(geographic_frame_proof::same_frame(session.m_navigation_frame, before) &&
                       geographic_frame_proof::same_matrix(session.m_state.p_n, position) &&
                       geographic_frame_proof::same_matrix(session.m_state.v_n, velocity) &&
                       session.m_output.m_current.time_us == epoch,
                   "Basis selection preserves frame, delayed inputs and output epoch");
    owner = nullptr;
}
} // namespace basis_proof

void verify_session_continuity_basis(session_proof::Session session, session_proof::Session::FrameAdmission response)
{
    basis_proof::check(session, response);
}
