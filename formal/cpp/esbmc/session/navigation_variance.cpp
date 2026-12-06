// SPDX-License-Identifier: BSD-3-Clause

#include "geographic_frame.hpp"
#include "frame_relation.hpp"

#ifndef FORMAL_ESKF_PROOF_VARIANCE_BLOCK
#define FORMAL_ESKF_PROOF_VARIANCE_BLOCK -1
#endif

#ifndef FORMAL_ESKF_PROOF_VARIANCE_FRAME
#define FORMAL_ESKF_PROOF_VARIANCE_FRAME 0
#endif

namespace navigation_variance_proof
{
using namespace geographic_frame_proof;
using Matrix = Session::matrix3_type;
using Vector = Session::vector3_type;
Session const * owner;
Matrix rotation_result, covariance_result, expected_axes;
unsigned start, rotations, sandwiches;
} // namespace navigation_variance_proof

namespace formal_eskf::so3
{
template <>
navigation_variance_proof::Matrix
to_rotation_matrix<session_proof::Backend>(UnitQuaternion<session_proof::Backend> const & input)
{
    using namespace navigation_variance_proof;
    __ESBMC_assert(rotations++ == 0 && sandwiches == 0 && start == 6 && &input == &owner->m_state.q_nb,
                   "Navigation attitude variance changes the body tangent basis with the delayed main attitude");
    return rotation_result;
}
} // namespace formal_eskf::so3

namespace formal_eskf::linalg
{
template <>
Matrix<session_proof::Backend, 3, 3>
sandwich<session_proof::Backend, 3, 3>(Matrix<session_proof::Backend, 3, 3> const & axes,
                                       Matrix<session_proof::Backend, 3, 3> const & covariance)
{
    using namespace navigation_variance_proof;
    __ESBMC_assert(sandwiches++ == 0 && rotations == unsigned(start == 6) && same_matrix(axes, expected_axes),
                   "Navigation variance uses the complete destination basis for its selected state block");
    for (unsigned row = 0; row < 3; ++row)
    {
        for (unsigned column = 0; column < 3; ++column)
        {
            __ESBMC_assert(
                geographic_frame_proof::same(covariance(row, column), owner->m_covariance(start + row, start + column)),
                "Navigation variance preserves every covariance cross term within the selected block");
        }
    }
    return covariance_result;
}
} // namespace formal_eskf::linalg

void check_session_navigation_variance(session_proof::Session & session, unsigned block,
                                       session_proof::Session::GeographicFrame frame,
                                       navigation_variance_proof::Matrix attitude,
                                       navigation_variance_proof::Matrix projected)
{
    using namespace navigation_variance_proof;
    // All complete 3x3 blocks are admitted; actual callers use 0, 3 or 6.
    __ESBMC_assume(block <= 12);
    owner = &session;
    start = block;
    rotation_result = attitude;
    covariance_result = projected;
    rotations = sandwiches = 0;
    expected_axes = frame.rotation;
    if (block == 6)
    {
        for (unsigned row = 0; row < 3; ++row)
        {
            for (unsigned column = 0; column < 3; ++column)
            {
                double value = 0.;
                for (unsigned k = 0; k < 3; ++k)
                {
                    value += frame.rotation(row, k) * attitude(k, column);
                }
                expected_axes(row, column) = value;
            }
        }
    }
    auto const covariance = session.m_covariance;
    auto const state = session.m_state;
    bool const available = !FORMAL_ESKF_PROOF_VARIANCE_FRAME || frame.status == Status::success;
    Vector result;
    if constexpr (FORMAL_ESKF_PROOF_VARIANCE_FRAME)
    {
        result = session.navigation_variance(block, frame);
    }
    else
    {
        result = session.navigation_variance(block, frame.rotation);
    }
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        __ESBMC_assert(available ? geographic_frame_proof::same(result(axis), projected(axis, axis))
                                 : std::isnan(result(axis)),
                       "Navigation variance returns all projected diagonals or three unavailable values");
    }
    __ESBMC_assert(rotations == unsigned(available && block == 6) && sandwiches == unsigned(available) &&
                       frame_relation::same_state(session.m_state, state) &&
                       frame_relation::same_matrix(session.m_covariance, covariance),
                   "Navigation variance never modifies the estimate or evaluates an unavailable frame");
}

void verify_session_navigation_variance(session_proof::Session session, unsigned block,
                                        session_proof::Session::GeographicFrame frame,
                                        navigation_variance_proof::Matrix attitude,
                                        navigation_variance_proof::Matrix projected)
{
    if constexpr (FORMAL_ESKF_PROOF_VARIANCE_BLOCK >= 0)
    {
        static_assert(FORMAL_ESKF_PROOF_VARIANCE_BLOCK <= 12);
        block = FORMAL_ESKF_PROOF_VARIANCE_BLOCK;
    }
    check_session_navigation_variance(session, block, frame, attitude, projected);
}

#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
