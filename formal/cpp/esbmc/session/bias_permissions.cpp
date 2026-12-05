// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"
#include "frame_relation.hpp"

namespace bias_permission_proof
{
using namespace session_proof;
using Capabilities = formal_eskf::runtime::InsCapabilities;
using Matrix = Session::matrix3_type;
using Quaternion = Session::quaternion_type;

Session const * owner;
Capabilities supplied;
Matrix rotation;
unsigned capability_calls, rotation_calls;
} // namespace bias_permission_proof

namespace formal_eskf::runtime
{
template <> InsCapabilities session_proof::Session::capabilities(std::uint64_t now) const
{
    using namespace bias_permission_proof;
    __ESBMC_assert(this == owner && capability_calls++ == 0 && rotation_calls == 0 &&
                       now == owner->m_output.current().time_us,
                   "Bias permission restriction queries current output capabilities once before rotation");
    return supplied;
}
} // namespace formal_eskf::runtime

namespace formal_eskf::so3
{
template <>
bias_permission_proof::Matrix to_rotation_matrix<session_proof::Backend>(bias_permission_proof::Quaternion const & q)
{
    using namespace bias_permission_proof;
    __ESBMC_assert(&q == &owner->m_state.q_nb && rotation_calls++ == 0 && capability_calls == 1,
                   "Bias permission restriction uses the original attitude after capability selection");
    return rotation;
}
} // namespace formal_eskf::so3

void check_session_bias_permissions(session_proof::Session & session, bias_permission_proof::Capabilities capabilities,
                                    bias_permission_proof::Matrix rotation)
{
    using namespace bias_permission_proof;
    owner = &session;
    supplied = capabilities;
    bias_permission_proof::rotation = rotation;
    capability_calls = rotation_calls = 0;
    auto const before = session.m_bias_learning_result;
    auto const state = session.m_state;
    auto const time = session.m_time_us;
    auto const covariance_time = session.m_covariance_time_us;
    auto const fault = session.m_fault;
    bool const unchanged = fault || (session.m_imu_context.land.known && session.m_imu_context.land.at_rest);
    unsigned const horizontal_aids =
        unsigned(capabilities.horizontal_position.aided) + unsigned(capabilities.horizontal_velocity.aided);
    unsigned const vertical_aids =
        unsigned(capabilities.vertical_position.aided) + unsigned(capabilities.vertical_velocity.aided);
    double const threshold = session.m_continuity.parameters().bias_direction_cosine;

    session.restrict_bias_learning();

    __ESBMC_assert(capability_calls == unsigned(!unchanged) && rotation_calls == unsigned(!unchanged),
                   "Fault and known rest preserve permissions without consulting capabilities or attitude");
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        bool keep = unchanged;
        if (!unchanged && vertical_aids != 0)
        {
            keep = horizontal_aids != 0 || std::abs(rotation(2, axis)) > threshold;
        }
        auto const & result = session.m_bias_learning_result.bias_update;
        __ESBMC_assert(result.accelerometer[axis] == (before.bias_update.accelerometer[axis] && keep) &&
                           result.gyroscope[axis] == before.bias_update.gyroscope[axis],
                       "Restriction can only clear acceleration permissions; gyro permissions are retained");
    }
    auto const & result = session.m_bias_learning_result;
    __ESBMC_assert(result.status == before.status && result.high_dynamics == before.high_dynamics &&
                       frame_relation::same(result.specific_force_peak, before.specific_force_peak) &&
                       frame_relation::same(result.angular_rate_peak, before.angular_rate_peak) &&
                       startup_proof::same_state(session.m_state, state) && session.m_fault == fault &&
                       session.m_time_us == time && session.m_covariance_time_us == covariance_time,
                   "Permission restriction preserves estimates, diagnostics, faults and estimator epochs");
}

void verify_session_bias_permissions(session_proof::Session session, bias_permission_proof::Capabilities capabilities,
                                     bias_permission_proof::Matrix rotation)
{
    check_session_bias_permissions(session, capabilities, rotation);
}

#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
