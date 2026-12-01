// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"

void verify_session_mean_rates(session_proof::Input input)
{
    using session_proof::same;
    using session_proof::Scalar;
    auto const before = input;
    Scalar const angular_dt = static_cast<Scalar>(input.angular_period_us) * static_cast<Scalar>(1e-6);
    Scalar const force_dt = static_cast<Scalar>(input.acceleration_period_us) * static_cast<Scalar>(1e-6);
    auto const result = input.mean_rates();

    // Independent storage-field oracles retain the full IEEE input and integer
    // period domains, including zero periods. Admission belongs to the caller.
    __ESBMC_assert(same(input.angular_interval_s(), angular_dt) && same(input.acceleration_interval_s(), force_dt),
                   "Session IMU conversion retains separate rounded angular and force periods");
    __ESBMC_assert(session_proof::same_input(input, before), "Session mean-rate conversion preserves complete input");
    using Access = formal_eskf::linalg::detail::MatrixAccess;
    auto const & angle = Access::storage(input.delta_angle_b).values;
    auto const & velocity = Access::storage(input.delta_velocity_b).values;
    auto const & angular_rate = Access::storage(result.angular_rate_b).values;
    auto const & force = Access::storage(result.specific_force_b).values;
    __ESBMC_assert(same(angular_rate.head, angle.head / angular_dt) &&
                       same(angular_rate.tail.head, angle.tail.head / angular_dt) &&
                       same(angular_rate.tail.tail.head, angle.tail.tail.head / angular_dt),
                   "Session mean angular rates use each angle coefficient and the angular period");
    __ESBMC_assert(same(force.head, velocity.head / force_dt) && same(force.tail.head, velocity.tail.head / force_dt) &&
                       same(force.tail.tail.head, velocity.tail.tail.head / force_dt),
                   "Session mean force uses each velocity coefficient and the acceleration period");
}
