// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"

using namespace startup_proof;

// No finite-domain premise: NaNs, infinities, signed zeros and product overflow
// are part of the configuration validation domain.
void verify_startup_configuration(Startup owner)
{
    Snapshot saved;
    capture(owner, saved);
    auto const & p = owner.parameters();
    Scalar const positive[] = {p.gravity,
                               p.minimum_force_ratio,
                               p.maximum_force_ratio,
                               p.maximum_angular_rate,
                               p.filter_time_constant,
                               p.minimum_interval,
                               p.minimum_quaternion_norm,
                               p.tilt_variance,
                               p.accelerometer_bias_variance,
                               p.gyroscope_bias_variance,
                               p.position_variance[0],
                               p.position_variance[1],
                               p.position_variance[2],
                               p.velocity_variance[0],
                               p.velocity_variance[1],
                               p.velocity_variance[2],
                               p.gravity * p.minimum_force_ratio};
    bool admissible = p.minimum_force_ratio <= Scalar{1} && p.maximum_force_ratio >= Scalar{1} &&
                      p.minimum_quaternion_norm <= Scalar{1} && std::isfinite(p.gravity * p.maximum_force_ratio);
    for (Scalar value : positive)
    {
        admissible = std::isfinite(value) && value > Scalar{0} && admissible;
    }

    bool const result = owner.valid();
    __ESBMC_assert(result == admissible, "Startup configuration accepts exactly the declared finite positive domain");
    __ESBMC_assert(&owner.parameters() == &owner.m_parameters && &owner.filtered() == &owner.m_filtered &&
                       owner.ready() == owner.m_ready,
                   "Startup views borrow the actual parameters/filter and expose seed readiness");
    same_owner(owner, saved);
}

void verify_startup_reset(Startup owner)
{
    Snapshot saved;
    capture(owner, saved);
    owner.reset();

    __ESBMC_assert(!owner.m_ready && !owner.m_collected, "Reset clears collection and readiness independently");
    __ESBMC_assert(same_parameters(owner.parameters(), saved.m_parameters),
                   "Reset preserves the complete frozen configuration");
    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        __ESBMC_assert(same(owner.filtered().specific_force_b(axis), Scalar{0}) &&
                           same(owner.filtered().angular_rate_b(axis), Scalar{0}),
                       "Reset clears every filtered coefficient to positive zero");
    }
}

void verify_startup_constructor(Parameters parameters)
{
    Startup const owner{parameters};
    __ESBMC_assert(same_parameters(owner.parameters(), parameters), "Construction copies every setting unchanged");
    __ESBMC_assert(!owner.m_collected && !owner.ready(), "Construction cannot expose a seed before admitted input");
    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        __ESBMC_assert(same(owner.filtered().specific_force_b(axis), Scalar{0}) &&
                           same(owner.filtered().angular_rate_b(axis), Scalar{0}),
                       "Construction initializes the full filter to positive zero");
    }
}
