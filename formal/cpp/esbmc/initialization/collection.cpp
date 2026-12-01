// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"

namespace startup_proof
{
struct Products
{
    Vector old_force, new_force, old_rate, new_rate, force, rate;
};
} // namespace startup_proof

namespace
{
using namespace startup_proof;
using Vector3 = startup_proof::Vector;
Products products;
Vector force_argument, rate_argument;
Vector const * previous_force;
Vector const * previous_rate;
Vector const * measured_force;
Vector const * measured_rate;
Scalar force_result, rate_result, alpha, beta;
unsigned norm_calls, force_scales, rate_scales, force_additions, rate_additions;

bool equal_vector(Vector const & a, Vector const & b)
{
    bool equal = true;
    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        equal = same(a(axis), b(axis)) && equal;
    }
    return equal;
}

bool shared_force() { return previous_force == measured_force && same(alpha, Scalar{1} - alpha); }

bool shared_rate() { return previous_rate == measured_rate && same(beta, Scalar{1} - beta); }
} // namespace

// Each primitive return remains arbitrary. The actual fixed-array operations
// are independent producer obligations. Do not impose a C++ operand-evaluation
// order on the two scaling calls within a sum.
namespace formal_eskf::linalg
{
template <> Vector3 Vector3::operator*(Scalar weight) const
{
    if (this == previous_force || this == measured_force)
    {
        ++force_scales;
        bool const old = this == previous_force && (this != measured_force || same(weight, Scalar{1} - alpha));
        __ESBMC_assert(same(weight, old ? Scalar{1} - alpha : alpha),
                       "Force scaling uses the matching old/current integration-period weight");
        if (old)
        {
            return products.old_force;
        }
        return products.new_force;
    }
    __ESBMC_assert(this == previous_rate || this == measured_rate,
                   "Startup scaling receives the corresponding force or angular-rate vector");
    ++rate_scales;
    bool const old = this == previous_rate && (this != measured_rate || same(weight, Scalar{1} - beta));
    __ESBMC_assert(same(weight, old ? Scalar{1} - beta : beta),
                   "Angular scaling uses its independent integration-period weight");
    if (old)
    {
        return products.old_rate;
    }
    return products.new_rate;
}

template <> Vector3 Vector3::operator+(Vector3 const & other) const
{
    if (force_additions == 0)
    {
        __ESBMC_assert(
            force_scales == 2 && rate_scales == 0 && equal_vector(*this, products.old_force) &&
                (shared_force() ? equal_vector(other, products.old_force) : equal_vector(other, products.new_force)),
            "Force filtering sums the old-force contribution and current-force contribution");
        ++force_additions;
        return products.force;
    }
    __ESBMC_assert(
        rate_additions++ == 0 && force_scales == 2 && rate_scales == 2 && equal_vector(*this, products.old_rate) &&
            (shared_rate() ? equal_vector(other, products.old_rate) : equal_vector(other, products.new_rate)),
        "Angular filtering follows force filtering with the independent angular-period contributions");
    return products.rate;
}

template <> Scalar norm<Backend, 3>(Vector3 const & input)
{
    __ESBMC_assert(norm_calls < 2, "Startup requests only force and rate norms");
    if (norm_calls++ == 0)
    {
        force_argument = input;
        return force_result;
    }
    rate_argument = input;
    return rate_result;
}
} // namespace formal_eskf::linalg

void verify_startup_collection(Startup owner, Imu external, Scalar angular_dt, Scalar force_dt, Scalar force,
                               Scalar rate, Products arithmetic)
{
    Snapshot saved;
    capture(owner, saved);
    auto const external_saved = external;
    auto const & input = FORMAL_ESKF_PROOF_ALIAS ? owner.filtered() : external;
    auto const & p = saved.m_parameters;
    bool const admitted = owner.valid() && contract_proof::finite_vector(input.specific_force_b) &&
                          contract_proof::finite_vector(input.angular_rate_b) && std::isfinite(angular_dt) &&
                          std::isfinite(force_dt) && angular_dt >= p.minimum_interval && force_dt >= p.minimum_interval;
    bool const denominators = !saved.m_collected || (std::isfinite(p.filter_time_constant + angular_dt) &&
                                                     std::isfinite(p.filter_time_constant + force_dt));
    bool const filtering = admitted && denominators && saved.m_collected;
    Imu expected = input;
    if (filtering)
    {
        alpha = force_dt / (p.filter_time_constant + force_dt);
        beta = angular_dt / (p.filter_time_constant + angular_dt);
        expected.specific_force_b = arithmetic.force;
        expected.angular_rate_b = arithmetic.rate;
    }

    previous_force = &owner.m_filtered.specific_force_b;
    previous_rate = &owner.m_filtered.angular_rate_b;
    measured_force = &input.specific_force_b;
    measured_rate = &input.angular_rate_b;
    products = arithmetic;
    force_result = force;
    rate_result = rate;
    norm_calls = force_scales = rate_scales = force_additions = rate_additions = 0;
    bool const result = owner.update(input, angular_dt, force_dt);
    bool const stored = admitted && denominators && contract_proof::finite_vector(expected.specific_force_b) &&
                        contract_proof::finite_vector(expected.angular_rate_b) && std::isfinite(force) &&
                        std::isfinite(rate);
    bool const ready = stored && force >= p.minimum_force_ratio * p.gravity &&
                       force <= p.maximum_force_ratio * p.gravity && rate <= p.maximum_angular_rate;

    __ESBMC_assert(result == ready && owner.ready() == ready,
                   "Startup readiness uses both inclusive force bounds and rate limit");
    __ESBMC_assert(norm_calls == (admitted && denominators ? 2U : 0U) && force_scales == (filtering ? 2U : 0U) &&
                       rate_scales == (filtering ? 2U : 0U) && force_additions == static_cast<unsigned>(filtering) &&
                       rate_additions == static_cast<unsigned>(filtering),
                   "Input/denominator rejection precedes arithmetic; first collection bypasses interpolation");
    if (norm_calls != 0)
    {
        __ESBMC_assert(equal_vector(force_argument, expected.specific_force_b) &&
                           equal_vector(rate_argument, expected.angular_rate_b),
                       "Norms receive the complete candidate filter outputs");
    }

    __ESBMC_assert(owner.m_collected == (stored || saved.m_collected),
                   "A finite candidate advances collection; rejection retains its prior flag");
    if (stored)
    {
        __ESBMC_assert(same_imu(owner.filtered(), expected), "Valid motion publishes the complete filter candidate");
    }
    else
    {
        __ESBMC_assert(same_imu(owner.filtered(), saved.m_filtered),
                       "Invalid input/arithmetic retains the previous filter");
    }
    __ESBMC_assert(same_parameters(owner.parameters(), saved.parameters()) && same_imu(external, external_saved),
                   "Collection preserves settings and the separate input");
}
