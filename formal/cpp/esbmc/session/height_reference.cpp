// SPDX-License-Identifier: BSD-3-Clause

#include "height_frame.hpp"

namespace height_reference_proof
{
using session_proof::Height;
using session_proof::Status;
static_assert(std::is_same_v<Height::altitude_type, double> && std::is_same_v<Height::value_type, double>);

Status transported(double old_height, double new_height, double old_bias, double & result)
{
    if (!std::isfinite(old_height) || !std::isfinite(new_height) || !std::isfinite(old_bias))
    {
        return Status::non_finite_input;
    }
    double const shift = new_height - old_height;
    double const candidate = old_bias - shift;
    if (!std::isfinite(candidate))
    {
        return Status::non_finite_result;
    }
    result = candidate;
    return Status::success;
}

void check(Height & owner, double origin, double old_height, double new_height)
{
    auto const before = owner;
    auto expected = owner;
    bool const admitted = before.m_started != 0 && std::isfinite(origin) &&
                          origin > before.m_parameters.minimum_altitude_m &&
                          origin < before.m_parameters.maximum_altitude_m;
    Status status = admitted ? Status::success : Status::domain_error;
    for (unsigned source = 0; source < 2; ++source)
    {
        if (status == Status::success && before.m_sessions[source].sample_time != 0)
        {
            status = transported(old_height, new_height, before.m_sessions[source].bias.value,
                                 expected.m_sessions[source].bias.value);
        }
    }
    if (status == Status::success)
    {
        double shift{};
        status = transported(old_height, new_height, 0., shift);
    }
    if (status == Status::success)
    {
        expected.m_origin_altitude = origin;
    }
    else
    {
        expected = before;
    }

    auto const actual = owner.change_reference(origin, old_height, new_height);

    __ESBMC_assert(actual == status,
                   "Height reference preserves admission, source order and final empty-source validation");
    __ESBMC_assert(session_proof::same_height(owner, expected),
                   "Height reference transports only initialized offsets and origin, or preserves the complete owner");
}
} // namespace height_reference_proof

void verify_coordinate_height_reference(session_proof::Height owner, double origin, double old_height,
                                        double new_height)
{
    height_reference_proof::check(owner, origin, old_height, new_height);
}

#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
