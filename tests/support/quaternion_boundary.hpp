/*
 * formal-eskf is freely redistributable under the BSD 3-Clause License.
 * See the file "LICENSE" for information on usage and redistribution of this
 * file.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include <cmath>
#include <string_view>

#include <formal_eskf/so3/unit_quaternion.hpp>
#include "test_support.hpp"

namespace formal_eskf::test
{

// A legal rounded prior. With zero rotation its coefficients are also
// the final normalization candidate, independent of the attitude map.
template <typename Linalg>
auto rounded_unit_norm(Context & test, std::string_view profile, so3::UnitQuaternion<Linalg> & q)
{
    using value_type = typename Linalg::value_type;
    auto const status = so3::UnitQuaternion<Linalg>::from_coefficients(value_type{1}, value_type{1}, value_type{0},
                                                                       value_type{0}, value_type{1}, q);
    auto const norm = std::sqrt(q.q0() * q.q0() + q.q1() * q.q1());
    test.expect(status == Status::success && norm < value_type{1}, profile,
                "rounded unit prior has a representable norm below one");
    return norm;
}

} /* end namespace formal_eskf::test */
