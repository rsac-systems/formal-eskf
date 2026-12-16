// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include <cmath>

namespace ins_test
{
// Compare to a pure rotation about Down. Projection onto the orthogonal quaternion
// components retains small errors near zero and treats q and -q identically.
template <typename Quaternion> double rotation_error(Quaternion const & q, double angle)
{
    double const c = std::cos(angle / 2);
    double const s = std::sin(angle / 2);
    double const parallel = c * q.q0() + s * q.q3();
    double const normal = std::hypot(double(q.q1()), double(q.q2()), c * q.q3() - s * q.q0());
    return 2 * std::atan2(normal, std::abs(parallel));
}
} // namespace ins_test
