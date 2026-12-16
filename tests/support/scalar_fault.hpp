/*
 * formal-eskf is freely redistributable under the BSD 3-Clause License.
 * See the file "LICENSE" for information on usage and redistribution of this
 * file.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include <cstddef>
#include <limits>
#include <string_view>

#include "test_support.hpp"

namespace formal_eskf::test
{

// Observe a successful path first. Then make each scalar call on that path
// return NaN once, without substituting any estimator or checked-math logic.
template <typename Backend> struct ScalarFault : Backend
{
    using Math = typename Backend::scalar_math_type;
    using Scalar = typename Backend::value_type;

    struct scalar_math_type : Math
    {
        static Scalar sqrt(Scalar x) { return observe(Math::sqrt(x)); }

        static Scalar sin(Scalar x) { return observe(Math::sin(x)); }

        static Scalar cos(Scalar x) { return observe(Math::cos(x)); }

        static Scalar atan2(Scalar y, Scalar x) { return observe(Math::atan2(y, x)); }
    };

    template <typename Trial> static std::size_t check(Context & test, std::string_view profile, Trial trial)
    {
        calls = 0U;
        trial(false);
        auto const total = calls;
        test.expect(total > 0U, profile, "control reaches the scalar provider");
        for (std::size_t index = 1U; index <= total; ++index)
        {
            calls = 0U;
            fail_at = index;
            trial(true);
            test.expect(fail_at == 0U, profile, "requested scalar fault was consumed");
            fail_at = 0U;
        }
        return total;
    }

private:
    static inline std::size_t calls{};
    static inline std::size_t fail_at{};

    static Scalar observe(Scalar value)
    {
        if (++calls == fail_at)
        {
            fail_at = 0U;
            return std::numeric_limits<Scalar>::quiet_NaN();
        }
        return value;
    }
};

} /* end namespace formal_eskf::test */
