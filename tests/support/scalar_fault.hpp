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
        counter = {};
        trial(false);
        auto const total = counter.calls;
        test.expect(total != 0U, profile, "control reaches the scalar provider");
        for (std::size_t index = 0U; index != total; ++index)
        {
            counter = {0U, index + 1U};
            trial(true);
            test.expect(counter.fail_at == 0U, profile, "requested scalar fault was consumed");
        }
        counter = {};
        return total;
    }

private:
    struct Counter
    {
        std::size_t calls{};
        std::size_t fail_at{};
    };

    static inline Counter counter{};

    static Scalar observe(Scalar value)
    {
        if (++counter.calls == counter.fail_at)
        {
            counter.fail_at = 0U;
            return std::numeric_limits<Scalar>::quiet_NaN();
        }
        return value;
    }
};

} /* end namespace formal_eskf::test */
