/*
 * formal-eskf is freely redistributable under the BSD 3-Clause License.
 * See the file "LICENSE" for information on usage and redistribution of this
 * file.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include <cmath>
#include <cstddef>
#include <limits>

#include <formal_eskf/linalg/matrix.hpp>

namespace formal_eskf::test
{

enum class MagneticFailure
{
    joseph,
    injection,
    reset,
};

// Identity attitude, PSD prior and SPD observation noise. The yaw correction
// is unchanged by the Down-axis projection. These are arithmetic stress cases.
template <typename Linalg, std::size_t Size> struct MagneticBoundary
{
    using T = typename Linalg::value_type;
    using Noise = linalg::Matrix<Linalg, 3U, 3U>;
    using Covariance = linalg::Matrix<Linalg, Size, Size>;

    Covariance P = Covariance::identity();
    Noise V = Noise::identity();
    linalg::Vector<Linalg, 3U> reference{};
    linalg::Vector<Linalg, 3U> sample{};

    explicit MagneticBoundary(MagneticFailure stage)
    {
        static_assert(Size == 3U || Size == 15U);
        constexpr std::size_t x = Size == 3U ? 0U : 6U;
        constexpr auto y = x + 1U;
        constexpr auto z = x + 2U;
        T const large = stage == MagneticFailure::injection ? T{1} : T{0.75} * std::numeric_limits<T>::max();
        P(x, x) = large;
        P(x, y) = large;
        P(y, x) = large;
        P(y, y) = large;

        if (stage == MagneticFailure::joseph)
        {
            // The x/y block annihilates [-1, 1]. S stays finite and the yaw
            // gain is [2/5, -2/5, -16/5]. A P overflows before cancellation.
            reference(0U) = T{1};
            reference(1U) = T{1};
            sample = reference;
            V(0U, 2U) = T{1} / T{16};
            V(2U, 0U) = V(0U, 2U);
            V(1U, 2U) = -T{1} / T{16};
            V(2U, 1U) = V(1U, 2U);
            V(2U, 2U) = T{1} / T{64};
            return;
        }

        // K_zy = -scale/2. A 3*scale rotation overflows its squared norm.
        // A pi/2 rotation is finite, but concentrates the large x/y block
        // beyond the scalar range in either covariance reset.
        T const scale = std::ldexp(T{1}, std::numeric_limits<T>::max_exponent / 2 - 1);
        P(z, z) = scale * scale;
        V(2U, 2U) = T{256};
        reference(0U) = T{1} / scale;
        sample = reference;
        sample(1U) = stage == MagneticFailure::injection ? -T{6} : -std::acos(-T{1}) / scale;
    }
};

} /* end namespace formal_eskf::test */
