// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"

using namespace startup_proof;
using Vector4 = formal_eskf::linalg::Vector<Backend, 4>;

void verify_startup_normalization(Vector4 input, Scalar minimum, Scalar root, Quaternion output)
{
    Scalar coefficients[4];
    covariance_oracle::flatten(input, coefficients);
    auto const previous = output.coefficients();
    bool finite = true;
    Scalar squared{};
    for (unsigned i = 0; i < 4; ++i)
    {
        finite = finite && std::isfinite(coefficients[i]);
        squared += coefficients[i] * coefficients[i];
    }
    Math::sqrt = {root, Scalar{0}, Scalar{0}, Scalar{0}, 0};

    Status expected = Status::success;
    Scalar candidate[4]{};
    if (!std::isfinite(minimum))
    {
        expected = Status::non_finite_input;
    }
    else if (!(minimum > Scalar{0}))
    {
        expected = Status::domain_error;
    }
    else if (!finite)
    {
        expected = Status::non_finite_input;
    }
    else if (!std::isfinite(root))
    {
        expected = Status::non_finite_result;
    }
    else if (root < minimum)
    {
        expected = Status::invalid_quaternion_norm;
    }
    else
    {
        for (unsigned i = 0; i < 4; ++i)
        {
            candidate[i] = coefficients[i] / root;
            if (!std::isfinite(candidate[i]))
            {
                expected = Status::non_finite_result;
            }
        }
    }

    auto const result = Quaternion::from_coefficients(input, minimum, output);
    __ESBMC_assert(result == expected, "Startup quaternion producer preserves validation and divisor failure order");
    bool const rooted = finite && std::isfinite(minimum) && minimum > Scalar{0};
    __ESBMC_assert(Math::sqrt.calls == static_cast<unsigned>(rooted),
                   "Startup quaternion normalization requests a root only after admissible input");
    if (rooted)
    {
        __ESBMC_assert(same(Math::sqrt.argument0, squared), "Normalization sends the complete ordered squared norm");
    }
    auto const actual = output.coefficients();
    for (unsigned i = 0; i < 4; ++i)
    {
        __ESBMC_assert(same(actual(i), expected == Status::success ? candidate[i] : previous(i)),
                       "Startup quaternion normalization publishes all coefficients or preserves the complete output");
        __ESBMC_assert(same(input(i), coefficients[i]), "Startup normalization preserves its input");
    }
}
