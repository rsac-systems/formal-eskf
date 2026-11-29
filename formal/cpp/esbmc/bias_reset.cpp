// SPDX-License-Identifier: BSD-3-Clause
#include "covariance_oracle.hpp"
#include <formal_eskf/eskf/bias_reset.hpp>

namespace bias_reset_proof
{
using contract_proof::Linalg;
using contract_proof::same;
using contract_proof::same_vector;
using contract_proof::Scalar;
using formal_eskf::Status;
using State = formal_eskf::configuration::Ins::NominalState<Linalg>;
using Covariance = formal_eskf::linalg::Matrix<Linalg, 15, 15>;
using Reset = formal_eskf::BiasReset<Linalg>;

bool selected(std::size_t index, Reset const & reset)
{
    return (index >= 9 && index < 12 && reset.accelerometer) || (index >= 12 && reset.gyroscope);
}
} // namespace bias_reset_proof

void verify_bias_reset(bias_reset_proof::State state, bias_reset_proof::Covariance covariance,
                       bias_reset_proof::Reset reset)
{
    using namespace bias_reset_proof;
    auto const before = state;
    Scalar old_covariance[225], new_covariance[225];
    covariance_oracle::flatten(covariance, old_covariance);

    bool finite = true, nonnegative = true;
    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        finite = finite && (!reset.accelerometer || std::isfinite(reset.accelerometer_variance(axis))) &&
                 (!reset.gyroscope || std::isfinite(reset.gyroscope_variance(axis)));
        nonnegative = nonnegative && (!reset.accelerometer || !(reset.accelerometer_variance(axis) < Scalar{0})) &&
                      (!reset.gyroscope || !(reset.gyroscope_variance(axis) < Scalar{0}));
    }
    Status const expected = !finite ? Status::non_finite_input : !nonnegative ? Status::domain_error : Status::success;
    auto const result = formal_eskf::reset_biases(state, covariance, reset);
    __ESBMC_assert(result == expected, "bias reset: selected variance admission and failure precedence");

    bool const success = expected == Status::success;
    __ESBMC_assert(same_vector(state.p_n, before.p_n) && same_vector(state.v_n, before.v_n) &&
                       same_vector(state.q_nb.coefficients(), before.q_nb.coefficients()),
                   "bias reset: position, velocity and quaternion are unchanged");
    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        __ESBMC_assert(same(state.b_a(axis), success && reset.accelerometer ? Scalar{0} : before.b_a(axis)) &&
                           same(state.b_g(axis), success && reset.gyroscope ? Scalar{0} : before.b_g(axis)),
                       "bias reset: selected biases zeroed; all others preserved");
    }

    covariance_oracle::flatten(covariance, new_covariance);
    for (std::size_t row = 0; row < 15; ++row)
    {
        for (std::size_t column = 0; column < 15; ++column)
        {
            Scalar expected_cell = old_covariance[row * 15 + column];
            if (success && (selected(row, reset) || selected(column, reset)))
            {
                expected_cell = Scalar{0};
                if (row == column)
                {
                    expected_cell =
                        row < 12 ? reset.accelerometer_variance(row - 9) : reset.gyroscope_variance(row - 12);
                }
            }
            __ESBMC_assert(same(new_covariance[row * 15 + column], expected_cell),
                           "bias reset: complete covariance restriction, diagonal insertion and failure frame");
        }
    }
}

int main() { return 0; }
