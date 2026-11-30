// SPDX-License-Identifier: BSD-3-Clause

#include "height_transaction_support.hpp"

namespace height_preparation_proof
{
using namespace height_transaction_proof;
using Prediction = Manager::prediction_type;
using Observation = formal_eskf::runtime::FrameObservation<Backend, 1>;

void check_prediction(Prediction const & a, Prediction const & b)
{
    __ESBMC_assert(same(a.altitude, b.altitude), "Height prediction: altitude frame");
    check_matrix(a.H, b.H);
}
} // namespace height_preparation_proof

void verify_height_prediction(height_proof::Manager manager, step_correction_proof::State state,
                              height_preparation_proof::Prediction output)
{
    using namespace height_preparation_proof;
    auto const before = manager;
    auto const prior_state = state;
    auto const prior_output = output;
    Scalar const height = manager.m_origin_altitude - state.p_n(2);
    bool const inputs = std::isfinite(manager.m_origin_altitude) && std::isfinite(state.p_n(0)) &&
                        std::isfinite(state.p_n(1)) && std::isfinite(state.p_n(2));
    auto const expected = !inputs                  ? Status::non_finite_input
                          : !std::isfinite(height) ? Status::non_finite_result
                                                   : Status::success;
    auto const status = manager.height_prediction(state, nullptr, output);
    __ESBMC_assert(status == expected, "Height prediction: flat input and arithmetic failure precedence");
    if (status == Status::success)
    {
        __ESBMC_assert(same(output.altitude, height) && std::isfinite(output.altitude),
                       "Height prediction: exact finite origin-minus-Down altitude");
        for (std::size_t column = 0; column < 15; ++column)
        {
            __ESBMC_assert(same(output.H(0, column), column == 2 ? Scalar{1} : Scalar{0}),
                           "Height prediction: complete flat Down row");
        }
    }
    else
    {
        check_prediction(output, prior_output);
    }
    check_manager(manager, before);
    check_state(state, prior_state);
}

void verify_height_observation(height_preparation_proof::Prediction prediction, height_proof::Scalar measurement,
                               height_proof::Scalar offset, double allowance,
                               height_preparation_proof::Observation output)
{
    using namespace height_preparation_proof;
    auto const before = prediction;
    auto const prior_output = output;
    bool inputs = std::isfinite(prediction.altitude) && std::isfinite(measurement) && std::isfinite(offset);
    for (std::size_t column = 0; column < 15; ++column)
    {
        inputs = inputs && std::isfinite(prediction.H(0, column));
    }
    Scalar const residual = prediction.altitude - (measurement - offset);
    auto const expected = !inputs                     ? Status::non_finite_input
                          : !std::isfinite(residual)  ? Status::non_finite_result
                          : !std::isfinite(allowance) ? Status::non_finite_input
                          : allowance < 0             ? Status::domain_error
                                                      : Status::success;
    auto const status =
        formal_eskf::runtime::prepare_height_observation(prediction, measurement, offset, output, allowance);
    __ESBMC_assert(status == expected, "Height preparation: exact input, residual and allowance failure precedence");
    if (status == Status::success)
    {
        __ESBMC_assert(same(output.innovation(0), residual) && std::isfinite(output.innovation(0)),
                       "Height preparation: finite prior-offset residual with no second rounding");
        check_matrix(output.H, prediction.H);
    }
    else
    {
        check_matrix(output.H, prior_output.H);
        check_matrix(output.innovation, prior_output.innovation);
    }
    check_prediction(prediction, before);
}

int main() { return 0; }
