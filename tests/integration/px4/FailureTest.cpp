// SPDX-License-Identifier: BSD-3-Clause
#include "ModuleTest.hpp"

#include <array>
#include <bit>
#include <limits>

namespace formal_eskf::testing
{
namespace
{
template <typename Matrix> bool same_bits(Matrix const & a, Matrix const & b)
{
    using Bits = std::array<std::byte, sizeof(typename Matrix::value_type)>;
    for (std::size_t row = 0; row < Matrix::row_count; ++row)
    {
        for (std::size_t col = 0; col < Matrix::column_count; ++col)
        {
            if (std::bit_cast<Bits>(a(row, col)) != std::bit_cast<Bits>(b(row, col)))
            {
                return false;
            }
        }
    }
    return true;
}
} // namespace

void failure_input(FailureInput kind, bool mature)
{
    ImuFixture input;
    auto & session = input.filter.m_session;
    if (mature)
    {
        for (unsigned tick = 0; tick < 500; ++tick)
        {
            input.step();
        }
    }
    auto const state = session.state();
    auto const covariance = session.covariance();
    auto const fusion = session.fusion_time_us();
    auto const current = session.output_predictor().current().time_us;
    auto const completed = session.output_predictor().fusion_time_us();
    auto const predictions = session.statistics().predictions;
    auto const errors = session.statistics().errors;
    auto const attempts = session.m_prediction_attempts;
    expect(session.initialized() && !session.fault() && (mature ? predictions > 0 : predictions == 0),
           "fault begins at the declared seeded or mature production phase");

    auto const valid = input.imu;
    switch (kind)
    {
    case FailureInput::nonfinite:
        input.imu.delta_velocity[0] = std::numeric_limits<float>::infinity();
        break;
    case FailureInput::period:
        input.imu.delta_velocity_dt = 0;
        break;
    case FailureInput::duplicate:
        input.imu.timestamp_sample -= formal_eskf::px4::profile::input_period_us;
        break;
    }
    input.step();
    expect(session.fault() && session.m_failure_operation == runtime::InsOperation::input &&
               !succeeded(session.failure_status()) && session.statistics().errors == errors + 1 &&
               session.fusion_time_us() == fusion && session.output_predictor().current().time_us == current &&
               session.output_predictor().fusion_time_us() == completed &&
               session.imu_history().latest_time_us() == current && session.statistics().predictions == predictions &&
               session.m_prediction_attempts == attempts,
           "invalid ingress latches exactly one input failure without admitting or propagating either horizon");

    auto const failure = session.failure_status();
    input.imu = valid;
    for (unsigned tick = 0; tick < 20; ++tick)
    {
        input.step();
        input.filter.publish_status(clock_us);
        expect(session.fault() && session.failure_status() == failure &&
                   session.m_failure_operation == runtime::InsOperation::input &&
                   session.statistics().errors == errors + 1 && session.statistics().predictions == predictions &&
                   !session.output_validity(clock_us).healthy && same_bits(session.covariance(), covariance) &&
                   same_bits(session.state().p_n, state.p_n) && same_bits(session.state().v_n, state.v_n) &&
                   same_bits(session.state().b_a, state.b_a) && same_bits(session.state().b_g, state.b_g) &&
                   same_bits(session.state().q_nb.coefficients(), state.q_nb.coefficients()),
               "later valid samples and reports neither clear/recount the fault nor alter committed state/P");
    }
}
} // namespace formal_eskf::testing
