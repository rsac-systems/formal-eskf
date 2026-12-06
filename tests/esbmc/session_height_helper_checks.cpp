// SPDX-License-Identifier: BSD-3-Clause

// Native witnesses qualify the current session instantiations. Symbolic entries
// retain arbitrary inputs; these examples are not the source proof domain.
#define main height_helper_unused_main
// The imported storage entry deliberately tests self assignment/move; this
// witness selects product operations, and production warnings remain enabled.
#if defined(__clang__) && defined(FORMAL_ESKF_TEST_HEIGHT_PRODUCT)
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wself-move"
#pragma clang diagnostic ignored "-Wself-assign-overloaded"
#endif
#include FORMAL_ESKF_TEST_HEIGHT_HELPER
#if defined(__clang__) && defined(FORMAL_ESKF_TEST_HEIGHT_PRODUCT)
#pragma clang diagnostic pop
#endif
#undef main

#include <cstdio>
#include <cstdlib>

void __ESBMC_assert(bool condition, char const * description)
{
    if (!condition)
    {
        std::fprintf(stderr, "%s\n", description);
        std::abort();
    }
}

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Height helper witness: premises are feasible"); }

float nondet_float() { std::abort(); }

int main()
{
#if defined(FORMAL_ESKF_TEST_HEIGHT_PRODUCT)
    using namespace linalg_proof;
    Matrix H;
    formal_eskf::linalg::Matrix<Backend, columns, FORMAL_ESKF_PROOF_OTHER_COLUMNS> P;
    for (std::size_t axis = 0; axis < columns; ++axis)
    {
        H(0, axis) = static_cast<Scalar>(axis + 1) / Scalar{8};
        for (std::size_t column = 0; column < FORMAL_ESKF_PROOF_OTHER_COLUMNS; ++column)
        {
            P(axis, column) = static_cast<Scalar>(axis + column + 1) / Scalar{16};
        }
    }
    verify_linalg_product(H, P);
#else
    using namespace height_proof;
    Manager owner{parameters()};
    owner.m_started = owner.m_tick = owner.m_last_height_progress = 1;
    owner.m_origin_altitude = Scalar{100};
    owner.m_barometer_samples = warmup_samples + 1;
    owner.m_barometer_lpf = Scalar{90};
    owner.m_reference = static_cast<Source>(FORMAL_ESKF_PROOF_HEIGHT_SOURCE);
    for (auto & aid : owner.m_sessions)
    {
        aid.active = true;
        aid.sample_time = aid.data_time = aid.progress_time = 1;
    }
    Sample sample;
    sample.time_us = 100;
    sample.device_id = 17;
    sample.altitude = Scalar{95};
    sample.variance = Scalar{2};
    sample.qualified = true;
    Result result;
    for (unsigned scenario = 0; scenario < 6; ++scenario)
    {
#if defined(FORMAL_ESKF_TEST_HEIGHT_ADMISSION)
        auto input = sample;
        if (scenario == 1)
            input.time_us = 0;
        if (scenario == 2)
            input.time_us = 101;
        if (scenario == 3)
            input.qualified = false;
        if (scenario == 4)
            input.generation = 3;
        if (scenario == 5)
            input.variance = std::numeric_limits<Scalar>::quiet_NaN();
        verify_height_stop(owner, static_cast<Reason>(scenario));
        verify_height_admission(owner, 100, input, result, scenario != 1);
        verify_height_initialization(owner, scenario == 1 ? 0 : 100, input.altitude);
        verify_height_configuration(owner);
        auto cold = owner;
        cold.m_started = 0;
        verify_height_configuration(cold);
        formal_eskf::runtime::GnssFusion::VerticalAccelerationTimes health{100, 1};
        verify_height_queries(owner, scenario == 2 ? 0 : 100, health);
#elif defined(FORMAL_ESKF_TEST_HEIGHT_FILTER)
        auto input = owner;
        input.m_barometer_samples = scenario % 3 == 0 ? 0 : scenario % 3 == 1 ? warmup_samples : warmup_samples + 1;
        input.m_sessions[0].fault = scenario >= 3;
        verify_height_filter(input, sample, Scalar{98}, result);
#elif defined(FORMAL_ESKF_TEST_HEIGHT_PREPARATION)
        step_correction_proof::State state;
        state.p_n(2) = Scalar{2};
        if (scenario == 1)
            state.p_n(0) = std::numeric_limits<Scalar>::infinity();
        Manager::prediction_type prediction;
        prediction.altitude = Scalar{98};
        prediction.H(0, 2) = Scalar{1};
        if (scenario == 2)
            prediction.H(0, 4) = std::numeric_limits<Scalar>::quiet_NaN();
        verify_height_prediction(owner, state, prediction);
        formal_eskf::runtime::FrameObservation<step_correction_proof::Backend, 1> observation;
        double const allowance = scenario == 3 ? -1 : scenario == 4 ? std::numeric_limits<double>::infinity() : 0;
        verify_height_observation(prediction, sample.altitude, scenario == 5 ? Scalar{-0.0} : Scalar{3}, allowance,
                                  observation);
#elif defined(FORMAL_ESKF_TEST_HEIGHT_RESET)
        using namespace height_transaction_proof;
        State state;
        state.p_n(2) = Scalar{2};
        Covariance P = Covariance::identity();
        ResetResult position{state, P, Scalar{3}, Status::success};
        ResetResult velocity{state, P, Scalar{4}, Status::success};
        position.state.p_n(2) = Scalar{5};
        velocity.state.v_n(2) = Scalar{6};
        if (scenario == 1)
            position.status = Status::non_finite_result;
        if (scenario == 2)
            velocity.status = Status::domain_error;
        if (scenario == 3)
            position.state.p_n(0) = std::numeric_limits<Scalar>::quiet_NaN();
        owner.m_parameters.zero_velocity_on_barometer_reset = scenario != 4;
        verify_height_reset(owner, state, P, 6000000, sample.altitude, sample.variance, result, position);
        verify_height_recovery(owner, state, P, 6000000, sample, sample.variance, result, position, velocity,
                               scenario == 5, Acceleration{});
#endif
    }
#endif
    return 0;
}
