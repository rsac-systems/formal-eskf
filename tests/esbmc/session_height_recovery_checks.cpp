// SPDX-License-Identifier: BSD-3-Clause

#define main height_recovery_unused_main
#include "../../formal/cpp/esbmc/session/height_recovery.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Geographic recovery witness: feasible premises"); }

float nondet_float() { std::abort(); }

enum class Scenario
{
    success,
    height_failure,
    prediction_failure,
    frame_failure,
    velocity_failure,
    velocity_aided,
    nonreference,
    recent,
    unhealthy,
    zero_velocity_disabled
};

int main()
{
    using namespace height_recovery_proof;
    for (auto scenario :
         {Scenario::success, Scenario::height_failure, Scenario::prediction_failure, Scenario::frame_failure,
          Scenario::velocity_failure, Scenario::velocity_aided, Scenario::nonreference, Scenario::recent,
          Scenario::unhealthy, Scenario::zero_velocity_disabled})
    {
        Manager owner{height_proof::parameters()};
        owner.m_started = owner.m_tick = owner.m_last_height_progress = 1;
        owner.m_parameters.zero_velocity_on_barometer_reset = true;
        owner.m_origin_altitude = Scalar{100};
        owner.m_barometer_lpf = Scalar{90};
        owner.m_reference = selected;
        for (auto & aid : owner.m_sessions)
        {
            aid.active = true;
            aid.progress_time = aid.sample_time = aid.data_time = 1;
            aid.bias.value = Scalar{2};
        }
        State state;
        state.p_n(2) = Scalar{3};
        state.v_n(2) = Scalar{4};
        Covariance P = Covariance::identity();
        Sample sample;
        sample.time_us = 100;
        sample.altitude = Scalar{95};
        Result result;
        result.velocity_delta = Scalar{11};
        result.velocity_delta_n(0) = Scalar{12};
        Replies replies;
        replies.owner = owner;
        replies.owner.m_barometer_lpf = Scalar{91};
        replies.owner.m_parameters.zero_velocity_on_barometer_reset = scenario != Scenario::zero_velocity_disabled;
        replies.position = state;
        replies.position.p_n(2) = Scalar{5};
        replies.velocity = replies.position;
        replies.velocity.v_n(2) = Scalar{6};
        replies.position_P = P;
        replies.velocity_P = P * Scalar{2};
        replies.altitude = Scalar{95};
        replies.result = result;
        replies.prediction = replies.frame = replies.velocity_status = Status::success;
        replies.delta(2) = Scalar{7};
        if (scenario == Scenario::height_failure)
            replies.result.status = Status::non_finite_result;
        if (scenario == Scenario::prediction_failure)
            replies.prediction = Status::domain_error;
        if (scenario == Scenario::frame_failure)
            replies.frame = Status::out_of_range;
        if (scenario == Scenario::velocity_failure)
            replies.velocity_status = Status::non_finite_result;
        if (scenario == Scenario::nonreference)
            owner.m_reference = selected == Source::barometer ? Source::gnss : Source::barometer;
        std::uint64_t const now = scenario == Scenario::recent || scenario == Scenario::unhealthy ? 100 : 6000000;
        Acceleration acceleration;
        if (scenario == Scenario::unhealthy)
            acceleration.times.update_time_us = 99;
        Frame frame;
        Datum datum;
        verify_session_geographic_height_recovery(owner, state, P, now, sample, Scalar{2}, result, acceleration,
                                                  scenario == Scenario::velocity_aided, frame, datum, Scalar{100},
                                                  replies);
    }
    return 0;
}
