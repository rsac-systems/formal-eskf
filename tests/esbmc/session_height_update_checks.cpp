// SPDX-License-Identifier: BSD-3-Clause

#define main height_update_unused_main
#include "../../formal/cpp/esbmc/session/height_update.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible height update witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace height_update_proof;
    enum class Scenario
    {
        barometer_failure,
        gnss_failure,
        reference_reset_failure,
        reference_prediction_failure,
        invalid_receipt,
        missing_receipt,
        changed_generation,
        old_tick,
        nonfinite_position,
        negative_variance,
        nonfinite_bias,
        invalid_health
    };
    for (auto scenario : {Scenario::barometer_failure, Scenario::gnss_failure, Scenario::reference_reset_failure,
                          Scenario::reference_prediction_failure, Scenario::invalid_receipt, Scenario::missing_receipt,
                          Scenario::changed_generation, Scenario::old_tick, Scenario::nonfinite_position,
                          Scenario::negative_variance, Scenario::nonfinite_bias, Scenario::invalid_health})
    {
        for (unsigned error = 0; error < 9; ++error)
        {
            for (bool geographic : {false, true})
            {
                Manager owner{height_proof::parameters()};
                owner.m_started = 10;
                owner.m_tick = 100;
                owner.m_sessions[0].generation = 2;
                owner.m_sessions[0].active = true;
                owner.m_sessions[0].bias.value = 7;
                owner.m_sessions[1].bias.value = 11;
                State state;
                state.p_n = startup_proof::Vector::from_row_major({1, 2, 3});
                Covariance P = Covariance::identity();
                Sample baro{120, 5, 0, 100, 1, true, 2};
                Sample gps{120, 7, 0, 101, 2, true, 3};
                Receipt receipt{200, 150, 2};
                Permissions permission;
                Acceleration health;
                Replies outcomes;
                outcomes.barometer.owner = outcomes.gnss.owner = outcomes.reset.owner = owner;
                outcomes.barometer.state = outcomes.gnss.state = outcomes.reset.state = state;
                outcomes.barometer.state.p_n(0) = 31;
                outcomes.gnss.state.p_n(1) = 47;
                outcomes.reset.state.p_n(2) = 59;
                outcomes.barometer.covariance = outcomes.gnss.covariance = outcomes.reset.covariance = P;
                outcomes.barometer.covariance(0, 0) = 13;
                outcomes.gnss.covariance(1, 1) = 17;
                outcomes.reset.covariance(2, 2) = 19;
                outcomes.barometer.result.evidence[0].evaluated = true;
                outcomes.gnss.result.evidence[1].reset_attempted = true;
                outcomes.reset.result.evidence[1].reset_attempted = true;
                outcomes.variance = 0.2;
                outcomes.altitude = 70;
                outcomes.prediction = Status::success;
                Frame frame;
                Datum datum;
                std::uint64_t time = 130;
                switch (scenario)
                {
                case Scenario::barometer_failure:
                    outcomes.barometer.result.status = static_cast<Status>(error);
                    break;
                case Scenario::gnss_failure:
                    outcomes.gnss.result.status = static_cast<Status>(error);
                    break;
                case Scenario::reference_reset_failure:
                    outcomes.reset.result.status = static_cast<Status>(error);
                    break;
                case Scenario::reference_prediction_failure:
                    outcomes.barometer.owner.m_last_height_progress = 110;
                    outcomes.prediction = static_cast<Status>(error);
                    break;
                case Scenario::invalid_receipt:
                    receipt.latest_time_us = 129;
                    receipt.push_time_us = 120;
                    break;
                case Scenario::missing_receipt:
                    receipt.push_time_us = 0;
                    break;
                case Scenario::changed_generation:
                    receipt.generation = 9;
                    break;
                case Scenario::old_tick:
                    time = 100;
                    break;
                case Scenario::nonfinite_position:
                    state.p_n(2) = std::numeric_limits<double>::quiet_NaN();
                    break;
                case Scenario::negative_variance:
                    P(2, 2) = -1;
                    break;
                case Scenario::nonfinite_bias:
                    outcomes.barometer.owner.m_sessions[1].bias.value = std::numeric_limits<double>::infinity();
                    outcomes.gnss.owner.m_sessions[1].bias.value = std::numeric_limits<double>::infinity();
                    gps.qualified = false;
                    break;
                case Scenario::invalid_health:
                    health.bad = true;
                    break;
                }
                verify_session_height_update(owner, state, P, time, baro, gps, receipt, permission, health, false,
                                             false, true, frame, datum, 100, geographic, outcomes);
            }
        }
    }
}
