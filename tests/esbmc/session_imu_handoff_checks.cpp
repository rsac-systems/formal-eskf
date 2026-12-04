// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/imu_handoff.cpp"
#include <cstdio>
#include <cstdlib>
#include <limits>

void __ESBMC_assert(bool condition, char const * description)
{
    if (!condition)
    {
        std::fprintf(stderr, "%s\n", description);
        std::abort();
    }
}

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible IMU handoff witness"); }

float nondet_float() { std::abort(); }

enum class Condition
{
    ready,
    active_phase,
    session_fault,
    history_fault,
    counter_wrap,
    faulted_active_phase
};

int main()
{
    using namespace imu_handoff_proof;
    unsigned cases = 0;
    for (std::size_t length : {0U, 1U, 4U, 64U})
    {
        for (std::size_t oldest = 0; oldest < (length == 0 ? 1 : length); ++oldest)
        {
            for (std::size_t count : {std::size_t{0}, length / 2, length})
            {
                for (Condition condition :
                     {Condition::ready, Condition::active_phase, Condition::session_fault, Condition::history_fault,
                      Condition::counter_wrap, Condition::faulted_active_phase})
                {
                    // Before, equal to and after the completed fusion epoch (100).
                    for (std::uint64_t interval_time : {99U, 100U, 101U})
                    {
                        Session session{profile::session_parameters<Session>()};
                        auto & history = session.m_imu_history;
                        auto & ring = history.m_samples;
                        ring.m_length = length;
                        ring.m_oldest = oldest;
                        ring.m_count = count;
                        ring.m_write = length == 0 ? 0 : (oldest + count) % length;
                        history.m_fusion_time_us = 100;
                        session.m_time_us = 70;
                        session.m_covariance_time_us = 73;
                        session.m_completed_fusion_us = 67;
                        session.m_statistics.errors = 13;
                        session.m_fault_count = 17;
                        session.m_failure_operation = Operation::magnetic;
                        session.m_failure_status = Status::non_finite_input;
                        session.m_phase =
                            condition == Condition::active_phase || condition == Condition::faulted_active_phase
                                ? Session::Phase::magnetic_model
                                : Session::Phase::idle;
                        session.m_fault =
                            condition == Condition::session_fault || condition == Condition::faulted_active_phase;
                        history.m_fault = condition == Condition::history_fault ? History::Fault::invalid_completion
                                                                                : History::Fault::none;
                        if (condition == Condition::counter_wrap)
                        {
                            session.m_statistics.errors = session.m_fault_count =
                                std::numeric_limits<std::uint64_t>::max();
                            session.m_phase = Session::Phase::fusion_completion;
                        }

                        for (std::size_t slot = 0; slot < Layout::imu_capacity; ++slot)
                        {
                            auto & interval = ring.m_samples[slot];
                            interval.time_us = interval_time;
                            interval.start_time_us = 51 + slot;
                            interval.arrival_time_us = 111 + slot;
                            interval.hold_period_us = 7 + slot;
                            interval.sample.time_us = 71 + slot;
                            interval.sample.source = {11, 13, 17, 19};
                            interval.sample.angular_period_us = 3000;
                            interval.sample.acceleration_period_us = 4000;
                            interval.sample.accelerometer_clipping = 5;
                            interval.sample.gyroscope_clipping = 2;
                            interval.sample.accelerometer_clipping_available = true;
                            for (unsigned axis = 0; axis < 3; ++axis)
                            {
                                interval.sample.delta_angle_b(axis) = 1. + slot + axis;
                                interval.sample.delta_velocity_b(axis) = 101. + slot + axis;
                                interval.held_rate.specific_force_b(axis) = 201. + slot + axis;
                                interval.held_rate.angular_rate_b(axis) = 301. + slot + axis;
                            }
                            interval.sample.delta_angle_b(1) = -0.;
                            interval.sample.delta_velocity_b(2) = std::numeric_limits<double>::quiet_NaN();
                            interval.held_rate.angular_rate_b(0) = std::numeric_limits<double>::infinity();
                        }
                        history.m_previous = ring.m_samples[63].sample;

                        check(session);
                        ++cases;
                    }
                }
            }
        }
    }
    std::printf("IMU handoff native cases: %u\n", cases);
}
