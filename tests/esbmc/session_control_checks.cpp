// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/control.cpp"
#include "../../formal/cpp/esbmc/session/configuration.cpp"
#include "../../formal/cpp/esbmc/session/phase_guards.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible session control witness"); }

float nondet_float() { std::abort(); }

void configuration_cases()
{
    Session owner{session_proof::profile::session_parameters<Session>()};
    auto const pi = Session::math_type::pi();
    auto const nan = std::numeric_limits<double>::quiet_NaN();
    auto const inf = std::numeric_limits<double>::infinity();
    auto const max = std::numeric_limits<double>::max();
    for (bool valid : {false, true})
    {
        for (bool fault : {false, true})
        {
            for (std::uint64_t epoch : {0U, 1000U})
            {
                owner.m_parameters_valid = valid;
                owner.m_fault = fault;
                owner.m_time_us = epoch;
                owner.m_configuration.error = "prior configuration error";
                for (bool configured : {false, true})
                {
                    owner.m_configured = configured;
                    check_session_configuration_view(owner);
                }
                for (bool enabled : {false, true})
                {
                    check_session_gravity_configuration(owner, enabled);
                }
                for (double declination : {-inf, -max, -pi - 0.01, -pi, -0., 0., pi, pi + 0.01, max, inf, nan})
                {
                    check_session_magnetic_configuration(owner, {true, false, declination});
                    check_session_magnetic_configuration(owner, {false, true, declination});
                }
                Session::SensorPositions positions;
                positions.imu_b = Session::vector3_type::from_row_major({1., -2., 3.});
                positions.gnss_b = Session::vector3_type::from_row_major({-4., 5., -6.});
                check_session_position_configuration(owner, positions);
                for (unsigned axis = 0; axis < 3; ++axis)
                {
                    for (double value : {-max, -0., max, inf, nan})
                    {
                        auto changed = positions;
                        changed.imu_b(axis) = value;
                        check_session_position_configuration(owner, changed);
                        changed = positions;
                        changed.gnss_b(axis) = value;
                        check_session_position_configuration(owner, changed);
                    }
                }
                for (auto phase :
                     {Session::Phase::idle, Session::Phase::magnetic_model, Session::Phase::fusion_completion})
                {
                    owner.m_phase = phase;
                    owner.m_completed_fusion_us = 900;
                    Controls controls = owner.gnss_controls();
                    check_session_gnss_configuration(owner, controls);
                    bool * bits[] = {&controls.fusion.horizontal_position,
                                     &controls.fusion.height,
                                     &controls.fusion.velocity,
                                     &controls.checks.satellites,
                                     &controls.checks.pdop,
                                     &controls.checks.horizontal_accuracy,
                                     &controls.checks.vertical_accuracy,
                                     &controls.checks.speed_accuracy,
                                     &controls.checks.horizontal_drift,
                                     &controls.checks.vertical_drift,
                                     &controls.checks.horizontal_speed,
                                     &controls.checks.vertical_speed,
                                     &controls.checks.spoofed};
                    for (bool * bit : bits)
                    {
                        *bit = !*bit;
                        check_session_gnss_configuration(owner, controls);
                        check_session_gnss_configuration(owner, controls);
                    }
                }
            }
        }
    }
}

void phase_cases()
{
    for (bool fault : {false, true})
    {
        for (auto phase : {Session::Phase::idle, Session::Phase::magnetic_model, Session::Phase::fusion_completion})
        {
            for (bool completion : {false, true})
            {
                bool const invalid = completion ? phase == Session::Phase::idle : phase != Session::Phase::idle;
                if (!fault && !invalid)
                {
                    continue;
                }
                Session owner{session_proof::profile::session_parameters<Session>()};
                owner.m_fault = fault;
                owner.m_phase = phase;
                owner.m_time_us = 1000;
                owner.m_completed_fusion_us = 900;
                owner.m_state.p_n(2) = 15;
                owner.m_covariance(14, 14) = 21;
                owner.m_model_request = {true, 12., 14., -23., 51.};
                check_session_phase_guard(owner, completion, 224);
            }
        }
    }
}

int main()
{
    Session owner{session_proof::profile::session_parameters<Session>()};
    owner.m_operation = session_proof::Operation::bias_reset;
    owner.m_time_us = 1000;
    owner.m_phase = Session::Phase::magnetic_model;
    for (bool prior_fault : {false, true})
    {
        for (unsigned first = 0; first <= static_cast<unsigned>(Status::non_finite_result); ++first)
        {
            for (unsigned later = 0; later <= static_cast<unsigned>(Status::non_finite_result); ++later)
            {
                owner.m_fault = prior_fault;
                owner.m_fault_count = 17;
                owner.m_statistics.errors = 23;
                owner.m_failure_status = Status::not_positive_definite;
                owner.m_failure_operation = session_proof::Operation::initialization;
                check_session_status(owner, static_cast<Status>(first), static_cast<Status>(later));
            }
        }
        for (bool accepted : {false, true})
        {
            owner.m_fault = prior_fault;
            check_session_timing_status(owner, accepted);
        }
    }

    for (std::uint64_t sample : {0U, 1U, 900U, 1000U, 1001U})
    {
        for (std::uint64_t maximum_age : {0U, 99U, 100U, 999U, 1000U})
        {
            check_session_recent(owner, sample, maximum_age);
        }
    }
    configuration_cases();
    phase_cases();
}
