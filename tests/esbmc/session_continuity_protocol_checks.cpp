// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/continuity_protocol.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible continuity witness"); }

float nondet_float() { std::abort(); }

enum class Change
{
    unseeded,
    repeated_epoch,
    nonfinite_velocity,
    missing_frame,
    translation_failure,
    heading_failure,
    terminal_failure,
    unlimited_velocity,
    limit_equality,
    height_only,
    zupt_only,
    old_zupt,
    heading_ineligible,
    heading_reset
};

int main()
{
    using namespace continuity_protocol_proof;
    using Action = Session::magnetic_lifecycle_type::Action;
    double const velocities[]{-11., -10., -0., 0., 10., 10.000000000000002, INFINITY, NAN};
    unsigned cases = 0;
    for (unsigned flags = 0; flags < 256; ++flags)
    {
        auto initialize = [flags](Session & session)
        {
            session.m_time_us = 100;
            session.m_covariance_time_us = 100;
            session.m_output.m_current.time_us = 110;
            session.m_fault = (flags & 128) != 0;
            session.m_fault_count = 3;
            session.m_statistics.errors = 5;
            session.m_failure_status = Status::domain_error;
            session.m_continuity.m_state.epoch_us = 99;
            session.m_continuity.m_parameters.velocity_limit = 10.;
            session.m_tilt_alignment.m_aligned = true;
            session.m_pending_magnetic.usable = session.m_pending_conditions.enabled = true;
            session.m_magnetic.observation.field.accepted = true;
            session.m_magnetic.lifecycle.m_state.action = Action::fuse;
            session.m_magnetic.lifecycle.m_state.last_fuse_time_us = 95;
            session.m_magnetic.lifecycle.m_state.last_reset_time_us = 97;
            session.m_zero_velocity.m_state.fused = (flags & 64) != 0;
            session.m_zero_velocity.m_state.sample.time_us = 100;
            session.m_covariance(0, 14) = NAN;
            session.m_covariance(14, 0) = -0.;
        };
        Results results;
        results.basis = Matrix::from_row_major({0., 1., 0., 0., 0., 1., 1., 0., 0.});
        results.gnss.rotation = Matrix::identity();
        results.gnss_status = results.translation_status = results.heading_status = Status::success;
        results.support.horizontal_position.available = (flags & 1) != 0;
        results.support.vertical_position.available = (flags & 2) != 0;
        results.support.horizontal_velocity.available = (flags & 4) != 0;
        results.support.vertical_velocity.available = (flags & 8) != 0;
        results.support.horizontal_position.aided = (flags & 16) != 0;
        results.support.horizontal_velocity.aided = (flags & 32) != 0;
        results.support.vertical_position.aided = (flags & 64) != 0;
        results.support.heading.available = (flags & 128) != 0;
        results.translation_owner.m_state.translation_updates = 11;
        results.translation_owner.m_state.epoch_us = 102;
        results.heading_owner.m_state.heading_updates = 13;
        results.heading_owner.m_state.heading = true;
        results.heading_owner.m_state.epoch_us = 103;
        results.translation_covariance(3, 3) = 7.;
        results.translation_covariance(0, 14) = NAN;
        results.heading_covariance(4, 4) = 9.;
        results.heading_covariance(14, 0) = -0.;
        results.limited_result = true;

        for (auto velocity : velocities)
        {
            Session session({});
            initialize(session);
            session.m_state.v_n = Vector::from_row_major({velocity, 11., -10.});
            check_session_continuity(session, results);
            ++cases;
        }

        for (auto change : {Change::unseeded, Change::repeated_epoch, Change::nonfinite_velocity, Change::missing_frame,
                            Change::translation_failure, Change::heading_failure, Change::terminal_failure,
                            Change::unlimited_velocity, Change::limit_equality, Change::height_only, Change::zupt_only,
                            Change::old_zupt, Change::heading_ineligible, Change::heading_reset})
        {
            Session candidate({});
            initialize(candidate);
            auto replies = results;
            candidate.m_state.v_n = Vector::from_row_major({11., 12., 13.});
            switch (change)
            {
            case Change::unseeded:
                candidate.m_continuity.m_state.epoch_us = 0;
                break;
            case Change::repeated_epoch:
                candidate.m_continuity.m_state.epoch_us = 100;
                break;
            case Change::nonfinite_velocity:
                candidate.m_state.v_n(1) = NAN;
                break;
            case Change::missing_frame:
                replies.gnss_status = Status::out_of_range;
                break;
            case Change::translation_failure:
                replies.translation_status = Status::domain_error;
                break;
            case Change::heading_failure:
                replies.heading_status = Status::non_finite_result;
                break;
            case Change::terminal_failure:
                replies.limited_result = false;
                break;
            case Change::unlimited_velocity:
                candidate.m_state.v_n = Vector::from_row_major({1., 2., 3.});
                break;
            case Change::limit_equality:
                candidate.m_state.v_n = Vector::from_row_major({-10., 10., -0.});
                break;
            case Change::height_only:
                replies.support.vertical_position.aided = true;
                candidate.m_zero_velocity.m_state.fused = false;
                break;
            case Change::zupt_only:
                replies.support.vertical_position.aided = false;
                candidate.m_zero_velocity.m_state.fused = true;
                break;
            case Change::old_zupt:
                candidate.m_zero_velocity.m_state.sample.time_us = 99;
                break;
            case Change::heading_ineligible:
                candidate.m_pending_magnetic.usable = false;
                break;
            case Change::heading_reset:
                candidate.m_magnetic.lifecycle.m_state.action = Action::reset;
                break;
            }
            check_session_continuity(candidate, replies);
            ++cases;
        }
    }
    std::printf("Continuity protocol witnesses: %u\n", cases);
}
