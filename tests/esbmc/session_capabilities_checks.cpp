// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/capabilities.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible capability witness"); }

float nondet_float() { std::abort(); }

enum class Change : unsigned
{
    gnss_generation,
    magnetic_generation,
    barometer_generation,
    gnss_missing,
    barometer_missing,
    msl_uninitialized,
    heading_regularized,
    delayed_domain,
    delayed_frame,
    current_domain,
    current_frame,
    delayed_datum_unavailable,
    current_datum_unavailable,
    magnetic_inactive,
    gnss_inactive,
    barometer_inactive,
    logical_gnss,
    position_north,
    velocity_north,
    position_east,
    velocity_east,
    position_down,
    velocity_down,
    count
};

int main()
{
    using namespace capability_proof;
    std::uint64_t const times[]{0, 1, 79, 80, 89, 90, 99, 100, 101, UINT64_MAX};
    double const variances[]{0., -0., 0.5, 0.5000000000000001, INFINITY, NAN};
    unsigned cases = 0;
    for (unsigned flags = 0; flags < 1024; ++flags)
    {
        auto initialize = [flags](Session & session)
        {
            session.m_initialized = (flags & 1) == 0;
            session.m_fault = (flags & 2) != 0;
            session.m_tilt_alignment.m_aligned = (flags & 4) == 0;
            session.m_output.m_tracking = (flags & 8) == 0;
            session.m_output.m_fault = (flags & 16) != 0 ? Session::output_predictor_type::Fault::history_loss
                                                         : Session::output_predictor_type::Fault::none;
            session.m_output.m_current.time_us = 100;
            session.m_time_us = 100;
            session.m_covariance_time_us = 97;
            session.m_seed_time_us = 11;
            session.m_settings.output.maximum_age_us = 10;
            session.m_settings.aiding.current_age_us = 10;
            session.m_settings.aiding.maximum_age_us = 20;
            session.m_settings.magnetic.maximum_heading_age_us = 20;
            session.m_settings.magnetic.maximum_heading_variance = 0.5;
            session.m_settings.origin.datum_maximum_age_us = 10;
            session.m_navigation_frame.m_generation = 9;
            session.m_navigation_frame.m_working.m_initialized = (flags & 32) == 0;
            session.m_navigation_frame.m_reference.m_initialized = (flags & 64) == 0;
            session.m_external_heading = (flags & 128) != 0;
            session.m_heading_reference_id = (flags & 256) == 0 ? 7 : 0;
            session.m_heading_reference = Result::HeadingReference::true_north;
            session.m_velocity_seed_time_us = (flags & 512) == 0 ? 1 : 0;
            session.m_msl_initialized = true;
            session.m_gnss.generation = 5;
            session.m_magnetic.generation = 6;
            session.m_observations.m_gnss_time.generation = 5;
            session.m_observations.m_magnetic_time.generation = 6;
            session.m_observations.m_barometer_time.generation = 7;
            session.m_observations.m_gnss_time.source.device_id = 31;
            session.m_observations.m_barometer_time.source.device_id = 32;
            session.m_observations.m_latest_time_us = 113;
            session.m_observations.m_barometer_push_time_us = 109;
            session.m_height_aiding.m_sessions[0].generation = 7;
            session.m_height_aiding.m_sessions[1].generation = 5;
            session.m_height_aiding.m_sessions[1].active = true;
            session.m_gnss.lifecycle.m_state.horizontal_position.active = true;
            session.m_gnss.lifecycle.m_state.velocity.active = true;
            session.m_state.p_n(0) = NAN;
            session.m_covariance(14, 0) = -0.;
            session.m_covariance(0, 14) = NAN;
        };
        Session session{session_proof::profile::session_parameters<Session>()};
        initialize(session);
        Decisions replies{};
        replies.magnetic = replies.gnss = replies.barometer = true;
        replies.delayed.within_domain = replies.delayed.within_frame = true;
        replies.current.within_domain = replies.current.within_frame = true;
        replies.delayed.datum_usable = true;
        replies.current.datum_usable = true;
        replies.basis = Matrix::from_row_major({1., 2., 3., 4., 5., 6., 7., 8., 9.});

        for (auto time : times)
        {
            session.m_gnss.lifecycle.m_state.horizontal_position.last_fuse_time_us = time;
            session.m_gnss.lifecycle.m_state.horizontal_position.last_reset_time_us = 89;
            session.m_gnss.lifecycle.m_state.velocity.last_fuse_time_us = 90;
            session.m_gnss.lifecycle.m_state.velocity.last_reset_time_us = time;
            session.m_magnetic.lifecycle.m_state.last_fuse_time_us = time;
            session.m_magnetic.lifecycle.m_state.last_reset_time_us = 0;
            session.m_height_aiding.m_sessions[0].fused_time = time;
            session.m_height_aiding.m_sessions[1].reset_time = 91;
            session.m_height_datum.m_time_us = time;
            for (auto variance : variances)
            {
                replies.attitude_variance(2) = variance;
                check_session_capabilities(session, time, replies);
                ++cases;
            }
        }

        // Change one authority/provenance input from the same pre-state for
        // each witness; the native controls do not build on prior mutations.
        for (unsigned condition = 0; condition < unsigned(Change::count); ++condition)
        {
            Session changed{session_proof::profile::session_parameters<Session>()};
            initialize(changed);
            auto decisions = replies;
            decisions.attitude_variance(2) = 0.;
            changed.m_gnss.lifecycle.m_state.horizontal_position.last_reset_time_us = 89;
            changed.m_gnss.lifecycle.m_state.velocity.last_fuse_time_us = 90;
            changed.m_height_aiding.m_sessions[1].reset_time = 91;
            changed.m_gnss.lifecycle.m_state.horizontal_position.last_fuse_time_us = 99;
            changed.m_gnss.lifecycle.m_state.velocity.last_reset_time_us = 99;
            changed.m_magnetic.lifecycle.m_state.last_fuse_time_us = 99;
            changed.m_height_aiding.m_sessions[0].fused_time = 99;
            changed.m_height_datum.m_time_us = 99;
            switch (static_cast<Change>(condition))
            {
            case Change::gnss_generation:
                ++changed.m_observations.m_gnss_time.generation;
                break;
            case Change::magnetic_generation:
                ++changed.m_observations.m_magnetic_time.generation;
                break;
            case Change::barometer_generation:
                ++changed.m_observations.m_barometer_time.generation;
                break;
            case Change::gnss_missing:
                changed.m_observations.m_gnss_time.source.device_id = 0;
                break;
            case Change::barometer_missing:
                changed.m_observations.m_barometer_time.source.device_id = 0;
                break;
            case Change::msl_uninitialized:
                changed.m_msl_initialized = false;
                break;
            case Change::heading_regularized:
                changed.m_continuity.m_state.heading = true;
                break;
            case Change::delayed_domain:
                decisions.delayed.within_domain = false;
                break;
            case Change::delayed_frame:
                decisions.delayed.within_frame = false;
                break;
            case Change::current_domain:
                decisions.current.within_domain = false;
                break;
            case Change::current_frame:
                decisions.current.within_frame = false;
                break;
            case Change::delayed_datum_unavailable:
                decisions.delayed.datum_usable = false;
                break;
            case Change::current_datum_unavailable:
                decisions.current.datum_usable = false;
                break;
            case Change::magnetic_inactive:
                decisions.magnetic = false;
                break;
            case Change::gnss_inactive:
                decisions.gnss = false;
                break;
            case Change::barometer_inactive:
                decisions.barometer = false;
                break;
            case Change::logical_gnss:
                changed.m_observations.m_gnss_time.source.device_id = 0;
                changed.m_observations.m_gnss_time.source.logical_stream_id = 8;
                break;
            case Change::position_north:
                decisions.regularized[0] = true;
                break;
            case Change::velocity_north:
                decisions.regularized[1] = true;
                break;
            case Change::position_east:
                decisions.regularized[2] = true;
                break;
            case Change::velocity_east:
                decisions.regularized[3] = true;
                break;
            case Change::position_down:
                decisions.regularized[4] = true;
                break;
            case Change::velocity_down:
                decisions.regularized[5] = true;
                break;
            case Change::count:
                std::abort();
            }
            check_session_capabilities(changed, 100, decisions);
            ++cases;
        }
    }
    std::printf("Capability witnesses: %u\n", cases);
}
