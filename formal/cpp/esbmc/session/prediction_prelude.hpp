// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "diagnostic_contract.hpp"

namespace prediction_protocol_proof
{
// Only the actual prediction prelude is observed here. Later aiding producers
// may modify these participants; this is not a whole-session frame claim.
struct Prelude
{
    Session::Gravity gravity;
    decltype(Session::m_magnetic.heading) heading;
    decltype(Session::m_vertical_health.m_state) health;
    decltype(Session::m_gravity_source) source;
    decltype(Session::m_gravity_conditions) conditions;
    diagnostic_proof::Diagnostic report;
    double average;
    bool clipping_available;

    explicit Prelude(Session const & session)
        : gravity(session.m_gravity), heading(session.m_magnetic.heading), health(session.m_vertical_health.m_state),
          source(session.m_gravity_source), conditions(session.m_gravity_conditions),
          report(session.m_reports[unsigned(Session::Group::gravity)]), average(session.m_average_imu_interval),
          clipping_available(session.m_gravity_clipping_available)
    {
    }

    void expect_source_change(bool changed, bool held)
    {
        if (changed)
        {
            source = {};
            conditions = {};
            clipping_available = false;
            auto const counts = report.counts;
            report = {};
            report.counts = counts;
        }
        if (changed || held)
        {
            heading.m_acceleration = {};
            heading.m_state.horizontal_acceleration = 0.;
            heading.m_state.observable = false;
        }
        if (changed && !held)
        {
            expect_sample_reset();
        }
    }

    void expect_sample_reset()
    {
        auto & sampler = gravity.sampler;
        sampler.m_magnitude.m_filtered_specific_force_b = {};
        sampler.m_magnitude.m_initialized = false;
        sampler.m_delta_velocity = {};
        sampler.m_interval_us = sampler.m_samples = 0;
        sampler.m_clipping_mask = 0;
        sampler.m_average_period_us = 5000.;
        sampler.m_required_samples = 2;
        sampler.m_target_period_us = 10000.;
        sampler.m_minimum_period_us = 5000.;
        gravity.active = false;
        gravity.clipping_available = true;
    }

    void check(Session const & session) const
    {
        using geographic_frame_proof::same_matrix;
        using session_proof::same;
        auto const & actual = session.m_gravity;
        auto const & a = actual.sampler;
        auto const & e = gravity.sampler;
        __ESBMC_assert(
            same_matrix(a.m_magnitude.m_filtered_specific_force_b, e.m_magnitude.m_filtered_specific_force_b) &&
                a.m_magnitude.m_initialized == e.m_magnitude.m_initialized &&
                same_matrix(a.m_delta_velocity, e.m_delta_velocity) && a.m_interval_us == e.m_interval_us &&
                a.m_samples == e.m_samples && a.m_clipping_mask == e.m_clipping_mask &&
                same(a.m_average_period_us, e.m_average_period_us) && a.m_required_samples == e.m_required_samples &&
                same(a.m_target_period_us, e.m_target_period_us) &&
                same(a.m_minimum_period_us, e.m_minimum_period_us) && actual.active == gravity.active &&
                actual.clipping_available == gravity.clipping_available && actual.samples == gravity.samples &&
                actual.corrections == gravity.corrections && actual.interval_us == gravity.interval_us,
            "Prediction resets only required gravity history while retaining lifetime counters");
        auto const & h = session.m_magnetic.heading;
        __ESBMC_assert(same_matrix(h.m_acceleration, heading.m_acceleration) &&
                           same(h.m_state.horizontal_acceleration, heading.m_state.horizontal_acceleration) &&
                           h.m_state.observable == heading.m_state.observable &&
                           same(h.m_state.innovation, heading.m_state.innovation) &&
                           same(h.m_state.filtered_innovation, heading.m_state.filtered_innovation) &&
                           h.m_state.innovation_valid == heading.m_state.innovation_valid &&
                           h.m_state.consistent == heading.m_state.consistent &&
                           h.m_heading_seed_pending == heading.m_heading_seed_pending,
                       "Prediction clears maneuver evidence without clearing retained heading evidence");
        auto const & v = session.m_vertical_health.m_state;
        __ESBMC_assert(
            v.likelihood == health.likelihood && v.clip_count == health.clip_count &&
                v.bad_clipping == health.bad_clipping && v.bad_sample == health.bad_sample &&
                v.bad_vertical_acceleration == health.bad_vertical_acceleration &&
                v.last_bad_time_us == health.last_bad_time_us && v.last_good_time_us == health.last_good_time_us &&
                v.last_update_time_us == health.last_update_time_us && same(session.m_average_imu_interval, average),
            "Prediction invalidates complete health and cadence evidence only at its specified boundaries");
        __ESBMC_assert(session_proof::same_source(session.m_gravity_source, source) &&
                           session.m_gravity_clipping_available == clipping_available &&
                           session.m_gravity_conditions.status == conditions.status &&
                           session.m_gravity_conditions.active == conditions.active &&
                           session.m_gravity_conditions.sample_eligible == conditions.sample_eligible &&
                           diagnostic_proof::same(session.m_reports[unsigned(Session::Group::gravity)], report),
                       "Prediction source change clears gravity provenance and the last event while retaining totals");
    }
};
} // namespace prediction_protocol_proof
