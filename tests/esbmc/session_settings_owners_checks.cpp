// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/settings_owners.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible settings owner witness"); }

float nondet_float() { std::abort(); }

using namespace settings_history_proof;
using namespace settings_owner_proof;

void populate(Session & owner)
{
    owner.m_startup.m_ready = true;
    owner.m_continuity.m_state.velocity_limits = 19;
    owner.m_origin.height_ellipsoid_m = 23.;
    owner.m_navigation_frame.m_candidate.covariance(14, 14) = 29.;
    owner.m_height_datum.m_time_us = 31;
    owner.m_origin_control.output_axes(2, 1) = 37.;

    owner.m_tilt_alignment.m_variance = 41.;
    owner.m_gravity.sampler.m_delta_velocity(2) = 43.;
    owner.m_bias_learning.m_angular_rate_peak = 47.;
    owner.m_accelerometer_stability.m_state.anchor(2) = 53.;
    owner.m_gyroscope_stability.m_state.anchor(2) = 59.;
    owner.m_zero_velocity.m_previous_rest = true;
    owner.m_bias_learning_result.bias_update.gyroscope[2] = true;
    owner.m_vertical_health.m_state.last_update_time_us = 61;

    owner.m_imu_context.time_us = 67;
    owner.m_barometer.sample.altitude_m = 71.;
    owner.m_height_aiding.m_sessions[1].bias.value = 73.;
    owner.m_barometric.m_maximum_altitude_m = 79.;
    owner.m_ground_effect.m_history.m_samples[0].time_us = 83;
    owner.m_magnetic.corrections = 89;
    owner.m_magnetic_model.m_lookup_count = 97;
    owner.m_gnss.velocity_test_ratios(2) = 101.;

    owner.m_resets.odometry_count = 103;
    owner.m_innovations.clear_height = true;
    owner.m_context.land.time_us = 107;
    owner.m_model_request.origin_longitude_deg = 109.;
    owner.m_diagnostic_imu_source.gyroscope_calibration = 5;
    owner.m_gravity_source.gyroscope_calibration = 7;
    owner.m_reports[5].counts.reset_failures = 113;
    owner.m_admissions[2].overflow = true;
    owner.m_gnss_quality_epoch.calibration_count = 11;
    owner.m_magnetic_quality_epoch.calibration_count = 13;
    owner.m_diagnostic_magnetic_quality.heading_error = 127.;
    owner.m_diagnostic_gnss_quality.last_pass_us = 131;
    owner.m_gnss_quality_motion.in_air = true;
    owner.m_gravity_conditions.sample_eligible = true;
    owner.m_filtered_imu_source.gyroscope_calibration = 17;
    owner.m_imu_source_changes.gyroscope_time_us = 137;
    owner.m_pending_magnetic.field_b(2) = 139.;
    owner.m_pending_conditions.heading_aligned = true;

    owner.m_height_datum.m_separation = -0.;

    owner.m_bias_learning.m_specific_force_peak = std::numeric_limits<double>::quiet_NaN();

    owner.m_gnss.input.sample.velocity_n(2) = -0.;

    owner.m_reports[5].test_ratio[2] = std::numeric_limits<double>::quiet_NaN();
}

int main()
{
    for (Setting setting : {Setting::gravity, Setting::magnetic, Setting::positions, Setting::gnss, Setting::view})
    {
        for (bool valid : {false, true})
        {
            for (bool fault : {false, true})
            {
                for (std::uint64_t epoch : {0U, 1000U})
                {
                    for (auto phase : {Session::Phase::idle, Session::Phase::magnetic_model})
                    {
                        Session owner{session_proof::profile::session_parameters<Session>()};
                        populate(owner);
                        owner.m_parameters_valid = valid;
                        owner.m_fault = fault;
                        owner.m_time_us = epoch;
                        owner.m_phase = phase;
                        Request request{};
                        request.setting = setting;
                        request.gravity = !owner.m_gravity_enabled;
                        request.magnetic = {true, true, .7};
                        request.positions.imu_b(0) = 1.;
                        request.positions.gnss_b(1) = 2.;
                        request.gnss = owner.gnss_controls();
                        request.gnss.fusion.velocity = !request.gnss.fusion.velocity;
                        request.gnss.checks.satellites = !request.gnss.checks.satellites;

                        // Each check starts from a fresh fixture. An erroneous
                        // write to a late slot must not become the next baseline.
                        auto check_owner = [&](auto check)
                        {
                            Session candidate{session_proof::profile::session_parameters<Session>()};
                            populate(candidate);
                            candidate.m_parameters_valid = valid;
                            candidate.m_fault = fault;
                            candidate.m_time_us = epoch;
                            candidate.m_phase = phase;
                            check(candidate, request);
                        };
                        check_owner(check_navigation);
                        check_owner(check_inertial);
                        check_owner(check_aiding);
                        check_owner(check_diagnostics);
                    }
                }
            }
        }
    }
}
