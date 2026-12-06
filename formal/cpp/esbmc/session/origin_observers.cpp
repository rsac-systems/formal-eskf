// SPDX-License-Identifier: BSD-3-Clause

#include "origin_participants.hpp"
#include "height_frame.hpp"

// Preserve the original short-circuit observer as an independent equivalence
// oracle. These predicates inspect typed fields and never alter production state.
namespace origin_observer_oracle
{
using session_proof::same;

bool same_parameters(height_proof::Manager::Parameters const & a, height_proof::Manager::Parameters const & b)
{
    return same(a.minimum_quaternion_norm, b.minimum_quaternion_norm) && a.fusion_timeout_us == b.fusion_timeout_us &&
           same(a.minimum_altitude_m, b.minimum_altitude_m) && same(a.maximum_altitude_m, b.maximum_altitude_m) &&
           a.barometer_timeout_us == b.barometer_timeout_us && a.gnss_timeout_us == b.gnss_timeout_us &&
           a.barometer_maximum_age_us == b.barometer_maximum_age_us && a.gnss_maximum_age_us == b.gnss_maximum_age_us &&
           same(a.barometer_lpf_gain, b.barometer_lpf_gain) &&
           a.barometer_warmup_samples == b.barometer_warmup_samples &&
           same(a.reset_velocity_variance, b.reset_velocity_variance) &&
           same(a.maximum_aided_gnss_variance, b.maximum_aided_gnss_variance) &&
           same(a.ground_effect_deadzone_m, b.ground_effect_deadzone_m) && same(a.gate_sigma, b.gate_sigma) &&
           same(a.bias.initial_maximum_variance, b.bias.initial_maximum_variance) &&
           same(a.bias.initial_interval_s, b.bias.initial_interval_s) &&
           same(a.bias.offset_ratio, b.bias.offset_ratio) && same(a.bias.offset_duration_s, b.bias.offset_duration_s) &&
           same(a.bias.process_variance_density, b.bias.process_variance_density) &&
           same(a.bias.offset_variance_multiplier, b.bias.offset_variance_multiplier) &&
           same(a.bias.minimum_variance, b.bias.minimum_variance) &&
           same(a.bias.measurement_variance_floor, b.bias.measurement_variance_floor) &&
           same(a.bias.gate_squared, b.bias.gate_squared) &&
           same(a.bias.ratio_filter_time_s, b.bias.ratio_filter_time_s) &&
           same(a.bias_limits.accelerometer, b.bias_limits.accelerometer) &&
           same(a.bias_limits.gyroscope, b.bias_limits.gyroscope) &&
           a.zero_velocity_on_barometer_reset == b.zero_velocity_on_barometer_reset;
}

bool same_bias(height_proof::Bias const & a, height_proof::Bias const & b)
{
    return same(a.value, b.value) && same(a.variance, b.variance) && same(a.maximum_variance, b.maximum_variance) &&
           same(a.signed_ratio, b.signed_ratio) && same(a.positive_time, b.positive_time) &&
           same(a.negative_time, b.negative_time) && same(a.dt, b.dt);
}

bool same_height_aid(session_proof::Height::Session const & a, session_proof::Height::Session const & b)
{
    auto const & x = a.fusion;
    auto const & y = b.fusion;
    return origin_observer_oracle::same_bias(a.bias, b.bias) && x.status == y.status && x.decision == y.decision &&
           x.diagnostics_valid == y.diagnostics_valid && same(x.innovation(0), y.innovation(0)) &&
           same(x.innovation_variance(0), y.innovation_variance(0)) && same(x.test_ratio(0), y.test_ratio(0)) &&
           same(a.fusion_innovation, b.fusion_innovation) && a.innovation_limited == b.innovation_limited &&
           a.sample_time == b.sample_time && a.data_time == b.data_time && a.progress_time == b.progress_time &&
           a.fused_time == b.fused_time && a.reset_time == b.reset_time && a.logical_stream_id == b.logical_stream_id &&
           a.device_id == b.device_id && a.calibration_count == b.calibration_count && a.generation == b.generation &&
           a.active == b.active && a.fusion_reset == b.fusion_reset && a.fault == b.fault &&
           a.stop_reason == b.stop_reason;
}

bool same_height(session_proof::Height const & a, session_proof::Height const & b)
{
    return origin_observer_oracle::same_parameters(a.m_parameters, b.m_parameters) &&
           same_height_aid(a.m_sessions[0], b.m_sessions[0]) && same_height_aid(a.m_sessions[1], b.m_sessions[1]) &&
           a.m_reference == b.m_reference && same(a.m_origin_altitude, b.m_origin_altitude) &&
           same(a.m_barometer_lpf, b.m_barometer_lpf) && a.m_barometer_samples == b.m_barometer_samples &&
           a.m_started == b.m_started && a.m_tick == b.m_tick && a.m_last_height_progress == b.m_last_height_progress &&
           a.m_gnss_reference_initialized == b.m_gnss_reference_initialized &&
           height_proof::same_precision(a.m_precision, b.m_precision);
}

bool same_heading(origin_participants_proof::Heading const & a, origin_participants_proof::Heading const & b)
{
    return frame_relation::same_matrix(a.m_acceleration, b.m_acceleration) &&
           frame_relation::same(a.m_state.innovation, b.m_state.innovation) &&
           frame_relation::same(a.m_state.filtered_innovation, b.m_state.filtered_innovation) &&
           frame_relation::same(a.m_state.horizontal_acceleration, b.m_state.horizontal_acceleration) &&
           a.m_state.innovation_valid == b.m_state.innovation_valid && a.m_state.observable == b.m_state.observable &&
           a.m_state.consistent == b.m_state.consistent && a.m_heading_seed_pending == b.m_heading_seed_pending;
}

bool same_tilt(origin_participants_proof::Tilt const & a, origin_participants_proof::Tilt const & b)
{
    return a.m_aligned == b.m_aligned && frame_relation::same(a.m_variance, b.m_variance);
}
} // namespace origin_observer_oracle

void verify_origin_observers(geographic_frame_proof::Frame a, geographic_frame_proof::Frame b, session_proof::Height h,
                             session_proof::Height k, origin_participants_proof::Heading p,
                             origin_participants_proof::Heading q, origin_participants_proof::Tilt t,
                             origin_participants_proof::Tilt u)
{
    __ESBMC_assert(origin_participants_proof::same_origin_frame(a.m_working, b.m_working) ==
                       geographic_frame_proof::same_ned(a.m_working, b.m_working),
                   "Direct NED observer equals the independent indexed frame relation");
    __ESBMC_assert(frame_relation::same_matrix(a.m_to_reference.rotation, b.m_to_reference.rotation) ==
                       geographic_frame_proof::same_matrix(a.m_to_reference.rotation, b.m_to_reference.rotation),
                   "Direct 3x3 observer equals the independent indexed matrix relation");
    __ESBMC_assert(frame_relation::same_matrix(a.m_to_reference.translation, b.m_to_reference.translation) ==
                       geographic_frame_proof::same_matrix(a.m_to_reference.translation, b.m_to_reference.translation),
                   "Direct 3x1 observer equals the independent indexed vector relation");
    __ESBMC_assert(
        frame_relation::same_matrix(a.m_candidate.rotation.coefficients(), b.m_candidate.rotation.coefficients()) ==
            geographic_frame_proof::same_matrix(a.m_candidate.rotation.coefficients(),
                                                b.m_candidate.rotation.coefficients()),
        "Direct 4x1 observer equals the independent indexed quaternion relation");
    __ESBMC_assert(origin_participants_proof::same_navigation(a, b) == geographic_frame_proof::same_frame(a, b),
                   "Direct origin observer equals the complete flattened frame including inactive covariance scratch");
    __ESBMC_assert(height_proof::same_parameters(h.m_parameters, k.m_parameters) ==
                       origin_observer_oracle::same_parameters(h.m_parameters, k.m_parameters),
                   "Eager height parameter observer preserves every original comparison");
    __ESBMC_assert(height_proof::same_bias(h.m_sessions[0].bias, k.m_sessions[0].bias) ==
                       origin_observer_oracle::same_bias(h.m_sessions[0].bias, k.m_sessions[0].bias),
                   "Eager height bias observer preserves every original comparison");
    __ESBMC_assert(session_proof::same_height_aid(h.m_sessions[0], k.m_sessions[0]) ==
                       origin_observer_oracle::same_height_aid(h.m_sessions[0], k.m_sessions[0]),
                   "Eager source observer preserves every original comparison");
    __ESBMC_assert(session_proof::same_height(h, k) == origin_observer_oracle::same_height(h, k),
                   "Eager height owner observer preserves every original comparison");
    __ESBMC_assert(origin_participants_proof::same_heading(p, q) == origin_observer_oracle::same_heading(p, q),
                   "Eager heading observer preserves every original comparison");
    __ESBMC_assert(origin_participants_proof::same_tilt(t, u) == origin_observer_oracle::same_tilt(t, u),
                   "Eager tilt observer preserves every original comparison");
}

#if FORMAL_ESKF_PROOF_COVARIANCE_WITNESS
namespace origin_observer_oracle
{
using frame_relation::selected_column;
using Cells = formal_eskf::verification::CovarianceRow<formal_eskf::verification::CovarianceRow<double>>;

// Independent original selector; its complete coefficient correspondence is
// checked by the covariance witness profiles and native all-index controls.
double original_cell(Cells const & rows, unsigned row, unsigned column)
{
    return row == 0    ? selected_column(rows.c0, column)
           : row == 1  ? selected_column(rows.c1, column)
           : row == 2  ? selected_column(rows.c2, column)
           : row == 3  ? selected_column(rows.c3, column)
           : row == 4  ? selected_column(rows.c4, column)
           : row == 5  ? selected_column(rows.c5, column)
           : row == 6  ? selected_column(rows.c6, column)
           : row == 7  ? selected_column(rows.c7, column)
           : row == 8  ? selected_column(rows.c8, column)
           : row == 9  ? selected_column(rows.c9, column)
           : row == 10 ? selected_column(rows.c10, column)
           : row == 11 ? selected_column(rows.c11, column)
           : row == 12 ? selected_column(rows.c12, column)
           : row == 13 ? selected_column(rows.c13, column)
                       : selected_column(rows.c14, column);
}
} // namespace origin_observer_oracle

void verify_origin_witness(geographic_frame_proof::Frame a, geographic_frame_proof::Frame b, unsigned row,
                           unsigned column)
{
    __ESBMC_assume(row < 15 && column < 15);
    frame_relation::select_covariance(row, column);
    auto unrelated = b;
    unrelated.m_candidate.covariance = a.m_candidate.covariance;
    bool const expected =
        geographic_frame_proof::same_frame(a, unrelated) &&
        geographic_frame_proof::same(
            origin_observer_oracle::original_cell(covariance_oracle::cells(a.m_candidate.covariance), row, column),
            origin_observer_oracle::original_cell(covariance_oracle::cells(b.m_candidate.covariance), row, column));
    __ESBMC_assert(origin_participants_proof::same_navigation(a, b) == expected,
                   "Origin witness retains every noncovariance field and the arbitrary selected scratch coefficient");
}
#endif

#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
