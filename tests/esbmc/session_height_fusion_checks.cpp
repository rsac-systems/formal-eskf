// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/height_fusion.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible height transaction witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace height_fusion_proof;
    enum class Failure
    {
        none,
        admission_domain,
        admission_frame,
        frame,
        current,
        origin,
        origin_datum,
        current_datum,
        reference,
        update,
        recovery,
        output_fault,
        output_refusal
    };
    double const accuracies[]{0., -0., -1., .5, 2., NAN, INFINITY, -INFINITY};
    unsigned count = 0;
    for (unsigned mode = 0; mode < 256; ++mode)
    {
        for (unsigned reset = 0; reset < 4; ++reset)
        {
            for (auto stop :
                 {Failure::none, Failure::admission_domain, Failure::admission_frame, Failure::frame, Failure::current,
                  Failure::origin, Failure::origin_datum, Failure::current_datum, Failure::reference, Failure::update,
                  Failure::recovery, Failure::output_fault, Failure::output_refusal})
            {
                Session owner({});
                owner.m_time_us = 1000;
                owner.m_covariance_time_us = 999;
                owner.m_completed_fusion_us = 900;
                owner.m_navigation_frame.m_working.m_initialized = mode & 1;
                owner.m_gnss.reference_stamp.time_us = mode & 2 ? 100 : 0;
                owner.m_gnss.sample.time_us = mode & 4 ? 800 : 0;
                owner.m_gnss.metadata_valid = mode & 8;
                owner.m_gnss.input.sample.altitude_msl_m = mode & 16 ? 123. : NAN;
                owner.m_gnss.input.sample.vertical_accuracy_m = accuracies[mode % 8];
                owner.m_gnss.input.sample.stamp = {810, {13, 17, 19}};
                owner.m_gnss.input.generation = 23;
                owner.m_msl_initialized = mode & 32;
                owner.m_fault = mode & 128;
                owner.m_fault_count = owner.m_statistics.errors = UINT64_MAX;
                owner.m_failure_status = Status::domain_error;
                owner.m_failure_operation = Operation::prediction;
                owner.m_gnss_fusion = {bool(mode & 1), bool(mode & 2), bool(mode & 4)};
                owner.m_gnss.lifecycle.m_state.velocity.active = mode & 8;
                owner.m_barometer.time_us = 600;
                owner.m_barometer.sample.stamp = {650, {29, 31, 37}};
                owner.m_barometer.sample.altitude_m = -0.;
                owner.m_barometer.generation = 41;
                owner.m_settings.height.barometer_variance = 7.;
                owner.m_settings.height.minimum_gnss_noise_m = .25;
                owner.m_state.p_n = Vector::from_row_major({4., 5., -0.});
                owner.m_origin.height_ellipsoid_m = 300.;
                owner.m_origin.altitude_msl_m = 250.;
                owner.m_origin_control.relative_height_ellipsoid_m = 80.;
                owner.m_height_datum.m_time_us = 810;
                owner.m_height_datum.m_separation = 50.;
                owner.m_statistics.baro_updates = owner.m_statistics.rejections = UINT64_MAX;
                owner.m_gnss.corrections = UINT64_MAX;
                owner.m_height_aiding.m_sessions[0].generation = 43;
                owner.m_height_aiding.m_sessions[1].bias.value = -0.;
                owner.m_height_aiding.m_tick = 991;
                owner.m_continuity.m_state.epoch_us = 993;
                owner.m_continuity.m_state.position.m_rank = 1;
                owner.m_continuity.m_state.position.m_axes(1, 0) = 1.;
                owner.m_innovations.height[0].time_us = 123;
                owner.m_innovations.height[1].innovation = NAN;
                for (unsigned row = 0; row < 15; ++row)
                {
                    for (unsigned column = 0; column < 15; ++column)
                    {
                        owner.m_covariance(row, column) = row * 15 + column + 1.;
                    }
                }
                owner.m_covariance(14, 0) = -0.;
                owner.m_covariance(0, 14) = NAN;

                Results results{};
                results.admission.within_domain = stop != Failure::admission_domain;
                results.admission.within_frame = stop != Failure::admission_frame;
                results.frame.rotation = Matrix::from_row_major({0., 0., 1., 0., 1., 0., -1., 0., 0.});
                results.offset = Vector::from_row_major({1., 2., 3.});
                results.rotated_offset =
                    Vector::from_row_major({accuracies[mode % 8], 11., accuracies[(mode + 3) % 8]});
                results.variance = accuracies[(mode + 5) % 8];
                results.current.point.height_ellipsoid_m = 100.;
                results.origin.point.height_ellipsoid_m = 90.;
                results.origin_msl = 40.;
                results.current_msl = 50.;
                results.qualified = mode & 64;
                results.affected = mode & 16;
                results.frame_status = stop == Failure::frame ? Status::non_finite_input : Status::success;
                results.current.status = stop == Failure::current ? Status::non_finite_result : Status::success;
                results.origin.status = stop == Failure::origin ? Status::out_of_range : Status::success;
                results.origin_msl_status = stop == Failure::origin_datum ? Status::domain_error : Status::success;
                results.current_msl_status =
                    stop == Failure::current_datum ? Status::non_finite_result : Status::success;
                results.reference_status = stop == Failure::reference ? Status::ill_conditioned : Status::success;
                results.recovery_status = stop == Failure::recovery ? Status::out_of_range : Status::success;
                results.output_status = stop == Failure::output_fault ? Status::non_finite_result : Status::success;
                results.output_return = stop != Failure::output_fault && stop != Failure::output_refusal;
                results.reference = owner.m_height_aiding;
                results.reference.m_origin_altitude = 44.;
                results.reference.m_sessions[1].generation = 88;
                results.updated = results.reference;
                results.updated.m_sessions[0].fused_time = mode & 1 ? 1000 : 1001;
                results.updated.m_sessions[1].fused_time = mode & 2 ? 1000 : 999;
                results.updated.m_tick = 1000;
                results.updated.m_barometer_lpf = NAN;
                results.state = owner.m_state;
                results.state.p_n(2) = 60.;
                results.state.b_a(1) = 70.;
                results.covariance = owner.m_covariance;
                results.covariance(0, 14) = 77.;
                results.covariance(14, 0) = -0.;
                results.basis = Matrix::from_row_major({0., 1., 0., 0., 0., -1., -1., 0., 0.});
                results.recovered = owner.m_continuity;
                results.recovered.m_state.position.m_rank = 0;
                results.recovered.m_state.epoch_us = 9999;
                results.result.status = stop == Failure::update ? Status::domain_error : Status::success;
                results.result.height_resets = reset & 1 ? 2 : 0;
                results.result.velocity_resets = reset & 2 ? 1 : 0;
                results.result.rejected = 3;
                results.result.fused = 2;
                results.result.height_delta = 8.;
                results.result.velocity_delta = 9.;
                results.result.position_delta_n = Vector::from_row_major({1., 2., 3.});
                results.result.velocity_delta_n = Vector::from_row_major({4., 5., 6.});
                results.result.diagnostics[0].innovation = NAN;
                results.result.diagnostics[1].test_ratio = -0.;
                results.result.evidence[0].fusion.innovation(0) = NAN;
                results.result.evidence[1].fusion.test_ratio(0) = -0.;
                Receipt input{};
                input.latest_time_us = 777;
                input.push_time_us = 778;
                input.generation = 779;
                check(owner, input, results);
                ++count;
            }
        }
    }
    std::printf("Height transaction native cases: %u\n", count);
}
