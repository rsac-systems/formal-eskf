// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/gnss_quality.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible GNSS quality witness"); }

float nondet_float() { std::abort(); }

enum class InputCase
{
    normal,
    repeated,
    future,
    velocity_missing,
    expired,
    latitude,
    longitude,
    ellipsoid,
    dop,
    fix,
    velocity,
    accuracy,
    msl,
    datum_epoch,
    spoofed,
    epv_limit,
    epv_over,
    separation_limit,
    separation_over,
    step_limit,
    step_over,
    logical_source,
    physical_source,
    generation,
};

int main()
{
    using namespace session_gnss_quality_proof;
    unsigned cases = 0;
    for (auto scenario : {InputCase::normal,
                          InputCase::repeated,
                          InputCase::future,
                          InputCase::velocity_missing,
                          InputCase::expired,
                          InputCase::latitude,
                          InputCase::longitude,
                          InputCase::ellipsoid,
                          InputCase::dop,
                          InputCase::fix,
                          InputCase::velocity,
                          InputCase::accuracy,
                          InputCase::msl,
                          InputCase::datum_epoch,
                          InputCase::spoofed,
                          InputCase::epv_limit,
                          InputCase::epv_over,
                          InputCase::separation_limit,
                          InputCase::separation_over,
                          InputCase::step_limit,
                          InputCase::step_over,
                          InputCase::logical_source,
                          InputCase::physical_source,
                          InputCase::generation})
    {
        // Vary initialization independently of the three aiding switches.
        for (unsigned controls = 0; controls < 16; ++controls)
        {
            for (auto decision : {Decision::accepted, Decision::waiting, Decision::rejected, Decision::invalid_call})
            {
                for (bool conversion : {false, true})
                {
                    for (bool datum : {false, true})
                    {
                        for (bool fault : {false, true})
                        {
                            Session owner{session_proof::profile::session_parameters<Session>()};
                            owner.m_session_id = 7;
                            owner.m_frame_epoch = 9;
                            owner.m_evaluation_order = UINT64_MAX;
                            owner.m_time_us = 1000;
                            owner.m_covariance_time_us = 997;
                            owner.m_completed_fusion_us = 996;
                            owner.m_initialized = controls & 8;
                            owner.m_gnss_fusion = {bool(controls & 1), bool(controls & 2), bool(controls & 4)};
                            owner.m_settings.gnss.maximum_sample_age_us = 10;
                            owner.m_gnss.input.time_us = 990;
                            owner.m_gnss.input.arrival_time_us = 1001;
                            owner.m_gnss.input.generation = owner.m_gnss.generation = 11;
                            owner.m_gnss.device_id = 21;
                            owner.m_gnss.sample_time_us = 980;
                            owner.m_gnss.lifecycle.m_state.velocity.active = true;
                            owner.m_gnss.lifecycle.m_state.velocity.last_fuse_time_us = 975;
                            owner.m_gnss.quality.m_last_pass_us = 974;
                            owner.m_gnss.quality.m_qualified = true;
                            owner.m_gnss.previous_fix.m_time_us = 973;
                            owner.m_gnss.previous_altitude = -0.;
                            owner.m_gnss.previous_ellipsoid_altitude = NAN;
                            owner.m_gnss.position_rejected = true;
                            owner.m_gnss.velocity_rejected = true;
                            owner.m_gnss.position_test_ratio = -0.;
                            owner.m_gnss.velocity_test_ratios = Session::vector3_type::from_row_major({1., 2., 3.});
                            owner.m_gnss.reference = {20., 120., 140.};
                            owner.m_gnss.reference_stamp.time_us = fault ? 970 : 0;
                            owner.m_gnss.reference_generation = 4;
                            for (auto & event : owner.m_innovations.position)
                            {
                                event = {false, true, true, 965, NAN, -0.};
                            }
                            for (auto & event : owner.m_innovations.velocity)
                            {
                                event = {false, true, false, 964, 1., 2.};
                            }
                            owner.m_gnss.metadata_valid = fault;
                            owner.m_gnss.quality_result.decision = Decision::waiting;
                            owner.m_gnss.quality_result.horizontal_drift = NAN;
                            owner.m_gnss.quality_result.last_fail_us = 100;
                            owner.m_gnss_quality_evaluated = fault;
                            owner.m_gnss_quality_motion = {!fault, fault};
                            owner.m_gnss.context.land = {990, bool(controls & 2), fault, !fault, false};
                            owner.m_gnss.context.vehicle = {990, bool(controls & 4), !fault, false};
                            owner.m_gnss.sample = {978, Decision::accepted, false};
                            owner.m_fault = fault;
                            owner.m_fault_count = owner.m_statistics.errors = owner.m_statistics.rejections =
                                UINT64_MAX;
                            owner.m_failure_status = Status::ill_conditioned;
                            owner.m_failure_operation = Operation::bias_reset;
                            owner.m_state.p_n(0) = -0.;
                            owner.m_covariance(14, 0) = NAN;
                            owner.m_covariance(0, 14) = -0.;
                            auto & gps = owner.m_gnss.input.sample;
                            gps.stamp.time_us = 995;
                            gps.stamp.source.device_id = 21;
                            gps.stamp.source.calibration_count = 31;
                            gps.latitude_deg = 25.;
                            gps.longitude_deg = 121.;
                            gps.altitude_ellipsoid_m = 150.;
                            gps.altitude_msl_m = 130.;
                            gps.hdop = gps.vdop = 1.;
                            gps.fix_type = 3;
                            gps.satellites = 9;
                            gps.velocity_valid = true;
                            gps.horizontal_accuracy_m = 1.;
                            gps.vertical_accuracy_m = 2.;
                            gps.speed_accuracy_m_s = 0.2;
                            owner.m_gnss.quality_parameters.maximum_vertical_accuracy = 5.;

                            switch (scenario)
                            {
                            case InputCase::normal:
                                break;
                            case InputCase::repeated:
                                owner.m_gnss.sample_time_us = 990;
                                break;
                            case InputCase::future:
                                owner.m_gnss.input.time_us = 1001;
                                break;
                            case InputCase::velocity_missing:
                                gps.velocity_valid = false;
                                break;
                            case InputCase::expired:
                                owner.m_gnss.input.time_us = 989;
                                break;
                            case InputCase::latitude:
                                gps.latitude_deg = 91.;
                                break;
                            case InputCase::longitude:
                                gps.longitude_deg = NAN;
                                break;
                            case InputCase::ellipsoid:
                                gps.altitude_ellipsoid_m = INFINITY;
                                break;
                            case InputCase::dop:
                                gps.hdop = -1.;
                                break;
                            case InputCase::fix:
                                gps.fix_type = 2;
                                break;
                            case InputCase::velocity:
                                gps.velocity_n(2) = NAN;
                                break;
                            case InputCase::accuracy:
                                gps.horizontal_accuracy_m = -1.;
                                break;
                            case InputCase::msl:
                                gps.altitude_msl_m = NAN;
                                break;
                            case InputCase::datum_epoch:
                                gps.stamp.time_us = 0;
                                break;
                            case InputCase::spoofed:
                                gps.spoofed = true;
                                break;
                            case InputCase::epv_limit:
                            case InputCase::epv_over:
                                gps.vertical_accuracy_m = scenario == InputCase::epv_limit ? 5. : 6.;
                                break;
                            case InputCase::separation_limit:
                            case InputCase::separation_over:
                                // Negative separation exercises the absolute bound.
                                gps.altitude_msl_m = scenario == InputCase::separation_limit ? 270. : 271.;
                                break;
                            case InputCase::step_limit:
                            case InputCase::step_over:
                                owner.m_height_datum.m_time_us = 980;
                                owner.m_height_datum.m_separation = scenario == InputCase::step_limit ? 25. : 26.;
                                break;
                            case InputCase::logical_source:
                                gps.stamp.source.logical_stream_id = 5;
                                gps.stamp.source.device_id = 22;
                                break;
                            case InputCase::physical_source:
                                gps.stamp.source.device_id = 22;
                                break;
                            case InputCase::generation:
                                owner.m_gnss.input.generation = 12;
                                break;
                            }
                            Results results{};
                            results.conversion = conversion ? Status::success : Status::out_of_range;
                            results.datum = datum;
                            results.sample.time_us = 987;
                            results.sample.position_reference_time_us = 800;
                            results.sample.velocity_n(1) = -0.;
                            results.quality.decision = decision;
                            results.quality.status = datum ? Status::success : Status::domain_error;
                            results.quality.vertical_speed = NAN;
                            results.quality.horizontal_speed = -0.;
                            results.quality.last_pass_us = 888;
                            results.monitor.m_last_pass_us = 555;
                            results.monitor.m_velocity(1) = NAN;
                            results.sine = 0.25;
                            results.cosine = 0.75;
                            check(owner, results);
                            ++cases;
                        }
                    }
                }
            }
        }
    }
    std::printf("GNSS quality admission native cases: %u\n", cases);
}
