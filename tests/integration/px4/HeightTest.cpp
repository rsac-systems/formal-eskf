// SPDX-License-Identifier: BSD-3-Clause
#include "ModuleTest.hpp"

#include <bit>
#include <cmath>
#include <limits>
#include <px4_platform_common/param.h>

namespace formal_eskf::testing
{
namespace
{
using Source = FormalEskf::height_type::Source;

template <typename Matrix> bool same_bits(Matrix const & a, Matrix const & b)
{
    for (std::size_t row = 0; row < Matrix::row_count; ++row)
    {
        for (std::size_t column = 0; column < Matrix::column_count; ++column)
        {
            if (std::bit_cast<std::uint64_t>(a(row, column)) != std::bit_cast<std::uint64_t>(b(row, column)))
            {
                return false;
            }
        }
    }
    return true;
}

class HeightFixture
{
public:
    HeightFixture()
    {
        barometer.baro_device_id = 301;
        barometer.baro_alt_meter = 538.f;
        gps.device_id = 201;
        gps.fix_type = 3;
        gps.satellites_used = 12;
        gps.latitude_deg = 47.397742;
        gps.longitude_deg = 8.545594;
        gps.altitude_msl_m = 488.;
        gps.altitude_ellipsoid_m = 535.;
        gps.hdop = gps.vdop = .7f;
        gps.eph = .7f;
        gps.epv = 1.f;
        gps.s_variance_m_s = .2f;
        gps.vel_ned_valid = true;
        land.landed = land.at_rest = true;
    }

    void step()
    {
        ++ticks;
        auto const epoch = input.imu.timestamp_sample + 4000;
        land.timestamp = epoch;
        expect(land_pub.publish(land), "publish actual historical height context");
        if (send_barometer && ticks % 3 == 0)
        {
            barometer.timestamp = barometer.timestamp_sample = epoch;
            expect(barometer_pub.publish(barometer), "publish supplied air-data altitude without reconversion");
        }
        if (send_gps && ticks % 13 == 0)
        {
            gps.timestamp = gps.timestamp_sample = epoch;
            expect(gps_pub.publish(gps), "publish real paired-height GNSS sample");
        }
        if (send_magnetic && ticks % 3 == 1)
        {
            vehicle_magnetometer_s magnetic{};
            magnetic.timestamp = magnetic.timestamp_sample = epoch;
            magnetic.device_id = 401;
            magnetic.magnetometer_ga[0] = .22f;
            magnetic.magnetometer_ga[2] = .43f;
            expect(magnetic_pub.publish(magnetic), "publish real heading aid for geographic attachment");
        }
        input.step();
        expect(!input.filter.m_session.fault(), "ordinary height events preserve a healthy session");
    }

    void advance(unsigned milliseconds)
    {
        for (unsigned i = 0; i < milliseconds / 4; ++i)
        {
            step();
        }
    }

    void navigate()
    {
        send_barometer = send_gps = send_magnetic = true;
        advance(18000);
        auto const & session = input.filter.m_session;
        expect(session.navigation_frame().initialized() && session.m_msl_initialized &&
                   session.height_aiding().session(Source::gnss).active &&
                   session.height_aiding().session(Source::barometer).active &&
                   session.height_aiding().reference() == Source::gnss,
               "real quality and source warmup establish concurrent height aiding with GNSS reference");
    }

    ImuFixture input;
    vehicle_air_data_s barometer{};
    sensor_gps_s gps{};
    vehicle_land_detected_s land{};
    bool send_barometer{}, send_gps{}, send_magnetic{};
    unsigned ticks{};
    uORB::Publication<vehicle_air_data_s> barometer_pub{ORB_ID(vehicle_air_data)};
    uORB::Publication<sensor_gps_s> gps_pub{ORB_ID(vehicle_gps_position)};
    uORB::Publication<vehicle_magnetometer_s> magnetic_pub{ORB_ID(vehicle_magnetometer)};
    uORB::Publication<vehicle_land_detected_s> land_pub{ORB_ID(vehicle_land_detected)};
};
} // namespace

void height_warmup(bool extended)
{
    if (extended)
    {
        std::int32_t const delay_ms = 239, barometer_ms = 40;
        expect(param_set_no_notification(param_find("FESKF_DELAY_MS"), &delay_ms) == 0 &&
                   param_set_no_notification(param_find("FESKF_BARO_DLY"), &barometer_ms) == 0,
               "select supported nondefault history and barometer delay before startup");
    }
    HeightFixture test;
    test.advance(1000);
    auto & session = test.input.filter.m_session;
    auto const expected = extended ? 60U : 50U; // ceil(D / 4 ms), less than round(1.5 D / 4 ms).
    expect(session.tilt_alignment().aligned() && session.height_aiding().barometer_warmup_samples() == expected &&
               session.m_observations.m_barometer.get_length() == 128,
           "effective timing determines warmup independently of reserved observation storage");
    unsigned selected = 0;
    double lowpass = 0.;
    test.send_barometer = true;
    for (unsigned i = 0; i < 500 && selected <= expected; ++i)
    {
        test.barometer.baro_alt_meter = 538.f + float(i / 3) * .01f;
        auto const old_time = session.height_aiding().session(Source::barometer).sample_time;
        test.step();
        auto const & owner = session.height_aiding();
        auto const & aid = owner.session(Source::barometer);
        if (aid.sample_time != old_time)
        {
            ++selected;
            auto const & selected_sample = session.m_barometer;
            double const altitude = selected_sample.sample.altitude_m;
            lowpass = selected == 1 ? altitude : .9 * lowpass + .1 * altitude;
            expect(selected_sample.time_us == selected_sample.sample.stamp.time_us - (extended ? 40000 : 0) - 2000 &&
                       selected_sample.time_us <= session.fusion_time_us() &&
                       std::abs(owner.m_barometer_lpf - lowpass) < 1e-10 && owner.m_barometer_samples == selected &&
                       aid.active == (selected > expected),
                   "each real delayed valid event counts once, retains its epoch and drives the specified LPF");
        }
        if (i % 7 == 0)
        {
            auto const receipt = session.m_observations.barometer_receipt().push_time_us;
            auto const count = owner.m_barometer_samples;
            auto duplicate = test.barometer;
            duplicate.timestamp_sample = session.m_observations.m_barometer_time.sample_time_us;
            duplicate.timestamp = clock_us;
            expect(test.barometer_pub.publish(duplicate), "publish duplicate without advancing IMU");
            test.input.filter.Run();
            expect(session.m_observations.barometer_receipt().push_time_us == receipt &&
                       owner.m_barometer_samples == count,
                   "duplicate arrival contributes neither receipt freshness nor a warmup event");
            auto invalid = test.barometer;
            invalid.timestamp = invalid.timestamp_sample = clock_us;
            invalid.baro_alt_meter = std::numeric_limits<float>::quiet_NaN();
            expect(test.barometer_pub.publish(invalid), "publish a new invalid altitude without advancing IMU");
            test.input.filter.Run();
            expect(session.m_observations.barometer_receipt().push_time_us == receipt &&
                       owner.m_barometer_samples == count,
                   "nonfinite new traffic cannot refresh receipt or replace a selected valid warmup event");
        }
    }
    expect(selected == expected + 1 && session.height_aiding().session(Source::barometer).active,
           "source starts on N+1 selected valid events, not an IMU tick or reserved-slot count");
}

void height_relative_sign(bool upward)
{
    HeightFixture test;
    test.send_barometer = true;
    test.advance(3000);
    auto & session = test.input.filter.m_session;
    auto const before = session.state().p_n(2);
    auto const progress = session.statistics().baro_updates;
    double const change = upward ? 2. : -2.;
    test.barometer.baro_alt_meter += float(change);
    bool selected = false;
    for (unsigned i = 0; i < 200 && !selected; ++i)
    {
        test.step();
        if (session.m_barometer.time_us != 0 &&
            session.m_barometer.sample.altitude_m == double(test.barometer.baro_alt_meter))
        {
            selected = true;
            auto const & aid = session.height_aiding().session(Source::barometer);
            expect(aid.fusion.decision == runtime::FusionDecision::fused &&
                       std::abs(aid.fusion.innovation(0) + change) < 1e-3 &&
                       (session.state().p_n(2) - before) * change < 0. && session.statistics().baro_updates > progress,
                   "Up-positive model-altitude change produces opposite Down residual and actual position correction");
        }
    }
    auto const capabilities = session.capabilities(clock_us);
    expect(selected && capabilities.vertical_position.available && !capabilities.msl_altitude.available &&
               !session.navigation_frame().initialized() && !session.m_height_datum.initialized(),
           "relative barometric correction supplies no fabricated geographic or MSL datum");
}

void height_source_change(bool calibration, bool protection)
{
    HeightFixture test;
    test.send_barometer = true;
    test.advance(3000);
    if (protection)
    {
        test.land.landed = test.land.at_rest = false;
        test.land.in_ground_effect = true;
        test.advance(400);
        expect(test.input.filter.m_session.ground_effect().active, "activate protection before replacing source");
    }
    auto & session = test.input.filter.m_session;
    auto const seed = session.m_seed_time_us;
    auto const generation = session.m_observations.barometer_generation();
    auto const resets = session.resets().height_count;
    expect(session.height_aiding().session(Source::barometer).active && session.m_observations.entries()[2] > 0,
           "source replacement begins with an active source and old delayed packets still pending");
    if (calibration)
    {
        ++test.barometer.calibration_count;
    }
    else
    {
        ++test.barometer.baro_device_id;
    }
    test.barometer.baro_alt_meter += 50.f;
    while (session.m_observations.barometer_generation() == generation)
    {
        test.step();
    }
    expect(session.m_observations.entries()[2] == 1 && session.m_admissions[2].result.source_discarded > 0 &&
               !session.height_aiding().session(Source::barometer).active && session.resets().height_count == resets,
           "new receipt retires old pending samples and cannot keep the older delayed source active");
    bool selected_new = false;
    for (unsigned i = 0; i < 450; ++i)
    {
        test.step();
        if (session.m_barometer.time_us != 0)
        {
            selected_new = true;
            expect(session.m_barometer.generation == generation + 1 &&
                       session.m_barometer.sample.altitude_m == double(test.barometer.baro_alt_meter),
                   "only the replacement altitude reaches the delayed owner after the source change");
        }
    }
    expect(!protection || session.ground_effect().active,
           "source replacement cannot erase independent ground-effect protection");
    auto const & aid = session.height_aiding().session(Source::barometer);
    expect(session.m_seed_time_us == seed && aid.active && aid.generation == generation + 1 &&
               aid.device_id == test.barometer.baro_device_id &&
               aid.calibration_count == test.barometer.calibration_count && selected_new,
           "the new generation requalifies through delayed warmup without restarting INS");
}

void height_other_source(bool lose_barometer)
{
    HeightFixture test;
    test.navigate();
    auto & session = test.input.filter.m_session;
    auto const resets = session.resets().height_count;
    auto const seed = session.m_seed_time_us;
    test.send_barometer = !lose_barometer;
    test.send_gps = lose_barometer;
    test.advance(2000);
    auto const & owner = session.height_aiding();
    expect(owner.session(Source::barometer).active == !lose_barometer &&
               owner.session(Source::gnss).active == lose_barometer &&
               owner.reference() == (lose_barometer ? Source::gnss : Source::barometer) &&
               session.capabilities(clock_us).vertical_position.available && session.resets().height_count == resets &&
               session.m_seed_time_us == seed,
           "losing either publisher retains independent height support without reseeding or a loss-triggered reset");
}

void height_simultaneous_outliers(bool falling)
{
    HeightFixture test;
    test.navigate();
    test.land.landed = test.land.at_rest = false;
    test.advance(400);
    auto & session = test.input.filter.m_session;
    auto const resets = session.resets().height_count;
    auto const velocity_time = session.report(FormalEskf::session_type::Group::gnss_velocity).last_correction_us;
    test.barometer.baro_alt_meter += 100.f;
    test.gps.altitude_msl_m += falling ? 100. : -100.;
    test.gps.altitude_ellipsoid_m += falling ? 100. : -100.;
    test.advance(600);
    auto const & owner = session.height_aiding();
    expect(owner.session(Source::barometer).active && owner.session(Source::gnss).active &&
               session.m_vertical_health.state().bad_vertical_acceleration == falling &&
               session.gnss_state().quality_result.decision == runtime::GnssQualityDecision::accepted &&
               session.resets().height_count == resets &&
               session.report(FormalEskf::session_type::Group::gnss_velocity).last_correction_us > velocity_time,
           "height outliers preserve independent velocity progress and do not request a new reset");
    for (Source source : {Source::barometer, Source::gnss})
    {
        auto const & aid = owner.session(source);
        expect(aid.fusion.diagnostics_valid && aid.fusion.test_ratio(0) > 1. && aid.innovation_limited == falling &&
                   aid.fusion.decision ==
                       (falling ? runtime::FusionDecision::fused : runtime::FusionDecision::rejected),
               "opposed height errors reject; agreeing apparent-falling evidence permits bounded vertical fusion");
        using Group = FormalEskf::session_type::Group;
        using Outcome = runtime::FusionDiagnostic::Outcome;
        auto const group = source == Source::barometer ? Group::barometer : Group::gnss_height;
        auto const & report = session.report(group);
        FormalEskf::Diagnostics snapshot{};
        expect(test.input.filter.read_diagnostics(snapshot), "read actual height diagnostic exchange");
        auto const & wire = snapshot.session.groups[static_cast<std::size_t>(group)];
        expect(report.gate_valid && report.dimension == 1 && report.innovation_limited == falling &&
                   report.outcome == (falling ? Outcome::corrected : Outcome::rejected) &&
                   report.innovation[0] == aid.fusion.innovation(0) &&
                   report.fusion_innovation[0] == aid.fusion_innovation && wire.innovation == report.innovation &&
                   wire.fusion_innovation == report.fusion_innovation && wire.test_ratio == report.test_ratio &&
                   wire.outcome == report.outcome && wire.epoch.selection_time_us == aid.sample_time &&
                   wire.epoch.evaluation_time_us <= session.fusion_time_us(),
               "real height diagnostics preserve rejected raw evidence separately from the bounded applied residual");
        if (falling)
        {
            double const expected =
                std::copysign(5. * std::sqrt(aid.fusion.innovation_variance(0)), aid.fusion.innovation(0));
            expect(std::abs(aid.fusion_innovation - expected) < 1e-12 &&
                       std::abs(aid.fusion_innovation) < std::abs(aid.fusion.innovation(0)),
                   "the selected correction is the signed five-sigma limit while raw rejection evidence remains");
        }
    }
}

void gravity_aiding_sequence()
{
    HeightFixture test;
    test.navigate();
    auto & session = test.input.filter.m_session;
    auto const gravity = session.gravity().corrections;
    auto const stationary = session.m_zero_velocity.state().successes;
    test.advance(500);
    expect(session.gnss_state().lifecycle.state().velocity.active && session.gravity().corrections == gravity &&
               session.m_zero_velocity.state().successes == stationary,
           "retained real GNSS velocity inhibits gravity/ZUPT between receiver packets");

    test.send_gps = false;
    test.advance(8000);
    expect(!session.gnss_state().lifecycle.state().velocity.active &&
               !session.gnss_state().lifecycle.state().horizontal_position.active &&
               session.height_aiding().session(Source::barometer).active && session.gravity().corrections > gravity &&
               session.m_zero_velocity.state().successes > stationary,
           "loss of real GNSS releases gravity and stationary aiding while height-only barometer continues");
    test.send_gps = true;
    test.advance(5000);
    expect(session.gnss_state().lifecycle.state().velocity.active,
           "genuine GNSS quality recovery resumes real velocity aiding");
    auto const recovered_gravity = session.gravity().corrections;
    auto const recovered_stationary = session.m_zero_velocity.state().successes;
    test.advance(500);
    expect(session.gravity().corrections == recovered_gravity &&
               session.m_zero_velocity.state().successes == recovered_stationary,
           "recovered real aiding stops both independent constraints without clearing their prior success history");
}

void gravity_late_failure(bool stationary)
{
    HeightFixture test;
    test.send_barometer = true;
    test.advance(8000);
    auto & module = test.input.filter;
    auto & session = module.m_session;
    using Group = FormalEskf::session_type::Group;
    expect(session.height_aiding().session(Source::barometer).active && session.tilt_alignment().aligned() &&
               session.m_zero_velocity.state().successes > 0,
           "real rest and barometer updates precede the fault-injection boundary");
    // Align a genuine 12 ms barometer stream with the next 204 ms stationary
    // tick (the strict 200 ms boundary at a 4 ms filter period).
    auto const barometer_phase = (session.m_zero_velocity.state().last_success_us + 204000) % 12000;
    bool injected = false;
    for (unsigned i = 0; i < 300 && !injected; ++i)
    {
        // Split the actual adapter phases only to inject AFTER a real height
        // commit. Normal producer/Run composition is covered by the other cases.
        auto const epoch = test.input.imu.timestamp_sample + 4000;
        test.land.timestamp = epoch;
        expect(test.land_pub.publish(test.land), "retain actual delayed rest context");
        if (epoch % 12000 == barometer_phase)
        {
            test.barometer.timestamp = test.barometer.timestamp_sample = epoch;
            expect(test.barometer_pub.publish(test.barometer), "queue an actual height measurement");
        }
        test.input.imu.timestamp = epoch + 500;
        test.input.imu.timestamp_sample = epoch;
        clock_us = epoch + 700;
        expect(test.input.publication.publish(test.input.imu), "supply the actual IMU endpoint");
        auto const updates = module.read_inputs();
        expect(updates.imu, "split adapter reads the real uORB update");
        module.process_imu(module.decode_imu(updates.sample));
        if (updates.barometer)
        {
            session.receive_barometer(module.decode_barometer(module.m_baro), clock_us);
        }
        expect(session.fusion_ready(), "real delayed history is ready before split completion");
        session.begin_fusion();
        auto const & receipt = session.report(Group::barometer);
        auto const & z = session.m_zero_velocity.state();
        bool const due = session.fusion_time_us() - z.last_success_us > 200000;
        if (receipt.last_correction_us == session.fusion_time_us() && (!stationary || due))
        {
            auto const before = session.state();
            auto const covariance = session.covariance();
            auto const barometer_updates = session.statistics().baro_updates;
            auto const height_epoch = receipt.last_correction_us;
            auto const prior_success = z.last_success_us;
            if (stationary)
            {
                // Invalid correction premise, not an admissible covariance.
                session.m_parameters.minimum_quaternion_norm = NAN;
                expect(!session.complete_fusion(std::nullopt),
                       "later actual ZUPT correction rejects invalid norm policy");
            }
            else
            {
                // Explicit private gravity boundary: the independent Run cases
                // above establish the sampler's real inputs and scheduling.
                FormalEskf::ImuInput input = session.imu_history().latest()->sample;
                input.time_us = session.fusion_time_us();
                auto rates = input.mean_rates();
                rates.specific_force_b(0) = NAN;
                session.fuse_gravity(input, rates, 0);
                expect(!session.complete_fusion(std::nullopt), "a failed gravity phase blocks later completion");
            }
            expect(session.fault() && session.m_fault_count == 1 &&
                       session.m_failure_operation ==
                           (stationary ? runtime::InsOperation::zero_velocity : runtime::InsOperation::gravity) &&
                       session.statistics().baro_updates == barometer_updates &&
                       session.report(Group::barometer).last_correction_us == height_epoch &&
                       session.m_zero_velocity.state().last_success_us == prior_success &&
                       same_bits(session.covariance(), covariance) && same_bits(session.state().p_n, before.p_n) &&
                       same_bits(session.state().v_n, before.v_n) &&
                       same_bits(session.state().q_nb.coefficients(), before.q_nb.coefficients()) &&
                       same_bits(session.state().b_a, before.b_a) && same_bits(session.state().b_g, before.b_g),
                   "later failure preserves its input state/P and earlier real height commit with one fault event");
            module.publish_status(clock_us);
            auto const capabilities = session.capabilities(clock_us);
            estimator_status_flags_s flags{};
            uORB::Subscription flags_sub{ORB_ID(estimator_status_flags)};
            expect(!capabilities.attitude.available && !capabilities.horizontal_position.available &&
                       flags_sub.copy(&flags) && !flags.cs_tilt_align,
                   "failure publication cannot leave a healthy attitude or navigation claim");
            injected = true;
        }
        else
        {
            expect(session.complete_fusion(std::nullopt), "complete intervening real fusion before fault injection");
            session.update_bias_stability();
        }
    }
    expect(injected, "reach a genuine preceding barometer commit and eligible later correction");
}

void ground_effect_excluded()
{
    HeightFixture test;
    test.send_barometer = true;
    test.advance(4000);
    test.land.landed = test.land.at_rest = false;
    test.land.in_ground_effect = true;
    test.advance(400);
    auto const & session = test.input.filter.m_session;
    auto const d = session.diagnostics(clock_us);
    expect(!d.ground_effect_supported && !d.ground_effect.active && d.ground_effect_counts.admitted == 0 &&
               d.ground_effect_capacity == 0 && d.ground_effect_deadzone_m == 0 &&
               session.height_aiding().session(Source::barometer).active == bool(ESKF_CFG_BAROMETER),
           "excluding protection or its barometer dependency prevents policy work while remaining sources operate");
}

void ground_effect_residual(bool upward, bool outlier)
{
    HeightFixture test;
    test.navigate();
    test.land.landed = test.land.at_rest = false;
    test.land.in_ground_effect = true;
    test.advance(400);
    auto & session = test.input.filter.m_session;
    expect(session.ground_effect().active, "real land publication activates delayed protection before the dip");
    auto const height_resets = session.resets().height_count;
    test.barometer.baro_alt_meter += upward ? 3.f : (outlier ? -100.f : -3.f);
    auto const target = double(test.barometer.baro_alt_meter);
    bool selected = false;
    for (unsigned i = 0; i < 80 && !selected; ++i)
    {
        auto const progress = session.statistics().baro_updates;
        auto const bias_before = session.height_aiding().session(Source::barometer).bias.value;
        test.step();
        if (session.m_barometer.time_us == 0 || session.m_barometer.sample.altitude_m != target)
        {
            continue;
        }
        selected = true;
        auto const & aid = session.height_aiding().session(Source::barometer);
        double const raw = aid.fusion.innovation(0);
        double const deadzone = formal_eskf::px4::profile::height::ground_effect_deadzone_m;
        double const expected = raw > 0 ? std::max(raw - deadzone, 0.) : raw;
        expect(aid.fusion.diagnostics_valid && (upward ? raw < 0 : raw > 0) &&
                   (aid.fusion.test_ratio(0) > 1.) == outlier && !aid.innovation_limited &&
                   !session.m_vertical_health.state().bad_vertical_acceleration &&
                   session.resets().height_count == height_resets,
               "raw signed residual and gate remain independent of the one-sided deadzone");
        expect(aid.fusion.decision == (outlier ? runtime::FusionDecision::rejected : runtime::FusionDecision::fused) &&
                   session.statistics().baro_updates == progress + unsigned(!outlier),
               "raw rejection cannot become a correction merely because protection is active");
        if (!outlier)
        {
            expect(std::abs(aid.fusion_innovation - expected) < 1e-12 &&
                       (aid.bias.value - bias_before) * (upward ? 1. : -1.) > 0.,
                   "only positive residual is reduced; real nonreference offset training continues");
        }
        auto const & gnss = session.height_aiding().session(Source::gnss);
        expect(gnss.active && gnss.fusion.decision == runtime::FusionDecision::fused &&
                   gnss.fusion_innovation == gnss.fusion.innovation(0),
               "barometer protection cannot alter independent GNSS height residuals");
        test.input.filter.publish_status(clock_us);
        estimator_status_flags_s flags{};
        estimator_status_s status{};
        uORB::Subscription flags_sub{ORB_ID(estimator_status_flags)}, status_sub{ORB_ID(estimator_status)};
        expect(flags_sub.copy(&flags) && status_sub.copy(&status) && flags.cs_gnd_effect &&
                   (status.control_mode_flags & (1ULL << status.CS_GND_EFFECT)),
               "named and packed mode flags agree even for zero deadzone or a rejected barometer event");
    }
    expect(selected, "consume the actual delayed modified barometer event");
}

void ground_effect_reference()
{
    HeightFixture test;
    test.navigate();
    test.land.landed = test.land.at_rest = false;
    test.land.in_ground_effect = true;
    test.advance(400);
    auto & session = test.input.filter.m_session;
    auto const resets = session.resets().height_count;
    test.send_gps = false;
    test.advance(2000);
    expect(session.height_aiding().reference() == Source::barometer && session.ground_effect().active &&
               session.resets().height_count == resets,
           "loss of GNSS reference does not clear independently admitted protection or reset height");
    test.send_gps = true;
    test.advance(5000);
    expect(session.height_aiding().reference() == Source::gnss && session.ground_effect().active &&
               session.height_aiding().session(Source::barometer).active &&
               session.resets().height_count == static_cast<std::uint8_t>(resets + 1),
           "GNSS re-entry performs its required height reset; protection remains independent of reference recovery");
}

void ground_effect_limited()
{
    HeightFixture test;
    test.navigate();
    test.land.landed = test.land.at_rest = false;
    test.land.in_ground_effect = true;
    test.advance(400);
    // Real agreeing apparent-falling innovations establish the existing health
    // permission; protection cannot manufacture that permission itself.
    test.barometer.baro_alt_meter += 100.f;
    test.gps.altitude_msl_m += 100.;
    test.gps.altitude_ellipsoid_m += 100.;
    test.advance(600);
    auto & session = test.input.filter.m_session;
    expect(session.m_vertical_health.state().bad_vertical_acceleration && session.ground_effect().active,
           "real opposing-model height evidence establishes independent vertical-acceleration permission");
    test.barometer.baro_alt_meter -= 200.f;
    auto const target = double(test.barometer.baro_alt_meter);
    bool selected = false;
    for (unsigned i = 0; i < 80 && !selected; ++i)
    {
        test.step();
        if (session.m_barometer.time_us == 0 || session.m_barometer.sample.altitude_m != target)
        {
            continue;
        }
        selected = true;
        auto const & aid = session.height_aiding().session(Source::barometer);
        double const limit = 5. * std::sqrt(aid.fusion.innovation_variance(0));
        double const deadzone = formal_eskf::px4::profile::height::ground_effect_deadzone_m;
        double const expected = std::max(limit - deadzone, 0.);
        expect(session.m_vertical_health.state().bad_vertical_acceleration && aid.innovation_limited &&
                   aid.fusion.innovation(0) > limit && aid.fusion.test_ratio(0) > 1. &&
                   aid.fusion.decision == runtime::FusionDecision::fused &&
                   std::abs(aid.fusion_innovation - expected) < 1e-12,
               "raw gate precedes authorized five-sigma limit, then the one-sided deadzone; raw evidence survives");
        expect(deadzone == 0 || expected < limit,
               "positive deadzone distinguishes limit-then-reduce from the reversed order");
    }
    expect(selected, "reach the actual delayed positive outlier while the independent health permission is active");
}
} // namespace formal_eskf::testing
