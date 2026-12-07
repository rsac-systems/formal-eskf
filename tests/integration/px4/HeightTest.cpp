// SPDX-License-Identifier: BSD-3-Clause
#include "ModuleTest.hpp"

#include <cmath>
#include <limits>
#include <px4_platform_common/param.h>

namespace formal_eskf::testing
{
namespace
{
using Source = FormalEskf::height_type::Source;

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

void height_source_change(bool calibration)
{
    HeightFixture test;
    test.send_barometer = true;
    test.advance(3000);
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
} // namespace formal_eskf::testing
